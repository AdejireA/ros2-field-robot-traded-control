#!/usr/bin/env python3
"""
teleop_sequence: automated operator for the bypass in Conditions B, D and E.

Publishes to /cmd_vel_teleop, the same input a person uses through
keyboard_teleop.py, so arbitration_node cannot tell the two apart. It never
publishes /cmd_vel and never changes the mode; run_experiment.py does that
through /mode. Using a program instead of a person makes the manoeuvre
repeatable and keeps operator skill out of the results.

The node is idle until it receives this std_msgs/String on
/teleop_sequence/trigger:

  start_bypass corridor_x=<X> bypass_offset_x=<X> obstruction_y=<Y> intervention_id=<ID>

A missing key falls back to the Corridor 3 (B2) value in experiment_common, so
a bare "start_bypass" also works. The manoeuvre is the same in both corridors
and only the x values differ. Phases:

  STABILISE         wait until odometry shows the robot at rest
  TURN_TO_BYPASS    rotate in place by TURN_ANGLE toward the bypass side
  ADVANCE_BYPASS    drive until map x reaches the bypass offset
  TURN_BACK         turn back to the original heading
  ADVANCE_CLEAR     drive until map y is CLEAR_MARGIN_Y past the rock
  TURN_TO_CENTRE    turn toward the corridor centre-line
  ADVANCE_TO_CENTRE drive until map x is within CENTRELINE_TOLERANCE_M of it
  REALIGN_NORTH     turn back to the original heading
  DONE              publish /teleop_sequence/done and go idle

Losing the operator (Condition E). Two more keys make the node go silent
partway through, as if the operator's link had failed:

  start_bypass ... silence_phase=ADVANCE_CLEAR silence_after_s=2.0

Once that phase has lasted that long, the node stops publishing. It sends no
zero command and no further phases run. It reports the phase as SILENT and emits
a manual_silence_start event. The message "end_silence" on the trigger topic
makes it send one zero command, report 'done failure ... reason=silenced' and go
idle.

CENTRELINE_TOLERANCE_M (0.25 m) matches xy_goal_tolerance in nav2_params.yaml
and leaves at least 1.4 m from the robot's centre to either ridge.

Positions and headings use the map-frame pose from
experiment_common.MapPoseTracker. Raw /odom is used only for the at-rest check.

Each phase has a time limit (PHASE_TIMEOUT_S). If a phase runs out of time the
takeover has failed: the node commands zero velocity, emits a
teleop_sequence_failure event and publishes

  done failure phase=<PHASE> reason=fallback_timeout intervention_id=<ID>

It does not move on to the next phase, because in an early test that drove the
robot into the rock. "done success ..." therefore means every phase met its
geometric condition. run_experiment.py returns to AUTO only on "done success".
"""
import math
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import experiment_common as ec

# Slower than the limits in keyboard_teleop (0.50 m/s and 0.80 rad/s), because
# the robot passes close to the rock. These speeds do not represent how a human
# operator would drive.
BYPASS_LIN = 0.18       # m/s
BYPASS_ANG = 0.35       # rad/s

# Angle turned away from the corridor direction before passing the rock. The
# rock's south edge is only about 1 m ahead of the takeover point, so the robot
# has to turn steeply to clear the rock's south-east corner.
TURN_ANGLE = 1.00  # rad (about 57 degrees)
# Angle for steering back to the corridor centre line, in radians (about 32
# degrees). The robot has to move about 0.90 m sideways, and a smaller angle
# would not finish within the 10 s limit.
RETURN_TURN_ANGLE = 0.55
YAW_TOLERANCE = 0.05  # rad
CLEAR_MARGIN_Y = 0.5  # m past the far (north) edge of the rock
CENTRELINE_TOLERANCE_M = 0.25  # m, same as xy_goal_tolerance in nav2_params.yaml

STOPPED_LIN = ec.ODOM_LINEAR_STOPPED
STOPPED_ANG = ec.ODOM_ANGULAR_STOPPED

# Turn on the spot. Moving forward while turning used up the space in front of
# the rock before the turn was finished.
TURN_TO_BYPASS_LIN = 0.0  # m/s

# Time limit for each phase. They are stored in experiment_common.py so that
# run_experiment.py can work out how long to wait for the whole sequence.
PHASE_TIMEOUT_S = dict(ec.TELEOP_PHASE_TIMEOUTS_S)

PUBLISH_RATE_HZ = 10.0


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TeleopSequence(Node):

    def __init__(self):
        super().__init__('teleop_sequence')

        self._pub = self.create_publisher(TwistStamped, '/cmd_vel_teleop', 10)
        status_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self._phase_pub = self.create_publisher(String, '/teleop_sequence/phase', status_qos)
        self._done_pub = self.create_publisher(String, '/teleop_sequence/done', 10)

        # The start and end of each phase are published on the same event topic
        # that run_experiment.py uses, so the recorder saves them all with
        # simulation timestamps. The end event says whether the phase reached
        # its target (GEOMETRIC_CONDITION) or ran out of time
        # (FALLBACK_TIMEOUT).
        self._event_pub = self.create_publisher(String, '/experiment/event', 10)

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(String, '/teleop_sequence/trigger', self._trigger_cb, 10)

        # Speed from wheel odometry, used to check that the robot has stopped.
        self._lin = 0.0
        self._ang = 0.0
        self._have_odom = False

        # Position and heading on the map, from tf2.
        self._map_pose = ec.MapPoseTracker(self)
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._yaw = 0.0
        self._have_map_pose = False

        self._phase = None
        self._phase_start_t = 0.0
        self._start_yaw = 0.0

        # Position of the rock and the path past it. Set by the trigger
        # message; the B2 values are the default.
        self._corridor_x = ec.INTERVENTIONS[1]['corridor_x']
        self._bypass_offset_x = ec.INTERVENTIONS[1]['bypass_offset_x']
        self._obstruction_y = ec.OBSTRUCTION_Y
        self._intervention_id = ec.INTERVENTIONS[1]['id']

        # Condition E: where to go silent (None = never), and whether the node
        # is silent now.
        self._silence_phase = None
        self._silence_after_s = 0.0
        self._silent = False

        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._tick)
        # Report IDLE at startup so that reset_trial.py can confirm this node
        # is running and not in the middle of a manoeuvre.
        self._publish_phase('IDLE')
        self.get_logger().info(
            'teleop_sequence ready, idle (waiting on /teleop_sequence/trigger "start_bypass")')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry):
        # Only the speed is used here. Position and heading come from
        # _map_pose.
        self._lin = msg.twist.twist.linear.x
        self._ang = msg.twist.twist.angular.z
        self._have_odom = True

    def _refresh_map_pose(self):
        pose = self._map_pose.get_pose()
        if pose is not None:
            self._pos_x, self._pos_y, self._yaw = pose
            self._have_map_pose = True

    def _trigger_cb(self, msg: String):
        tokens = msg.data.strip().split()
        if tokens and tokens[0] == 'end_silence':
            if self._silent:
                self._finish(success=False, failed_phase=self._phase, fail_reason='silenced')
            return
        if not tokens or tokens[0] != 'start_bypass':
            return
        if self._phase is not None:
            self.get_logger().warn('trigger received while already running — ignored')
            return
        # Read the values given in the message. Missing ones keep the B2
        # default.
        kv = {}
        for tok in tokens[1:]:
            if '=' in tok:
                k, v = tok.split('=', 1)
                kv[k] = v
        try:
            self._corridor_x = float(kv.get('corridor_x', self._corridor_x))
            self._bypass_offset_x = float(kv.get('bypass_offset_x', self._bypass_offset_x))
            self._obstruction_y = float(kv.get('obstruction_y', self._obstruction_y))
        except ValueError:
            self.get_logger().warn(f'malformed trigger params {msg.data!r} — using defaults')
        self._intervention_id = kv.get('intervention_id', self._intervention_id)
        self._silence_phase = kv.get('silence_phase')
        try:
            self._silence_after_s = float(kv.get('silence_after_s', 0.0))
        except ValueError:
            self._silence_after_s = 0.0
        self.get_logger().info(
            f'trigger: intervention_id={self._intervention_id} corridor_x={self._corridor_x} '
            f'bypass_offset_x={self._bypass_offset_x} obstruction_y={self._obstruction_y}')
        self._refresh_map_pose()
        self._start_yaw = self._yaw
        self._set_phase('STABILISE')

    def _publish_phase(self, phase):
        msg = String()
        msg.data = phase
        self._phase_pub.publish(msg)

    def _emit_event(self, text):
        """Publish an event for the recorder to save."""
        m = String()
        m.data = text
        self._event_pub.publish(m)

    def _diag_fields(self):
        """Position, heading and speed as text, added to every phase event."""
        return (f'map_x={self._pos_x:.3f} map_y={self._pos_y:.3f} '
                f'yaw={self._yaw:.4f} '
                f'yaw_delta_from_start={_wrap(self._yaw - self._start_yaw):.4f} '
                f'body_lin={self._lin:.3f} body_ang={self._ang:.3f}')

    def _end_phase(self, completion, extra=''):
        """Publish the end of the current phase. `completion` is
        'GEOMETRIC_CONDITION' or 'FALLBACK_TIMEOUT'. Call it before moving to
        the next phase.
        """
        if self._phase is None:
            return
        dur = self._now() - self._phase_start_t
        self._emit_event(
            f'teleop_phase_end intervention_id={self._intervention_id} '
            f'phase={self._phase} completion={completion} '
            f'duration_s={dur:.3f} t_sim={self._now():.4f} '
            f'{self._diag_fields()}'
            + (f' {extra}' if extra else ''))

    def _set_phase(self, phase):
        self._phase = phase
        self._phase_start_t = self._now()
        self._publish_phase(phase)
        self._emit_event(
            f'teleop_phase_start intervention_id={self._intervention_id} '
            f'phase={phase} t_sim={self._phase_start_t:.4f} '
            f'{self._diag_fields()}')
        self.get_logger().info(f'teleop_sequence phase -> {phase}')

    def _finish(self, success: bool, failed_phase=None, fail_reason=None):
        """End the sequence and report the result. It is a success only if
        every phase reached its target. Otherwise `failed_phase` names the
        phase and `fail_reason` gives the cause.
        """
        self._phase = None
        self._silent = False
        self._silence_phase = None
        self._publish_cmd(0.0, 0.0)
        if success:
            status = f'done success intervention_id={self._intervention_id}'
        else:
            status = (f'done failure phase={failed_phase} reason={fail_reason} '
                      f'intervention_id={self._intervention_id}')
        msg = String()
        msg.data = status
        self._done_pub.publish(msg)
        self._publish_phase('IDLE')
        self.get_logger().info(f'teleop_sequence done: {status}')

    def _publish_cmd(self, lin, ang):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = lin
        msg.twist.angular.z = ang
        self._pub.publish(msg)

    def _elapsed(self):
        return self._now() - self._phase_start_t

    def _timed_out(self):
        return self._elapsed() > PHASE_TIMEOUT_S.get(self._phase, 15.0)

    def _fail_phase(self, reason, extra=''):
        """Stop the robot and end the sequence because a phase ran out of time.
        Going on to the next phase from the wrong position is unsafe; in an
        early test it drove the robot into the rock.
        """
        phase = self._phase
        dur = self._now() - self._phase_start_t
        self._publish_cmd(0.0, 0.0)
        self._emit_event(
            f'teleop_sequence_failure intervention_id={self._intervention_id} '
            f'phase={phase} reason={reason} duration_s={dur:.3f} '
            f't_sim={self._now():.4f} {self._diag_fields()}'
            + (f' {extra}' if extra else ''))
        self._finish(success=False, failed_phase=phase, fail_reason=reason)

    def _advance_or_fail(self, natural_condition, next_phase, extra=''):
        """Move to next_phase if the target was reached, or fail if the phase
        has run out of time. `extra` is text describing the target and the
        error, added to the events.
        """
        if natural_condition:
            self._end_phase('GEOMETRIC_CONDITION', extra)
            self._set_phase(next_phase)
            return True
        if self._timed_out():
            self._end_phase('FALLBACK_TIMEOUT', extra)
            self._fail_phase('fallback_timeout', extra)
            return True
        return False

    def _go_silent(self):
        """Stop publishing, without a final zero command (Condition E)."""
        self._silent = True
        self._emit_event(
            f'manual_silence_start intervention_id={self._intervention_id} '
            f'phase={self._phase} t_sim={self._now():.4f} {self._diag_fields()}')
        self._publish_phase('SILENT')
        self.get_logger().info('teleop_sequence is now silent')

    def _tick(self):
        if self._phase is None or self._silent:
            return

        self._refresh_map_pose()
        if self._phase == self._silence_phase and self._elapsed() >= self._silence_after_s:
            self._go_silent()
            return
        if not self._have_odom or not self._have_map_pose:
            self._publish_cmd(0.0, 0.0)
            return

        if self._phase == 'STABILISE':
            self._publish_cmd(0.0, 0.0)
            stopped = abs(self._lin) < STOPPED_LIN and abs(self._ang) < STOPPED_ANG
            self._advance_or_fail(stopped, 'TURN_TO_BYPASS',
                             extra=(f'target=at_rest '
                                    f'stopped_lin_thresh={STOPPED_LIN} '
                                    f'stopped_ang_thresh={STOPPED_ANG}'))

        elif self._phase == 'TURN_TO_BYPASS':
            # Turn on the spot towards the open side of the rock. In ROS a
            # negative angular.z is a clockwise turn, which is towards the east
            # when facing north.
            turn_sign = -1.0 if ec.BYPASS_SIDE == 'east' else 1.0
            self._publish_cmd(TURN_TO_BYPASS_LIN, turn_sign * BYPASS_ANG)
            delta = abs(_wrap(self._yaw - self._start_yaw))
            self._advance_or_fail(delta >= TURN_ANGLE, 'ADVANCE_BYPASS',
                             extra=(f'linear_cmd={TURN_TO_BYPASS_LIN:.3f} '
                                    f'rotate_in_place=true '
                                    f'start_yaw={self._start_yaw:.4f} '
                                    f'current_yaw={self._yaw:.4f} '
                                    f'target_yaw_delta={TURN_ANGLE:.4f} '
                                    f'actual_yaw_delta={delta:.4f} '
                                    f'ang_err={TURN_ANGLE - delta:.4f}'))

        elif self._phase == 'ADVANCE_BYPASS':
            self._publish_cmd(BYPASS_LIN, 0.0)
            if ec.BYPASS_SIDE == 'east':
                reached = self._pos_x >= self._bypass_offset_x
            else:
                reached = self._pos_x <= self._bypass_offset_x
            self._advance_or_fail(reached, 'TURN_BACK',
                             extra=(f'target_x={self._bypass_offset_x:.4f} '
                                    f'pos_err_x={self._bypass_offset_x - self._pos_x:.4f}'))

        elif self._phase == 'TURN_BACK':
            turn_sign = 1.0 if ec.BYPASS_SIDE == 'east' else -1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            ang_err = abs(_wrap(self._yaw - self._start_yaw))
            realigned = ang_err <= YAW_TOLERANCE
            self._advance_or_fail(realigned, 'ADVANCE_CLEAR',
                             extra=(f'target_yaw={self._start_yaw:.4f} '
                                    f'ang_err={ang_err:.4f} yaw_tol={YAW_TOLERANCE}'))

        elif self._phase == 'ADVANCE_CLEAR':
            self._publish_cmd(BYPASS_LIN, 0.0)
            clear_y = self._obstruction_y + ec.OBSTRUCTION_DEPTH_Y / 2.0 + CLEAR_MARGIN_Y
            reached = self._pos_y >= clear_y
            self._advance_or_fail(reached, 'TURN_TO_CENTRE',
                             extra=(f'target_y={clear_y:.4f} '
                                    f'pos_err_y={clear_y - self._pos_y:.4f}'))

        elif self._phase == 'TURN_TO_CENTRE':
            # Turn the other way, back towards the corridor centre line.
            turn_sign = 1.0 if ec.BYPASS_SIDE == 'east' else -1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            delta = abs(_wrap(self._yaw - self._start_yaw))
            self._advance_or_fail(delta >= RETURN_TURN_ANGLE, 'ADVANCE_TO_CENTRE',
                             extra=(f'target_yaw_delta={RETURN_TURN_ANGLE:.4f} '
                                    f'actual_yaw_delta={delta:.4f} '
                                    f'ang_err={RETURN_TURN_ANGLE - delta:.4f}'))

        elif self._phase == 'ADVANCE_TO_CENTRE':
            self._publish_cmd(BYPASS_LIN, 0.0)
            pos_err_x = self._pos_x - self._corridor_x
            reached = abs(pos_err_x) < CENTRELINE_TOLERANCE_M
            self._advance_or_fail(reached, 'REALIGN_NORTH',
                             extra=(f'target_x={self._corridor_x:.4f} '
                                    f'pos_err_x={pos_err_x:.4f} '
                                    f'centreline_tol={CENTRELINE_TOLERANCE_M}'))

        elif self._phase == 'REALIGN_NORTH':
            turn_sign = -1.0 if ec.BYPASS_SIDE == 'east' else 1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            ang_err = abs(_wrap(self._yaw - self._start_yaw))
            realigned = ang_err <= YAW_TOLERANCE
            extra = (f'target_yaw={self._start_yaw:.4f} '
                     f'ang_err={ang_err:.4f} yaw_tol={YAW_TOLERANCE}')
            if realigned:
                self._end_phase('GEOMETRIC_CONDITION', extra)
                self._finish(success=True)
            elif self._timed_out():
                self._end_phase('FALLBACK_TIMEOUT', extra)
                self._fail_phase('fallback_timeout', extra)

    def destroy_node(self):
        self._publish_cmd(0.0, 0.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
