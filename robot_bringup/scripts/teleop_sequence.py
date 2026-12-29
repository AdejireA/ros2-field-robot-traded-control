#!/usr/bin/env python3
"""
teleop_sequence: automated operator for the Condition B bypass.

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

# Conservative, deliberately slower than keyboard_teleop's MAX_LIN/MAX_ANG
# (0.50 m/s / 0.80 rad/s) — this is a controlled manoeuvre close to a
# physical obstruction, not a claim about typical human-operator speed.
BYPASS_LIN = 0.18       # m/s
BYPASS_ANG = 0.35       # rad/s

# The rock was widened 1.3 m -> 2.0 m (west face now flush against ridge r2,
# bypass only on the east). The robot's x=2.0 corridor line is now 0.30 m
# INSIDE the rock's east face (2.30), and the rock's leading (south) edge is
# only ~1.05 m north of the takeover point, so the old 26 deg diagonal clipped
# the rock's south-east corner. Steepened so the robot is east of the rock's
# east face + radius before it draws level with the rock.
TURN_ANGLE = 1.00        # rad (~57 deg) yaw change for TURN_TO_BYPASS
                          #   (was 0.45 / ~26 deg -- see redesign note above)
RETURN_TURN_ANGLE = 0.55 # rad (~32 deg) -- was 0.35. The outbound/return
                          # lateral shift is now ~0.90 m (x 2.0 <-> 2.90),
                          # not 0.6 m; at the old 20 deg the ADVANCE_TO_CENTRE
                          # leg would exceed its 10 s phase timeout.
YAW_TOLERANCE = 0.05      # rad, "realigned" check (TURN_BACK, REALIGN_NORTH)
CLEAR_MARGIN_Y = 0.5      # m past the obstruction's far (north) edge
CENTRELINE_TOLERANCE_M = 0.25  # m -- matches nav2_params.yaml's own
                                 # xy_goal_tolerance; see module docstring

STOPPED_LIN = ec.ODOM_LINEAR_STOPPED
STOPPED_ANG = ec.ODOM_ANGULAR_STOPPED

# TURN_TO_BYPASS rotates in place. In a test run, creeping forward while turning
# consumed the ~1.1 m of longitudinal room
# between the B1 trigger pose (y ~ -1.35) and the C1 rock south face (y ~
# -0.25) before the ~57 deg (TURN_ANGLE = 1.0 rad) bypass heading was reached
# -- the phase then failed closed. Spending that clearance budget on heading
# instead of forward motion is the minimal fix. TURN_ANGLE, the geometric
# completion criterion, the angular direction and the fail-closed timeout are
# all UNCHANGED -- only this phase's linear command changes (0.18 -> 0.0).
# ADVANCE_BYPASS still creeps forward at BYPASS_LIN afterwards, unchanged.
TURN_TO_BYPASS_LIN = 0.0     # m/s -- rotate in place

# The per-phase fallback timeouts now live in experiment_common
# (TELEOP_PHASE_TIMEOUTS_S) as the shared source of truth, so
# run_experiment.py's OUTER wait on this sequence is sized from the SAME
# numbers and cannot silently fall below their sum (the 45 s-vs-69 s bug).
# Values are unchanged.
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

        # per-phase teleop_phase_start / teleop_phase_end events on the SAME
        # /experiment/event stream run_experiment.py uses, so
        # experiment_recorder timestamps them on the sim clock alongside every
        # other orchestration event. Each teleop_phase_end carries
        # completion=GEOMETRIC_CONDITION vs completion=FALLBACK_TIMEOUT -- the
        # state machine knows which at the transition instant, so this is NOT
        # inferred later from the final done string. Movement logic is
        # unchanged.
        self._event_pub = self.create_publisher(String, '/experiment/event', 10)

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(String, '/teleop_sequence/trigger', self._trigger_cb, 10)

        # Raw /odom -- body-frame velocity only (frame-invariant, used for
        # the STABILISE stopped-check). NOT used for absolute position.
        self._lin = 0.0
        self._ang = 0.0
        self._have_odom = False

        # tf2-derived MAP-frame pose -- used for every absolute-position check
        # (ADVANCE_BYPASS, ADVANCE_CLEAR) and for yaw.
        self._map_pose = ec.MapPoseTracker(self)
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._yaw = 0.0
        self._have_map_pose = False

        self._phase = None
        self._phase_start_t = 0.0
        self._start_yaw = 0.0

        # per-intervention geometry, set from the trigger message (or left at
        # the Corridor-3 / B2 default).
        self._corridor_x = ec.INTERVENTIONS[1]['corridor_x']
        self._bypass_offset_x = ec.INTERVENTIONS[1]['bypass_offset_x']
        self._obstruction_y = ec.OBSTRUCTION_Y
        self._intervention_id = ec.INTERVENTIONS[1]['id']

        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._tick)
        # readiness check: publish an explicit IDLE status at startup
        # (transient_local) so reset_trial.py can confirm this node is up AND
        # not already mid-manoeuvre before a trial begins.
        self._publish_phase('IDLE')
        self.get_logger().info(
            'teleop_sequence ready, idle (waiting on /teleop_sequence/trigger "start_bypass")')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_cb(self, msg: Odometry):
        # Body-frame velocity only -- frame-invariant, used for the
        # STABILISE stopped-check. Position/yaw come from _map_pose (below).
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
        if not tokens or tokens[0] != 'start_bypass':
            return
        if self._phase is not None:
            self.get_logger().warn('trigger received while already running — ignored')
            return
        # Parse optional per-intervention geometry; keep the B2/Corridor-3
        # defaults for any missing key.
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
        """Diagnostic event onto /experiment/event (recorder timestamps it)."""
        m = String()
        m.data = text
        self._event_pub.publish(m)

    def _diag_fields(self):
        """Pose / heading / body-speed snapshot common to every phase event."""
        return (f'map_x={self._pos_x:.3f} map_y={self._pos_y:.3f} '
                f'yaw={self._yaw:.4f} '
                f'yaw_delta_from_start={_wrap(self._yaw - self._start_yaw):.4f} '
                f'body_lin={self._lin:.3f} body_ang={self._ang:.3f}')

    def _end_phase(self, completion, extra=''):
        """Emit teleop_phase_end for the phase now ending. `completion` is
        'GEOMETRIC_CONDITION' or 'FALLBACK_TIMEOUT' -- known here, at the
        transition, never inferred afterwards. Called before _set_phase()
        advances self._phase (or before _finish())."""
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
        """Success => every phase met its geometric condition; failure => `failed_phase`
        did not, and `fail_reason` says why (currently only
        'fallback_timeout'). The old "done timeout (fallback timeouts: ...)"
        success-with-caveats string is gone -- a bypass that used any timeout
        is now a FAILURE, not a qualified success."""
        self._phase = None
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
        """A safety-critical phase did not meet its geometric completion condition within
        its bound. Stop the robot, emit an explicit failure event, and end the
        sequence -- NEVER advance to the next phase on a timeout (in a test run,
        blind fallback progression drove the robot into the C1 rock)."""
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
        """Geometric condition satisfied -> advance to next_phase. Phase
        timeout -> FAIL CLOSED via _fail_phase() (stop + end sequence),
        NOT a silent transition. `extra` is the phase-specific target/error
        string carried on both the teleop_phase_end and the failure event."""
        if natural_condition:
            self._end_phase('GEOMETRIC_CONDITION', extra)
            self._set_phase(next_phase)
            return True
        if self._timed_out():
            self._end_phase('FALLBACK_TIMEOUT', extra)
            self._fail_phase('fallback_timeout', extra)
            return True
        return False

    def _tick(self):
        if self._phase is None:
            return

        self._refresh_map_pose()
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
            # ROTATE IN PLACE (linear_x = TURN_TO_BYPASS_LIN = 0.0). bypass
            # side is EAST: turning east from a north heading is clockwise,
            # i.e. NEGATIVE angular.z (REP103) -- direction unchanged from
            # before.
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
            # Opposite sign of TURN_TO_BYPASS: steer back toward the
            # corridor centreline (west, if the bypass side was east).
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
