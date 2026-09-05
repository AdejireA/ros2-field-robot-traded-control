#!/usr/bin/env python3
"""
teleop_sequence — deterministic, pose/heading-driven scripted manual
manoeuvre for Condition B (obstruction bypass).

Publishes ONLY to /cmd_vel_teleop — exactly the same input arbitration_node
accepts from a human at the keyboard (mode_arbitration/arbitration_node.py
is untouched and unaware of this node). It never publishes to /cmd_vel and
never requests mode changes itself; mode transfer (AUTO<->MANUAL) is done
by run_experiment.py via /mode, same as a human operator would do with
keyboard_teleop. This node supplies a reproducible substitute for keyboard-
driving skill for the formal per-condition trials (Phase B1 instruction:
results should not depend on operator skill); a human operator using
keyboard_teleop.py remains a valid way to run this scenario for pilots /
diagnostics (P6).

Idle until it receives std_msgs/String "start_bypass" on
/teleop_sequence/trigger. Then runs a phase state machine gated primarily
on /odom pose/heading (not fixed sleeps):

  STABILISE      -> wait until odom shows the robot at rest (post-takeover stop)
  TURN_TO_BYPASS -> turn toward the bypass side while creeping forward, until
                    yaw has rotated by TURN_ANGLE from the heading recorded
                    at trigger time
  ADVANCE_BYPASS -> drive forward on that heading until the robot's MAP-FRAME
                    x reaches experiment_common.BYPASS_OFFSET_X (past the
                    obstruction, on the bypass side)
  TURN_BACK      -> turn back toward the original heading until yaw is back
                    within YAW_TOLERANCE of it
  ADVANCE_CLEAR  -> drive straight until the robot's MAP-FRAME y is past the
                    obstruction's far edge by CLEAR_MARGIN_Y
  TURN_TO_CENTRE -> (Phase B1-fix2 blocker #3) turn back toward the corridor
                    centreline side while creeping forward, by RETURN_TURN_ANGLE
                    from the original (north) heading
  ADVANCE_TO_CENTRE -> drive on that heading until MAP-FRAME x is back within
                    CENTRELINE_TOLERANCE_M of the corridor-3 centreline
                    (experiment_common.CORRIDOR3_X) -- NOT required to hit
                    x=2.000000 exactly; see the tolerance note below
  REALIGN_NORTH  -> turn back until yaw is within YAW_TOLERANCE of the
                    original heading
  DONE           -> publish /teleop_sequence/done and go idle

Independent review (Phase B1-fix2) found the manoeuvre cleared the rock but
left the robot parked at the bypass offset (x=2.90, was x=2.6 before the
2026-09-05 rock-geometry redesign) instead of returning to the Corridor-3
centreline (x=2.0) before handing back to AUTO. TURN_TO_CENTRE
/ ADVANCE_TO_CENTRE / REALIGN_NORTH close that gap with the same pose/heading-
gated approach as the outbound bypass, using the SAME map-frame pose source.
CENTRELINE_TOLERANCE_M = 0.25 m is not an arbitrary choice: it matches
nav2_params.yaml's own `xy_goal_tolerance: 0.25` (controller_server's
general_goal_checker and DWB's FollowPath) — i.e. "close enough that Nav2's
own goal checker would already call this the target pose", and it leaves the
robot at least ~1.6 m from either corridor-3 ridge surface (§ obstruction
geometry: ridge r3 surface at x=3.70, so even at x=2.0+0.25=2.25 there is
3.70-2.25=1.45 m clearance, and the west ridge r2 surface at 0.30 leaves
2.25-0.30=1.95 m — both comfortably above the corridor centre-to-ridge margin
used everywhere else in this design).

Phase B1-fix (blocker #3, "map/odom frame mismatch"): BYPASS_OFFSET_X and
OBSTRUCTION_CENTER are MAP-frame constants. ADVANCE_BYPASS/ADVANCE_CLEAR now
compare against experiment_common.MapPoseTracker's tf2-derived map-frame
pose, not raw /odom pose (which is in the ODOM frame — rotated/offset from
MAP by the static map->odom transform and therefore not comparable to
map-frame constants). The TURN_TO_BYPASS/TURN_BACK yaw checks are RELATIVE
deltas from the heading recorded at trigger time; a relative yaw delta is
identical in both frames (they differ only by a fixed rotation offset), so
those two phases also now read yaw from the map-frame tracker for a single
consistent pose source, though the raw-odom yaw would have given the same
delta. Raw /odom LINEAR/ANGULAR VELOCITY (STABILISE's stopped-check) is
unchanged — twist is reported in the body frame and needs no transform.

Every phase also has a fixed max duration (PHASE_TIMEOUT_S) as a FALLBACK
ONLY, per Phase B1 instruction: pose-based exit conditions are primary: the
timeout exists solely so the sequence cannot hang forever if /odom stops
updating (sensor dropout), not as the intended termination path. A phase
that only finished via its timeout is reported honestly in
/teleop_sequence/done (e.g. "done timeout (fallback timeouts:
ADVANCE_BYPASS)") rather than silently reported as a clean success.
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

# RUNTIME CONDITION B GEOMETRY REDESIGN (2026-09-05): the rock was widened
# 1.3 m -> 2.0 m (west face now flush against ridge r2, bypass only on the
# east). The robot's x=2.0 corridor line is now 0.30 m INSIDE the rock's
# east face (2.30), and the rock's leading (south) edge is only ~1.05 m
# north of the takeover point, so the old 26 deg diagonal clipped the
# rock's south-east corner. Steepened so the robot is east of the rock's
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

PHASE_TIMEOUT_S = {
    'STABILISE': 3.0,
    'TURN_TO_BYPASS': 8.0,
    'ADVANCE_BYPASS': 12.0,
    'TURN_BACK': 8.0,
    'ADVANCE_CLEAR': 12.0,
    'TURN_TO_CENTRE': 8.0,
    'ADVANCE_TO_CENTRE': 10.0,
    'REALIGN_NORTH': 8.0,
}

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

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(String, '/teleop_sequence/trigger', self._trigger_cb, 10)

        # Raw /odom -- body-frame velocity only (frame-invariant, used for
        # the STABILISE stopped-check). NOT used for absolute position.
        self._lin = 0.0
        self._ang = 0.0
        self._have_odom = False

        # tf2-derived MAP-frame pose -- used for every absolute-position
        # check (ADVANCE_BYPASS, ADVANCE_CLEAR) and for yaw (blocker #3).
        self._map_pose = ec.MapPoseTracker(self)
        self._pos_x = 0.0
        self._pos_y = 0.0
        self._yaw = 0.0
        self._have_map_pose = False

        self._phase = None
        self._phase_start_t = 0.0
        self._start_yaw = 0.0
        self._timeout_phases = []

        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._tick)
        # readiness check (blocker #13): publish an explicit IDLE status at
        # startup (transient_local) so reset_trial.py can confirm this node
        # is up AND not already mid-manoeuvre before a trial begins.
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
        if msg.data.strip() != 'start_bypass':
            return
        if self._phase is not None:
            self.get_logger().warn('trigger received while already running — ignored')
            return
        self._refresh_map_pose()
        self._start_yaw = self._yaw
        self._timeout_phases = []
        self._set_phase('STABILISE')

    def _publish_phase(self, phase):
        msg = String()
        msg.data = phase
        self._phase_pub.publish(msg)

    def _set_phase(self, phase):
        self._phase = phase
        self._phase_start_t = self._now()
        self._publish_phase(phase)
        self.get_logger().info(f'teleop_sequence phase -> {phase}')

    def _finish(self, success: bool):
        self._phase = None
        self._publish_cmd(0.0, 0.0)
        if self._timeout_phases:
            tag = ','.join(self._timeout_phases)
            status = f'done {"success" if success else "timeout"} (fallback timeouts: {tag})'
        else:
            status = 'done success' if success else 'done timeout'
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

    def _advance_if(self, natural_condition, next_phase):
        """Transition to next_phase if natural_condition is True, or if this
        phase has timed out (recorded as a fallback, not silently)."""
        if natural_condition:
            self._set_phase(next_phase)
            return True
        if self._timed_out():
            self._timeout_phases.append(self._phase)
            self._set_phase(next_phase)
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
            self._advance_if(stopped, 'TURN_TO_BYPASS')

        elif self._phase == 'TURN_TO_BYPASS':
            # bypass side is EAST: turning east from a north heading is
            # clockwise, i.e. NEGATIVE angular.z (REP103 convention)
            turn_sign = -1.0 if ec.BYPASS_SIDE == 'east' else 1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            delta = abs(_wrap(self._yaw - self._start_yaw))
            self._advance_if(delta >= TURN_ANGLE, 'ADVANCE_BYPASS')

        elif self._phase == 'ADVANCE_BYPASS':
            self._publish_cmd(BYPASS_LIN, 0.0)
            if ec.BYPASS_SIDE == 'east':
                reached = self._pos_x >= ec.BYPASS_OFFSET_X
            else:
                reached = self._pos_x <= ec.BYPASS_OFFSET_X
            self._advance_if(reached, 'TURN_BACK')

        elif self._phase == 'TURN_BACK':
            turn_sign = 1.0 if ec.BYPASS_SIDE == 'east' else -1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            realigned = abs(_wrap(self._yaw - self._start_yaw)) <= YAW_TOLERANCE
            self._advance_if(realigned, 'ADVANCE_CLEAR')

        elif self._phase == 'ADVANCE_CLEAR':
            self._publish_cmd(BYPASS_LIN, 0.0)
            clear_y = ec.OBSTRUCTION_CENTER[1] + ec.OBSTRUCTION_DEPTH_Y / 2.0 + CLEAR_MARGIN_Y
            reached = self._pos_y >= clear_y
            self._advance_if(reached, 'TURN_TO_CENTRE')

        elif self._phase == 'TURN_TO_CENTRE':
            # Opposite sign of TURN_TO_BYPASS: steer back toward the
            # corridor centreline (west, if the bypass side was east).
            turn_sign = 1.0 if ec.BYPASS_SIDE == 'east' else -1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            delta = abs(_wrap(self._yaw - self._start_yaw))
            self._advance_if(delta >= RETURN_TURN_ANGLE, 'ADVANCE_TO_CENTRE')

        elif self._phase == 'ADVANCE_TO_CENTRE':
            self._publish_cmd(BYPASS_LIN, 0.0)
            reached = abs(self._pos_x - ec.CORRIDOR3_X) < CENTRELINE_TOLERANCE_M
            self._advance_if(reached, 'REALIGN_NORTH')

        elif self._phase == 'REALIGN_NORTH':
            turn_sign = -1.0 if ec.BYPASS_SIDE == 'east' else 1.0
            self._publish_cmd(BYPASS_LIN, turn_sign * BYPASS_ANG)
            realigned = abs(_wrap(self._yaw - self._start_yaw)) <= YAW_TOLERANCE
            if realigned:
                self._finish(success=True)
            elif self._timed_out():
                self._timeout_phases.append(self._phase)
                self._finish(success=False)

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
