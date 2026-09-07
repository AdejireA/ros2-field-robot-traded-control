#!/usr/bin/env python3
"""
run_experiment — orchestrator for the Phase B redesigned experiment
(Condition A/B/C). Replaces scout_mission.py for the NEW experiment;
scout_mission.py is left untouched as the historical harness.

Phase B1-fix (independent review corrections, THEN extended to the
three-aisle mission — see EXPERIMENT_PROTOCOL.md and the Phase B1-fix
PROJECT_JOURNEY.md entries for the full rationale):

  - MISSION EXTENSION (2026-09-06, EXPERIMENT_PROTOCOL.md §24): the route is
    now 15 waypoints -- a full four-corridor serpentine scout plus RTH:
    join C1 -> C1 north -> north headland -> C2 south -> south headland ->
    C3 north -> north headland -> C4 south -> RTH westbound along the south
    headland -> HOME. Conditions A and B run the WHOLE route (including RTH);
    Condition C still stops at its Corridor-2 measurement and does not
    continue. Mission success for A/B requires the robot to actually be back
    near HOME (check_home()).
  - RUNTIME FIX (2026-09-05, first real Condition A smoke
    test): each headland transition used to be ONE combined waypoint doing
    a ~4 m lateral move AND a 180-degree heading reversal at once; in real
    Nav2/DWB execution this let the controller swing into a crop ridge
    during the turn, so each transition is now staged into an explicit
    lateral move (heading unchanged) followed by an explicit in-place
    rotation, with the achieved heading independently re-checked via tf2
    (see drive_plain_legs()'s ALIGNMENT_CHECKS handling) before the next
    long corridor leg is allowed to start. ALL THREE conditions drive every
    PLAIN leg that precedes their condition-specific injection point in the
    exact same order Condition A always uses for the whole route — B and C
    never skip a leg or cut a diagonal shortcut from spawn (blocker #2, and
    the three-aisle redesign's own requirement that "the route before
    intervention must be identical to Condition A"). See drive_plain_legs().
  - Condition B has TWO injection points (MISSION EXTENSION 2026-09-06):
    B1 on the C1 northbound leg and B2 on the C3 northbound leg, both found
    by name via experiment_common.INTERVENTIONS -> ec.route_index(). B1 and
    B2 are paired intervention INSTANCES within one Condition-B mission, not
    separate conditions; run_intervention() runs the identical cycle for
    each (only the translated geometry differs), and the scripted teleop
    node re-arms to IDLE between them.
  - Condition C's injection point is still 'corridor2_south_end' (Corridor 2
    SOUTHBOUND), likewise found by name via ec.route_index() — relocated
    from Corridor 1 northbound so it is geometrically independent of the
    Corridor-3 rock and still occurs on a clear, already-cruising straight
    segment.
  - Every trigger/threshold comparison against a MAP-frame constant
    (OBSTRUCTION_CENTER, BYPASS_OFFSET_X, GATE_CLOSE_TRIGGER_Y) now uses the
    robot's tf2-derived MAP-frame pose (ExperimentMonitor.get_map_pose()),
    not raw /odom (which is in the ODOM frame) (blocker #3).
  - Condition B: at the intervention trigger, run_intervention() now
    EXPLICITLY cancels the monitored-leg Nav2 goal and waits (bounded,
    ec.NAV_CANCEL_CONFIRM_TIMEOUT_S) for isTaskComplete() to confirm the
    task is terminal BEFORE requesting MANUAL -- so the scripted bypass
    never runs on top of a live Nav2 controller/recovery task (Condition B
    NAV2 LIFECYCLE FIX 2026-09-06, EXPERIMENT_PROTOCOL.md §24.11; supersedes
    the earlier "leave the goal active, let the handback goToPose preempt
    it" approach after B_SMOKE_02 recorded a rock contact during a resume
    on top of an unhealthy leftover task). FAIL CLOSED (reason
    'nav_cancel_timeout') if the cancel is not confirmed. The handback
    resume is then a genuinely fresh goToPose(). Conditions A and C are
    unchanged -- neither cancels around an injection point (blocker #4 still
    holds for C: its teardown cancel runs strictly AFTER measurement).
  - Condition C NEVER calls nav.cancelTask() before or during the failure
    window. The gate-close request is followed by an explicit wait for
    /gate/state to confirm CLOSED before the loss event is logged; any
    /cmd_vel_auto message observed after that confirmed instant marks the
    trial INVALID (gate_leak_after_close). The goal is only cancelled for
    teardown AFTER the safety stop has been fully measured (blockers
    #5, #6).
  - Condition C's trigger additionally requires the robot to already be
    MOVING (odom linear or angular speed above the "moving" threshold) AND
    the last /cmd_vel_auto command to be non-zero — command loss is never
    injected while the robot is naturally stopped/slowing (blocker #7).

  - No wall-clock LATENCY MEASUREMENT here. Every timestamp that matters for
    a reported metric comes from experiment_recorder's sim-clock event log,
    not this script's Python time.time(). time.sleep() below is control-flow
    poll cadence only.

Usage:
  python3 run_experiment.py --condition reference    --trial-id A_01
  python3 run_experiment.py --condition intervention --trial-id B_01
  python3 run_experiment.py --condition deadman      --trial-id C_01

Requires experiment.launch.py already running. For --condition intervention,
also requires it launched with spawn_rock:=true (the obstruction is no
longer embedded in farm.sdf — see EXPERIMENT_PROTOCOL.md §1/§8 and
farm_world/models/obstacle_rock/).

Exit code 0 = trial outcome SUCCESS, 1 = FAIL/UNKNOWN (a lightweight
real-time verdict for run_experiment_trials.sh's trials_index.csv
bookkeeping, NOT the final research-grade determination, which
analyse_experiment.py makes from the raw recorder trace). Exit code 3 =
DIAGNOSTIC_STOP (see --stop-after-waypoint below) -- deliberately distinct
from both 0 and 1 so a diagnostic run can never be mistaken for a formal
trial outcome by anything (a human, a shell script) checking the exit code.

RUNTIME DIAGNOSTIC (2026-09-05), --stop-after-waypoint <label>: TEMPORARY,
diagnostic-only flag for isolating where MAP-frame vs. Gazebo-frame pose
divergence begins. Runs the named --condition's route EXACTLY as currently
defined (ROUTE, Nav2 parameters, arbitration, the gate, farm geometry, and
Condition A/B/C behaviour are all completely untouched by this flag) but
stops cleanly the instant the named waypoint reports SUCCEEDED: any active
Nav2 goal is (trivially, since the named waypoint just completed) not
left running, one safe zero /cmd_vel_auto is published via the existing
perform_shutdown_cleanup() path, the current MapPoseTracker (tf2 MAP-frame)
pose is printed and logged, and the process exits 3 (DIAGNOSTIC_STOP) --
never 0 (SUCCESS) or 1 (FAIL). This is NOT a formal experimental trial, is
never fed into trials_index_v2.csv's scientific/runtime verdicts as a real
attempt, and defines no new scientific metric or failure_reason. Example
(diagnosing where pose divergence begins, stopping right after Corridor 1
northbound completes):
  python3 run_experiment.py --condition reference --trial-id DIAG_01 \
      --stop-after-waypoint corridor1_north_end
"""
import argparse
import math
import os
import signal
import sys
import time
import traceback
from threading import Thread

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import experiment_common as ec

CMD_ZERO_EPS = 0.0005   # below this, a /cmd_vel_auto command counts as "zero"

# Phase B1-fix2 (blocker #14): command-stream "freshness" bound for the
# Condition C trigger precondition. controller_server's controller_frequency
# and velocity_smoother's smoothing_frequency are both 20.0 Hz
# (nav2_params.yaml), so /cmd_vel_nav's nominal inter-message interval is
# 0.05 s on the SIM clock (tied to controller iterations, not wall-clock RTF
# jitter). 0.2 s is 4x that nominal period -- generous enough to absorb a
# missed tick or two without ever accepting a command that is actually
# stale (a genuinely stalled/crashed Nav2 would leave this at seconds, not
# fractions of a second).
AUTO_CMD_FRESHNESS_BOUND_S = 0.2


class _StopTrial(Exception):
    """Sentinel used only to short-circuit main()'s try block when a plain
    prefix leg fails before reaching the condition's injection point --
    outcome/reason are already set by the caller before raising."""


class _DiagnosticStop(Exception):
    """RUNTIME DIAGNOSTIC (2026-09-05): raised by run_waypoint() the
    instant --stop-after-waypoint's named waypoint reports SUCCEEDED, so
    main()'s own except clause can end the run cleanly and report the
    MapPoseTracker pose, instead of continuing on to drive the rest of the
    route. TEMPORARY and diagnostic-only -- see --stop-after-waypoint's
    own module-docstring help text and PROJECT_JOURNEY.md. Never raised
    unless --stop-after-waypoint was explicitly passed; carries the
    waypoint label that triggered the stop, for reporting."""

    def __init__(self, label):
        self.label = label
        super().__init__(f'diagnostic stop requested after waypoint {label!r}')


class _MissionInterrupted(Exception):
    """RUNTIME SAFETY FIX 2 (2026-09-05): raised by THIS script's own
    SIGINT/SIGTERM handler (see _install_signal_handlers()), never by
    rclpy or Python's own default signal handling. main() is run with
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO), so a
    SIGINT/SIGTERM no longer invalidates the ROS context on its own --
    this exception is what tells main()'s own except clause a signal
    arrived, while rclpy.ok() is still guaranteed True, so
    perform_shutdown_cleanup() can actually cancel the active Nav2 goal
    and publish a safe stop before this script chooses to call
    rclpy.shutdown() itself."""

    def __init__(self, signum):
        self.signum = signum
        try:
            self.signal_name = signal.Signals(signum).name
        except Exception:
            self.signal_name = str(signum)
        super().__init__(f'interrupted by signal {self.signal_name}')


def _install_signal_handlers():
    """RUNTIME SAFETY FIX 2 (2026-09-05): install this process's own
    SIGINT/SIGTERM handlers -- for THIS SCRIPT ONLY, since they are
    installed here in run_experiment.py's own main(), not in any shared
    module; no other node or process in the system is affected.

    Deliberately does NO ROS work, and nothing else "heavy", inside the
    handler itself: it only raises _MissionInterrupted. Signal delivery in
    CPython always runs on the main thread, between bytecode instructions
    -- this is exactly the same mechanism Python's own default SIGINT
    handler already uses to raise KeyboardInterrupt -- so raising here
    correctly interrupts whatever blocking call (almost always a
    time.sleep() inside a waypoint poll loop) main()'s own try block is
    inside of at the time, and propagates up to main()'s except clause,
    which does the actual cleanup work as ordinary main-thread code, with
    the ROS context still fully valid.

    A second SIGINT/SIGTERM arriving after the first is deliberately
    ignored (not re-raised): a repeated Ctrl+C landing WHILE
    perform_shutdown_cleanup() is already running must not interrupt
    cleanup itself and leave it half-done."""
    already_raised = {'flag': False}

    def _handler(signum, frame):
        if already_raised['flag']:
            return
        already_raised['flag'] = True
        raise _MissionInterrupted(signum)

    signal.signal(signal.SIGINT, _handler)
    signal.signal(signal.SIGTERM, _handler)


def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


class ExperimentMonitor(Node):
    """Tracks /odom (body-frame velocity), tf2 map-frame pose, /current_mode,
    /gate/state, and /cmd_vel_auto for run_experiment's own control-flow
    decisions, and republishes every orchestration decision as
    /experiment/event for experiment_recorder to log with a sim timestamp."""

    def __init__(self):
        super().__init__('run_experiment_monitor')
        self._mode = 'unknown'

        # Raw /odom -- body-frame velocity only. NOT used for absolute
        # position (blocker #3) -- see _map_pose below.
        self._lin = 0.0
        self._ang = 0.0
        self._have_odom = False
        self._stopped_run = 0

        # tf2-derived MAP-frame pose.
        self._map_pose = ec.MapPoseTracker(self)
        self._map_x = 0.0
        self._map_y = 0.0
        self._map_yaw = 0.0
        self._have_map_pose = False
        self.create_timer(0.05, self._map_pose_tick)  # 20 Hz

        # Raw /odom position too -- recorded alongside map pose in every
        # event log (Phase B1-fix instruction: "Record both"), never used
        # for a map-frame comparison.
        self._odom_x = 0.0
        self._odom_y = 0.0

        # RUNTIME FIX (2026-09-05): whether a Nav2 goToPose() goal may still
        # be active right now -- the single source of truth run_waypoint()
        # and the shutdown-cleanup path both read/update, so any abnormal
        # exit knows whether there is actually anything to cancel before
        # ROS context teardown. True only between a successful goToPose()
        # call and that same goal's own completion; deliberately left True
        # across a 'TRIGGERED' monitor_fn break (Condition B/C's own
        # design -- the goal is intentionally left active for the caller to
        # decide what to do with, see run_waypoint()'s docstring) until
        # whatever handles that trigger explicitly clears it.
        self._nav_goal_active = False

        # RUNTIME SAFETY FIX 2 (2026-09-05): guards perform_shutdown_cleanup()
        # against running more than once for a single trial -- multiple
        # paths (a signal, an exception, the residual-goal check) could in
        # principle all reach it; this makes a second call a harmless,
        # logged no-op instead of repeating cancellation/stop publishing.
        self._cleanup_done = False

        # RUNTIME DIAGNOSTIC (2026-09-05): --stop-after-waypoint's target
        # label, if any -- None (the default) means this diagnostic is not
        # active and run_waypoint() behaves exactly as before. Set once by
        # main() from args.stop_after_waypoint immediately after this node
        # is constructed; never touched by ROUTE/condition/injection logic
        # itself.
        self._diagnostic_stop_after = None

        # Condition C: gate state + command-stream-loss bookkeeping.
        self._gate_open = True
        self._gate_confirmed_closed = False
        self._last_auto_nonzero = False
        self._last_auto_lin = 0.0
        self._last_auto_ang = 0.0
        self._last_auto_msg_sim_t = None
        self._leak_after_close = False

        self.create_subscription(String, '/current_mode', self._mode_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Bool, '/gate/state', self._gate_state_cb, 10)
        self.create_subscription(TwistStamped, '/cmd_vel_auto', self._cmd_vel_auto_cb, 10)

        # /experiment/event stays RELIABLE + VOLATILE (rmw default, depth 10).
        # The one-shot trial_start startup-discovery race (trial_start lost
        # while every later event landed -> analyser UNKNOWN) is fixed by
        # gating the FIRST publish on recorder discovery in wait_for_recorder(),
        # NOT by latching this stream TRANSIENT_LOCAL -- a latched multi-event
        # stream would replay stale events from an earlier attempt into a
        # later trace. See wait_for_recorder() and PROJECT_JOURNEY.md
        # (2026-09-05, "trial_start one-shot event lost at process startup").
        self._event_pub = self.create_publisher(String, '/experiment/event', 10)

        # RUNTIME EVENT-TRACE FIX (2026-09-05): latched view of the recorder's
        # own readiness line. experiment_recorder publishes
        # /experiment_recorder/status TRANSIENT_LOCAL depth 1; match that QoS
        # so a late-joining subscriber still gets the last message. Used only
        # by wait_for_recorder() below.
        self._recorder_status = None
        _status_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(String, '/experiment_recorder/status',
                                 self._recorder_status_cb, _status_qos)

        self._gate_pub = self.create_publisher(Bool, '/gate/set', 10)
        self._teleop_trigger_pub = self.create_publisher(String, '/teleop_sequence/trigger', 10)
        self._teleop_done = None
        self.create_subscription(String, '/teleop_sequence/done', self._teleop_done_cb, 10)

    # ── Subscriptions ───────────────────────────────────────────────────
    def _mode_cb(self, msg):
        self._mode = msg.data.strip().lower()

    def _odom_cb(self, msg: Odometry):
        self._lin = msg.twist.twist.linear.x
        self._ang = msg.twist.twist.angular.z
        self._odom_x = msg.pose.pose.position.x
        self._odom_y = msg.pose.pose.position.y
        self._have_odom = True
        stopped = (abs(self._lin) < ec.ODOM_LINEAR_STOPPED and
                   abs(self._ang) < ec.ODOM_ANGULAR_STOPPED)
        self._stopped_run = self._stopped_run + 1 if stopped else 0

    def _map_pose_tick(self):
        pose = self._map_pose.get_pose()
        if pose is not None:
            self._map_x, self._map_y, self._map_yaw = pose
            self._have_map_pose = True

    def _gate_state_cb(self, msg: Bool):
        self._gate_open = bool(msg.data)

    def _cmd_vel_auto_cb(self, msg: TwistStamped):
        nonzero = (abs(msg.twist.linear.x) + abs(msg.twist.angular.z)) > CMD_ZERO_EPS
        self._last_auto_nonzero = nonzero
        self._last_auto_lin = msg.twist.linear.x
        self._last_auto_ang = msg.twist.angular.z
        self._last_auto_msg_sim_t = self.get_clock().now().nanoseconds * 1e-9
        # blocker #6: ANY /cmd_vel_auto message after confirmed gate closure
        # is a leak -- once closed+confirmed, nothing should ever arrive here.
        if self._gate_confirmed_closed:
            self._leak_after_close = True

    def _teleop_done_cb(self, msg):
        self._teleop_done = msg.data

    def _recorder_status_cb(self, msg):
        self._recorder_status = msg.data.strip()

    # ── Recorder-discovery handshake ────────────────────────────────────
    def wait_for_recorder(self, timeout=15.0):
        """RUNTIME EVENT-TRACE FIX (2026-09-05): block until experiment_recorder
        has actually DISCOVERED this node's /experiment/event publisher before
        the one-shot trial_start is published.

        The failure this closes: /experiment/event is RELIABLE but VOLATILE.
        This publisher is created milliseconds before main() publishes
        trial_start; the recorder's subscription has existed since launch, but
        DDS endpoint discovery between the two has NOT completed at that
        instant. A VOLATILE sample published with no matched subscriber is
        dropped outright (RELIABLE only redelivers to ALREADY-matched
        subscribers) -- so trial_start was lost while every later
        /experiment/event message (published seconds later, after discovery)
        landed. analyse_experiment.py then saw trial_end but no trial_start
        and could not identify the condition (UNKNOWN, no metrics computed).

        Fixing the FIRST publish fixes the whole stream: every other
        /experiment/event message (waypoint_start, mode_*, gate_close_*,
        teleop_*, trial_end) goes through the same publisher AFTER this
        returns, i.e. after discovery is complete.

        Positive readiness = BOTH:
          * self._event_pub.get_subscription_count() >= 1 -- the exact
            condition whose absence drops the sample; once a matched
            subscriber exists a RELIABLE publish is guaranteed delivered.
          * the recorder's /experiment_recorder/status (TRANSIENT_LOCAL,
            latched) reports file_open=true -- discovered AND actually writing.

        Not an arbitrary sleep: returns the instant both signals hold, and
        only reports failure after `timeout`. The executor is already
        spinning this node in a background thread (main()), so this
        sleep-poll observes both signals updating. Returns (ok, detail)."""
        deadline = time.time() + timeout
        sub_seen = status_seen = False
        while time.time() < deadline:
            if self._event_pub.get_subscription_count() >= 1:
                sub_seen = True
            if self._recorder_status and 'file_open=true' in self._recorder_status:
                status_seen = True
            if sub_seen and status_seen:
                return True, (f'event_sub_count={self._event_pub.get_subscription_count()} '
                              f'recorder_status="{self._recorder_status}"')
            time.sleep(0.05)
        return False, (f'timeout after {timeout:.1f}s '
                       f'event_sub_count={self._event_pub.get_subscription_count()} '
                       f'sub_seen={sub_seen} status_seen={status_seen} '
                       f'recorder_status="{self._recorder_status}"')

    # ── Helpers ─────────────────────────────────────────────────────────
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def log(self, text):
        m = String()
        m.data = text
        self._event_pub.publish(m)
        self.get_logger().info(f'[experiment] {text}')

    def get_map_pose(self):
        return (self._map_x, self._map_y, self._map_yaw) if self._have_map_pose else None

    def mark_nav_goal_active(self):
        self._nav_goal_active = True

    def mark_nav_goal_inactive(self):
        self._nav_goal_active = False

    def nav_goal_may_be_active(self):
        return self._nav_goal_active

    def is_cleanup_done(self):
        return self._cleanup_done

    def mark_cleanup_done(self):
        self._cleanup_done = True

    def distance_to_map(self, x, y):
        """Euclidean distance from the robot's MAP-frame pose to (x, y),
        also in map frame. Returns None until a map pose is available."""
        if not self._have_map_pose:
            return None
        return math.hypot(self._map_x - x, self._map_y - y)

    def pose_log_fields(self):
        """Both odom-frame raw position and map-frame pose, for event logs
        (Phase B1-fix instruction: record both, never just one)."""
        return (f'odom_pos=({self._odom_x:.3f},{self._odom_y:.3f}) '
                f'map_pos=({self._map_x:.3f},{self._map_y:.3f},{self._map_yaw:.3f})')

    def speed_body(self):
        return math.hypot(self._lin, self._ang)

    def is_moving(self):
        return (abs(self._lin) > ec.ODOM_LINEAR_MOVING or
                abs(self._ang) > ec.ODOM_ANGULAR_MOVING)

    def is_stopped(self, debounce=ec.ODOM_STOPPED_DEBOUNCE_SAMPLES):
        return self._stopped_run >= debounce

    def set_mode(self, mode_pub, mode_str, timeout=5.0):
        """Phase B1-fix2 (blockers #4/#5): logs the FIRST /mode publication
        (mode_request_sent) and the later confirmation (mode_confirmed) as
        two SEPARATE events with their own sim timestamps, instead of one
        combined line logged only after confirmation. The analyser's
        AUTO<->MANUAL command-response timing is defined from the first
        publication (below the /mode topic's own raw recorder timestamp is
        the authoritative source; this event is the human-readable mirror),
        not from the (later, polling-delayed) confirmation."""
        msg = String()
        msg.data = mode_str
        t_sent = self._now()
        self.log(f'mode_request_sent {mode_str} t_sim={t_sent:.4f}')
        deadline = time.time() + timeout
        for _ in range(5):
            mode_pub.publish(msg)
            time.sleep(0.05)
        while self._mode != mode_str and time.time() < deadline:
            time.sleep(0.02)
        confirmed = self._mode == mode_str
        self.log(f'mode_confirmed {mode_str} confirmed={confirmed}')
        return confirmed

    def request_gate_close(self):
        m = Bool()
        m.data = False
        self._gate_pub.publish(m)
        self.log(f'gate_close_requested {self.pose_log_fields()} speed={self.speed_body():.3f}')

    def wait_gate_closed(self, timeout=2.0):
        """Blocks until /gate/state reports CLOSED (or timeout). Only after
        this returns True is the command-stream-loss event considered
        confirmed (blocker #6) -- _gate_confirmed_closed then arms the
        zero-leak check in _cmd_vel_auto_cb."""
        deadline = time.time() + timeout
        while self._gate_open and time.time() < deadline:
            time.sleep(0.01)
        if not self._gate_open:
            self._gate_confirmed_closed = True
            last_t = f'{self._last_auto_msg_sim_t:.4f}' if self._last_auto_msg_sim_t is not None else 'none'
            self.log(f'gate_close_confirmed {self.pose_log_fields()} '
                     f'last_auto_cmd=(lin={self._last_auto_lin:.3f},ang={self._last_auto_ang:.3f}) '
                     f'last_auto_cmd_sim_t={last_t} mode={self._mode}')
            return True
        self.log('gate_close_NOT_confirmed (timeout waiting for /gate/state)')
        return False

    def run_teleop_sequence(self, iv=None, timeout=None):
        """Phase B1-fix2 (blocker #6): explicit teleop_start / teleop_done
        events with their own sim timestamps -- the analyser's manual-
        manoeuvre-duration metric is defined between these two, not between
        the (looser) mode_confirmed events, which include the arbitration
        polling/confirmation overhead before the manoeuvre itself begins.

        MISSION EXTENSION (2026-09-06): `iv` is one experiment_common.
        INTERVENTIONS entry (B1 / B2). Its corridor centre-line and bypass
        hold x are passed to teleop_sequence in the trigger message so the
        SAME manoeuvre serves both instances; both events carry
        intervention_id for B1/B2 attribution. `iv=None` keeps the bare
        'start_bypass' for manual/diagnostic use.

        CONDITION B ORCHESTRATION FIX (2026-09-06): the outer wait defaults
        to ec.TELEOP_OUTER_TIMEOUT_S (teleop_sequence's total phase budget +
        margin, ~84 s), NOT a hand-picked 45 s that was shorter than the 69 s
        phase budget and could expire mid-sequence. Returns the
        /teleop_sequence/done string, or None if that message never arrived
        by the deadline -- the caller MUST treat None as fail-closed (do not
        hand back to AUTO).

        SCRIPTED-BYPASS FAIL-CLOSED (2026-09-06, §24.12): the /teleop_sequence/
        done string is now either 'done success intervention_id=<ID>' (every
        phase met its geometric condition) or 'done failure phase=<P>
        reason=fallback_timeout intervention_id=<ID>' (a phase hit its time
        limit -- the sequence STOPS there, it does not advance). The caller
        treats anything that is not a clean 'done success' as fail-closed."""
        if timeout is None:
            timeout = ec.TELEOP_OUTER_TIMEOUT_S
        self._teleop_done = None
        t_start = self._now()
        iv_id = iv['id'] if iv else 'B?'
        self.log(f'teleop_start intervention_id={iv_id} t_sim={t_start:.4f}')
        t = String()
        if iv is not None:
            t.data = (f"start_bypass corridor_x={iv['corridor_x']} "
                      f"bypass_offset_x={iv['bypass_offset_x']} "
                      f"obstruction_y={iv['centre'][1]} intervention_id={iv['id']}")
        else:
            t.data = 'start_bypass'
        self._teleop_trigger_pub.publish(t)
        deadline = time.time() + timeout
        while self._teleop_done is None and time.time() < deadline:
            time.sleep(0.05)
        result = self._teleop_done or 'TIMEOUT (no /teleop_sequence/done)'
        self.log(f'teleop_done intervention_id={iv_id} result={result}')
        return self._teleop_done


def run_waypoint(nav, mon, label, x, y, yaw, monitor_fn=None):
    """Send one goToPose, spin until complete, optionally calling monitor_fn()
    each poll tick. monitor_fn returning True BREAKS this function's own
    polling loop but does NOT touch the Nav2 goal (blocker #4/#5: neither B
    nor C may cancel the task around their injection point) -- the goal is
    left exactly as Nav2 has it; the caller decides what, if anything, to do
    with it afterwards. Returns (status_str, triggered: bool)."""
    goal = make_pose(nav, x, y, yaw)
    mon.log(f'waypoint_start {label} target=({x},{y},yaw={yaw:.3f})')
    nav.goToPose(goal)
    mon.mark_nav_goal_active()
    triggered = False
    while not nav.isTaskComplete():
        if monitor_fn is not None and monitor_fn():
            triggered = True
            break
        time.sleep(0.05)
    if triggered:
        status = 'TRIGGERED'
        # RUNTIME FIX (2026-09-05): goal deliberately left ACTIVE here --
        # do NOT mark it inactive. blocker #4/#5 (unchanged): neither
        # Condition B nor C may cancel the task around their injection
        # point, so mon._nav_goal_active correctly stays True until
        # whatever the caller does next (a fresh goToPose() via another
        # run_waypoint() call, or an explicit nav.cancelTask() +
        # mark_nav_goal_inactive()) resolves it.
    else:
        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            status = 'SUCCEEDED'
        elif result == TaskResult.CANCELED:
            status = 'CANCELED'
        else:
            status = 'FAILED'
        # The task itself is genuinely finished (Nav2 says so) -- nothing
        # left to cancel for this goal.
        mon.mark_nav_goal_inactive()
    mon.log(f'waypoint_end {label} status={status}')

    # RUNTIME DIAGNOSTIC (2026-09-05): --stop-after-waypoint. Only ever
    # fires when that flag was explicitly passed (mon._diagnostic_stop_after
    # defaults to None) and only on a genuine SUCCEEDED completion of the
    # NAMED waypoint -- never on a TRIGGERED break (Condition B/C's own
    # injection points behave exactly as before regardless of this flag).
    # Raising here, rather than checking in every individual call site,
    # means the diagnostic works uniformly wherever run_waypoint() is
    # called from (drive_plain_legs()'s prefix legs, or a condition's own
    # direct call for its injection/finish leg) with no change to any of
    # those call sites' own logic.
    if (status == 'SUCCEEDED' and mon._diagnostic_stop_after is not None
            and label == mon._diagnostic_stop_after):
        raise _DiagnosticStop(label)

    return status, triggered


def _check_headland_alignment(mon, label, expected_yaw):
    """RUNTIME FIX (2026-09-05, headland alignment guard false failure):
    bounded settle-and-sample check run immediately after Nav2 reports a
    headland rotation waypoint SUCCEEDED. The first staged-headland smoke
    test showed a single TF sample taken the instant SUCCEEDED is reported
    can disagree with the goal by a hair more than the guard's tolerance
    (observed: expected_yaw=-1.571, actual_yaw=-1.319, error ~0.252 rad
    against the old 0.25 rad guard) -- not because the rotation was wrong,
    but because one sample at one instant is not a settling check. Rather
    than take one sample against a looser tolerance, this samples
    repeatedly over a short bounded SIM-TIME window
    (ec.HEADING_ALIGNMENT_SETTLE_TIMEOUT_S) and accepts the first sample
    where BOTH: the angular error is within
    ec.HEADING_ALIGNMENT_ACCEPT_TOLERANCE (0.30 rad -- independent of and
    deliberately only slightly looser than Nav2's own 0.25 rad
    yaw_goal_tolerance, itself unchanged), AND the robot's own odometry
    angular speed is below the existing, already-validated
    ec.ODOM_ANGULAR_MOVING threshold (i.e. not still visibly rotating) --
    reusing that threshold rather than inventing a new one for this fix.
    Times out to headland_alignment_failed, exactly as before, if no
    sample ever clears both conditions within the window -- this makes the
    guard robust to sampling timing, it does not weaken what "aligned"
    means. Returns True/False; always logs expected/first/final yaw,
    angular error, and settle duration (sim time) for traceability,
    regardless of outcome."""
    poll = ec.HEADING_ALIGNMENT_POLL_S
    t_start = mon._now()
    deadline = t_start + ec.HEADING_ALIGNMENT_SETTLE_TIMEOUT_S
    first_yaw = None
    final_yaw = None
    final_error = None
    accepted = False
    while True:
        pose = mon.get_map_pose()
        if pose is not None:
            _, _, actual_yaw = pose
            error = ec.yaw_error(actual_yaw, expected_yaw)
            if first_yaw is None:
                first_yaw = actual_yaw
            final_yaw, final_error = actual_yaw, error
            heading_ok = error <= ec.HEADING_ALIGNMENT_ACCEPT_TOLERANCE
            # blocker-style requirement #8: also require the robot is not
            # still visibly rotating at the instant of acceptance, using
            # the existing (already-validated) "moving" threshold rather
            # than a new one invented solely for this check.
            settled = abs(mon._ang) < ec.ODOM_ANGULAR_MOVING
            if heading_ok and settled:
                accepted = True
                break
        if mon._now() >= deadline:
            break
        time.sleep(poll)
    settle_duration_s = mon._now() - t_start
    mon.log(
        f'headland_alignment_check {label} expected_yaw={expected_yaw:.4f} '
        f'first_yaw={"none" if first_yaw is None else f"{first_yaw:.4f}"} '
        f'final_yaw={"none" if final_yaw is None else f"{final_yaw:.4f}"} '
        f'angular_error={"none" if final_error is None else f"{final_error:.4f}"} '
        f'settle_duration_s={settle_duration_s:.3f} accepted={accepted}')
    return accepted


def drive_plain_legs(nav, mon, route, indices):
    """Drive route[i] for each i in indices, IN ORDER, as plain waypoints —
    no injection, no monitor_fn. Every condition uses this for whatever
    prefix of the route precedes its own injection point, so that prefix is
    byte-for-byte identical to how Condition A drives the same legs
    (three-aisle redesign requirement: "the route before intervention must
    be identical to Condition A"). Returns (ok, reason).

    RUNTIME FIX (2026-09-05): after a waypoint that experiment_common's
    ALIGNMENT_CHECKS names as a pure in-place rotation onto a corridor
    heading, this additionally confirms via tf2 MAP-frame yaw
    (MapPoseTracker, _check_headland_alignment()) that the robot actually
    reached and settled onto that heading -- Nav2 reporting the rotation
    goal SUCCEEDED is not, by itself, trusted as proof the heading is
    correct before the long corridor leg that follows is allowed to begin.
    A misaligned (or never-settled) robot fails the trial with
    'headland_alignment_failed' rather than driving the next leg on a bad
    heading."""
    for i in indices:
        label, x, y, yaw = route[i]
        status, _ = run_waypoint(nav, mon, label, x, y, yaw)
        if status != 'SUCCEEDED':
            return False, f'waypoint_{label}_{status}'
        expected_yaw = ec.ALIGNMENT_CHECKS.get(label)
        if expected_yaw is not None:
            if not _check_headland_alignment(mon, label, expected_yaw):
                return False, 'headland_alignment_failed'
    return True, ''


def perform_shutdown_cleanup(nav, mon, trigger_reason):
    """Best-effort motion cleanup for every ABNORMAL or
    otherwise-uncleaned-up mission exit -- a SIGINT/SIGTERM
    (_MissionInterrupted), an unexpected exception, or a controlled
    failure return that leaves mon.nav_goal_may_be_active() True -- called
    from main()'s except clauses and from the one place a normal
    completion can still leave a goal active (Condition C's
    gate_close_not_confirmed timeout, see main()).

    RUNTIME SAFETY FIX 2 (2026-09-05): main() now runs with
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO) and its own
    SIGINT/SIGTERM handlers (_install_signal_handlers()), specifically so
    this function always runs BEFORE the ROS context is invalidated --
    previously, rclpy's own default signal handling could tear the context
    down before this function's rclpy.ok() check ever ran, silently
    skipping cancellation and the safe stop (exactly the "wheels keep
    driving" failure the first real smoke test showed). This function
    itself is unchanged in that respect (it still checks rclpy.ok() and
    still runs strictly before node destruction / rclpy.shutdown() in
    every caller) -- the fix is in WHO controls when rclpy.ok() goes False.

    Idempotent (requirement #5): the first call marks
    mon.is_cleanup_done() so ANY later call, from any path, is a logged
    no-op rather than repeating cancellation/stop publishing -- guards
    against multiple call sites (signal, exception, residual-goal check)
    ever overlapping, now or after a future change.

    Condition C scientific validity (requirement #4/#5 of this pass,
    unchanged from the previous pass): this function is NEVER called from
    Condition C's own normal measurement flow. The dead-man branch's own
    unconditional nav.cancelTask() already runs strictly AFTER the safety
    stop has been fully measured and recorded (blocker #5) and itself
    clears mon._nav_goal_active there. This function only runs on paths
    that bypass that flow entirely (a signal/exception mid-trial --
    already scientifically invalid the moment that happens, regardless of
    this cleanup -- or the one already-FAIL timeout path where the flow
    never reaches its own cancel at all), so it can never race with or
    shortcut an in-progress, otherwise-valid dead-man measurement window.

    A courtesy stop layered on top of existing teardown, not a shutdown
    redesign: does not touch arbitration_node.py or the dead-man timeout.
    Wrapped in one outer try/except so it can never itself raise past its
    caller (requirement #6/#7: no ExternalShutdownException/"publisher's
    context is invalid" traceback should ever originate from this
    function) -- every failure inside it is caught and printed, not
    raised. Skips all ROS interaction outright if rclpy is no longer OK to
    publish/call on. Never claims a cancellation was confirmed unless
    nav.isTaskComplete() actually reported it (cleanup_nav_cancel_confirmed
    vs. cleanup_nav_cancel_timeout, requirement #6)."""
    try:
        if mon.is_cleanup_done():
            print(f'[run_experiment] shutdown_cleanup ({trigger_reason}): '
                  f'already performed for this trial, skipping (idempotent)')
            return
        mon.mark_cleanup_done()

        if not rclpy.ok():
            print(f'[run_experiment] shutdown_cleanup skipped ({trigger_reason}): '
                  f'rclpy is no longer OK')
            return

        goal_active = mon.nav_goal_may_be_active()
        mon.log(f'cleanup_triggered reason={trigger_reason} '
                f'nav_goal_may_be_active={goal_active}')

        if goal_active:
            try:
                mon.log('cleanup_nav_cancel_requested')
                nav.cancelTask()
                # Best-effort short wait for the cancellation to actually
                # land before we also force a zero command below -- not a
                # hard requirement (a stale/never-started goal handle can
                # legitimately never report complete), just gives a
                # genuinely active goal a brief chance to stop cleanly.
                deadline = time.time() + 1.0
                confirmed = False
                while rclpy.ok() and time.time() < deadline:
                    try:
                        if nav.isTaskComplete():
                            confirmed = True
                            break
                    except Exception:
                        break
                    time.sleep(0.05)
                mon.log('cleanup_nav_cancel_confirmed' if confirmed
                        else 'cleanup_nav_cancel_timeout')
            except Exception as e:
                print(f'[run_experiment] cleanup: cancelTask() failed (ignored): {e}')
            finally:
                mon.mark_nav_goal_inactive()

        if not rclpy.ok():
            return
        try:
            stop_pub = mon.create_publisher(TwistStamped, '/cmd_vel_auto', 10)
            m = TwistStamped()
            m.header.stamp = mon.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            # linear/angular default to zero -- an explicit stop command.
            stop_pub.publish(m)
            mon.log('cleanup_safe_stop_sent')
        except Exception as e:
            print(f'[run_experiment] cleanup: stop publish failed (ignored): {e}')

        if rclpy.ok():
            mon.log('cleanup_complete')
    except Exception as e:
        print(f'[run_experiment] shutdown_cleanup: unexpected error (ignored): {e}')


def run_intervention(nav, mon, mode_pub, route, iv):
    """MISSION EXTENSION (2026-09-06): one complete Condition B intervention
    cycle on iv['monitored_leg'] --
      AUTO approach -> trigger -> AUTO->MANUAL (confirm) -> scripted bypass
      -> MANUAL->AUTO (confirm) -> autonomous resume of the same leg.
    Condition B now runs this TWICE per mission (B1 in Corridor 1, B2 in
    Corridor 3). The cycle is byte-for-byte the same for every instance; only
    the geometry in `iv` (experiment_common.INTERVENTIONS) differs, so the
    two instances are directly comparable and no logic is duplicated.

    Emits `intervention_start` / `intervention_end` bracketing events
    carrying intervention_id -- the analyser attributes every mode/teleop
    event that falls inside the bracket to that instance.

    CONDITION B NAV2 LIFECYCLE FIX (2026-09-06, EXPERIMENT_PROTOCOL.md
    §24.11): the monitored-leg Nav2 goal is NO LONGER left running under the
    MANUAL bypass. B_SMOKE_02 showed that leaving it active let Nav2 enter
    controller/recovery behaviour underneath the scripted teleop, so the
    later resume was a preemption of an unhealthy task, not a clean new
    navigation episode. The sequence is now:
      trigger -> nav.cancelTask() -> WAIT for isTaskComplete() (bounded,
      ec.NAV_CANCEL_CONFIRM_TIMEOUT_S) -> MANUAL -> scripted bypass ->
      real /teleop_sequence/done -> AUTO -> genuinely fresh resume goToPose().
    FAIL CLOSED (reason 'nav_cancel_timeout') if the cancellation is not
    confirmed: no teleop, no AUTO, no resume; the existing safe-stop/cleanup
    path runs. This is a Condition-B-only change -- Conditions A and C never
    call cancelTask around an injection point (Condition C's own teardown
    cancel still runs strictly AFTER its measurement, unchanged).

    SCRIPTED-BYPASS FAIL-CLOSED (2026-09-06, EXPERIMENT_PROTOCOL.md §24.12):
    teleop_sequence now ends on the first phase that misses its geometric
    completion condition ('done failure phase=<P> ...'). Any result that is
    not a clean 'done success' -> FAIL CLOSED here too: no MANUAL->AUTO, no
    resume goToPose(); stay MANUAL, safe-stop, return
    'teleop_sequence_failed_<phase>'. Only a clean 'done success' proceeds to
    the AUTO hand-back and the fresh resume. Returns (ok, reason)."""
    leg_idx = ec.route_index(route, iv['monitored_leg'])
    label, x, y, yaw = route[leg_idx]
    ocx, ocy = iv['centre']
    mon.log(f"intervention_start intervention_id={iv['id']} corridor={iv['corridor']} "
            f"rock_entity={iv['rock_entity']} monitored_leg={label} "
            f"obstruction=({ocx},{ocy}) bypass_offset_x={iv['bypass_offset_x']}")

    def trigger_check():
        d = mon.distance_to_map(ocx, ocy)
        if d is not None and d < ec.TRIGGER_DISTANCE_M:
            mon.log(f"intervention_trigger intervention_id={iv['id']} distance={d:.3f} "
                    f"{mon.pose_log_fields()} speed={mon.speed_body():.3f} "
                    f"obstruction=({ocx},{ocy}) active_goal={label} mode={mon._mode}")
            return True
        return False

    status, triggered = run_waypoint(nav, mon, label, x, y, yaw, monitor_fn=trigger_check)
    if not triggered:
        r = f'trigger_never_fired_{status}'
        mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r}")
        return False, r

    # CONDITION B NAV2 LIFECYCLE FIX (2026-09-06): explicitly cancel the
    # still-ACTIVE monitored-leg goal and CONFIRM the task is terminal
    # before any MANUAL takeover. Previously the goal was deliberately left
    # active and the handback goToPose() preempted it -- B_SMOKE_02 showed
    # that let Nav2 run controller/recovery behaviour underneath the scripted
    # bypass. FAIL CLOSED if cancellation cannot be confirmed.
    t_cancel_req = mon._now()
    mon.log(f"intervention_nav_cancel_requested intervention_id={iv['id']} "
            f"active_goal={label} t_sim={t_cancel_req:.4f} "
            f"{mon.pose_log_fields()} speed={mon.speed_body():.3f}")
    try:
        nav.cancelTask()
    except Exception as e:
        mon.log(f"intervention_nav_cancel_error intervention_id={iv['id']} error={e}")
    cancel_confirmed = False
    deadline = time.time() + ec.NAV_CANCEL_CONFIRM_TIMEOUT_S
    while time.time() < deadline:
        try:
            if nav.isTaskComplete():
                cancel_confirmed = True
                break
        except Exception:
            break
        time.sleep(ec.NAV_CANCEL_CONFIRM_POLL_S)
    cancel_elapsed = mon._now() - t_cancel_req
    if not cancel_confirmed:
        r = 'nav_cancel_timeout'
        mon.log(f"intervention_nav_cancel_timeout intervention_id={iv['id']} "
                f"elapsed_s={cancel_elapsed:.3f} "
                f"cancel_confirm_timeout_s={ec.NAV_CANCEL_CONFIRM_TIMEOUT_S:.1f} "
                f"{mon.pose_log_fields()} -- FAIL CLOSED, no MANUAL takeover, no resume")
        perform_shutdown_cleanup(nav, mon, f"{iv['id']}_nav_cancel_timeout")
        mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r}")
        return False, r
    # Task is terminal -- nothing left for Nav2 to do on this leg. Keep
    # mon._nav_goal_active semantically correct so the shutdown-cleanup path
    # does not later think a goal is still running.
    mon.mark_nav_goal_inactive()
    mon.log(f"intervention_nav_cancel_confirmed intervention_id={iv['id']} "
            f"elapsed_s={cancel_elapsed:.3f} {mon.pose_log_fields()} "
            f"speed={mon.speed_body():.3f}")

    # Only now -- with the monitored-leg goal confirmed cancelled -- request
    # MANUAL and confirm it before the scripted bypass begins.
    mon.set_mode(mode_pub, 'manual')
    teleop_result = mon.run_teleop_sequence(iv=iv)

    # CONDITION B ORCHESTRATION FIX (2026-09-06): FAIL CLOSED. A None result
    # means /teleop_sequence/done never arrived within the outer deadline --
    # the scripted bypass may still be driving. Do NOT hand back to AUTO and
    # do NOT issue the resume goToPose (that overlap is exactly what
    # contaminated B_SMOKE_01). Stay in MANUAL, run the existing safe-stop /
    # cleanup path, and fail with a stable reason. Only a clean
    # 'done success ...' string allows the MANUAL->AUTO hand-back below.
    if teleop_result is None:
        r = 'teleop_sequence_outer_timeout'
        mon.log(f"teleop_outer_timeout intervention_id={iv['id']} "
                f"outer_timeout_s={ec.TELEOP_OUTER_TIMEOUT_S:.1f} "
                f"phase_budget_s={ec.TELEOP_PHASE_BUDGET_S:.1f} -- staying MANUAL, no resume")
        perform_shutdown_cleanup(nav, mon, f"{iv['id']}_teleop_outer_timeout")
        mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r} "
                f"teleop_result=None")
        return False, r

    # SCRIPTED-BYPASS FAIL-CLOSED (2026-09-06, EXPERIMENT_PROTOCOL.md §24.12):
    # teleop_sequence now ENDS the sequence the moment a phase misses its
    # geometric completion condition ('done failure phase=<P>
    # reason=fallback_timeout ...'); it never advances on a fallback timeout.
    # B_SMOKE_03 showed the old "advance anyway" behaviour drove the robot
    # into the C1 rock during the later straight-line phases. Anything that is
    # not a clean 'done success' is FAIL CLOSED here: NO MANUAL->AUTO, NO
    # resume goToPose(); stay MANUAL, safe-stop via the existing cleanup path.
    # The failed phase is carried in the stable reason for the B1/B2 bucket.
    if not teleop_result.startswith('done success'):
        failed_phase = next((tok.split('=', 1)[1] for tok in teleop_result.split()
                             if tok.startswith('phase=')), 'unknown')
        r = f'teleop_sequence_failed_{failed_phase}'
        mon.log(f"teleop_sequence_failed intervention_id={iv['id']} "
                f"failed_phase={failed_phase} teleop_result=\"{teleop_result}\" "
                f"-- staying MANUAL, no AUTO hand-back, no resume")
        perform_shutdown_cleanup(nav, mon, f"{iv['id']}_teleop_sequence_failed")
        mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r} "
                f"teleop_result=\"{teleop_result}\"")
        return False, r

    mon.set_mode(mode_pub, 'auto')
    time.sleep(0.5)

    # CONDITION B NAV2 LIFECYCLE FIX (2026-09-06): the earlier monitored-leg
    # goal was already explicitly cancelled and confirmed terminal at the
    # trigger, so this is a GENUINELY FRESH navigation episode for the leg,
    # not a preemption of a half-finished / recovering task. Reached only
    # after a clean 'done success' (every bypass phase met geometrically).
    status2, _ = run_waypoint(nav, mon, label + '_resume', x, y, yaw)
    if status2 != 'SUCCEEDED':
        ok, r = False, f'resume_{status2}'
    else:
        ok, r = True, ''
    mon.log(f"intervention_end intervention_id={iv['id']} "
            f"outcome={'SUCCESS' if ok else 'FAIL'} reason={r} teleop_result={teleop_result}")
    return ok, r


def check_home(mon):
    """MISSION EXTENSION (2026-09-06): RTH verification for Conditions A/B.
    Mission success is NOT declared until the robot's tf2 MAP-frame pose is
    within ec.HOME_POSITION_TOLERANCE_M of ec.HOME. Heading at home is not a
    scientific criterion (no yaw check). Returns (ok, reason)."""
    p = mon.get_map_pose()
    if p is None:
        mon.log('home_reached map_pose=none error_m=nan')
        return False, 'home_position_mismatch'
    d = math.hypot(p[0] - ec.HOME[0], p[1] - ec.HOME[1])
    ok = d <= ec.HOME_POSITION_TOLERANCE_M
    mon.log(f'home_reached map_pos=({p[0]:.3f},{p[1]:.3f}) '
            f'home=({ec.HOME[0]},{ec.HOME[1]}) error_m={d:.3f} '
            f'tolerance_m={ec.HOME_POSITION_TOLERANCE_M} ok={ok}')
    return ok, ('' if ok else 'home_position_mismatch')


# ---------------------------------------------------------------------------
# SHUTDOWN OWNERSHIP / ORDER (2026-09-06, EXPERIMENT_PROTOCOL.md §24.16)
# ---------------------------------------------------------------------------
# This process owns exactly three ROS nodes -- the BasicNavigator (nav), the
# ExperimentMonitor (mon, spun by mon_exec on mon_thread), and mode_pub_node
# -- plus the rclpy context. They must be torn down in strict order:
#
#   1. stop the monitor executor   (while the ROS context is still valid)
#   2. join its spin thread        (nothing may still be spinning `mon`)
#   3. destroy every owned node     (each exactly once, nav INCLUDED --
#      BasicNavigator owns action/service clients that must be released
#      before the context is gone)
#   4. only THEN rclpy.shutdown()
#
# Previously nav was never destroy_node()'d and the mon_exec spin thread was
# started as a bare daemon Thread whose handle was discarded and never
# join()'d. Native ROS resources (BasicNavigator's action clients; anything
# the still-running spin thread touched) were left to be reaped by the
# interpreter AFTER rclpy.shutdown() had already torn the context down --
# the "terminate called without an active exception / Aborted (core
# dumped)" seen AFTER an already-correct SUCCESS RESULT line (B_SMOKE_06).
# That is a teardown defect only; it does not affect the scientific result,
# which is fully logged (trial_end + RESULT) before this runs.
#
# Extracted into a module-level function purely so the ordering is unit
# testable (test_run_experiment_teardown.py) with fakes -- no behavioural
# change vs. doing it inline in main()'s finally. It is the single teardown
# path for every exit (SUCCESS / controlled FAIL / diagnostic stop / signal
# / unexpected exception), so each step runs exactly once per process; each
# step is wrapped so a late failure cannot mask the RESULT line or the exit
# code, and cannot skip the steps after it.
def _shutdown_teardown(mon_exec, mon_thread, nav, mon, mode_pub_node,
                       join_timeout_s=5.0):
    try:
        mon_exec.shutdown(timeout_sec=join_timeout_s)
        print('[run_experiment] teardown_executor_shutdown')
    except Exception as e:
        print(f'[run_experiment] teardown: mon_exec.shutdown() failed (ignored): {e}')

    try:
        mon_thread.join(timeout=join_timeout_s)
    except Exception as e:
        print(f'[run_experiment] teardown: mon_thread.join() failed (ignored): {e}')
    monitor_thread_joined = not mon_thread.is_alive()
    if monitor_thread_joined:
        print('[run_experiment] teardown_monitor_thread_joined')
    else:
        # Requirement #9: report clearly, do NOT hang, do NOT destroy `mon`
        # concurrently with a live spin. It is a daemon thread, so it
        # cannot block process exit.
        print('[run_experiment] teardown_monitor_thread_join_timeout: monitor '
              f'spin thread still alive {join_timeout_s:.0f}s after '
              'mon_exec.shutdown() -- NOT calling mon.destroy_node() '
              'concurrently; daemon thread, will not block process exit')

    # nav and mode_pub_node are always safe to destroy here; mon only once
    # its spin thread has actually exited.
    teardown_nodes = [('nav', nav)]
    if monitor_thread_joined:
        teardown_nodes.append(('monitor', mon))
    teardown_nodes.append(('mode_pub', mode_pub_node))
    for label, node in teardown_nodes:
        try:
            node.destroy_node()
            print(f'[run_experiment] teardown_{label}_destroyed')
        except Exception as e:
            print(f'[run_experiment] teardown: {label}.destroy_node() '
                  f'failed (ignored): {e}')

    try:
        if rclpy.ok():
            rclpy.shutdown()
        print('[run_experiment] teardown_rclpy_shutdown')
    except Exception as e:
        print(f'[run_experiment] teardown: rclpy.shutdown() failed (ignored): {e}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--condition', required=True,
                     choices=['reference', 'intervention', 'deadman'])
    ap.add_argument('--trial-id', required=True)
    ap.add_argument('--stop-after-waypoint', default=None, metavar='LABEL',
                     help='RUNTIME DIAGNOSTIC, TEMPORARY: run the named '
                          '--condition\'s route exactly as currently '
                          'defined, but stop cleanly (report the '
                          'MapPoseTracker map-frame pose, publish a safe '
                          'stop, exit code 3) the instant the waypoint '
                          'named LABEL reports SUCCEEDED, instead of '
                          'continuing the trial. NOT a formal experimental '
                          'trial result -- see the module docstring and '
                          'PROJECT_JOURNEY.md.')
    args = ap.parse_args()

    # RUNTIME DIAGNOSTIC (2026-09-05): fail fast on a typo'd label, before
    # rclpy/Gazebo/Nav2 are even touched -- ec.ROUTE is a plain Python
    # import, no ROS required to check this.
    if args.stop_after_waypoint is not None:
        try:
            ec.route_index(ec.ROUTE, args.stop_after_waypoint)
        except KeyError:
            valid = ', '.join(repr(w[0]) for w in ec.ROUTE)
            print(f'[run_experiment] ERROR: --stop-after-waypoint '
                  f'{args.stop_after_waypoint!r} is not a waypoint in ROUTE. '
                  f'Valid labels: {valid}', file=sys.stderr)
            sys.exit(2)

    # RUNTIME SAFETY FIX 2 (2026-09-05): signal_handler_options=NO disables
    # rclpy's OWN default SIGINT/SIGTERM handling for this process --
    # normally rclpy installs a handler that can invalidate the ROS
    # context (rclpy.ok() -> False) as soon as a signal arrives, which
    # could happen BEFORE this script's own exception-based cleanup ever
    # runs. This script now owns that ordering itself: see
    # _install_signal_handlers() immediately below and _MissionInterrupted
    # above. This affects only this process/this rclpy Context -- no other
    # node or process's signal handling changes.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    _install_signal_handlers()
    nav = BasicNavigator()
    mon = ExperimentMonitor()
    mon._diagnostic_stop_after = args.stop_after_waypoint
    mon_exec = SingleThreadedExecutor()
    mon_exec.add_node(mon)
    # SHUTDOWN OWNERSHIP FIX (2026-09-06, EXPERIMENT_PROTOCOL.md §24.16):
    # retain the spin-thread handle so teardown can mon_exec.shutdown()
    # and then join() it -- proving nothing is still spinning `mon` when
    # its node (and the rclpy context) are destroyed. Still a daemon
    # thread so a genuinely wedged spin can never block process exit
    # (teardown requirement #9).
    mon_thread = Thread(target=mon_exec.spin, name='mon_exec_spin', daemon=True)
    mon_thread.start()

    mode_pub_node = rclpy.create_node('mode_pub')
    mode_pub = mode_pub_node.create_publisher(String, '/mode', 10)

    route = ec.ROUTE
    outcome, reason = 'UNKNOWN', ''

    # RUNTIME SAFETY FIX 2 (2026-09-05): widened to cover the whole mission
    # body, including the Nav2-readiness wait and the initial AUTO mode
    # switch -- previously these ran BEFORE this try block even started,
    # so a signal arriving during nav.waitUntilNav2Active() (which can
    # block for a while) propagated straight past all cleanup and the
    # node-destruction/rclpy.shutdown() finally block entirely. No
    # experiment logic moved, only which block encloses it.
    try:
        # RUNTIME EVENT-TRACE FIX (2026-09-05): the one-shot trial_start must
        # not be published until the recorder's subscription to
        # /experiment/event is actually discovered -- otherwise it is lost to
        # the VOLATILE startup race and the trace has trial_end but no
        # trial_start (analyser -> UNKNOWN). See ExperimentMonitor.
        # wait_for_recorder(). A trial with no recorder is unrecordable, so a
        # handshake failure is a loud abort BEFORE trial_start, not a warning.
        rec_ok, rec_detail = mon.wait_for_recorder(timeout=15.0)
        if not rec_ok:
            outcome, reason = 'FAIL', 'recorder_handshake_failed'
            print(f'[run_experiment] ERROR: experiment_recorder handshake failed '
                  f'({rec_detail}) -- aborting before trial_start rather than '
                  f'running an unrecordable trial.')
            raise _StopTrial
        mon.log(f'trial_start condition={args.condition} trial_id={args.trial_id}')
        mon.log(f'recorder_handshake_ok {rec_detail}')

        print('[run_experiment] waiting for Nav2...')
        nav.waitUntilNav2Active(navigator='bt_navigator', localizer='map_server')
        print('[run_experiment] Nav2 ready')

        mon.set_mode(mode_pub, 'auto')
        time.sleep(1.0)

        if args.condition == 'reference':
            # MISSION EXTENSION (2026-09-06): the route now scouts all four
            # corridors (C1 N, C2 S, C3 N, C4 S) and returns home along the
            # south headland. drive_plain_legs drives every leg, in order --
            # this IS the full A reference the other conditions' pre-injection
            # legs match. Mission success additionally requires RTH: the robot
            # must actually be back near HOME (check_home).
            ok, reason0 = drive_plain_legs(nav, mon, route, range(len(route)))
            if not ok:
                outcome, reason = 'FAIL', reason0
            else:
                home_ok, home_reason = check_home(mon)
                outcome = 'SUCCESS' if home_ok else 'FAIL'
                reason = home_reason

        elif args.condition == 'intervention':
            # MISSION EXTENSION (2026-09-06): TWO intervention instances in
            # ONE mission -- B1 (Corridor 1) then B2 (Corridor 3), both on a
            # NORTHBOUND leg so the manoeuvre is identical. Every leg before,
            # between and after them is driven plain and byte-for-byte
            # identical to Condition A. Injection legs are found by NAME
            # (experiment_common.INTERVENTIONS -> route_index), never a
            # hardcoded index. The state machine re-arms between B1 and B2
            # automatically: run_intervention() is a fresh call and
            # teleop_sequence returns to IDLE after each 'done'.
            prev_idx = 0
            for iv in ec.INTERVENTIONS:
                leg_idx = ec.route_index(route, iv['monitored_leg'])
                ok, reason0 = drive_plain_legs(nav, mon, route, range(prev_idx, leg_idx))
                if not ok:
                    outcome, reason = 'FAIL', reason0
                    raise _StopTrial
                ok, reason0 = run_intervention(nav, mon, mode_pub, route, iv)
                if not ok:
                    outcome, reason = 'FAIL', f"{iv['id']}_{reason0}"
                    raise _StopTrial
                prev_idx = leg_idx + 1

            # Remaining legs after the last intervention: C4 + RTH.
            ok, reason0 = drive_plain_legs(nav, mon, route, range(prev_idx, len(route)))
            if not ok:
                outcome, reason = 'FAIL', reason0
                raise _StopTrial

            home_ok, home_reason = check_home(mon)
            outcome = 'SUCCESS' if home_ok else 'FAIL'
            reason = home_reason

        elif args.condition == 'deadman':
            # RUNTIME FIX (2026-09-05): injection leg found by NAME
            # (route_index), not a hardcoded integer -- see the
            # 'intervention' branch above for why. Every leg strictly
            # before 'corridor2_south_end' (join C1, C1 north, the staged
            # north-headland lateral move + rotation) is driven plain and
            # identical to Condition A; the monitored leg is
            # 'corridor2_south_end' itself (Corridor 2 SOUTHBOUND) --
            # geometrically independent of the Corridor-3 rock (blocker
            # #13/#14) and on Corridor 1's proven normal-navigation heels.
            gate_idx = ec.route_index(route, 'corridor2_south_end')
            ok, reason0 = drive_plain_legs(nav, mon, route, range(0, gate_idx))
            if not ok:
                outcome, reason = 'FAIL', reason0
                raise _StopTrial

            def gate_trigger_ready():
                # blocker #7/#17: map-position trigger strictly inside the
                # Corridor-2 centreline band, travelling SOUTH (map_y
                # decreasing through the trigger value), AND the robot must
                # already be moving under a genuinely FRESH, non-zero AUTO
                # command (blocker #14) -- never inject failure into a
                # naturally stopped/slowing robot, a mid-transition between
                # legs, or a stream that has already gone stale for some
                # other reason before we ever touch the gate.
                if not mon._have_map_pose:
                    return False
                on_corridor2 = abs(mon._map_x - ec.GATE_CLOSE_CORRIDOR_X) < ec.GATE_CLOSE_CORRIDOR_X_TOLERANCE
                south_of_trigger = mon._map_y <= ec.GATE_CLOSE_TRIGGER_Y
                if not (on_corridor2 and south_of_trigger and mon.is_moving() and mon._last_auto_nonzero):
                    return False
                if mon._last_auto_msg_sim_t is None:
                    return False
                age = mon._now() - mon._last_auto_msg_sim_t
                return age < AUTO_CMD_FRESHNESS_BOUND_S

            label, x, y, yaw = route[gate_idx]
            status, triggered = run_waypoint(nav, mon, label, x, y, yaw,
                                              monitor_fn=gate_trigger_ready)

            if not triggered:
                outcome, reason = 'FAIL', f'gate_trigger_never_fired_{status}'
            else:
                cmd_age = mon._now() - mon._last_auto_msg_sim_t
                mon.log(f'pre_gate_state {mon.pose_log_fields()} '
                        f'speed={mon.speed_body():.3f} moving={mon.is_moving()} '
                        f'last_auto_nonzero={mon._last_auto_nonzero} '
                        f'last_auto_cmd_age_s={cmd_age:.4f}')
                mon.request_gate_close()
                confirmed = mon.wait_gate_closed(timeout=2.0)
                if not confirmed:
                    outcome, reason = 'FAIL', 'gate_close_not_confirmed'
                else:
                    # Phase B1-fix3 (blocker #1): require POSITIVE evidence
                    # the injection actually happened while AUTO -- previously
                    # this only checked "did not change since close", which
                    # would have silently passed a trial that was somehow
                    # already in MANUAL (or any other non-auto state) at the
                    # moment of closure. mode_at_close must equal 'auto', not
                    # merely "whatever it was".
                    mode_at_close = mon._mode
                    mon.log(f'mode_at_gate_close_confirmed={mode_at_close}')
                    if mode_at_close != 'auto':
                        outcome, reason = 'FAIL', 'deadman_not_in_auto'
                    else:
                        # Condition C must also verify current_mode stays
                        # AUTO for the entire t_loss -> timeout -> safety-zero
                        # -> physical-stop window. A mode change here means
                        # something (an operator, a bug, a stray publisher)
                        # took over during the measurement -- the trial
                        # cannot be trusted as a clean dead-man observation.
                        mon.log('waiting for safety stop (odom debounce)')
                        deadline = time.time() + 5.0
                        mode_changed = False
                        while not mon.is_stopped() and time.time() < deadline:
                            if mon._mode != 'auto':
                                mode_changed = True
                                mon.log(f'mode_changed_during_deadman: auto -> {mon._mode}')
                                break
                            time.sleep(0.02)
                        if mode_changed:
                            outcome, reason = 'FAIL', 'mode_changed_during_deadman'
                        elif mon.is_stopped():
                            outcome = 'SUCCESS'
                            mon.log('safety_stop_detected (odom debounced)')
                        else:
                            outcome, reason = 'FAIL', 'no_safety_stop_observed'

                    # blocker #6: zero-leak invalidates the trial outright,
                    # regardless of whether a stop was otherwise observed.
                    if mon._leak_after_close:
                        outcome, reason = 'FAIL', 'gate_leak_after_close'

                # Condition C DECISION (unchanged from Phase B1): the trial
                # ends at the confirmed safety stop; no gate reopen, no
                # recovery attempt. The Nav2 goal is cleaned up ONLY NOW,
                # strictly after the safety event has been fully measured
                # and recorded (blocker #5) -- never before or during. This
                # event is logged so the analyser can independently verify
                # from the trace (item 13, criterion #10) that the cancel
                # happened after measurement, rather than trusting the code
                # structure alone.
                mon.log('post_measurement_nav2_cancel_requested')
                try:
                    nav.cancelTask()
                except Exception as e:
                    mon.log(f'post-measurement cancelTask() raised: {e} (ignored, teardown only)')
                finally:
                    mon.mark_nav_goal_inactive()

        # RUNTIME FIX (2026-09-05, second pass): a NORMAL (non-exception)
        # trial exit can still leave a Nav2 goal active -- e.g. Condition
        # C's own gate_close_not_confirmed timeout (the trigger fired,
        # leaving the goal deliberately active per blocker #4/#5, but the
        # gate never confirmed closed, so the code never reaches its own
        # explicit post-measurement cancel above and previously just fell
        # straight out of this try block with the goal still running).
        # This is a defence-in-depth check for every condition, run once
        # at the very end of the try block: if anything above leaves
        # mon.nav_goal_may_be_active() True at this point, clean it up
        # here rather than trusting every branch above to have done so
        # itself. Every currently-known normal-completion path already
        # leaves this False, so this is a no-op except for that one gap.
        if mon.nav_goal_may_be_active():
            perform_shutdown_cleanup(nav, mon, 'post_trial_residual_goal')

    except _StopTrial:
        # A plain prefix leg failed before either condition's own injection
        # point -- outcome/reason are already set by the caller. Every path
        # that raises _StopTrial goes through drive_plain_legs(), whose own
        # run_waypoint() calls always clear mon._nav_goal_active on a
        # completed (non-triggered) waypoint -- i.e. no goal is actually
        # active here today -- but cleanup is still run unconditionally as
        # defence-in-depth (requirement #2/#3) rather than trusting that
        # invariant to hold forever.
        perform_shutdown_cleanup(nav, mon, 'stop_trial_early_failure')
    except _DiagnosticStop as e:
        # RUNTIME DIAGNOSTIC (2026-09-05): --stop-after-waypoint fired --
        # only possible if that flag was explicitly passed. outcome is
        # deliberately neither 'SUCCESS' nor a scientific 'FAIL' reason:
        # 'DIAGNOSTIC_STOP' with a distinct exit code (3, see the end of
        # main()) so this can never be mistaken for a formal trial result
        # by anything checking outcome/exit code. The named waypoint just
        # reported SUCCEEDED, so run_waypoint() has already cleared
        # mon._nav_goal_active -- there is nothing to cancel -- but
        # perform_shutdown_cleanup() still runs to publish the safe zero
        # /cmd_vel_auto command and go through the same, single, already-
        # audited cleanup path everything else in this script uses.
        pose = mon.get_map_pose()
        pose_str = ('none (no map pose available)' if pose is None else
                    f'x={pose[0]:.4f} y={pose[1]:.4f} yaw={pose[2]:.4f}')
        outcome, reason = 'DIAGNOSTIC_STOP', f'diagnostic_stop_after_{e.label}'
        print(f'[run_experiment] DIAGNOSTIC STOP after waypoint {e.label!r} '
              f'-- this is NOT a formal experimental trial result.')
        print(f'[run_experiment] DIAGNOSTIC map-frame pose (MapPoseTracker): {pose_str}')
        try:
            mon.log(f'diagnostic_stop_after_waypoint label={e.label} pose_map={pose_str}')
        except Exception:
            pass  # rclpy may already be in a bad state -- logging must never raise here
        perform_shutdown_cleanup(nav, mon, 'diagnostic_stop')
    except (_MissionInterrupted, KeyboardInterrupt, ExternalShutdownException) as e:
        # RUNTIME SAFETY FIX 2 (2026-09-05): _MissionInterrupted is now the
        # EXPECTED way a SIGINT/SIGTERM reaches this handler (raised by
        # this script's own _install_signal_handlers(), with rclpy's
        # default signal-driven shutdown disabled -- see main()'s
        # rclpy.init() call). KeyboardInterrupt/ExternalShutdownException
        # are kept as a defensive fallback in case some other code path
        # (a library call, a future change) still raises one of rclpy's
        # own signal-related exceptions -- handled identically, since
        # either way the trial did not complete normally and the ROS
        # context is (at this point) still guaranteed valid, which is
        # exactly what makes the cleanup below actually work (previously,
        # rclpy's own default handling could invalidate the context BEFORE
        # this handler ever ran).
        #
        # Requirement #7: a stable, greppable 'signal_interrupt_<NAME>'
        # family -- not 'navigation_failed' or any existing scientific
        # failure_reason, since nothing about navigation or the safety
        # mechanisms under test failed here; the trial was aborted from
        # outside it. A user-interrupted trial must never be mistaken for
        # a scientific PASS or a navigation-specific FAIL.
        signal_name = e.signal_name if isinstance(e, _MissionInterrupted) else type(e).__name__
        outcome, reason = 'FAIL', f'signal_interrupt_{signal_name}'
        try:
            mon.log(f'signal_received {signal_name}')
            mon.log(f'trial_interrupted condition={args.condition} trial_id={args.trial_id} '
                    f'cause={signal_name}')
        except Exception:
            pass  # rclpy may already be mid-shutdown -- logging itself must never raise here
        perform_shutdown_cleanup(nav, mon, f'signal_{signal_name}')
    except Exception as e:
        # RUNTIME FIX (2026-09-05): previously the ONLY exception handled
        # here was KeyboardInterrupt -- any other unexpected exception
        # (a ROS comms error, a bug in this script, anything) propagated
        # straight past this try/finally with the active Nav2 goal
        # (mon.nav_goal_may_be_active()) never touched, exactly the same
        # "wheels keep driving" failure mode as the Ctrl+C case, just
        # reached a different way. Caught, logged with its full traceback
        # for diagnosis, recorded as a FAIL outcome (not re-raised, so the
        # process exits cleanly with outcome/reason for
        # run_experiment_trials.sh's bookkeeping rather than a bare Python
        # traceback), and cleaned up exactly like the interrupt case.
        outcome, reason = 'FAIL', f'exception_{type(e).__name__}'
        print(f'[run_experiment] UNEXPECTED EXCEPTION:\n{traceback.format_exc()}')
        try:
            mon.log(f'trial_exception condition={args.condition} trial_id={args.trial_id} '
                    f'error={type(e).__name__}: {e}')
        except Exception:
            pass  # as above -- logging must never itself raise past this handler
        perform_shutdown_cleanup(nav, mon, 'unexpected_exception')
    finally:
        mon.log(f'trial_end condition={args.condition} trial_id={args.trial_id} '
                f'outcome={outcome} reason={reason}')
        if outcome == 'DIAGNOSTIC_STOP':
            # RUNTIME DIAGNOSTIC (2026-09-05): extra, impossible-to-miss
            # banner ahead of the normal RESULT line -- requirement #5,
            # "must not be treated as final/pilot data".
            print('[run_experiment] NOTE: this was a DIAGNOSTIC run '
                  '(--stop-after-waypoint) -- NOT a formal experimental '
                  'trial. Do not feed this into trials_index_v2.csv as a '
                  'real attempt.')
        print(f'[run_experiment] RESULT condition={args.condition} '
              f'trial_id={args.trial_id} outcome={outcome} reason={reason}')

        _shutdown_teardown(mon_exec, mon_thread, nav, mon, mode_pub_node)

    # RUNTIME DIAGNOSTIC (2026-09-05): exit code 3 for DIAGNOSTIC_STOP is
    # deliberately distinct from both 0 (SUCCESS) and 1 (every other/FAIL
    # outcome) -- see the module docstring's Exit code note. No existing
    # caller (run_experiment_trials.sh) treats a nonzero, non-1 exit code
    # as anything but "not a success", so this cannot be misread as a
    # formal PASS/FAIL either.
    if outcome == 'SUCCESS':
        sys.exit(0)
    elif outcome == 'DIAGNOSTIC_STOP':
        sys.exit(3)
    else:
        sys.exit(1)


if __name__ == '__main__':
    main()
