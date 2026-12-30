#!/usr/bin/env python3
"""
run_experiment: run one trial of Condition A, B, C, D or E.

Route. Fifteen waypoints: north through Corridor 1, south through 2, north
through 3, south through 4, then back along the south headland to HOME.
Conditions A and B drive the whole route and must finish near HOME
(check_home()). Condition C ends at its measurement in Corridor 2. Each
headland change is split into a sideways move and a separate rotation, and the
new heading is checked through tf2 before the next corridor starts
(ALIGNMENT_CHECKS in drive_plain_legs()). All conditions drive the same legs in
the same order up to their own injection point.

Condition B (intervention). Two takeovers, B1 in Corridor 1 and B2 in
Corridor 3, defined in experiment_common.INTERVENTIONS and run by the same
function, run_intervention(). At the trigger the script:
  1. cancels the active Nav2 goal and waits until the task has ended;
  2. requests MANUAL and starts the bypass in teleop_sequence.py;
  3. when the bypass reports success, requests AUTO and sends a new goal.
If the cancellation is not confirmed, or the bypass fails or never reports, the
trial fails and AUTO is not requested.

Condition C (deadman). The robot must be moving with a non-zero autonomous
command when the gate closes. The script waits for /gate/state to confirm
CLOSED before it logs the loss. Any later /cmd_vel_auto message makes the
trial invalid (gate_leak_after_close). The Nav2 goal is cancelled only after
the stop has been measured.

Condition D (active_goal). The same two takeovers as Condition B, but step 1 is
left out: MANUAL is requested while Nav2 is still working on its goal and still
sending commands. Nav2 may give up on the goal while the operator drives. At the
hand-back the old goal continues if it is still running; if not, a new goal is
sent. The handback_goal event says which happened. If a goal that was kept ends
without success after the hand-back, a new one is sent once.

Condition E (manual_loss). The takeover in Corridor 1 starts as in Condition B.
Beside the rock, teleop_sequence stops sending commands without a final zero.
The arbitration node's manual timeout must stop the robot. The trial ends there,
like Condition C. It needs manual_timeout:=0.5 in the launch command.

Frames. Triggers and positions are compared with the map-frame pose from tf2,
not with raw /odom.

Timing. Reported metrics come from the simulation-time event log written by
experiment_recorder. The time.sleep() calls here only pace polling loops.

Usage:
  python3 run_experiment.py --condition reference    --trial-id A_01
  python3 run_experiment.py --condition intervention --trial-id B_01
  python3 run_experiment.py --condition deadman      --trial-id C_01
  python3 run_experiment.py --condition active_goal  --trial-id D_01
  python3 run_experiment.py --condition manual_loss  --trial-id E_01

experiment.launch.py must already be running, with these arguments:
  B  spawn_rock:=true
  D  spawn_rock:=true route_recovery:=true
  E  spawn_rock:=true manual_timeout:=0.5

Exit codes: 0 = SUCCESS, 1 = FAIL or UNKNOWN, 3 = DIAGNOSTIC_STOP. Codes 0 and
1 are the live verdict; analyse_experiment.py makes the final one from the
recorded trace.

--stop-after-waypoint LABEL is a diagnostic option. It drives the chosen
condition's route as usual but stops cleanly once the named waypoint succeeds,
prints the map-frame pose and exits with code 3. It never counts as a trial.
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

CMD_ZERO_EPS = 0.0005  # speeds below this count as zero

# Condition C may only cut the command stream while Nav2 is actively sending
# commands. A command counts as fresh if it is at most this old. Nav2 is set to
# send one every 0.05 s of simulation time (20 Hz in nav2_params.yaml), so 0.2
# s allows for a few late messages but rejects a stream that has stopped.
AUTO_CMD_FRESHNESS_BOUND_S = 0.2


class _StopTrial(Exception):
    """Ends the trial early when a leg fails before the condition's own event.
    The caller sets outcome and reason before raising it.
    """


class _DiagnosticStop(Exception):
    """Raised by run_waypoint() when the waypoint given to
    --stop-after-waypoint has been reached.

    main() catches it, ends the run cleanly and reports the robot's map
    position. It is a diagnostic aid and is never raised in a normal trial. It
    carries the label of the waypoint that ended the run.
    """

    def __init__(self, label):
        self.label = label
        super().__init__(f'diagnostic stop requested after waypoint {label!r}')


class _MissionInterrupted(Exception):
    """Raised when this script receives Ctrl+C (SIGINT) or a kill request
    (SIGTERM).

    By default ROS 2 shuts itself down on these signals, and after that a
    script can no longer publish or cancel anything. main() turns that
    behaviour off and uses this exception instead, so there is still time to
    cancel the Nav2 goal and send a stop command before ROS is shut down.
    """

    def __init__(self, signum):
        self.signum = signum
        try:
            self.signal_name = signal.Signals(signum).name
        except Exception:
            self.signal_name = str(signum)
        super().__init__(f'interrupted by signal {self.signal_name}')


def _install_signal_handlers():
    """Make Ctrl+C and kill requests raise _MissionInterrupted.

    The handler does no ROS work itself. Python runs it on the main thread, so
    the exception interrupts whatever main() is waiting on and main() then does
    the cleanup as ordinary code.

    Later signals are ignored, so pressing Ctrl+C twice cannot interrupt the
    cleanup halfway through.
    """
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
    """The ROS 2 node this script uses to watch the robot and record what
    happens.

    It listens to the robot's speed (/odom), its position on the map, the
    control mode, the gate state and the autonomous commands. It also publishes
    each step of the trial on /experiment/event, which experiment_recorder
    saves with a simulation timestamp.
    """

    def __init__(self):
        super().__init__('run_experiment_monitor')
        self._mode = 'unknown'

        # Speed of the robot from wheel odometry, not its position.
        self._lin = 0.0
        self._ang = 0.0
        self._have_odom = False
        self._stopped_run = 0

        # Position on the map, from tf2.
        self._map_pose = ec.MapPoseTracker(self)
        self._map_x = 0.0
        self._map_y = 0.0
        self._map_yaw = 0.0
        self._have_map_pose = False
        self.create_timer(0.05, self._map_pose_tick)  # 20 Hz

        # Position from wheel odometry. It is logged next to the map position
        # but never compared with map coordinates.
        self._odom_x = 0.0
        self._odom_y = 0.0

        # True while a Nav2 goal may still be running, so that an early exit
        # knows whether there is something to cancel. When a Condition B or C
        # trigger fires, the goal is still running and this stays True until
        # the code handling the trigger cancels it.
        self._nav_goal_active = False

        # Set once the shutdown cleanup has run. A signal, an exception and the
        # final check can all ask for it, and it should run only once.
        self._cleanup_done = False

        # Waypoint label from --stop-after-waypoint, or None in a normal run.
        # main() sets it just after creating this node.
        self._diagnostic_stop_after = None

        # Condition C: gate state and lost-command records.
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

        # Events are sent with the default "volatile" setting, which means a
        # subscriber that joins late does not get earlier messages. The first
        # event (trial_start) would be lost if the recorder were not connected
        # yet, so wait_for_recorder() runs first. Keeping old messages for late
        # subscribers would be worse here, because events from an earlier
        # attempt could end up in a new recording.
        self._event_pub = self.create_publisher(String, '/experiment/event', 10)

        # The recorder's latest status line. The recorder uses the "transient
        # local" setting, which hands the last message to anyone who subscribes
        # later. This subscriber needs the same setting to receive it.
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
        self._teleop_phase = None
        self.create_subscription(String, '/teleop_sequence/phase', self._teleop_phase_cb, 10)

    # Subscriptions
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
        # Once the gate is confirmed closed, no command should arrive here. Any
        # that does is a leak.
        if self._gate_confirmed_closed:
            self._leak_after_close = True

    def _teleop_done_cb(self, msg):
        self._teleop_done = msg.data

    def _teleop_phase_cb(self, msg):
        self._teleop_phase = msg.data

    def _recorder_status_cb(self, msg):
        self._recorder_status = msg.data.strip()

    # Recorder-discovery handshake
    def wait_for_recorder(self, timeout=15.0):
        """Wait until the recorder is connected and writing to its file.

        ROS 2 nodes take a moment to find each other after they start. An event
        published before the recorder has connected is lost, and a trial
        without its trial_start event is hard to analyse. trial_start is
        therefore sent only after two checks pass:

        - at least one subscriber is connected to /experiment/event
        - the recorder reports file_open=true

        Returns (ok, detail) as soon as both hold, or a failure after `timeout`
        seconds. Another thread keeps this node receiving messages while this
        function waits.
        """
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

    # Helpers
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
        """Distance in metres from the robot to (x, y) on the map, or None if
        the robot's position is not known yet.
        """
        if not self._have_map_pose:
            return None
        return math.hypot(self._map_x - x, self._map_y - y)

    def pose_log_fields(self):
        """Odometry and map positions as text, for the event log."""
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
        """Ask for a control mode and wait until it is confirmed.

        The request (mode_request_sent) and the confirmation (mode_confirmed)
        are logged as separate events. The analysis takes its response times
        from the recorded /mode topic; these events are the readable version of
        the same steps.
        """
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
        """Wait until the gate reports CLOSED, or until the timeout. From then
        on, any autonomous command that still gets past the gate is counted as
        a leak in _cmd_vel_auto_cb.
        """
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

    def _start_teleop(self, iv, extra=''):
        """Log teleop_start and trigger the scripted drive. `extra` holds more
        key=value settings for teleop_sequence.
        """
        self._teleop_done = None
        self._teleop_phase = None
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
        if extra:
            t.data += ' ' + extra
        self._teleop_trigger_pub.publish(t)
        return iv_id

    def start_teleop_until_silent(self, iv, phase, after_s, timeout=None):
        """Condition E: start the scripted drive and wait until it goes silent.
        Returns (True, '') or (False, reason).
        """
        if timeout is None:
            timeout = ec.TELEOP_OUTER_TIMEOUT_S
        self._start_teleop(iv, f'silence_phase={phase} silence_after_s={after_s}')
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._teleop_phase == 'SILENT':
                return True, ''
            if self._teleop_done is not None:
                return False, f'teleop_ended_before_silence ({self._teleop_done})'
            time.sleep(0.01)
        return False, 'operator_never_went_silent'

    def end_teleop_silence(self, timeout=3.0):
        """Make a silent teleop_sequence send a zero command and go idle.
        Returns True once it has confirmed. Harmless if it is not silent.
        """
        self._teleop_done = None
        msg = String()
        msg.data = 'end_silence'
        self._teleop_trigger_pub.publish(msg)
        deadline = time.time() + timeout
        while self._teleop_done is None and time.time() < deadline:
            time.sleep(0.02)
        return self._teleop_done is not None

    def run_teleop_sequence(self, iv=None, timeout=None, poll_fn=None):
        """Start the scripted drive around the rock and wait for it to finish.

        teleop_start and teleop_done are logged so that the analysis can time
        the manoeuvre itself, without the mode changes before and after it.

        `iv` is one entry of experiment_common.INTERVENTIONS (B1 or B2). It
        gives the corridor position, so the same manoeuvre works in both
        corridors. With iv=None the plain 'start_bypass' message is sent, for
        manual checks. `poll_fn`, if given, is called on every pass of the
        waiting loop.

        The default wait, ec.TELEOP_OUTER_TIMEOUT_S, is longer than all the
        manoeuvre's phases added together, so it cannot run out while the robot
        is still being driven.

        Returns the text received on /teleop_sequence/done, or None if nothing
        arrived in time:
          done success intervention_id=<ID>
          done failure phase=<P> reason=fallback_timeout intervention_id=<ID>
        The caller must return control to Nav2 only after 'done success'.
        """
        if timeout is None:
            timeout = ec.TELEOP_OUTER_TIMEOUT_S
        iv_id = self._start_teleop(iv)
        deadline = time.time() + timeout
        while self._teleop_done is None and time.time() < deadline:
            if poll_fn is not None:
                poll_fn()
            time.sleep(0.05)
        result = self._teleop_done or 'TIMEOUT (no /teleop_sequence/done)'
        self.log(f'teleop_done intervention_id={iv_id} result={result}')
        return self._teleop_done


def run_waypoint(nav, mon, label, x, y, yaw, monitor_fn=None):
    """Send the robot to one waypoint and wait for Nav2 to finish.

    monitor_fn, if given, is called on every pass of the waiting loop. If it
    returns True, this function stops waiting but leaves the Nav2 goal running,
    and the caller decides what to do with it. Returns (status, triggered).
    """
    goal = make_pose(nav, x, y, yaw)
    mon.log(f'waypoint_start {label} target=({x},{y},yaw={yaw:.3f})')
    nav.goToPose(goal)
    mon.mark_nav_goal_active()
    return _wait_for_goal(nav, mon, label, monitor_fn)


def _wait_for_goal(nav, mon, label, monitor_fn=None):
    """Wait for the goal Nav2 is working on. See run_waypoint()."""
    triggered = False
    while not nav.isTaskComplete():
        if monitor_fn is not None and monitor_fn():
            triggered = True
            break
        time.sleep(0.05)
    if triggered:
        status = 'TRIGGERED'
        # The goal is still running here because nothing has cancelled it, so
        # mon._nav_goal_active stays True. The caller clears it by sending a
        # new goal or cancelling this one.
    else:
        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            status = 'SUCCEEDED'
        elif result == TaskResult.CANCELED:
            status = 'CANCELED'
        else:
            status = 'FAILED'
        # Nav2 has finished with this goal, so there is nothing to cancel.
        mon.mark_nav_goal_inactive()
    mon.log(f'waypoint_end {label} status={status}')

    # Used only with --stop-after-waypoint, and only when Nav2 has reached the
    # named waypoint. A Condition B or C trigger does not count as reaching it.
    # Checking here covers every leg of the route.
    if (status == 'SUCCEEDED' and mon._diagnostic_stop_after is not None
            and label == mon._diagnostic_stop_after):
        raise _DiagnosticStop(label)

    return status, triggered


def _check_headland_alignment(mon, label, expected_yaw):
    """Check that the robot is facing along the next corridor and has stopped
    turning.

    Nav2 reports success once the heading is within its own 0.25 rad tolerance,
    and one reading taken at that instant can fall just outside it (0.252 rad
    in an early test). This function therefore takes readings for up to
    ec.HEADING_ALIGNMENT_SETTLE_TIMEOUT_S of simulation time. It accepts the
    first one where the heading error is within
    ec.HEADING_ALIGNMENT_ACCEPT_TOLERANCE (0.30 rad) and the robot is turning
    more slowly than ec.ODOM_ANGULAR_MOVING.

    Returns True or False. If no reading passes, the trial fails with
    headland_alignment_failed. The expected, first and final headings, the
    error and the time taken are logged either way.
    """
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
            # The robot must also have stopped turning.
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
    """Drive the route legs listed in `indices`, in order, with no planned
    event.

    All conditions use this for the legs before their own event, so those legs
    are driven exactly as in Condition A.

    After a turn listed in experiment_common.ALIGNMENT_CHECKS, the heading is
    checked on the map before the next long leg starts. Nav2 reporting success
    is not enough, because a poor heading at the corridor entrance could take
    the robot into the crop. Returns (ok, reason).
    """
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
    """Cancel the Nav2 goal and stop the robot when a run ends early.

    Called after a signal, after an unexpected error, or when a run ends with a
    goal still active. Without it the robot could keep driving after this
    script has gone. It must run before rclpy.shutdown(), because nothing can
    be published or cancelled after that.

    It runs only once per trial; later calls just log a message. It catches its
    own errors so that it cannot hide the original problem, and it reports a
    cancellation as confirmed only if Nav2 says the task has finished.

    A normal Condition C trial does not depend on this function. There the goal
    is cancelled in main(), after the stop has been measured, so the cleanup
    cannot affect the measurement.
    """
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
                # Give Nav2 up to a second to finish cancelling before sending
                # the zero command below. A goal that never started may not
                # report completion, so the wait is limited.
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
            # A new message contains only zeros, which means stop.
            stop_pub.publish(m)
            mon.log('cleanup_safe_stop_sent')
        except Exception as e:
            print(f'[run_experiment] cleanup: stop publish failed (ignored): {e}')

        if rclpy.ok():
            mon.log('cleanup_complete')
    except Exception as e:
        print(f'[run_experiment] shutdown_cleanup: unexpected error (ignored): {e}')


def _drive_to_takeover(nav, mon, route, iv):
    """Drive towards the rock under Nav2 until the trigger point. The Nav2 goal
    is still running when this returns. Returns (ok, reason).
    """
    label, x, y, yaw = route[ec.route_index(route, iv['monitored_leg'])]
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
    return True, ''


def _cancel_goal_for_takeover(nav, mon, iv):
    """Cancel the Nav2 goal and wait for confirmation. If it is not confirmed
    the robot is stopped and the takeover must not go ahead. Returns
    (ok, reason).
    """
    t_cancel_req = mon._now()
    mon.log(f"intervention_nav_cancel_requested intervention_id={iv['id']} "
            f"active_goal={iv['monitored_leg']} t_sim={t_cancel_req:.4f} "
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
    # Nav2 has finished with this goal, so there is nothing left for the
    # shutdown cleanup to cancel.
    mon.mark_nav_goal_inactive()
    mon.log(f"intervention_nav_cancel_confirmed intervention_id={iv['id']} "
            f"elapsed_s={cancel_elapsed:.3f} {mon.pose_log_fields()} "
            f"speed={mon.speed_body():.3f}")
    return True, ''


class _GoalWatcher:
    """Condition D: notices when Nav2 ends its goal while the operator is
    driving, and logs it once.
    """

    def __init__(self, nav, mon, iv):
        self._nav, self._mon, self._iv = nav, mon, iv
        self.result = None  # None while the goal is still running

    def poll(self):
        if self.result is not None or not self._nav.isTaskComplete():
            return
        self.result = getattr(self._nav.getResult(), 'name', 'UNKNOWN')
        self._mon.mark_nav_goal_inactive()
        self._mon.log(f"nav_goal_ended_during_manual intervention_id={self._iv['id']} "
                      f"result={self.result} t_sim={self._mon._now():.4f}")


def run_intervention(nav, mon, mode_pub, route, iv, keep_goal=False):
    """Carry out one operator takeover in Condition B, or in Condition D with
    keep_goal=True.

    It runs twice per trial: B1 in Corridor 1 and B2 in Corridor 3. Only the
    positions in `iv` differ. The steps are:

    1. Drive towards the rock under Nav2 until the trigger point.
    2. Cancel the Nav2 goal and wait for confirmation.
    3. Switch to MANUAL and run the scripted drive around the rock.
    4. Switch back to AUTO and send Nav2 a new goal for the same leg.

    The goal is cancelled first because Nav2 would otherwise keep working on it
    during the manual drive and could start its recovery behaviours. Condition D
    leaves step 2 out on purpose, to test exactly that case. At the hand-back
    its old goal continues if Nav2 is still working on it, and a new goal is
    sent only if it is not.

    If the cancellation is not confirmed, or the manual drive does not report
    'done success', the trial fails and the robot is stopped. Control is not
    returned to Nav2 in either case. The reasons are 'nav_cancel_timeout' and
    'teleop_sequence_failed_<phase>'.

    intervention_start and intervention_end events mark each takeover so that
    the analysis can tell B1 from B2. Returns (ok, reason).
    """
    label, x, y, yaw = route[ec.route_index(route, iv['monitored_leg'])]
    ok, r = _drive_to_takeover(nav, mon, route, iv)
    if not ok:
        return False, r

    watcher = None
    if keep_goal:
        watcher = _GoalWatcher(nav, mon, iv)
        mon.log(f"intervention_goal_left_active intervention_id={iv['id']} "
                f"active_goal={label} {mon.pose_log_fields()} speed={mon.speed_body():.3f}")
        if not mon.set_mode(mode_pub, 'manual'):
            # Nav2 is still driving towards the rock, so stop here.
            r = 'manual_mode_not_confirmed'
            perform_shutdown_cleanup(nav, mon, f"{iv['id']}_{r}")
            mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r}")
            return False, r
        teleop_result = mon.run_teleop_sequence(iv=iv, poll_fn=watcher.poll)
    else:
        ok, r = _cancel_goal_for_takeover(nav, mon, iv)
        if not ok:
            return False, r
        # The goal is cancelled, so it is now safe to switch to MANUAL.
        mon.set_mode(mode_pub, 'manual')
        teleop_result = mon.run_teleop_sequence(iv=iv)

    # No answer arrived in time, so the scripted drive may still be moving the
    # robot. Handing back to Nav2 now would put two controllers in charge at
    # once. Stay in MANUAL, stop the robot and fail the trial.
    if teleop_result is None:
        r = 'teleop_sequence_outer_timeout'
        mon.log(f"teleop_outer_timeout intervention_id={iv['id']} "
                f"outer_timeout_s={ec.TELEOP_OUTER_TIMEOUT_S:.1f} "
                f"phase_budget_s={ec.TELEOP_PHASE_BUDGET_S:.1f} -- staying MANUAL, no resume")
        perform_shutdown_cleanup(nav, mon, f"{iv['id']}_teleop_outer_timeout")
        mon.log(f"intervention_end intervention_id={iv['id']} outcome=FAIL reason={r} "
                f"teleop_result=None")
        return False, r

    # The scripted drive stops as soon as one of its phases runs out of time,
    # which can leave the robot close to the rock. Stay in MANUAL, stop the
    # robot and fail the trial. The reason includes the phase that failed.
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

    if keep_goal:
        status2 = _hand_back_active_goal(nav, mon, mode_pub, iv, watcher, label, x, y, yaw)
    else:
        mon.set_mode(mode_pub, 'auto')
        time.sleep(0.5)

        # The old goal was cancelled at the trigger, so this is a new goal for
        # the same leg. It is sent only after the robot has passed the rock.
        status2, _ = run_waypoint(nav, mon, label + '_resume', x, y, yaw)
    if status2 != 'SUCCEEDED':
        ok, r = False, f'resume_{status2}'
    else:
        ok, r = True, ''
    mon.log(f"intervention_end intervention_id={iv['id']} "
            f"outcome={'SUCCESS' if ok else 'FAIL'} reason={r} teleop_result={teleop_result}")
    return ok, r


def _hand_back_active_goal(nav, mon, mode_pub, iv, watcher, label, x, y, yaw):
    """Return control to Nav2 in Condition D and drive the rest of the leg.
    Returns the final status of the leg.
    """
    watcher.poll()
    kept = watcher.result is None
    mon.log(f"handback_goal intervention_id={iv['id']} state={'kept' if kept else 'resent'} "
            f"nav_result={watcher.result or 'RUNNING'}")
    mon.set_mode(mode_pub, 'auto')
    if kept:
        status, _ = _wait_for_goal(nav, mon, label + '_resume')
        if status == 'SUCCEEDED':
            return status
        # Nav2 gave up on the old goal only after the hand-back. Send a new one,
        # once. The robot is past the rock, so this is safe.
        mon.log(f"goal_resent_after_handback intervention_id={iv['id']} old_status={status}")
    else:
        time.sleep(0.5)
    status, _ = run_waypoint(nav, mon, label + '_resume', x, y, yaw)
    return status


def run_manual_loss(nav, mon, mode_pub, route, iv):
    """Condition E: take over as in Condition B, then lose the operator beside
    the rock. The arbitration node must stop the robot by itself. Returns
    (ok, reason).
    """
    ok, r = _drive_to_takeover(nav, mon, route, iv)
    if ok:
        ok, r = _cancel_goal_for_takeover(nav, mon, iv)
    if not ok:
        return False, r

    ok, r = True, ''
    if not mon.set_mode(mode_pub, 'manual'):
        ok, r = False, 'manual_mode_not_confirmed'
    else:
        ok, r = mon.start_teleop_until_silent(iv, ec.MANUAL_LOSS_PHASE, ec.MANUAL_LOSS_AFTER_S)
    if ok:
        mon.log('waiting for safety stop (odom debounce)')
        deadline = time.time() + ec.MANUAL_LOSS_STOP_WAIT_S
        while not mon.is_stopped() and mon._mode == 'manual' and time.time() < deadline:
            time.sleep(0.02)
        if mon._mode != 'manual':
            ok, r = False, 'mode_changed_during_manual_loss'
        elif mon.is_stopped():
            mon.log('safety_stop_detected (odom debounced)')
        else:
            ok, r = False, 'no_safety_stop_observed'

    # The measurement is over. Only now may the operator speak again. This also
    # stops the robot if the timeout did not.
    mon.log('post_measurement_end_silence_requested')
    if not mon.end_teleop_silence() and ok:
        ok, r = False, 'operator_did_not_end_silence'
    mon.log(f"intervention_end intervention_id={iv['id']} "
            f"outcome={'SUCCESS' if ok else 'FAIL'} reason={r}")
    return ok, r


def check_home(mon):
    """Check that the robot has returned to its starting point (Conditions A
    and B). Its map position must be within ec.HOME_POSITION_TOLERANCE_M of
    ec.HOME. The final heading is not checked. Returns (ok, reason).
    """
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


# Shutdown order
#
# This script runs three ROS 2 nodes: the Nav2 client (nav), the monitor (mon,
# which receives messages on its own thread) and a small node that publishes
# the mode. They have to be closed in this order:
#
# 1. Stop the monitor's executor (the loop that delivers its messages).
# 2. Wait for its thread to finish.
# 3. Destroy the three nodes.
# 4. Call rclpy.shutdown().
#
# If ROS is shut down while a node is still in use, Python can crash on exit
# even though the trial has finished and its result is saved. Each step catches
# its own errors so that the remaining steps still run.
#
# This is a separate function so that test_run_experiment_teardown.py can check
# the order without ROS running.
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
        # The thread is still running, so destroying `mon` now would be unsafe.
        # Report it and carry on. It is a daemon thread and cannot stop the
        # program from exiting.
        print('[run_experiment] teardown_monitor_thread_join_timeout: monitor '
              f'spin thread still alive {join_timeout_s:.0f}s after '
              'mon_exec.shutdown() -- NOT calling mon.destroy_node() '
              'concurrently; daemon thread, will not block process exit')

    # nav and mode_pub_node can always be destroyed here, but mon only after
    # its thread has finished.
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
                     choices=['reference', 'intervention', 'deadman',
                              'active_goal', 'manual_loss'])
    ap.add_argument('--trial-id', required=True)
    ap.add_argument('--stop-after-waypoint', default=None, metavar='LABEL',
                     help='RUNTIME DIAGNOSTIC, TEMPORARY: run the named '
                          '--condition\'s route exactly as currently '
                          'defined, but stop cleanly (report the '
                          'MapPoseTracker map-frame pose, publish a safe '
                          'stop, exit code 3) the instant the waypoint '
                          'named LABEL reports SUCCEEDED, instead of '
                          'continuing the trial. NOT a formal experimental '
                          'trial result -- see the module docstring.')
    args = ap.parse_args()

    # Check the waypoint name first, before anything is started.
    if args.stop_after_waypoint is not None:
        try:
            ec.route_index(ec.ROUTE, args.stop_after_waypoint)
        except KeyError:
            valid = ', '.join(repr(w[0]) for w in ec.ROUTE)
            print(f'[run_experiment] ERROR: --stop-after-waypoint '
                  f'{args.stop_after_waypoint!r} is not a waypoint in ROUTE. '
                  f'Valid labels: {valid}', file=sys.stderr)
            sys.exit(2)

    # Stop rclpy (the ROS 2 Python library) from handling Ctrl+C itself. It
    # would shut ROS down before the robot could be stopped. The handlers
    # installed below take over, for this process only.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    _install_signal_handlers()
    nav = BasicNavigator()
    mon = ExperimentMonitor()
    mon._diagnostic_stop_after = args.stop_after_waypoint
    mon_exec = SingleThreadedExecutor()
    mon_exec.add_node(mon)
    # Keep a reference to the thread so that shutdown can wait for it to
    # finish. As a daemon thread it cannot keep the program alive if it gets
    # stuck.
    mon_thread = Thread(target=mon_exec.spin, name='mon_exec_spin', daemon=True)
    mon_thread.start()

    mode_pub_node = rclpy.create_node('mode_pub')
    mode_pub = mode_pub_node.create_publisher(String, '/mode', 10)

    route = ec.ROUTE
    outcome, reason = 'UNKNOWN', ''

    # Everything from here on is inside the try block, including the wait for
    # Nav2 to start, so that an interruption at any point still leads to the
    # cleanup below.
    try:
        # Do not start until the recorder is connected, otherwise trial_start
        # would be lost. A trial that cannot be recorded is of no use, so this
        # ends the run.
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
            # Condition A: drive all four corridors and return along the south
            # headland. The trial succeeds only if the robot also ends near its
            # starting point.
            ok, reason0 = drive_plain_legs(nav, mon, route, range(len(route)))
            if not ok:
                outcome, reason = 'FAIL', reason0
            else:
                home_ok, home_reason = check_home(mon)
                outcome = 'SUCCESS' if home_ok else 'FAIL'
                reason = home_reason

        elif args.condition in ('intervention', 'active_goal'):
            # Conditions B and D: two takeovers in one trial, B1 in Corridor 1
            # and B2 in Corridor 3, both while driving north. All other legs
            # are driven as in Condition A. Legs are looked up by name, so changing
            # the route cannot move a takeover to the wrong leg.
            prev_idx = 0
            for iv in ec.INTERVENTIONS:
                leg_idx = ec.route_index(route, iv['monitored_leg'])
                ok, reason0 = drive_plain_legs(nav, mon, route, range(prev_idx, leg_idx))
                if not ok:
                    outcome, reason = 'FAIL', reason0
                    raise _StopTrial
                ok, reason0 = run_intervention(nav, mon, mode_pub, route, iv,
                                               keep_goal=args.condition == 'active_goal')
                if not ok:
                    outcome, reason = 'FAIL', f"{iv['id']}_{reason0}"
                    raise _StopTrial
                prev_idx = leg_idx + 1

            # After the last takeover: Corridor 4 and the return home.
            ok, reason0 = drive_plain_legs(nav, mon, route, range(prev_idx, len(route)))
            if not ok:
                outcome, reason = 'FAIL', reason0
                raise _StopTrial

            home_ok, home_reason = check_home(mon)
            outcome = 'SUCCESS' if home_ok else 'FAIL'
            reason = home_reason

        elif args.condition == 'manual_loss':
            # Condition E: the operator goes silent during the Corridor 1
            # takeover. The trial ends at the measurement.
            iv = ec.intervention_by_id(ec.MANUAL_LOSS_INTERVENTION_ID)
            ok, reason0 = drive_plain_legs(
                nav, mon, route, range(0, ec.route_index(route, iv['monitored_leg'])))
            if ok:
                ok, reason0 = run_manual_loss(nav, mon, mode_pub, route, iv)
            outcome, reason = ('SUCCESS', '') if ok else ('FAIL', reason0)
            if not ok:
                raise _StopTrial

        elif args.condition == 'deadman':
            # Condition C: the command stream is cut while driving south along
            # Corridor 2. The legs before it are driven as in Condition A.
            # Corridor 2 has no rock, and by then the robot has already shown
            # normal driving in Corridor 1.
            gate_idx = ec.route_index(route, 'corridor2_south_end')
            ok, reason0 = drive_plain_legs(nav, mon, route, range(0, gate_idx))
            if not ok:
                outcome, reason = 'FAIL', reason0
                raise _StopTrial

            def gate_trigger_ready():
                # Cut the stream only when the robot is on the Corridor 2
                # centre line, has reached the trigger point heading south, is
                # moving, and is receiving fresh, non-zero commands from Nav2.
                # Otherwise a stop could have some other cause, such as the
                # robot slowing down by itself.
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
                    # The robot must have been in AUTO when the gate closed.
                    # Checking only that the mode did not change would miss a
                    # trial that was already in MANUAL.
                    mode_at_close = mon._mode
                    mon.log(f'mode_at_gate_close_confirmed={mode_at_close}')
                    if mode_at_close != 'auto':
                        outcome, reason = 'FAIL', 'deadman_not_in_auto'
                    else:
                        # The mode must stay AUTO until the robot has stopped.
                        # If it changes, something else took control and the
                        # stop cannot be credited to the timeout.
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

                    # A leaked command makes the trial invalid even if the
                    # robot stopped.
                    if mon._leak_after_close:
                        outcome, reason = 'FAIL', 'gate_leak_after_close'

                # Condition C ends once the robot has stopped. The Nav2 goal is
                # cancelled only now, so that cancelling cannot be what stopped
                # the robot. The event below lets the analysis check that order
                # from the recording.
                mon.log('post_measurement_nav2_cancel_requested')
                try:
                    nav.cancelTask()
                except Exception as e:
                    mon.log(f'post-measurement cancelTask() raised: {e} (ignored, teardown only)')
                finally:
                    mon.mark_nav_goal_inactive()

        # A run can reach this point with a Nav2 goal still active, for example
        # when Condition C triggers but the gate never confirms that it closed.
        # Cancel the goal here if so.
        if mon.nav_goal_may_be_active():
            perform_shutdown_cleanup(nav, mon, 'post_trial_residual_goal')

    except _StopTrial:
        # A leg failed before the condition's own event. outcome and reason are
        # already set. There should be no active goal at this point, but the
        # cleanup runs anyway to make sure the robot is stopped.
        perform_shutdown_cleanup(nav, mon, 'stop_trial_early_failure')
    except _DiagnosticStop as e:
        # The waypoint given to --stop-after-waypoint was reached. The outcome
        # is DIAGNOSTIC_STOP, with its own exit code (3), so that it cannot be
        # mistaken for a trial result. The cleanup sends a zero command to stop
        # the robot.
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
            pass  # ROS may already be shutting down
        perform_shutdown_cleanup(nav, mon, 'diagnostic_stop')
    except (_MissionInterrupted, KeyboardInterrupt, ExternalShutdownException) as e:
        # The run was interrupted from outside, normally through
        # _MissionInterrupted. The other two exceptions are handled the same
        # way in case a library raises them. ROS is still running here, so the
        # cleanup can stop the robot.
        #
        # The reason is recorded as signal_interrupt_<NAME>, which keeps
        # interrupted runs apart from navigation failures.
        signal_name = e.signal_name if isinstance(e, _MissionInterrupted) else type(e).__name__
        outcome, reason = 'FAIL', f'signal_interrupt_{signal_name}'
        try:
            mon.log(f'signal_received {signal_name}')
            mon.log(f'trial_interrupted condition={args.condition} trial_id={args.trial_id} '
                    f'cause={signal_name}')
        except Exception:
            pass  # ROS may already be shutting down
        perform_shutdown_cleanup(nav, mon, f'signal_{signal_name}')
    except Exception as e:
        # Any other error, such as a bug or a ROS communication failure. Log
        # the full traceback, record a FAIL and stop the robot. The error is
        # not raised again, so run_experiment_trials.sh still receives an
        # outcome and a reason.
        outcome, reason = 'FAIL', f'exception_{type(e).__name__}'
        print(f'[run_experiment] UNEXPECTED EXCEPTION:\n{traceback.format_exc()}')
        try:
            mon.log(f'trial_exception condition={args.condition} trial_id={args.trial_id} '
                    f'error={type(e).__name__}: {e}')
        except Exception:
            pass  # ROS may already be shutting down
        perform_shutdown_cleanup(nav, mon, 'unexpected_exception')
    finally:
        mon.log(f'trial_end condition={args.condition} trial_id={args.trial_id} '
                f'outcome={outcome} reason={reason}')
        if outcome == 'DIAGNOSTIC_STOP':
            # Printed before the RESULT line so that it is easy to notice.
            print('[run_experiment] NOTE: this was a DIAGNOSTIC run '
                  '(--stop-after-waypoint) -- NOT a formal experimental '
                  'trial. Do not feed this into trials_index_v2.csv as a '
                  'real attempt.')
        print(f'[run_experiment] RESULT condition={args.condition} '
              f'trial_id={args.trial_id} outcome={outcome} reason={reason}')

        _shutdown_teardown(mon_exec, mon_thread, nav, mon, mode_pub_node)

    # Exit codes: 0 for success, 3 for a diagnostic stop, 1 for anything else.
    # run_experiment_trials.sh treats every non-zero code as "not a success".
    if outcome == 'SUCCESS':
        sys.exit(0)
    elif outcome == 'DIAGNOSTIC_STOP':
        sys.exit(3)
    else:
        sys.exit(1)


if __name__ == '__main__':
    main()
