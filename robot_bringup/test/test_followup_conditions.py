#!/usr/bin/env python3
"""
Tests for the code behind Condition D (active_goal) and E (manual_loss):
the manual timeout in the arbitration node, the operator going silent, and the
takeover with the Nav2 goal left running. Needs ROS 2, but not Gazebo.

Run:  python3 test_followup_conditions.py   (exit 0 if all pass)
"""
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
for _p in (_HERE, os.path.join(_HERE, '..', 'scripts'),
           os.path.join(_HERE, '..', '..', 'mode_arbitration')):
    sys.path.insert(0, os.path.normpath(_p))

import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import TaskResult

import experiment_common as ec
import run_experiment as rx
import teleop_sequence as ts
from mode_arbitration import arbitration_node as arb
from test_run_intervention_nav_cancel import FakeMon, FakeNav


def _check(cond, label):
    if not cond:
        raise AssertionError(label)
    print(f'  ok: {label}')


class Clock:
    """A clock that moves only when the test moves it."""

    def __init__(self):
        self.t = 100.0

    def now(self):
        return self

    @property
    def nanoseconds(self):
        return int(round(self.t * 1e9))

    def to_msg(self):
        return TimeMsg(sec=int(self.t), nanosec=0)


class Rec:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


def _twist(lin):
    m = TwistStamped()
    m.twist.linear.x = lin
    return m


def _mode(name):
    m = String()
    m.data = name
    return m


def _arb(manual_timeout):
    node = arb.ArbitrationNode()
    clock, out = Clock(), Rec()
    node.get_clock = lambda: clock
    node._cmd_pub = out
    node._manual_timeout = manual_timeout

    def speed():
        node._forward_cb()
        return out.msgs[-1].twist.linear.x
    return node, clock, speed


def test_arbitration():
    node, clock, speed = _arb(0.5)
    _check(arb.ArbitrationNode()._manual_timeout == arb.MANUAL_TIMEOUT, 'timeout is on by default')
    node._mode_cb(_mode('auto'))
    node._auto_cb(_twist(0.35))
    _check(speed() == 0.35, 'AUTO passes Nav2 commands')
    node._mode_cb(_mode('manual'))
    clock.t += 5.0
    _check(speed() == 0.0, 'MANUAL starts at zero, before any operator command')
    node._teleop_cb(_twist(0.18))
    node._auto_cb(_twist(0.35))
    clock.t += 0.45
    _check(speed() == 0.18, 'operator command held inside the timeout')
    clock.t += 0.10
    _check(speed() == 0.0, 'operator silent for more than 0.5 s: robot stopped')
    node._teleop_cb(_twist(0.18))
    _check(speed() == 0.18, 'operator can carry on after the stop')
    node._mode_cb(_mode('auto'))
    node._mode_cb(_mode('manual'))
    _check(speed() == 0.0, 'command from the last takeover is not reused')

    node, clock, speed = _arb(0.0)
    node._teleop_cb(_twist(0.18))
    clock.t += 60.0
    _check(speed() == 0.18, 'manual_timeout 0 turns the timeout off')


def test_operator_goes_silent():
    node = ts.TeleopSequence()
    clock, phases, done, events, cmds = Clock(), [], Rec(), [], []
    node.get_clock = lambda: clock
    node._publish_phase = phases.append
    node._emit_event = events.append
    node._done_pub = done
    node._publish_cmd = lambda lin, ang: cmds.append(lin)
    node._refresh_map_pose = lambda: None
    node._have_odom = node._have_map_pose = True
    trigger = String()
    trigger.data = ('start_bypass corridor_x=-6.0 bypass_offset_x=-5.1 obstruction_y=0.0 '
                    'intervention_id=B1 silence_phase=ADVANCE_CLEAR silence_after_s=2.0')
    node._trigger_cb(trigger)
    node._set_phase('ADVANCE_CLEAR')
    node._pos_y = -0.5
    clock.t += 1.9
    node._tick()
    _check(cmds == [ts.BYPASS_LIN], 'operator drives until the set time')
    for _ in range(300):  # far past the phase's own time limit
        clock.t += 0.1
        node._tick()
    _check(cmds == [ts.BYPASS_LIN], 'then sends nothing, not even a zero')
    _check(phases[-1] == 'SILENT' and sum('manual_silence_start' in e for e in events) == 1,
           'silence is reported once')
    trigger.data = 'end_silence'
    node._trigger_cb(trigger)
    _check(cmds[-1] == 0.0 and phases[-1] == 'IDLE' and 'reason=silenced' in done.msgs[-1].data,
           'end_silence sends a zero and goes idle')
    trigger.data = 'start_bypass intervention_id=B1'
    node._trigger_cb(trigger)
    _check(node._silence_phase is None, 'the next bypass does not go silent')


class ActiveMon(FakeMon):
    manual_ok = True
    polls = 5

    def set_mode(self, mode_pub, mode_str, timeout=5.0):
        super().set_mode(mode_pub, mode_str)
        return self.manual_ok or mode_str != 'manual'

    def run_teleop_sequence(self, iv=None, timeout=None, poll_fn=None):
        for _ in range(self.polls):
            poll_fn()
        return super().run_teleop_sequence(iv)


class ActiveNav(FakeNav):
    """`results` holds one result per goal, in order."""

    def __init__(self, complete_script, results):
        super().__init__(complete_script)
        self._results = list(results)

    def getResult(self):
        return self._results.pop(0)


def _takeover(nav, mon):
    def cleanup(nav_, mon_, reason):
        mon_.cleanup_reasons.append(reason)
        mon_.mark_nav_goal_inactive()
    rx.perform_shutdown_cleanup = cleanup
    return rx.run_intervention(nav, mon, None, ec.ROUTE, ec.INTERVENTIONS[0], keep_goal=True)


def test_active_goal():
    ok_, failed = TaskResult.SUCCEEDED, TaskResult.FAILED
    # One look before the trigger, five polls, one at the hand-back, then done.
    nav, mon = ActiveNav([False] * 7 + [True], [ok_]), ActiveMon()
    ok, reason = _takeover(nav, mon)
    _check(ok and nav.cancel_calls == 0 and len(nav.goto_labels) == 1,
           f'goal kept: never cancelled, no second goal {reason}')
    _check(mon.mode_requests == ['manual', 'auto'] and any('state=kept' in e for e in mon.events),
           'goal kept: MANUAL, then AUTO')

    nav, mon = ActiveNav([False] * 3 + [True, True], [failed, ok_]), ActiveMon()
    ok, _ = _takeover(nav, mon)
    _check(ok and len(nav.goto_labels) == 2
           and any('nav_goal_ended_during_manual' in e and 'FAILED' in e for e in mon.events)
           and any('state=resent' in e for e in mon.events),
           'Nav2 gives up during the takeover: a new goal is sent')

    nav, mon = ActiveNav([False] * 7 + [True, True], [failed, ok_]), ActiveMon()
    ok, _ = _takeover(nav, mon)
    _check(ok and len(nav.goto_labels) == 2
           and any('goal_resent_after_handback' in e for e in mon.events),
           'Nav2 gives up after the hand-back: a new goal is sent once')

    nav, mon = ActiveNav([False] * 7 + [True, True], [failed, failed]), ActiveMon()
    ok, reason = _takeover(nav, mon)
    _check(not ok and reason == 'resume_FAILED' and len(nav.goto_labels) == 2,
           'and only once')

    nav, mon = ActiveNav([False] * 50, []), ActiveMon()
    mon.manual_ok = False
    ok, reason = _takeover(nav, mon)
    _check(not ok and reason == 'manual_mode_not_confirmed' and mon.cleanup_reasons
           and not mon.teleop_started, 'MANUAL not confirmed: robot stopped, no bypass')


class LossMon(FakeMon):
    def __init__(self, stops):
        super().__init__()
        self.stops, self.ended = stops, 0

    def start_teleop_until_silent(self, iv, phase, after_s):
        self.silence = (iv['id'], phase, after_s)
        return True, ''

    def is_stopped(self):
        return self.stops

    def end_teleop_silence(self):
        self.ended += 1
        return True


def test_manual_loss():
    old, ec.MANUAL_LOSS_STOP_WAIT_S = ec.MANUAL_LOSS_STOP_WAIT_S, 0.1
    try:
        for stops, want in ((True, (True, '')), (False, (False, 'no_safety_stop_observed'))):
            nav, mon = FakeNav([False, True]), LossMon(stops)
            got = rx.run_manual_loss(nav, mon, None, ec.ROUTE, ec.INTERVENTIONS[0])
            _check(got == want and nav.cancel_calls == 1 and mon.mode_requests == ['manual']
                   and mon.ended == 1 and mon.silence == ('B1', 'ADVANCE_CLEAR', 2.0),
                   f'operator lost, robot stops={stops}: {got}')
    finally:
        ec.MANUAL_LOSS_STOP_WAIT_S = old


def main():
    print('test_followup_conditions:')
    rclpy.init()
    try:
        test_arbitration()
        test_operator_goes_silent()
    finally:
        rclpy.shutdown()
    test_active_goal()
    test_manual_loss()
    print('All follow-up condition checks PASSED.')


if __name__ == '__main__':
    main()
