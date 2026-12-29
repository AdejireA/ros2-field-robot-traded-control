#!/usr/bin/env python3
"""
Tests that a takeover starts only after the Nav2 goal has been cancelled.

Runs run_intervention() with stand-ins for Nav2 and the monitor:
  1. The cancellation is never confirmed: the takeover fails with
     'nav_cancel_timeout'. No mode change, no scripted drive, no new goal.
  2. The cancellation is confirmed: MANUAL, scripted drive, AUTO, new goal.
  3. The scripted drive fails: no return to AUTO and no new goal.

Run:  python3 test_run_intervention_nav_cancel.py   (exit 0 if all pass)
"""
import os
import sys

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import experiment_common as ec
import run_experiment as rx
from nav2_simple_commander.robot_navigator import TaskResult


class _Stamp:
    def to_msg(self):
        return self


class _Clock:
    def now(self):
        return _Stamp()


class FakeNav:
    """Stand-in for the Nav2 client. Each call to isTaskComplete() returns the
    next value in `complete_script`.
    """

    def __init__(self, complete_script):
        self._script = list(complete_script)
        self.goto_labels = []
        self.cancel_calls = 0
        self._result = TaskResult.SUCCEEDED

    def get_clock(self):
        return _Clock()

    def goToPose(self, pose):
        self.goto_labels.append(pose)

    def isTaskComplete(self):
        return self._script.pop(0) if self._script else True

    def cancelTask(self):
        self.cancel_calls += 1

    def getResult(self):
        return self._result


class FakeMon:
    def __init__(self, teleop_result='done success intervention_id=B1'):
        self.events = []
        self.mode_requests = []
        self.teleop_started = False
        self._teleop_result = teleop_result
        self._nav_goal_active = False
        self._cleanup_done = False
        self._diagnostic_stop_after = None
        self._mode = 'auto'
        self._t = 0.0
        self.cleanup_reasons = []

    # event log
    def log(self, text):
        self.events.append(text)

    def _now(self):
        self._t += 0.01
        return self._t

    def pose_log_fields(self):
        return 'odom_pos=(0,0) map_pos=(0,0,0)'

    def speed_body(self):
        return 0.0

    # trigger: always close enough to the rock
    def distance_to_map(self, x, y):
        return 0.1

    def get_map_pose(self):
        return (0.0, 0.0, 0.0)

    # Nav2 goal state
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

    # mode and scripted drive
    def set_mode(self, mode_pub, mode_str, timeout=5.0):
        self.mode_requests.append(mode_str)
        self._mode = mode_str
        return True

    def run_teleop_sequence(self, iv=None, timeout=None):
        self.teleop_started = True
        return self._teleop_result


def _run(nav, mon, monkey_cleanup=True):
    if monkey_cleanup:
        def _fake_cleanup(nav_, mon_, reason):
            mon_.cleanup_reasons.append(reason)
            mon_.mark_nav_goal_inactive()
        rx.perform_shutdown_cleanup = _fake_cleanup
    iv = ec.INTERVENTIONS[0]           # B1
    route = ec.ROUTE
    return rx.run_intervention(nav, mon, mode_pub=None, route=route, iv=iv)


def test_fail_closed_on_unconfirmed_cancel():
    ec_orig = ec.NAV_CANCEL_CONFIRM_TIMEOUT_S
    ec.NAV_CANCEL_CONFIRM_TIMEOUT_S = 0.2
    try:
        # False the first time lets the trigger check run. False after that
        # means the cancellation is never confirmed.
        nav = FakeNav(complete_script=[False] * 200)
        mon = FakeMon()
        ok, reason = _run(nav, mon)
    finally:
        ec.NAV_CANCEL_CONFIRM_TIMEOUT_S = ec_orig

    assert ok is False, ok
    assert reason == 'nav_cancel_timeout', reason
    assert nav.cancel_calls == 1, nav.cancel_calls
    assert mon.teleop_started is False, 'teleop must not start on fail-closed'
    assert 'manual' not in mon.mode_requests, mon.mode_requests
    assert 'auto' not in mon.mode_requests, mon.mode_requests
    # Only the first goal was sent.
    assert len(nav.goto_labels) == 1, nav.goto_labels
    assert any('intervention_nav_cancel_timeout' in e for e in mon.events)
    assert mon.cleanup_reasons and mon.cleanup_reasons[0].endswith('_nav_cancel_timeout')
    print('  ok: fail-closed on unconfirmed Nav2 cancellation')


def test_happy_path_confirmed_cancel():
    # False: the trigger check runs. True: the cancellation is confirmed. True:
    # the new goal is reached.
    nav = FakeNav(complete_script=[False, True, True])
    mon = FakeMon(teleop_result='done success intervention_id=B1')
    ok, reason = _run(nav, mon)

    assert ok is True, (ok, reason)
    assert reason == '', reason
    assert nav.cancel_calls == 1, nav.cancel_calls
    assert mon.mode_requests == ['manual', 'auto'], mon.mode_requests
    assert mon.teleop_started is True
    # Two goals: the first leg and the new one after the takeover.
    assert len(nav.goto_labels) == 2, nav.goto_labels
    assert any('intervention_nav_cancel_confirmed' in e for e in mon.events)
    assert any(e.startswith('waypoint_start corridor1_north_end_resume') for e in mon.events)
    print('  ok: happy path issues MANUAL, teleop, AUTO, fresh resume after confirmed cancel')


def test_fail_closed_on_teleop_phase_failure():
    # The goal is cancelled but the scripted drive fails, so control must not
    # go back to AUTO and no new goal may be sent.
    nav = FakeNav(complete_script=[False, True])
    mon = FakeMon(teleop_result='done failure phase=ADVANCE_BYPASS '
                                 'reason=fallback_timeout intervention_id=B1')
    ok, reason = _run(nav, mon)

    assert ok is False, (ok, reason)
    assert reason == 'teleop_sequence_failed_ADVANCE_BYPASS', reason
    assert nav.cancel_calls == 1, nav.cancel_calls
    assert mon.mode_requests == ['manual'], mon.mode_requests  # no 'auto'
    assert len(nav.goto_labels) == 1, nav.goto_labels  # first goal only
    assert any('teleop_sequence_failed' in e for e in mon.events)
    assert mon.cleanup_reasons and mon.cleanup_reasons[0].endswith('_teleop_sequence_failed')
    print('  ok: fail-closed on teleop phase failure (no AUTO, no resume)')


def main():
    print('test_run_intervention_nav_cancel:')
    test_fail_closed_on_unconfirmed_cancel()
    test_happy_path_confirmed_cancel()
    test_fail_closed_on_teleop_phase_failure()
    print('All run_intervention Nav2-lifecycle / teleop-fail-closed checks PASSED.')


if __name__ == '__main__':
    main()
