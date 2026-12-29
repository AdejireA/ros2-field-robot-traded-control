#!/usr/bin/env python3
"""
Tests for the shutdown order in run_experiment.py (_shutdown_teardown()).

Uses stand-ins for the ROS objects and checks that:
  1. the monitor is stopped, its thread is waited for, the three nodes are
     destroyed and ROS is shut down, in that order;
  2. the Nav2 client is destroyed too;
  3. if the monitor's thread does not finish in time, the monitor is not
     destroyed but everything else still is;
  4. an error in one step does not stop the later ones;
  5. nothing fails if ROS has already been shut down.

No ROS or Gazebo needs to be running.
Run:  python3 test_run_experiment_teardown.py   (exit 0 if all pass)
"""
import os
import sys

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import run_experiment as rx


class _Calls(list):
    def add(self, tag):
        self.append(tag)


class FakeExec:
    def __init__(self, calls):
        self._calls = calls
        self.shutdown_timeout = None

    def shutdown(self, timeout_sec=None):
        self.shutdown_timeout = timeout_sec
        self._calls.add('exec.shutdown')


class FakeThread:
    def __init__(self, calls, alive_after_join=False):
        self._calls = calls
        self._alive = True
        self._alive_after_join = alive_after_join

    def join(self, timeout=None):
        self._calls.add(f'thread.join(timeout={timeout})')
        self._alive = self._alive_after_join

    def is_alive(self):
        return self._alive


class FakeNode:
    def __init__(self, calls, label, raise_on_destroy=False):
        self._calls = calls
        self._label = label
        self._raise = raise_on_destroy
        self.destroyed = 0

    def destroy_node(self):
        self.destroyed += 1
        self._calls.add(f'destroy:{self._label}')
        if self._raise:
            raise RuntimeError(f'{self._label} already gone')


class FakeRclpy:
    def __init__(self, calls, ok=True):
        self._calls = calls
        self._ok = ok
        self.shutdown_called = 0

    def ok(self):
        return self._ok

    def shutdown(self):
        self.shutdown_called += 1
        self._calls.add('rclpy.shutdown')


def _run(alive_after_join=False, ok=True, nav_raises=False):
    calls = _Calls()
    ex = FakeExec(calls)
    th = FakeThread(calls, alive_after_join=alive_after_join)
    nav = FakeNode(calls, 'nav', raise_on_destroy=nav_raises)
    mon = FakeNode(calls, 'monitor')
    mode_pub = FakeNode(calls, 'mode_pub')
    fake_rclpy = FakeRclpy(calls, ok=ok)
    orig = rx.rclpy
    rx.rclpy = fake_rclpy
    try:
        rx._shutdown_teardown(ex, th, nav, mon, mode_pub, join_timeout_s=0.01)
    finally:
        rx.rclpy = orig
    return calls, ex, th, nav, mon, mode_pub, fake_rclpy


def _check(cond, label):
    if not cond:
        raise AssertionError(label)
    print(f'  ok: {label}')


def test_normal_order():
    calls, ex, th, nav, mon, mode_pub, fr = _run()
    _check(calls[0] == 'exec.shutdown', 'executor shut down first')
    _check(calls[1].startswith('thread.join'), 'spin thread joined second')
    _check(calls.index('destroy:nav') < calls.index('rclpy.shutdown'),
           'nav destroyed before rclpy.shutdown')
    _check(calls.index('destroy:monitor') < calls.index('rclpy.shutdown'),
           'monitor destroyed before rclpy.shutdown')
    _check(calls.index('destroy:mode_pub') < calls.index('rclpy.shutdown'),
           'mode_pub destroyed before rclpy.shutdown')
    _check(calls[-1] == 'rclpy.shutdown', 'rclpy.shutdown is the LAST step')
    _check(nav.destroyed == 1 and mon.destroyed == 1 and mode_pub.destroyed == 1,
           'every owned node destroyed exactly once (nav INCLUDED)')
    _check(fr.shutdown_called == 1, 'rclpy.shutdown called exactly once')
    _check(ex.shutdown_timeout == 0.01, 'executor shutdown got a bounded timeout')


def test_thread_join_timeout_is_deterministic():
    calls, ex, th, nav, mon, mode_pub, fr = _run(alive_after_join=True)
    _check(th.is_alive(), 'spin thread still alive after bounded join (simulated wedge)')
    _check('destroy:monitor' not in calls,
           'mon.destroy_node() NOT called concurrently with a live spin thread')
    _check(nav.destroyed == 1 and mode_pub.destroyed == 1,
           'nav + mode_pub still destroyed despite the stuck thread')
    _check(calls[-1] == 'rclpy.shutdown' and fr.shutdown_called == 1,
           'teardown still completes deterministically (rclpy.shutdown last, no hang)')


def test_destroy_failure_does_not_abort_rest():
    calls, ex, th, nav, mon, mode_pub, fr = _run(nav_raises=True)
    _check(nav.destroyed == 1, 'nav.destroy_node() was attempted')
    _check(mon.destroyed == 1 and mode_pub.destroyed == 1,
           'monitor + mode_pub still destroyed after nav.destroy_node() raised')
    _check(fr.shutdown_called == 1 and calls[-1] == 'rclpy.shutdown',
           'rclpy.shutdown still runs after a destroy_node() failure')


def test_rclpy_not_ok_skips_shutdown():
    calls, ex, th, nav, mon, mode_pub, fr = _run(ok=False)
    _check(fr.shutdown_called == 0, 'rclpy.shutdown() skipped when rclpy not OK')
    _check(nav.destroyed == 1 and mon.destroyed == 1 and mode_pub.destroyed == 1,
           'nodes still destroyed even when context already down')


def main():
    print('test_run_experiment_teardown:')
    test_normal_order()
    test_thread_join_timeout_is_deterministic()
    test_destroy_failure_does_not_abort_rest()
    test_rclpy_not_ok_skips_shutdown()
    print('All teardown-order checks PASSED.')


if __name__ == '__main__':
    main()
