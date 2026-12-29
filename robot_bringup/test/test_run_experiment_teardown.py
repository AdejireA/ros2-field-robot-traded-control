#!/usr/bin/env python3
"""
test_run_experiment_teardown.py -- focused tests for the RUNTIME SHUTDOWN /
CORE-DUMP FIX (2026-09-06, EXPERIMENT_PROTOCOL.md §24.16).

Exercises run_experiment._shutdown_teardown() with fakes and proves the
teardown ownership / order contract:

  1. mon_exec.shutdown()  ->  mon_thread.join()  ->  destroy every owned
     node (nav, monitor, mode_pub)  ->  rclpy.shutdown()  -- in that order,
     with rclpy.shutdown() strictly AFTER all owned-node destruction.
  2. BasicNavigator (nav) IS destroyed (previously it never was).
  3. If the monitor spin thread does not join inside the bounded timeout:
     mon.destroy_node() is NOT called concurrently, teardown still finishes
     deterministically (no hang), nav / mode_pub / rclpy.shutdown still run.
  4. A failure in one destroy_node() does not abort the remaining steps
     (rclpy.shutdown() still runs) -- "cleanup already partly done" path.
  5. rclpy not OK  ->  rclpy.shutdown() is skipped, no exception escapes.

No ROS runtime, no Gazebo.  Run:  python3 test_run_experiment_teardown.py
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
    print('All §24.16 teardown-order checks PASSED.')


if __name__ == '__main__':
    main()
