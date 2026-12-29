#!/usr/bin/env python3
"""
test_teleop_sequence_fail_closed.py — focused regression test for the
SCRIPTED-BYPASS FAIL-CLOSED state machine (2026-09-06,
EXPERIMENT_PROTOCOL.md §24.12).

Constructs a real TeleopSequence node (rclpy context, no spin, no Gazebo),
drives a single `_tick()` with hand-set pose/phase state, and asserts:

  1. geometric condition satisfied  -> phase ADVANCES to the next phase
  2. phase timeout, condition NOT satisfied -> sequence FAILS CLOSED:
     phase becomes None (ended), /teleop_sequence/done publishes
     'done failure phase=<P> reason=fallback_timeout ...', and the last
     /cmd_vel_teleop command is zero. It does NOT advance to the next phase.
  3. STABILISE also fails closed on timeout (no silent continue).

Run directly:  python3 test_teleop_sequence_fail_closed.py
Exit code 0 iff every case passes.
"""
import math
import os
import sys

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import rclpy
import teleop_sequence as ts


class _Rec:
    def __init__(self):
        self.data = []

    def publish(self, msg):
        self.data.append(msg.data)


def _mk_node():
    node = ts.TeleopSequence()
    done, cmd = _Rec(), _Rec()
    node._done_pub = done
    node._publish_cmd = lambda lin, ang: cmd.data.append((lin, ang))
    node._emit_event = lambda *a, **k: None
    node._publish_phase = lambda *a, **k: None
    node._have_odom = True
    node._have_map_pose = True
    node._intervention_id = 'B1'
    node._start_yaw = math.pi / 2.0
    node._corridor_x = -6.0
    node._bypass_offset_x = -5.10
    node._obstruction_y = 0.0
    return node, done, cmd


def _enter(node, phase, timed_out):
    node._phase = phase
    node._phase_start_t = node._now() - (10_000.0 if timed_out else 0.0)


def test_geometric_advances():
    rclpy.init()
    try:
        node, _done, _cmd = _mk_node()
        # ADVANCE_BYPASS, east bypass: pos_x >= bypass_offset_x -> reached
        node._pos_x, node._pos_y, node._yaw = -5.05, -1.0, 1.0
        _enter(node, 'ADVANCE_BYPASS', timed_out=False)
        node._tick()
        assert node._phase == 'TURN_BACK', node._phase
        print('  ok: geometric condition -> next phase (ADVANCE_BYPASS -> TURN_BACK)')
    finally:
        rclpy.shutdown()


def test_timeout_fails_closed_not_advance():
    rclpy.init()
    try:
        node, done, cmd = _mk_node()
        # ADVANCE_BYPASS, target NOT reached (still at corridor x), timed out
        node._pos_x, node._pos_y, node._yaw = -6.0, -1.0, 1.0
        _enter(node, 'ADVANCE_BYPASS', timed_out=True)
        node._tick()
        assert node._phase is None, f'must END, not advance; got {node._phase}'
        assert done.data, 'no /teleop_sequence/done published'
        assert done.data[-1] == ('done failure phase=ADVANCE_BYPASS '
                                 'reason=fallback_timeout intervention_id=B1'), done.data[-1]
        assert cmd.data[-1] == (0.0, 0.0), cmd.data[-1]        # stopped on failure
        print('  ok: timeout -> done failure phase=ADVANCE_BYPASS, phase ended (no advance), zero cmd')
    finally:
        rclpy.shutdown()


def test_stabilise_timeout_fails_closed():
    rclpy.init()
    try:
        node, done, _cmd = _mk_node()
        node._lin, node._ang = 5.0, 5.0            # never "stopped"
        node._pos_x, node._pos_y, node._yaw = -6.0, -1.3, math.pi / 2.0
        _enter(node, 'STABILISE', timed_out=True)
        node._tick()
        assert node._phase is None, node._phase
        assert done.data[-1].startswith('done failure phase=STABILISE '
                                        'reason=fallback_timeout'), done.data[-1]
        print('  ok: STABILISE timeout -> done failure (no silent continue)')
    finally:
        rclpy.shutdown()


def test_realign_north_timeout_fails_closed():
    rclpy.init()
    try:
        node, done, _cmd = _mk_node()
        node._pos_x, node._pos_y, node._yaw = -6.0, 1.0, 0.2   # far from start_yaw
        _enter(node, 'REALIGN_NORTH', timed_out=True)
        node._tick()
        assert node._phase is None, node._phase
        assert done.data[-1].startswith('done failure phase=REALIGN_NORTH '
                                        'reason=fallback_timeout'), done.data[-1]
        print('  ok: REALIGN_NORTH timeout -> done failure (not done success)')
    finally:
        rclpy.shutdown()


def test_turn_to_bypass_rotates_in_place():
    # §24.13: TURN_TO_BYPASS must command linear_x == 0.0 while rotating,
    # with angular still toward the bypass side (east -> negative omega),
    # and must NOT yet advance while the yaw target is unmet.
    rclpy.init()
    try:
        node, _done, cmd = _mk_node()
        node._pos_x, node._pos_y = -6.06, -1.30
        node._yaw = math.pi / 2.0 - 0.2                # only 0.2 rad turned so far
        _enter(node, 'TURN_TO_BYPASS', timed_out=False)
        node._tick()
        assert node._phase == 'TURN_TO_BYPASS', node._phase   # not advanced
        lin, ang = cmd.data[-1]
        assert lin == 0.0, f'linear_x must be 0.0 (rotate in place), got {lin}'
        assert ang < 0.0, f'east bypass -> clockwise -> negative omega, got {ang}'
        assert abs(ang) == ts.BYPASS_ANG, ang
        print('  ok: TURN_TO_BYPASS rotates in place (linear_x==0), omega toward east')
    finally:
        rclpy.shutdown()


def test_turn_to_bypass_geometric_advances():
    rclpy.init()
    try:
        node, _done, _cmd = _mk_node()
        node._pos_x, node._pos_y = -6.06, -1.30
        node._yaw = math.pi / 2.0 - 1.05              # delta 1.05 >= TURN_ANGLE(1.0)
        _enter(node, 'TURN_TO_BYPASS', timed_out=False)
        node._tick()
        assert node._phase == 'ADVANCE_BYPASS', node._phase
        print('  ok: TURN_TO_BYPASS yaw target met -> ADVANCE_BYPASS')
    finally:
        rclpy.shutdown()


def test_turn_to_bypass_timeout_fails_closed():
    rclpy.init()
    try:
        node, done, cmd = _mk_node()
        node._pos_x, node._pos_y = -6.06, -1.30
        node._yaw = math.pi / 2.0 - 0.3               # target NOT reached
        _enter(node, 'TURN_TO_BYPASS', timed_out=True)
        node._tick()
        assert node._phase is None, node._phase       # ended, not advanced
        assert done.data[-1] == ('done failure phase=TURN_TO_BYPASS '
                                 'reason=fallback_timeout intervention_id=B1'), done.data[-1]
        assert cmd.data[-1] == (0.0, 0.0), cmd.data[-1]
        print('  ok: TURN_TO_BYPASS timeout -> done failure, stopped, no advance')
    finally:
        rclpy.shutdown()


def test_other_phase_constants_unchanged():
    assert ts.BYPASS_LIN == 0.18, ts.BYPASS_LIN
    assert ts.BYPASS_ANG == 0.35, ts.BYPASS_ANG
    assert ts.TURN_ANGLE == 1.00, ts.TURN_ANGLE
    assert ts.RETURN_TURN_ANGLE == 0.55, ts.RETURN_TURN_ANGLE
    assert ts.CLEAR_MARGIN_Y == 0.5, ts.CLEAR_MARGIN_Y
    assert ts.CENTRELINE_TOLERANCE_M == 0.25, ts.CENTRELINE_TOLERANCE_M
    assert ts.TURN_TO_BYPASS_LIN == 0.0, ts.TURN_TO_BYPASS_LIN
    assert dict(ts.PHASE_TIMEOUT_S)['TURN_TO_BYPASS'] == 8.0
    print('  ok: TURN_ANGLE / RETURN_TURN_ANGLE / BYPASS_* / CLEAR_MARGIN_Y / timeouts unchanged')


def main():
    print('test_teleop_sequence_fail_closed:')
    test_geometric_advances()
    test_timeout_fails_closed_not_advance()
    test_stabilise_timeout_fails_closed()
    test_realign_north_timeout_fails_closed()
    test_turn_to_bypass_rotates_in_place()
    test_turn_to_bypass_geometric_advances()
    test_turn_to_bypass_timeout_fails_closed()
    test_other_phase_constants_unchanged()
    print('All teleop_sequence fail-closed + TURN_TO_BYPASS checks PASSED.')


if __name__ == '__main__':
    main()
