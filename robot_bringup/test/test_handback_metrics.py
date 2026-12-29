#!/usr/bin/env python3
"""
Tests for the Condition B takeover and hand-back metrics in
analyse_experiment.py. Uses hand-built event rows; no ROS needed.

Run:  python3 test_handback_metrics.py   (exit 0 iff all pass)
"""
import os
import sys

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import analyse_experiment as ax

_SID = [0]


def ev(sim_t, value):
    _SID[0] += 1
    return {'sample_id': f'e{_SID[0]}', 'sim_t': float(sim_t), 'wall_t': '0',
            'topic': '/experiment/event', 'field': 'data', 'value': value,
            'header_stamp': '', 'frame_id': '', 'child_frame_id': ''}


def msg(sim_t, topic, **fields):
    _SID[0] += 1
    sid = f'm{_SID[0]}'
    return [{'sample_id': sid, 'sim_t': float(sim_t), 'wall_t': '0', 'topic': topic,
             'field': k, 'value': str(v), 'header_stamp': '', 'frame_id': '',
             'child_frame_id': ''} for k, v in fields.items()]


def _check(cond, label):
    if not cond:
        raise AssertionError(label)
    print(f'  ok: {label}')


def _window(iv_id, base, leak=False, goal=True):
    """One takeover. The robot stops 0.03 s after the manual request. When
    autonomy is requested (base + 10) it is still turning under the last
    manual command, comes to rest 0.06 s later, gets a new goal at 1.00 s and
    moves at 1.12 s."""
    r = [ev(base, f'intervention_start intervention_id={iv_id}')]
    m = base + 1.0
    r += msg(m, '/mode', data='manual')
    r += msg(m + 0.001, '/cmd_vel', linear_x=0.0, angular_z=0.0)
    r += msg(m + 0.02, '/cmd_vel_auto', linear_x=0.22, angular_z=0.0)
    r += msg(m + 0.07, '/cmd_vel_auto', linear_x=0.10, angular_z=0.0)
    r += msg(m + 0.12, '/cmd_vel_auto', linear_x=0.0, angular_z=0.0)
    if leak:
        r += msg(m + 0.05, '/cmd_vel', linear_x=0.22, angular_z=0.0)
    r += msg(m + 0.01, '/odom', lin_x=0.20, ang_z=0.0)
    for k in range(5):
        r += msg(m + 0.03 + 0.02 * k, '/odom', lin_x=0.0, ang_z=0.0)
    r += msg(m + 1.0, '/cmd_vel_teleop', linear_x=0.0, angular_z=-0.35)
    r += msg(m + 1.05, '/cmd_vel', linear_x=0.0, angular_z=-0.35)
    r.append(ev(m + 1.0, 'teleop_start'))
    a = base + 10.0
    r.append(ev(a - 0.01, 'teleop_done result=done'))
    r += msg(a, '/mode', data='auto')
    r += msg(a, '/cmd_vel', linear_x=0.0, angular_z=0.35)       # leftover manual command
    r += msg(a + 0.02, '/odom', lin_x=0.0, ang_z=0.35)          # leftover manual motion
    for k in range(5):
        r += msg(a + 0.06 + 0.02 * k, '/odom', lin_x=0.0, ang_z=0.0)
    if goal:
        r.append(ev(a + 1.00, 'waypoint_start leg_resume target=(0,0)'))
    r += msg(a + 1.05, '/cmd_vel', linear_x=0.125, angular_z=0.0)
    r += msg(a + 1.12, '/odom', lin_x=0.125, ang_z=0.0)
    r.append(ev(base + 15.0, 'intervention_end outcome=SUCCESS reason='))
    return r


def _analyse(rows):
    rows = sorted(rows, key=lambda x: x['sim_t'])
    out = {}
    for iv_id, t0, t1 in ax._intervention_windows(rows):
        out[iv_id] = {}
        ax._analyse_one_intervention(rows, t0, t1, out[iv_id])
    return out


def main():
    print('test_handback_metrics:')
    both = _analyse(_window('B1', 100.0) + _window('B2', 200.0))
    _check(sorted(both) == ['B1', 'B2'], 'two separate takeovers')
    for iv_id, b in both.items():
        _check(b['autonomy_request_to_motion_s'] == 1.12,
               f'{iv_id}: leftover manual turn is not counted as the restart')
        _check(b['autonomy_request_to_command_s'] == 1.05,
               f'{iv_id}: leftover manual command is not counted')
        _check(b['autonomy_request_to_goal_s'] == 1.0 and b['goal_to_motion_s'] == 0.12,
               f'{iv_id}: request to goal and goal to motion')
        _check(b['physical_stopping_time_s'] == 0.03, f'{iv_id}: stopping time')
        _check((b['late_auto_commands_issued'], b['late_auto_commands_forwarded']) == (2, 0),
               f'{iv_id}: two late autonomous commands, none forwarded')
    _check(_analyse(_window('B1', 100.0, leak=True))['B1']['late_auto_commands_forwarded'] == 1,
           'a forwarded autonomous command is detected')
    nogoal = _analyse(_window('B1', 100.0, goal=False))['B1']
    _check('autonomy_request_to_goal_s' not in nogoal and 'goal_to_motion_s' not in nogoal,
           'missing goal event gives no value')
    print('All hand-back metric checks PASSED.')


if __name__ == '__main__':
    main()
