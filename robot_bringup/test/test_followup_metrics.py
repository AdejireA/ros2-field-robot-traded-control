#!/usr/bin/env python3
"""
Tests for the Condition D (active_goal) and Condition E (manual_loss) analysis
in analyse_experiment.py. Uses small made-up recordings; no ROS needed.

Run:  python3 test_followup_metrics.py   (exit 0 if all pass)
"""
import os
import sys

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)

import analyse_experiment as ax

_SID = [0]


def msg(t, topic, stamp='', **fields):
    _SID[0] += 1
    return [{'sample_id': str(_SID[0]), 'sim_t': float(t), 'wall_t': 0.0, 'topic': topic,
             'field': k, 'value': str(v), 'header_stamp': str(stamp), 'frame_id': '',
             'child_frame_id': ''} for k, v in fields.items()]


def ev(t, text):
    return msg(t, '/experiment/event', data=text)


def twist(t, topic, lin, ang=0.0, stamp=None):
    return msg(t, topic, stamp=t if stamp is None else stamp, linear_x=lin, angular_z=ang)


def _check(cond, label):
    if not cond:
        raise AssertionError(label)
    print(f'  ok: {label}')


def contact_rows(hit=False):
    rows = []
    for topic in ('/contact/obstacle_rock_c1', '/contact/obstacle_rock_c3'):
        rows += msg(0.1, topic, sensor_chain_publishers='1')
    if hit:
        rows += msg(12.0, '/contact/obstacle_rock_c1', pairs='waffle::base_link~obstacle_rock_c1::link')
    return rows


# Condition D
def takeover(iv_id, base, leak=None, kept=True, nav_silent=False):
    """Request MANUAL at base + 1 and AUTO at base + 5. Nav2 sends 0.35 m/s
    throughout, the operator 0.18 m/s. leak='auto' or 'unknown' lets one other
    command through to the robot."""
    r = ev(base, f'intervention_start intervention_id={iv_id}')
    r += ev(base + 0.9, f'intervention_goal_left_active intervention_id={iv_id}')
    req, auto = base + 1.0, base + 5.0
    r += msg(req, '/mode', data='manual')
    # On its way to the robot when the mode changed; not a leak.
    r += twist(req + 0.0005, '/cmd_vel_auto', 0.35, stamp=req)
    r += twist(req + 0.001, '/cmd_vel', 0.35, stamp=req)
    r += twist(req + 0.002, '/cmd_vel', 0.0)
    for k in range(1, 100):
        t = req + 0.05 * k
        if not nav_silent or t >= auto:
            r += twist(t, '/cmd_vel_auto', 0.35)
        if t < auto - 0.1:
            r += twist(t + 0.001, '/cmd_vel_teleop', 0.18)
            r += twist(t + 0.002, '/cmd_vel', 0.18, stamp=t + 0.001)
        elif t > auto + 0.02:
            r += twist(t + 0.002, '/cmd_vel', 0.35, stamp=t)
    if leak:
        r += twist(base + 3.0111, '/cmd_vel', 0.35 if leak == 'auto' else -0.05,
                   stamp=req + 0.05 * 40 if leak == 'auto' else 7)
    if not kept:
        r += ev(base + 3.0, f'nav_goal_ended_during_manual intervention_id={iv_id} result=FAILED')
    r += ev(auto - 0.01, f"handback_goal intervention_id={iv_id} state={'kept' if kept else 'resent'}")
    r += msg(auto, '/mode', data='auto')
    r += ev(base + 8.0, f'intervention_end intervention_id={iv_id} outcome=SUCCESS reason=')
    return r


def condition_d(**b2):
    r = ev(0.0, 'trial_start condition=active_goal') + contact_rows()
    r += takeover('B1', 100.0) + takeover('B2', 200.0, **b2)
    r += ev(300.0, 'waypoint_end corridor4_south_finish status=SUCCEEDED')
    r += ev(310.0, 'waypoint_end home status=SUCCEEDED')
    r += ev(311.0, 'home_reached ok=True')
    result = {'outcome': 'SUCCESS'}
    ax.analyse_condition_d(sorted(r, key=lambda x: x['sim_t']), result)
    return result


# Condition E
def condition_e(zero_after=0.51, stops=True, warn=True, talks=False, hit=False, mode='manual'):
    """The operator's last command is at 10.0 and it goes silent at 10.1."""
    r = ev(0.0, 'trial_start condition=manual_loss') + contact_rows(hit)
    r += ev(5.0, 'intervention_nav_cancel_confirmed intervention_id=B1')
    r += msg(6.0, '/mode', data='manual') + msg(9.8, '/current_mode', data='manual')
    r += twist(9.9, '/cmd_vel_teleop', 0.18) + twist(10.0, '/cmd_vel_teleop', 0.18)
    r += ev(10.1, 'manual_silence_start intervention_id=B1 phase=ADVANCE_CLEAR')
    rest = 10.0 + zero_after + 0.06
    for k in range(-10, 60):
        t = 10.0 + 0.05 * k
        moving = not stops or t < 10.0 + zero_after
        r += twist(t + 0.001, '/cmd_vel', 0.18 if moving else 0.0)
    if stops:
        r += twist(10.0 + zero_after, '/cmd_vel', 0.0)
    x = 0.0
    for k in range(-10, 150):
        t = 10.0 + 0.02 * k
        v = 0.18 if not stops or t < rest else 0.0
        x += v * 0.02
        r += msg(t + 0.003, '/odom', lin_x=v, ang_z=0.0, pos_x=x, pos_y=0.0)
        r += msg(t + 0.004, '/pose_map', pos_x=x, pos_y=0.0)
    if warn:
        r += msg(10.0 + zero_after, '/rosout',
                 arbitration_node='No /cmd_vel_teleop received for 0.5 s')
    if talks:
        r += twist(10.3, '/cmd_vel_teleop', 0.18)
    r += msg(10.8, '/current_mode', data=mode)
    r += ev(12.5, 'post_measurement_end_silence_requested')
    r += twist(12.55, '/cmd_vel_teleop', 0.0) + twist(12.6, '/cmd_vel', 0.0)
    result = {'outcome': 'SUCCESS'}
    ax.analyse_condition_e(sorted(r, key=lambda x: x['sim_t']), result)
    return result


def main():
    print('test_followup_metrics:')
    d = condition_d()
    _check(d['mission_success'] is True, f"D: clean trial passes ({d.get('scientific_failure_reason')})")
    _check((d['b1_robot_commands_from_auto'], d['b1_robot_commands_from_unknown']) == (0, 0)
           and d['b1_robot_commands_from_manual'] > 70, 'D: only operator commands reached the robot')
    _check(d['b1_auto_active_after_request_s'] > 3.8, 'D: Nav2 was sending throughout')
    _check(d['b1_handback_goal'] == 'kept' and d['b1_autonomy_request_to_command_s'] < 0.1
           and 'b1_autonomy_request_to_motion_s' not in d, 'D: hand-back with the old goal')
    for kind in ('auto', 'unknown'):
        d = condition_d(leak=kind)
        _check(d['mission_success'] is False and d[f'b2_robot_commands_from_{kind}'] == 1
               and d['scientific_failure_reason'] == 'B2_non_manual_command_reached_robot',
               f'D: one {kind} command to the robot fails the trial')
    d = condition_d(nav_silent=True)
    _check(d['b2_auto_active_after_request_s'] < 0.01, 'D: silent Nav2 is visible')
    d = condition_d(kept=False)
    _check(d['mission_success'] is True and d['b2_handback_goal'] == 'resent'
           and d['b2_nav_goal_ended_after_s'] == 2.0, 'D: Nav2 giving up during the takeover is recorded')

    e = condition_e()
    _check(e['safety_stop_success'] is True, f"E: clean trial passes ({e.get('causal_failure_reason')})")
    _check(e['manual_loss_command_response_s'] == 0.51 and 0.55 < e['manual_loss_total_stop_s'] < 0.62,
           'E: response and stopping time')
    _check(abs(e['post_failure_travel_distance_odom_m'] - 0.18 * 0.57) < 0.01, 'E: distance')
    for label, kw, want in (
            ('robot never stops', {'stops': False}, 'safety_zero_not_observed'),
            ('stop too early for the timeout', {'zero_after': 0.2}, 'stopped_before_timeout'),
            ('no timeout warning', {'warn': False}, 'timeout_not_observed'),
            ('operator not silent', {'talks': True}, 'manual_command_after_silence'),
            ('rock touched', {'hit': True}, 'robot_rock_collision'),
            ('mode changed', {'mode': 'auto'}, 'manual_retention_not_proven')):
        e = condition_e(**kw)
        _check(e['safety_stop_success'] is False and want in e['causal_failure_reason'].split(','),
               f'E: {label} fails the trial')
    print('All follow-up metric checks PASSED.')


if __name__ == '__main__':
    main()
