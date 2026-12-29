#!/usr/bin/env python3
"""
test_mode_confirmation_latency.py — focused tests for the §24.15 Condition B
mode-CONFIRMATION latency metrics in analyse_experiment.py:

  auto_to_manual_mode_confirmation_s
  manual_to_auto_mode_confirmation_s

No ROS runtime. Hand-builds event rows in the flat recorder schema
(sample_id, sim_t, topic, field, value, ...) and exercises
mode_confirmation_latency() directly plus _analyse_one_intervention() /
_intervention_windows() end to end.

Proves:
  1. AUTO->MANUAL confirmation = confirm_t - request_t
  2. MANUAL->AUTO confirmation = confirm_t - request_t
  3. unrelated / duplicate / other-mode / confirmed=False events don't win
  4. a confirmation before the request is ignored
  5. missing confirmation -> metric absent (no fabricated value)
  6. B1 / B2 windows stay isolated
  7. the existing *_command_response_s / physical_stopping_* /
     motion_resume_latency_s metrics are untouched and independent

Run:  python3 test_mode_confirmation_latency.py   (exit 0 iff all pass)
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


# ── 1-5: mode_confirmation_latency() unit behaviour ──────────────────────
def test_unit():
    rows = [
        ev(9.00, 'mode_confirmed manual confirmed=True'),      # BEFORE request -> ignore
        ev(10.00, 'mode_request_sent manual t_sim=10.0000'),
        ev(10.20, 'mode_confirmed auto confirmed=True'),        # other mode -> ignore
        ev(10.40, 'mode_confirmed manual confirmed=False'),     # not confirmed -> ignore
        ev(10.817, 'mode_confirmed manual confirmed=True'),     # <-- the one
        ev(10.95, 'mode_confirmed manual confirmed=True'),      # later dup -> not chosen
        ev(30.00, 'mode_request_sent auto t_sim=30.0000'),
        ev(30.376, 'mode_confirmed auto confirmed=True'),
    ]
    _check(ax.mode_confirmation_latency(rows, 'manual') == 0.817,
           'AUTO->MANUAL confirmation = confirm_t - request_t (0.817)')
    _check(ax.mode_confirmation_latency(rows, 'auto') == 0.376,
           'MANUAL->AUTO confirmation = confirm_t - request_t (0.376)')

    # missing confirmation -> None
    only_req = [ev(5.0, 'mode_request_sent manual t_sim=5.0')]
    _check(ax.mode_confirmation_latency(only_req, 'manual') is None,
           'missing confirmation -> no fabricated value')

    # confirmation strictly before request -> None
    pre = [ev(4.0, 'mode_confirmed manual confirmed=True'),
           ev(5.0, 'mode_request_sent manual t_sim=5.0')]
    _check(ax.mode_confirmation_latency(pre, 'manual') is None,
           'confirmation preceding request is ignored')

    # missing request -> None
    _check(ax.mode_confirmation_latency([ev(5.0, 'mode_confirmed auto confirmed=True')], 'auto') is None,
           'missing request -> no value')


# ── 6-7: end-to-end through _intervention_windows / _analyse_one_intervention
def _window(iv_id, base, a2m_conf, m2a_conf):
    """One intervention window's worth of rows. Mode CONFIRMATION gaps are
    a2m_conf / m2a_conf. Independently, /cmd_vel drops to zero 0.05 s after
    the manual request and rises 0.05 s after the auto request, the robot
    stops (debounced) later still, and starts moving 0.30 s after auto --
    so the four latency families must come out DIFFERENT."""
    r = [ev(base + 0.0, f"intervention_start intervention_id={iv_id} corridor=C? "
                        f"rock_entity=x monitored_leg=leg obstruction=(0,0) bypass_offset_x=0")]
    # AUTO->MANUAL
    t_mreq = base + 1.0
    r += msg(t_mreq, '/mode', data='manual')
    r.append(ev(t_mreq, 'mode_request_sent manual t_sim=%.4f' % t_mreq))
    r += msg(t_mreq + 0.05, '/cmd_vel', linear_x=0.0, angular_z=0.0)          # command output
    r.append(ev(t_mreq + a2m_conf, 'mode_confirmed manual confirmed=True'))   # confirmation
    # robot rolls to a stop a bit later (4 debounced /odom samples)
    for k in range(6):
        moving = k < 2
        r += msg(t_mreq + 0.10 + 0.02 * k, '/odom',
                 lin_x=(0.20 if moving else 0.0), ang_z=0.0)
    r += msg(t_mreq, '/pose_map', pos_x=0.0, pos_y=0.0)
    r += msg(t_mreq + 0.3, '/pose_map', pos_x=0.10, pos_y=0.0)
    # MANUAL->AUTO
    t_areq = base + 10.0
    r += msg(t_areq, '/mode', data='auto')
    r.append(ev(t_areq, 'mode_request_sent auto t_sim=%.4f' % t_areq))
    r.append(ev(t_areq, 'teleop_start intervention_id=%s t_sim=%.4f' % (iv_id, base + 1.5)))
    r.append(ev(t_areq, 'teleop_done intervention_id=%s result=done success intervention_id=%s'
               % (iv_id, iv_id)))
    r += msg(t_areq + 0.05, '/cmd_vel', linear_x=0.20, angular_z=0.0)         # command output
    r.append(ev(t_areq + m2a_conf, 'mode_confirmed auto confirmed=True'))     # confirmation
    r += msg(t_areq + 0.30, '/odom', lin_x=0.20, ang_z=0.0)                   # motion resume
    r.append(ev(base + 12.0, "intervention_end intervention_id=%s outcome=SUCCESS reason=" % iv_id))
    return r


def test_end_to_end_isolation_and_independence():
    rows = _window('B1', 100.0, a2m_conf=0.817, m2a_conf=0.376) \
        + _window('B2', 200.0, a2m_conf=0.714, m2a_conf=0.264)

    windows = ax._intervention_windows(rows)
    _check([w[0] for w in windows] == ['B1', 'B2'], 'two isolated windows B1, B2')

    per = {}
    for iv_id, t0, t1 in windows:
        sub = {}
        ax._analyse_one_intervention(rows, t0, t1, sub)
        per[iv_id] = sub

    _check(per['B1']['auto_to_manual_mode_confirmation_s'] == 0.817
           and per['B1']['manual_to_auto_mode_confirmation_s'] == 0.376,
           'B1 confirmation metrics = 0.817 / 0.376')
    _check(per['B2']['auto_to_manual_mode_confirmation_s'] == 0.714
           and per['B2']['manual_to_auto_mode_confirmation_s'] == 0.264,
           'B2 confirmation metrics = 0.714 / 0.264 (windows isolated, no bleed)')

    # independence: the command-output / physical / motion metrics still exist
    # and are DIFFERENT numbers from the confirmation metrics.
    b1 = per['B1']
    for k in ('auto_to_manual_command_response_s', 'physical_stopping_time_s',
              'physical_stopping_distance_m', 'manual_to_auto_command_response_s',
              'motion_resume_latency_s'):
        _check(k in b1, f'existing metric preserved: {k}')
    _check(b1['auto_to_manual_command_response_s'] == 0.05
           and b1['auto_to_manual_command_response_s'] != b1['auto_to_manual_mode_confirmation_s'],
           'command-output response (0.05) is separate from mode-confirmation (0.817)')
    _check(b1['manual_to_auto_command_response_s'] == 0.05
           and b1['motion_resume_latency_s'] == 0.30
           and b1['manual_to_auto_mode_confirmation_s'] == 0.376,
           'M->A: command 0.05, motion-resume 0.30, mode-confirm 0.376 all distinct')

    # fail-closed: a window with the request but no confirmed=True -> absent
    broken = _window('B1', 100.0, a2m_conf=0.5, m2a_conf=0.5)
    broken = [r for r in broken
              if not (r['topic'] == '/experiment/event'
                      and r['value'] == 'mode_confirmed manual confirmed=True')]
    sub = {}
    ax._analyse_one_intervention(broken, 100.0, float('inf'), sub)
    _check('auto_to_manual_mode_confirmation_s' not in sub,
           'missing confirmed=True in-window -> metric absent (fail closed)')
    _check(sub.get('manual_to_auto_mode_confirmation_s') == 0.5,
           'the other confirmation metric is unaffected')


def main():
    print('test_mode_confirmation_latency:')
    test_unit()
    test_end_to_end_isolation_and_independence()
    print('All §24.15 mode-confirmation-latency checks PASSED.')


if __name__ == '__main__':
    main()
