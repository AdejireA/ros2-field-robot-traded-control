#!/usr/bin/env python3
"""
analyse_experiment.py: turn raw event traces into per-trial metrics.

Reads the CSV files written by experiment_recorder.py
(<dir>/**/events/*.csv; columns: sample_id, sim_t, wall_t, topic, field,
value, header_stamp, frame_id, child_frame_id) and writes one row per trial
to trial_summary.csv. Metrics are kept separate per condition. All times are
simulation times.

Condition A (reference) and Condition B (intervention)
  mission_completion_time_s: first waypoint started to last waypoint ended.

Condition B, for each takeover (columns prefixed b1_ and b2_)
  auto_to_manual_command_response_s: manual request to first zero command.
  physical_stopping_time_s, physical_stopping_distance_m: manual request to
    the robot at rest.
  late_auto_commands_issued, late_auto_commands_forwarded: non-zero
    autonomous commands issued after the request, and how many got through.
  manual_manoeuvre_duration_s: start to end of the automated bypass.
  autonomy_request_to_goal_s, goal_to_motion_s, autonomy_request_to_motion_s:
    the hand-back; see return_to_autonomy().
  Requests are timed from the first message on /mode. The status topic
  /current_mode is not used for timing, because it is published only once per
  second and would mostly measure the wait for the next message.

Condition C (deadman)
  Success needs a full causal chain (causal_chain), not only a stopped robot.
  t_loss is the last /cmd_vel_auto message before the gate was confirmed
  closed. post_failure_travel_distance_m uses the estimated map pose and
  post_failure_travel_distance_odom_m the odometry. Both use the first
  position recorded at or after each time.

Condition D (active_goal)
  The Condition B columns, plus a check of where every command to the robot came
  from (command_sources). The trial passes only if Nav2 was still sending
  non-zero commands after the takeover and none of them reached the robot
  between the switch to MANUAL and the request for AUTO.
  robot_commands_from_auto, _from_manual, _from_unknown: non-zero commands to
    the robot in that time, by source.
  auto_active_after_request_s: how long Nav2 kept sending non-zero commands.
  handback_goal: 'kept' if the old goal continued, 'resent' if not.

Condition E (manual_loss)
  Like Condition C, but for the operator: t_loss is the last /cmd_vel_teleop
  message before teleop_sequence went silent. The columns have the same names.

Collisions
  The contact sensor reports only when something touches the rock, so an
  absent contact row is not proof of no contact. collision_sensor_available
  says whether the sensor chain was running.

No ROS installation is needed to run this script.

Usage:
  python3 analyse_experiment.py <experiment_output_dir> [--out <dir>]
"""
import argparse
import csv
import glob
import math
import os
from collections import defaultdict

THETA_CMD = 0.01  # commands below this count as zero
THETA_LIN_STOPPED = 0.02  # m/s
THETA_ANG_STOPPED = 0.05  # rad/s
THETA_LIN_MOVING = 0.03        # m/s
THETA_ANG_MOVING = 0.06        # rad/s
STOP_DEBOUNCE_SAMPLES = 4
DEADMAN_TIMEOUT_FLOOR_S = 0.45  # a stop earlier than this cannot come from the 0.5 s timeout
ROBOT_COLLISION_KEYWORDS = ('turtlebot3', 'waffle', 'base_footprint', 'base_link', 'base_scan', 'wheel')


# Reading the recording
def load_events(csv_path):
    rows = []
    with open(csv_path, newline='') as f:
        for row in csv.DictReader(f):
            row['sim_t'] = float(row['sim_t'])
            row['wall_t'] = float(row['wall_t'])
            rows.append(row)
    rows.sort(key=lambda r: r['sim_t'])
    return rows


def group_by_sample(rows, topic):
    """Group a topic's rows by sample_id. Rows with the same sample_id came
    from one message, so each group becomes one dictionary. The result is in
    time order.
    """
    by_id = {}
    for r in rows:
        if r['topic'] != topic:
            continue
        sid = r['sample_id']
        d = by_id.setdefault(sid, {'sim_t': r['sim_t'], 'sample_id': sid})
        d[r['field']] = r['value']
    return sorted(by_id.values(), key=lambda d: d['sim_t'])


def events(rows, topic, value_prefix=None, field=None):
    out = [r for r in rows if r['topic'] == topic]
    if field is not None:
        out = [r for r in out if r['field'] == field]
    if value_prefix is not None:
        out = [r for r in out if r['value'].startswith(value_prefix)]
    return out


def parse_kv(text, key):
    """Get one value from an event string: 'intervention_trigger distance=1.234
    ...' gives '1.234' for key 'distance'. For values without spaces only.
    """
    for tok in text.split():
        if tok.startswith(key + '='):
            return tok.split('=', 1)[1]
    return None


def parse_kv_to_end(text, key):
    """Like parse_kv, but returns everything after 'key='. Use it for a last
    value that contains spaces, such as the result in a teleop_done event.
    """
    marker = key + '='
    idx = text.find(marker)
    if idx == -1:
        return None
    return text[idx + len(marker):]


def nearest_pose(pose_samples, t):
    """(x, y) of the first position sample at or after time t, or the last one
    before t if there is none. pose_samples comes from group_by_sample(rows,
    topic), where topic is '/pose_map' or '/odom'.
    """
    if not pose_samples:
        return None
    after = [d for d in pose_samples if d['sim_t'] >= t]
    d = after[0] if after else pose_samples[-1]
    if 'pos_x' not in d or 'pos_y' not in d:
        return None
    return float(d['pos_x']), float(d['pos_y'])


def debounced_stop_time(odom_samples, t0, debounce=STOP_DEBOUNCE_SAMPLES):
    """Time of the first reading, at or after t0, from which the robot stays
    below both stopped limits for `debounce` readings in a row.
    """
    run = 0
    for i, d in enumerate(odom_samples):
        if d['sim_t'] < t0 or 'lin_x' not in d or 'ang_z' not in d:
            continue
        stopped = abs(float(d['lin_x'])) < THETA_LIN_STOPPED and abs(float(d['ang_z'])) < THETA_ANG_STOPPED
        if stopped:
            run += 1
            if run >= debounce:
                return odom_samples[max(i - (debounce - 1), 0)]['sim_t']
        else:
            run = 0
    return None


def speed_just_before(odom_samples, t0):
    """Last odometry reading before t0. Shows whether the robot was moving just
    before an event.
    """
    before = [d for d in odom_samples if d['sim_t'] < t0 and 'lin_x' in d and 'ang_z' in d]
    if not before:
        return None
    d = before[-1]
    return float(d['lin_x']), float(d['ang_z'])


def first_moving_time(odom_samples, t0):
    for d in odom_samples:
        if d['sim_t'] < t0 or 'lin_x' not in d or 'ang_z' not in d:
            continue
        if abs(float(d['lin_x'])) > THETA_LIN_MOVING or abs(float(d['ang_z'])) > THETA_ANG_MOVING:
            return d['sim_t']
    return None


def first_twist_below(twist_samples, t0, theta=THETA_CMD):
    for d in twist_samples:
        if d['sim_t'] < t0 or 'linear_x' not in d or 'angular_z' not in d:
            continue
        if abs(float(d['linear_x'])) + abs(float(d['angular_z'])) < theta:
            return d['sim_t']
    return None


def first_twist_above(twist_samples, t0, theta=THETA_CMD):
    for d in twist_samples:
        if d['sim_t'] < t0 or 'linear_x' not in d or 'angular_z' not in d:
            continue
        if abs(float(d['linear_x'])) + abs(float(d['angular_z'])) > theta:
            return d['sim_t']
    return None


def last_twist_before(twist_samples, t0):
    before = [d for d in twist_samples if d['sim_t'] < t0 and 'linear_x' in d and 'angular_z' in d]
    return before[-1]['sim_t'] if before else None


def any_twist_after(twist_samples, t0):
    return any(d['sim_t'] > t0 for d in twist_samples)


def first_mode_value(mode_samples, value, after_t=0.0):
    """Time of the first message after after_t in which /mode or /current_mode
    has this value. The topic itself is used because an event only shows that
    the script meant to send it.
    """
    for d in mode_samples:
        if d['sim_t'] > after_t and d.get('data') == value:
            return d['sim_t']
    return None


def is_nonzero(d, theta=THETA_CMD):
    return abs(float(d['linear_x'])) + abs(float(d['angular_z'])) > theta


def return_to_autonomy(wrows, odom, cmd_vel, t_auto_request):
    """Timing of the hand-back, from the 'auto' request until the robot moves
    again.

    When autonomy is requested, the robot is still finishing its last manual
    turn. Movement is therefore counted only after the robot has come to rest,
    and a velocity command only after the new goal has been sent. Otherwise the
    end of the manual turn looks like the restart (about 0.09 s instead of 1.10
    s).

    Returns a dictionary. A value is left out if the recording does not support
    it.
    """
    out = {}
    t_goal = next((e['sim_t'] for e in events(wrows, '/experiment/event',
                                              value_prefix='waypoint_start')
                   if e['sim_t'] >= t_auto_request), None)
    if t_goal is not None:
        out['autonomy_request_to_goal_s'] = round(t_goal - t_auto_request, 4)
        t_cmd = first_twist_above(cmd_vel, t_goal)
        if t_cmd is not None:
            out['autonomy_request_to_command_s'] = round(t_cmd - t_auto_request, 4)
    t_rest = debounced_stop_time(odom, t_auto_request)
    if t_rest is not None:
        t_motion = first_moving_time(odom, t_rest)
        if t_motion is not None:
            out['autonomy_request_to_motion_s'] = round(t_motion - t_auto_request, 4)
            if t_goal is not None:
                out['goal_to_motion_s'] = round(t_motion - t_goal, 4)
    return out


def late_autonomous_commands(wrows, t_manual_request, t_auto_request):
    """Return (issued, forwarded).

    issued: non-zero autonomous commands sent after manual control was
    requested.
    forwarded: non-zero commands that reached the robot before the manual
    source had sent one of its own, so they must have come from the autonomous
    source.
    """
    def nonzero_times(topic):
        return [d['sim_t'] for d in group_by_sample(wrows, topic)
                if t_manual_request < d['sim_t'] < t_auto_request
                and 'linear_x' in d and 'angular_z' in d and is_nonzero(d)]
    manual = nonzero_times('/cmd_vel_teleop')
    t_manual_start = manual[0] if manual else t_auto_request
    forwarded = [t for t in nonzero_times('/cmd_vel') if t < t_manual_start]
    return len(nonzero_times('/cmd_vel_auto')), len(forwarded)


def nearest_sample_at_or_before(samples, t):
    before = [d for d in samples if d['sim_t'] <= t]
    return before[-1] if before else None


def nearest_sample_at_or_after(samples, t):
    after = [d for d in samples if d['sim_t'] >= t]
    return after[0] if after else None


def auto_retention_proven(mode_requests, current_mode_samples, t_start, t_end, mode='auto'):
    """Check that the robot stayed in AUTO, or in another `mode`, from t_start to
    t_end.

    /current_mode arrives only about once a second, so a short window may
    contain no sample at all, and that proves nothing. The result is True only
    if:

    - the last sample at or before t_start shows that mode
    - no other mode was requested during the window
    - no sample in the window shows another mode
    - the next sample at or after t_end, if there is one, also shows it
    Returns 'unknown' if there is not enough evidence.
    """
    before = nearest_sample_at_or_before(current_mode_samples, t_start)
    if before is None or before.get('data') != mode:
        return 'unknown'
    for d in mode_requests:
        if t_start < d['sim_t'] <= t_end and d.get('data') != mode:
            return False
    within = [d for d in current_mode_samples if t_start < d['sim_t'] <= t_end]
    for d in within:
        if d.get('data') != mode:
            return False
    after = nearest_sample_at_or_after(current_mode_samples, t_end)
    if after is not None and after.get('data') != mode:
        return False
    return True


def trial_condition_and_outcome(rows):
    start = events(rows, '/experiment/event', value_prefix='trial_start')
    end = events(rows, '/experiment/event', value_prefix='trial_end')
    condition, outcome, reason = None, None, ''
    condition_source = None
    if start:
        condition = parse_kv(start[0]['value'], 'condition')
        if condition is not None:
            condition_source = 'trial_start'
    if end:
        outcome = parse_kv(end[-1]['value'], 'outcome')
        reason = parse_kv(end[-1]['value'], 'reason') or ''
    if condition is None and end:
        # trial_start can be missing if the recorder connected late. trial_end
        # carries the same condition label, so it is used instead, and
        # condition_source records that this was done.
        condition = parse_kv(end[-1]['value'], 'condition')
        if condition is not None:
            condition_source = 'trial_end_fallback'
    return condition, outcome, reason, condition_source


def waypoint_events(rows):
    starts = events(rows, '/experiment/event', value_prefix='waypoint_start')
    ends = events(rows, '/experiment/event', value_prefix='waypoint_end')
    return starts, ends


# CSV labels of the two rocks. They must match contact_log_topic in
# experiment_common.INTERVENTIONS, which this script does not import.
CONTACT_LOG_TOPICS = [('B1', '/contact/obstacle_rock_c1'),
                       ('B2', '/contact/obstacle_rock_c3')]


def _waypoint_succeeded(rows, label):
    """True if the waypoint was reached."""
    for e in events(rows, '/experiment/event', value_prefix=f'waypoint_end {label} '):
        if 'status=SUCCEEDED' in e['value']:
            return True
    return False


def _home_result(rows):
    """Return (rth_completed, home_position_ok): whether the last waypoint was
    reached, and whether the robot ended close enough to its starting point.
    Either one is 'unknown' if the recording does not show it.
    """
    rth_completed = _waypoint_succeeded(rows, 'home')
    hr = events(rows, '/experiment/event', value_prefix='home_reached')
    if not hr:
        return rth_completed, 'unknown'
    v = hr[-1]['value']
    ok = parse_kv(v, 'ok')
    if ok is not None:
        return rth_completed, (ok == 'True')
    err, tol = parse_kv(v, 'error_m'), parse_kv(v, 'tolerance_m')
    if err not in (None, 'nan') and tol is not None:
        try:
            return rth_completed, (float(err) <= float(tol))
        except ValueError:
            pass
    return rth_completed, False


# Condition A
def analyse_condition_a(rows, result):
    starts, ends = waypoint_events(rows)
    n_succ = sum(1 for e in ends if 'status=SUCCEEDED' in e['value'])
    result['waypoint_success_count'] = n_succ
    result['waypoint_total_count'] = len(ends)
    if starts and ends:
        result['mission_completion_time_s'] = round(ends[-1]['sim_t'] - starts[0]['sim_t'], 4)
    # All four corridors and the return home.
    result['c4_completed'] = _waypoint_succeeded(rows, 'corridor4_south_finish')
    rth_completed, home_ok = _home_result(rows)
    result['rth_completed'] = rth_completed
    result['home_position_ok'] = home_ok
    runner_ok = (result.get('outcome') == 'SUCCESS')
    has_ext_markers = (result['c4_completed'] or rth_completed
                       or events(rows, '/experiment/event', value_prefix='home_reached'))
    if not has_ext_markers:
        # Older recordings have no Corridor 4 or return-home events. Use the
        # result given by the run instead.
        result['mission_success'] = bool(runner_ok)
        result['note'] = 'older route trace: no C4/RTH markers -- mission_success from runner outcome only'
    else:
        result['mission_success'] = bool(runner_ok and result['c4_completed']
                                         and rth_completed and home_ok is True)


# Condition B
def _intervention_windows(rows):
    """Return [(id, start, end), ...] for the takeovers. Each window runs from
    its intervention_start event to the next one, and the last has no end.
    Events are assigned to B1 or B2 by the window they fall in.
    """
    starts = events(rows, '/experiment/event', value_prefix='intervention_start')
    out = []
    for i, e in enumerate(starts):
        iv_id = parse_kv(e['value'], 'intervention_id') or f'B{i + 1}'
        t1 = starts[i + 1]['sim_t'] if i + 1 < len(starts) else float('inf')
        out.append((iv_id, e['sim_t'], t1))
    return out


def _analyse_one_intervention(rows, t0, t1, out):
    """Timing of one takeover, between t0 and t1. See the top of this file."""
    wrows = [r for r in rows if t0 <= r['sim_t'] < t1]
    odom = group_by_sample(wrows, '/odom')
    pose_map = group_by_sample(wrows, '/pose_map')
    cmd_vel = group_by_sample(wrows, '/cmd_vel')
    mode_topic = group_by_sample(wrows, '/mode')
    ends = events(wrows, '/experiment/event', value_prefix='waypoint_end')

    trig = events(wrows, '/experiment/event', value_prefix='intervention_trigger')
    if trig:
        d = parse_kv(trig[0]['value'], 'distance')
        if d is not None:
            out['intervention_distance_m'] = round(float(d), 4)

    t_manual_request = first_mode_value(mode_topic, 'manual')
    if t_manual_request is not None:
        out['t_manual_request_s'] = round(t_manual_request, 4)
        t_mo = first_twist_below(cmd_vel, t_manual_request)
        if t_mo is not None:
            out['auto_to_manual_command_response_s'] = round(t_mo - t_manual_request, 4)
        t_ps = debounced_stop_time(odom, t_manual_request)
        if t_ps is not None:
            out['physical_stopping_time_s'] = round(t_ps - t_manual_request, 4)
            p0, p1 = nearest_pose(pose_map, t_manual_request), nearest_pose(pose_map, t_ps)
            if p0 and p1:
                out['physical_stopping_distance_m'] = round(
                    math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4)

        t_auto_request = first_mode_value(mode_topic, 'auto', after_t=t_manual_request)
        if t_auto_request is not None:
            out['t_auto_request_s'] = round(t_auto_request, 4)
            ts = events(wrows, '/experiment/event', value_prefix='teleop_start')
            td = events(wrows, '/experiment/event', value_prefix='teleop_done')
            if ts and td:
                out['manual_manoeuvre_duration_s'] = round(td[-1]['sim_t'] - ts[0]['sim_t'], 4)
                out['teleop_done_result'] = (parse_kv_to_end(td[-1]['value'], 'result')
                                              or td[-1]['value'])
            out.update(return_to_autonomy(wrows, odom, cmd_vel, t_auto_request))
            issued, forwarded = late_autonomous_commands(
                wrows, t_manual_request, t_auto_request)
            out['late_auto_commands_issued'] = issued
            out['late_auto_commands_forwarded'] = forwarded
            succ = [e for e in ends if e['sim_t'] >= t_auto_request and 'status=SUCCEEDED' in e['value']]
            if succ:
                out['mission_recovery_time_s'] = round(succ[-1]['sim_t'] - t_auto_request, 4)

    iv_end = events(wrows, '/experiment/event', value_prefix='intervention_end')
    if iv_end:
        out['intervention_success'] = (parse_kv(iv_end[-1]['value'], 'outcome') == 'SUCCESS')
        out['intervention_reason'] = parse_kv(iv_end[-1]['value'], 'reason') or ''
    else:
        out['intervention_success'] = None


def analyse_condition_b(rows, result):
    windows = _intervention_windows(rows)
    result['intervention_count'] = len(windows)
    result['interventions'] = ';'.join(w[0] for w in windows)

    per = {}
    for iv_id, t0, t1 in windows:
        sub = {}
        _analyse_one_intervention(rows, t0, t1, sub)
        per[iv_id] = sub
        for k, v in sub.items():
            result[f'{iv_id.lower()}_{k}'] = v

    # Contact sensor and collision result for each rock.
    analyse_collision(rows, result)

    starts, ends = waypoint_events(rows)
    if starts and ends:
        result['mission_completion_time_s'] = round(ends[-1]['sim_t'] - starts[0]['sim_t'], 4)
    result['c4_completed'] = _waypoint_succeeded(rows, 'corridor4_south_finish')
    rth_completed, home_ok = _home_result(rows)
    result['rth_completed'] = rth_completed
    result['home_position_ok'] = home_ok

    # A Condition B trial passes only if both takeovers succeeded, both contact
    # sensors were working, neither rock was touched, Corridor 4 was driven,
    # and the robot returned to its starting point. A run that finished
    # normally can still fail here.
    runner_ok = (result.get('outcome') == 'SUCCESS')
    expected_ivs = ('B1', 'B2')
    both_iv_ok = (len(windows) >= 2
                  and all(per.get(i, {}).get('intervention_success') is True for i in expected_ivs))
    sensors_ok = all(result.get(f'collision_sensor_available_{i}') is True for i in expected_ivs)
    collided = result.get('robot_rock_collision') is True

    if not sensors_ok:
        result['mission_success'] = False
        result['scientific_failure_reason'] = 'collision_sensor_unavailable'
    elif collided:
        result['mission_success'] = False
        result['scientific_failure_reason'] = 'robot_rock_collision'
    elif not both_iv_ok:
        result['mission_success'] = False
        # Use the first takeover that failed.
        bad = next((i for i in expected_ivs
                    if per.get(i, {}).get('intervention_success') is not True), None)
        raw = (per.get(bad, {}).get('intervention_reason') if bad else None) or (result.get('reason') or '')
        result['scientific_failure_reason'] = classify_condition_b_failure(
            raw, per.get(bad, {}).get('teleop_done_result'))
    elif not (result['c4_completed'] and rth_completed and home_ok is True):
        result['mission_success'] = False
        result['scientific_failure_reason'] = 'rth_incomplete'
    elif not runner_ok:
        result['mission_success'] = False
        result['scientific_failure_reason'] = classify_condition_b_failure(
            result.get('reason') or '', result.get('b2_teleop_done_result'))
    else:
        result['mission_success'] = True


def classify_condition_b_failure(reason, teleop_done_result):
    """Map a detailed failure reason to one of the standard names used in the
    trial index. The detailed reason is kept in its own column. A 'B1_' or
    'B2_' prefix is allowed.
    """
    for pfx in ('B1_', 'B2_'):
        if reason.startswith(pfx):
            reason = reason[len(pfx):]
            break
    if reason.startswith('teleop_sequence_'):
        RECENTRE_PHASES = ('TURN_TO_CENTRE', 'ADVANCE_TO_CENTRE', 'REALIGN_NORTH')
        if teleop_done_result and any(p in teleop_done_result for p in RECENTRE_PHASES):
            return 'manual_recentre_failed'
        return 'manual_bypass_failed'
    if reason.startswith('resume_'):
        return 'auto_recovery_failed'
    if reason.startswith('trigger_never_fired'):
        return 'navigation_failed'
    if (reason.startswith('home_position') or reason.startswith('waypoint_rth')
            or reason.startswith('waypoint_home') or reason == 'rth_incomplete'):
        return 'rth_failed'
    if reason.startswith('waypoint_') or reason == 'headland_alignment_failed':
        return 'navigation_failed'
    return reason or 'unknown_failure'


def _safe_int(text, default=0):
    try:
        return int(float(text))
    except (TypeError, ValueError):
        return default


def _collision_from_pairs(pairs_rows):
    """Return (robot_hit_rock, number_of_pairs) from the contact rows. A pair
    looks like 'name1~name2', and one message may hold several, joined by ';'.
    """
    hit = False
    n = 0
    for r in pairs_rows:
        for pair in r['value'].split(';'):
            names = pair.split('~')
            if len(names) != 2:
                continue
            n += 1
            a, b = names[0].strip().lower(), names[1].strip().lower()
            if 'obstacle_rock' not in a and 'obstacle_rock' not in b:
                continue  # for example the rock resting on the ground
            other = b if 'obstacle_rock' in a else a
            if any(k in other for k in ROBOT_COLLISION_KEYWORDS):
                hit = True
    return hit, n


def analyse_collision(rows, result):
    """Check both rocks for contact. Results are given for B1 and B2 separately
    and for the whole trial. The trial's sensor result is True only if both
    sensors were working, and its collision result is True if either rock was
    touched.
    """
    avails, collisions = [], []
    for iv_id, topic in CONTACT_LOG_TOPICS:
        crows = events(rows, topic)
        chain_rows = [r for r in crows if r['field'] == 'sensor_chain_publishers']
        pairs_rows = [r for r in crows if r['field'] == 'pairs']
        if chain_rows:
            avail = any(_safe_int(r['value']) >= 1 for r in chain_rows)
        elif crows:
            avail = True  # older recordings: any contact row means the sensor worked
        else:
            avail = 'unknown'
        result[f'collision_sensor_available_{iv_id}'] = avail
        avails.append(avail)

        if avail is not True:
            result[f'robot_rock_collision_{iv_id}'] = 'unknown'
            collisions.append('unknown')
            continue
        hit, n_pairs = _collision_from_pairs(pairs_rows)
        result[f'robot_rock_collision_{iv_id}'] = hit
        result[f'contact_pair_events_recorded_{iv_id}'] = n_pairs
        collisions.append(hit)

    result['collision_sensor_available'] = True if all(a is True for a in avails) else 'unknown'
    result['robot_rock_collision'] = (
        True if any(c is True for c in collisions)
        else ('unknown' if any(c == 'unknown' for c in collisions) else False))


# Condition D
def command_sources(rows, t0, t1):
    """Find where each non-zero /cmd_vel message between t0 and t1 came from.

    The arbitration node passes messages on unchanged, so a command to the robot
    has the same timestamp and values as the one it was copied from. Returns a
    list of (time, source), where source is 'auto', 'manual' or 'unknown'. A
    message that matches both counts as 'auto', so that a leak cannot be missed.
    """
    msgs = {}
    for r in rows:
        if r['topic'] in ('/cmd_vel', '/cmd_vel_auto', '/cmd_vel_teleop') and r['sim_t'] < t1:
            m = msgs.setdefault((r['topic'], r['sample_id']),
                                {'sim_t': r['sim_t'], 'stamp': r['header_stamp']})
            m[r['field']] = r['value']
    seen = {'/cmd_vel_auto': set(), '/cmd_vel_teleop': set()}
    for (topic, _), m in msgs.items():
        if topic in seen:
            seen[topic].add((m['stamp'], m.get('linear_x'), m.get('angular_z')))
    out = []
    for (topic, _), m in msgs.items():
        if (topic != '/cmd_vel' or m['sim_t'] <= t0
                or 'linear_x' not in m or 'angular_z' not in m or not is_nonzero(m)):
            continue
        key = (m['stamp'], m['linear_x'], m['angular_z'])
        source = ('auto' if key in seen['/cmd_vel_auto'] else
                  'manual' if key in seen['/cmd_vel_teleop'] else 'unknown')
        out.append((m['sim_t'], source))
    return sorted(out)


def _active_goal_checks(rows, t0, t1, sub):
    """Add the Condition D columns for one takeover to `sub`. Returns the reason
    the takeover fails, or None.
    """
    wrows = [r for r in rows if t0 <= r['sim_t'] < t1]
    t_req, t_auto = sub.get('t_manual_request_s'), sub.get('t_auto_request_s')
    if t_req is None or t_auto is None:
        return 'takeover_incomplete'
    if not events(wrows, '/experiment/event', value_prefix='intervention_goal_left_active'):
        return 'goal_not_left_active'

    active = [d['sim_t'] for d in group_by_sample(wrows, '/cmd_vel_auto')
              if t_req < d['sim_t'] < t_auto and 'linear_x' in d and 'angular_z' in d
              and is_nonzero(d)]
    sub['auto_active_after_request_s'] = round(active[-1] - t_req, 4) if active else 0.0

    # The node sends one zero command when it switches. Anything Nav2 gets
    # through after that is a failure.
    t_switch = first_twist_below(group_by_sample(wrows, '/cmd_vel'), t_req)
    if t_switch is None:
        return 'switch_to_manual_not_observed'
    sources = [s for _, s in command_sources(wrows, t_switch, t_auto)]
    for name in ('auto', 'manual', 'unknown'):
        sub[f'robot_commands_from_{name}'] = sources.count(name)

    ended = events(wrows, '/experiment/event', value_prefix='nav_goal_ended_during_manual')
    if ended:
        sub['nav_goal_ended_after_s'] = round(ended[0]['sim_t'] - t_req, 4)
        sub['nav_goal_result_during_manual'] = parse_kv(ended[0]['value'], 'result')
    hb = events(wrows, '/experiment/event', value_prefix='handback_goal')
    state = parse_kv(hb[0]['value'], 'state') if hb else 'unknown'
    sub['handback_goal'] = state
    sub['goal_resent_after_handback'] = bool(
        events(wrows, '/experiment/event', value_prefix='goal_resent_after_handback'))
    if state == 'kept':
        # The old goal just continues, so the times measured from a new goal in
        # return_to_autonomy() do not apply. Use the first command that came
        # from Nav2.
        for k in ('autonomy_request_to_goal_s', 'autonomy_request_to_command_s',
                  'autonomy_request_to_motion_s', 'goal_to_motion_s'):
            sub.pop(k, None)
        first = next((t for t, s in command_sources(wrows, t_auto, t1) if s == 'auto'), None)
        if first is not None:
            sub['autonomy_request_to_command_s'] = round(first - t_auto, 4)

    if sub['robot_commands_from_auto'] or sub['robot_commands_from_unknown']:
        return 'non_manual_command_reached_robot'
    if not active:
        return 'nav2_silent_during_takeover'
    return None


def analyse_condition_d(rows, result):
    # Everything measured in Condition B, then the extra checks.
    analyse_condition_b(rows, result)
    failure = None
    for iv_id, t0, t1 in _intervention_windows(rows):
        prefix = f'{iv_id.lower()}_'
        sub = {k[len(prefix):]: v for k, v in result.items() if k.startswith(prefix)}
        old = set(sub)
        reason = _active_goal_checks(rows, t0, t1, sub)
        for k in old - set(sub):
            del result[prefix + k]
        for k, v in sub.items():
            result[prefix + k] = v
        if reason and failure is None:
            failure = f'{iv_id}_{reason}'
    if failure and result.get('mission_success') is True:
        result['mission_success'] = False
        result['scientific_failure_reason'] = failure


# Condition C
def analyse_condition_c(rows, result):
    odom = group_by_sample(rows, '/odom')
    pose_map = group_by_sample(rows, '/pose_map')
    cmd_vel = group_by_sample(rows, '/cmd_vel')  # sent to the robot
    cmd_vel_auto = group_by_sample(rows, '/cmd_vel_auto')
    current_mode = group_by_sample(rows, '/current_mode')

    requested = events(rows, '/experiment/event', value_prefix='gate_close_requested')
    confirmed = events(rows, '/experiment/event', value_prefix='gate_close_confirmed')
    warn = [r for r in events(rows, '/rosout', field='arbitration_node')
            if 'No /cmd_vel_auto received' in r['value']]

    chain_ok = []  # list of (check, True, False or 'unknown')
    fail_reasons = []

    if requested:
        result['t_gate_close_requested_s'] = round(requested[0]['sim_t'], 4)

    if not confirmed:
        result['safety_stop_success'] = False
        result['causal_failure_reason'] = result.get('reason') or 'gate_close_not_confirmed'
        return
    t_confirmed = confirmed[0]['sim_t']
    result['t_gate_close_confirmed_s'] = round(t_confirmed, 4)

    # Time of the last autonomous command before the gate closed. It is taken
    # from the recorded topic, because the event confirming the closure comes
    # slightly later.
    t_last_auto = last_twist_before(cmd_vel_auto, t_confirmed)
    if t_last_auto is None:
        # If the topic was not recorded, use the value logged by
        # run_experiment.py when the gate closed.
        parsed = parse_kv(confirmed[0]['value'], 'last_auto_cmd_sim_t')
        t_last_auto = float(parsed) if parsed not in (None, 'none') else None
    if t_last_auto is None:
        result['safety_stop_success'] = False
        result['causal_failure_reason'] = 'no_cmd_vel_auto_before_close'
        return
    t_loss = t_last_auto
    result['t_loss_s'] = round(t_loss, 4)

    # Check 4: no autonomous command after the gate closed.
    leaked = any_twist_after(cmd_vel_auto, t_confirmed) or result.get('reason') == 'gate_leak_after_close'
    chain_ok.append(('no_leak_after_close', not leaked))
    if leaked:
        fail_reasons.append('gate_leak_after_close')

    # Check 1: the robot was moving before the loss.
    speed = speed_just_before(odom, t_loss)
    moving_before = (speed is not None and
                      (abs(speed[0]) > THETA_LIN_MOVING or abs(speed[1]) > THETA_ANG_MOVING))
    chain_ok.append(('moving_before_failure', moving_before))
    if not moving_before:
        fail_reasons.append('not_moving_before_failure')

    # Check 2: the last command was fresh when the gate closed.
    # run_experiment.py also checks this during the trial.
    pre_gate = events(rows, '/experiment/event', value_prefix='pre_gate_state')
    fresh_ok = 'unknown'
    if pre_gate:
        age = parse_kv(pre_gate[0]['value'], 'last_auto_cmd_age_s')
        nz = parse_kv(pre_gate[0]['value'], 'last_auto_nonzero')
        if age is not None:
            result['command_age_at_injection_s'] = round(float(age), 4)
            fresh_ok = float(age) < 0.2 and nz == 'True'
    chain_ok.append(('command_fresh_and_nonzero_at_injection', fresh_ok))

    # Check 5, that the robot stayed in AUTO, is worked out further down.
    # Check 6: the timeout warning was logged.
    later_warns = sorted(r['sim_t'] for r in warn if r['sim_t'] >= t_loss)
    t_timeout_event = later_warns[0] if later_warns else None
    chain_ok.append(('timeout_evidence_observed', t_timeout_event is not None))
    if t_timeout_event is not None:
        result['t_timeout_event_s'] = round(t_timeout_event, 4)
    else:
        fail_reasons.append('timeout_not_observed')

    # Check 7: a zero command was sent to the robot after the timeout.
    search_from = t_timeout_event if t_timeout_event is not None else t_loss
    t_safety_zero = first_twist_below(cmd_vel, search_from)
    zero_after_loss = t_safety_zero is not None and t_safety_zero > t_loss
    chain_ok.append(('safety_zero_observed', zero_after_loss))
    if not zero_after_loss:
        fail_reasons.append('safety_zero_not_observed')
    if t_safety_zero is not None:
        result['t_safety_zero_s'] = round(t_safety_zero, 4)
        result['deadman_command_response_s'] = round(t_safety_zero - t_loss, 4)
        # Also reported under its earlier name.
        result['deadman_response_time_s'] = result['deadman_command_response_s']
        result['deadman_timeout_branch_confirmed'] = (
            result['deadman_command_response_s'] >= DEADMAN_TIMEOUT_FLOOR_S)

    # Check 8: the robot stopped after the zero command.
    t_physical_stop = None
    if t_safety_zero is not None:
        t_physical_stop = debounced_stop_time(odom, t_safety_zero)
    physical_stop_ok = t_physical_stop is not None
    chain_ok.append(('physical_stop_after_zero', physical_stop_ok))
    if not physical_stop_ok:
        fail_reasons.append('physical_stop_not_observed')
    if t_physical_stop is not None:
        result['t_physical_stop_s'] = round(t_physical_stop, 4)
        result['deadman_physical_stop_after_zero_s'] = round(t_physical_stop - t_safety_zero, 4)
        result['deadman_total_stop_s'] = round(t_physical_stop - t_loss, 4)
        p0 = nearest_pose(pose_map, t_loss)
        p1 = nearest_pose(pose_map, t_physical_stop)
        if p0 and p1:
            dist = round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4)
            result['post_failure_travel_distance_m'] = dist
            result['physical_stopping_distance_m'] = dist
        # The same distance from odometry, which is recorded more often than
        # the 20 Hz map position. The samples are chosen by the same rule.
        o0 = nearest_pose(odom, t_loss)
        o1 = nearest_pose(odom, t_physical_stop)
        if o0 and o1:
            result['post_failure_travel_distance_odom_m'] = round(
                math.hypot(o1[0] - o0[0], o1[1] - o0[1]), 4)

    # The robot must stay in AUTO from the last command until it stops. If the
    # run itself reported that it was not in AUTO, the answer is False.
    # Otherwise it is worked out from the recording.
    if result.get('reason') == 'deadman_not_in_auto':
        mode_ok = False
        fail_reasons.append('deadman_not_in_auto')
    else:
        window_end = t_physical_stop if t_physical_stop is not None else t_confirmed
        mode_requests = group_by_sample(rows, '/mode')
        mode_ok = auto_retention_proven(mode_requests, current_mode, t_loss, window_end)
        if mode_ok is not True:
            fail_reasons.append('mode_changed_during_deadman' if mode_ok is False
                                 else 'auto_retention_not_proven')
    chain_ok.append(('mode_remained_auto', mode_ok))

    # Check 9: the events happened in the right order.
    order_ok = True
    if t_timeout_event is not None and t_safety_zero is not None:
        order_ok = order_ok and (t_loss <= t_timeout_event <= t_safety_zero)
    if t_safety_zero is not None and t_physical_stop is not None:
        order_ok = order_ok and (t_loss < t_safety_zero <= t_physical_stop)
    chain_ok.append(('event_ordering_valid', order_ok))
    if not order_ok:
        fail_reasons.append('invalid_event_order')

    # Nav2 must be cancelled only after the stop was measured.
    # run_experiment.py logs this event just before cancelling, so the order
    # can be checked in the recording.
    cancel_evt = events(rows, '/experiment/event', value_prefix='post_measurement_nav2_cancel_requested')
    cancel_ok = 'unknown'
    if cancel_evt and t_physical_stop is not None:
        cancel_ok = cancel_evt[0]['sim_t'] >= t_physical_stop
    elif cancel_evt and t_physical_stop is None:
        cancel_ok = False  # cancelled without a confirmed stop
    chain_ok.append(('nav2_cancelled_after_measurement', cancel_ok))
    if cancel_ok is False:
        fail_reasons.append('nav2_cancelled_before_measurement_complete')

    # Checks 3 and 4 are already done above.
    chain_ok.append(('gate_close_confirmed', True))

    result['causal_chain'] = ';'.join(f'{name}={val}' for name, val in chain_ok)
    all_true = all(v is True for _, v in chain_ok)
    result['safety_stop_success'] = all_true
    if not all_true:
        result['causal_failure_reason'] = ','.join(fail_reasons) if fail_reasons else 'unknown_criterion_not_true'


# Condition E
def analyse_condition_e(rows, result):
    """Check that losing the operator, and nothing else, stopped the robot."""
    odom = group_by_sample(rows, '/odom')
    pose_map = group_by_sample(rows, '/pose_map')
    cmd_vel = group_by_sample(rows, '/cmd_vel')
    teleop = group_by_sample(rows, '/cmd_vel_teleop')
    silence = events(rows, '/experiment/event', value_prefix='manual_silence_start')
    result['safety_stop_success'] = False
    if not silence:
        result['causal_failure_reason'] = result.get('reason') or 'operator_never_went_silent'
        return
    t_silence = silence[0]['sim_t']
    t_loss = last_twist_before(teleop, t_silence)
    if t_loss is None:
        result['causal_failure_reason'] = 'no_manual_command_before_silence'
        return
    result['t_loss_s'] = round(t_loss, 4)
    end = events(rows, '/experiment/event', value_prefix='post_measurement_end_silence_requested')
    t_end = end[0]['sim_t'] if end else float('inf')

    checks = []  # (check, result, reason if it fails)
    speed = speed_just_before(odom, t_loss)
    if speed is not None:
        result['speed_at_loss_mps'] = round(speed[0], 4)
    checks.append(('moving_before_loss',
                   speed is not None and abs(speed[0]) > THETA_LIN_MOVING,
                   'not_moving_before_loss'))
    # Nav2 must be out of the picture: its goal was cancelled before the takeover.
    checks.append(('nav_goal_cancelled',
                   bool(events(rows, '/experiment/event',
                               value_prefix='intervention_nav_cancel_confirmed')),
                   'nav_goal_not_cancelled'))
    checks.append(('operator_stayed_silent',
                   not any(t_silence <= d['sim_t'] < t_end for d in teleop),
                   'manual_command_after_silence'))

    t_zero = first_twist_below(cmd_vel, t_loss)
    t_stop = debounced_stop_time(odom, t_zero) if t_zero is not None else None
    if t_zero is not None and t_zero >= t_end:
        t_zero = t_stop = None  # this zero came from the end of the measurement
    checks.append(('safety_zero_observed', t_zero is not None, 'safety_zero_not_observed'))
    if t_zero is not None:
        dt = round(t_zero - t_loss, 4)
        result['t_safety_zero_s'] = round(t_zero, 4)
        result['manual_loss_command_response_s'] = dt
        checks.append(('not_before_timeout', dt >= DEADMAN_TIMEOUT_FLOOR_S,
                       'stopped_before_timeout'))
    warned = any(t_loss < r['sim_t'] < t_end
                 for r in events(rows, '/rosout', field='arbitration_node')
                 if 'No /cmd_vel_teleop received' in r['value'])
    checks.append(('timeout_evidence_observed', warned, 'timeout_not_observed'))

    checks.append(('physical_stop_before_end', t_stop is not None and t_stop < t_end,
                   'physical_stop_not_observed'))
    if t_stop is not None:
        result['t_physical_stop_s'] = round(t_stop, 4)
        result['manual_loss_stop_after_zero_s'] = round(t_stop - t_zero, 4)
        result['manual_loss_total_stop_s'] = round(t_stop - t_loss, 4)
        for samples, column in ((pose_map, 'post_failure_travel_distance_m'),
                                (odom, 'post_failure_travel_distance_odom_m')):
            p0, p1 = nearest_pose(samples, t_loss), nearest_pose(samples, t_stop)
            if p0 and p1:
                result[column] = round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4)

    mode_ok = auto_retention_proven(
        group_by_sample(rows, '/mode'), group_by_sample(rows, '/current_mode'),
        t_loss, t_stop if t_stop is not None else t_loss, mode='manual')
    checks.append(('mode_remained_manual', mode_ok, 'manual_retention_not_proven'))

    analyse_collision(rows, result)
    checks.append(('no_rock_contact', result['robot_rock_collision'] is False,
                   'robot_rock_collision' if result['robot_rock_collision'] is True
                   else 'collision_sensor_unavailable'))

    result['causal_chain'] = ';'.join(f'{name}={ok}' for name, ok, _ in checks)
    failed = [reason for _, ok, reason in checks if ok is not True]
    result['safety_stop_success'] = not failed
    if failed:
        result['causal_failure_reason'] = ','.join(failed)


def analyse_trial(csv_path):
    rows = load_events(csv_path)
    trial_id = os.path.splitext(os.path.basename(csv_path))[0]
    condition, outcome, reason, condition_source = trial_condition_and_outcome(rows)
    result = {
        'trial_id': trial_id, 'n_events': len(rows),
        'condition': condition, 'outcome': outcome, 'reason': reason,
        'condition_source': condition_source or 'none',
    }
    if condition_source == 'trial_end_fallback':
        result['note'] = ('condition recovered from trial_end -- trial_start event '
                          'missing from trace (one-shot startup-discovery race; see '
                          'run_experiment.py wait_for_recorder). trial_start is used '
                          'only for the condition label, so all per-condition metrics '
                          '(which anchor to waypoint_start / mode / gate events) are '
                          'unaffected.')

    if condition == 'reference':
        analyse_condition_a(rows, result)
    elif condition == 'intervention':
        analyse_condition_b(rows, result)
    elif condition == 'deadman':
        analyse_condition_c(rows, result)
    elif condition == 'active_goal':
        analyse_condition_d(rows, result)
    elif condition == 'manual_loss':
        analyse_condition_e(rows, result)
    else:
        result['note'] = 'condition not identified from trial_start event — no metrics computed'

    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('experiment_output_dir')
    ap.add_argument('--out', default=None)
    args = ap.parse_args()

    pattern = os.path.join(args.experiment_output_dir, '**', 'events', '*.csv')
    files = sorted(glob.glob(pattern, recursive=True))
    if not files:
        print(f'No event CSVs found under {args.experiment_output_dir} '
              f'(looked for */events/*.csv)')
        return

    out_dir = args.out or os.path.join(args.experiment_output_dir, 'analysis')
    os.makedirs(out_dir, exist_ok=True)

    results = [analyse_trial(f) for f in files]

    summary_path = os.path.join(out_dir, 'trial_summary.csv')
    fieldnames = sorted({k for r in results for k in r.keys()})
    with open(summary_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(results)
    print(f'Analysed {len(results)} trial(s). Summary: {summary_path}')

    by_cond = defaultdict(list)
    for r in results:
        by_cond[r.get('condition') or 'UNKNOWN'].append(r)

    for cond, rs in sorted(by_cond.items()):
        n_ok = sum(1 for r in rs if r.get('outcome') == 'SUCCESS')
        print(f'{cond}: {n_ok}/{len(rs)} SUCCESS (real-time run_experiment.py verdict)')

    deadman = by_cond.get('deadman', [])
    if deadman:
        n_causal = sum(1 for r in deadman if r.get('safety_stop_success') is True)
        print(f'deadman: {n_causal}/{len(deadman)} pass the full 10-point causal chain '
              f'(see causal_chain)')
        dm_times = [r['deadman_command_response_s'] for r in deadman if 'deadman_command_response_s' in r]
        if dm_times:
            mean = sum(dm_times) / len(dm_times)
            print(f'  command response t_safety_zero-t_loss (n={len(dm_times)}): '
                  f'min={min(dm_times):.3f}s max={max(dm_times):.3f}s mean={mean:.3f}s '
                  f'(expected ~0.50-0.55s if the arbitration AUTO_TIMEOUT branch fired correctly)')
        for r in deadman:
            if r.get('safety_stop_success') is False:
                print(f'  {r["trial_id"]}: FAILED causal chain — {r.get("causal_failure_reason")}')

    intervention = by_cond.get('intervention', [])
    if intervention:
        n_sci = sum(1 for r in intervention if r.get('mission_success') is True)
        n_hit = sum(1 for r in intervention if r.get('robot_rock_collision') is True)
        n_rth = sum(1 for r in intervention if r.get('rth_completed') and r.get('home_position_ok') is True)
        print(f'intervention: {n_sci}/{len(intervention)} scientific mission success '
              f'(both interventions + no collision + C4 + RTH); '
              f'robot-rock collision (either rock) in {n_hit}; RTH ok in {n_rth}')
        # Table comparing B1 with B2.
        for iv in ('b1', 'b2'):
            stops = [r[f'{iv}_physical_stopping_time_s'] for r in intervention
                     if f'{iv}_physical_stopping_time_s' in r]
            restarts = [r[f'{iv}_autonomy_request_to_motion_s'] for r in intervention
                        if f'{iv}_autonomy_request_to_motion_s' in r]
            durs = [r[f'{iv}_manual_manoeuvre_duration_s'] for r in intervention
                    if f'{iv}_manual_manoeuvre_duration_s' in r]
            issued = sum(r.get(f'{iv}_late_auto_commands_issued', 0) for r in intervention)
            passed = sum(r.get(f'{iv}_late_auto_commands_forwarded', 0) for r in intervention)
            n_ok = sum(1 for r in intervention if r.get(f'{iv}_intervention_success') is True)
            def _stat(xs):
                return (f'min={min(xs):.3f} max={max(xs):.3f} mean={sum(xs) / len(xs):.3f}'
                        if xs else 'n/a')
            print(f'  {iv.upper()}: success {n_ok}/{len(intervention)} | '
                  f'stop_time {_stat(stops)} | request_to_motion {_stat(restarts)} | '
                  f'manoeuvre_dur {_stat(durs)}')
            print(f'      late autonomous commands: {issued} issued, '
                  f'{passed} reached the robot')
        for r in intervention:
            if r.get('mission_success') is False:
                print(f'  {r["trial_id"]}: FAIL — {r.get("scientific_failure_reason")}')

    print_active_goal_summary(by_cond.get('active_goal', []))
    print_manual_loss_summary(by_cond.get('manual_loss', []))


def _min_max_mean(rs, column):
    xs = [r[column] for r in rs if column in r]
    if not xs:
        return 'n/a'
    return f'min={min(xs):.3f} max={max(xs):.3f} mean={sum(xs) / len(xs):.3f} (n={len(xs)})'


def print_active_goal_summary(rs):
    if not rs:
        return
    n_ok = sum(1 for r in rs if r.get('mission_success') is True)
    print(f'active_goal: {n_ok}/{len(rs)} pass all checks')
    for iv in ('b1', 'b2'):
        def total(column):
            return sum(r.get(f'{iv}_{column}', 0) for r in rs)
        kept = sum(1 for r in rs if r.get(f'{iv}_handback_goal') == 'kept')
        print(f'  {iv.upper()}: Nav2 sent {total("late_auto_commands_issued")} non-zero commands '
              f'during manual control; robot received {total("robot_commands_from_auto")} of them, '
              f'{total("robot_commands_from_manual")} from the operator, '
              f'{total("robot_commands_from_unknown")} unknown')
        print(f'      Nav2 kept sending for, s: '
              f'{_min_max_mean(rs, f"{iv}_auto_active_after_request_s")}')
        print(f'      old goal still running at hand-back: {kept}/{len(rs)} | stop_time '
              f'{_min_max_mean(rs, f"{iv}_physical_stopping_time_s")}')
    for r in rs:
        if r.get('mission_success') is not True:
            print(f'  {r["trial_id"]}: FAIL - {r.get("scientific_failure_reason")}')


def print_manual_loss_summary(rs):
    if not rs:
        return
    n_ok = sum(1 for r in rs if r.get('safety_stop_success') is True)
    print(f'manual_loss: {n_ok}/{len(rs)} pass all checks')
    for label, column in (('last command to zero, s', 'manual_loss_command_response_s'),
                          ('last command to rest, s', 'manual_loss_total_stop_s'),
                          ('distance (odometry), m', 'post_failure_travel_distance_odom_m')):
        print(f'  {label}: {_min_max_mean(rs, column)}')
    for r in rs:
        if r.get('safety_stop_success') is not True:
            print(f'  {r["trial_id"]}: FAIL - {r.get("causal_failure_reason")}')


if __name__ == '__main__':
    main()
