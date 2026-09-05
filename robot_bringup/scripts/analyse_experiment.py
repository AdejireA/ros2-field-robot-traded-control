#!/usr/bin/env python3
"""
analyse_experiment.py — new-schema analysis for the Phase B experiment.

Reads the raw event-trace CSVs written by experiment_recorder.py
(experiment_output/**/events/*.csv — schema: sample_id, sim_t, wall_t,
topic, field, value, header_stamp, frame_id, child_frame_id) and derives
the metrics defined in EXPERIMENT_PROTOCOL.md, SEPARATELY per condition —
never collapsed into one "stop latency"; both linear AND angular
stopped/moving thresholds are used throughout. Does NOT touch
analyse_trials.py, trial_results/, or analysis_output/ — all historical,
frozen.

Phase B1-fix2 (second independent review) corrections baked in here:
  - AUTO->MANUAL / MANUAL->AUTO timing is anchored to the FIRST raw /mode
    publication requesting the mode (not the later, polling-delayed
    "confirmed" event) -- see t_manual_request / t_auto_request below.
  - MANUAL->AUTO command resume is read from the FINAL /cmd_vel topic, never
    from /cmd_vel_auto (which can keep publishing while arbitration is still
    in MANUAL and simply not being forwarded).
  - Manual bypass duration comes from the explicit teleop_start/teleop_done
    /experiment/event markers, not a mode-request-to-mode-request span.
  - Condition C's t_loss is the timestamp of the LAST /cmd_vel_auto message
    before CONFIRMED gate closure (not the confirmation event's own
    timestamp) -- see t_last_auto_before_close.
  - Condition C success is now a 10-point CAUSAL chain
    (analyse_condition_c's `safety_stop_success` + `causal_failure_reason`),
    not "the robot happened to stop".
  - Contact interpretation distinguishes collision_sensor_available from
    robot_rock_collision. RUNTIME CONDITION B READINESS FIX (2026-09-05):
    the gz-sim Harmonic contact sensor is event-driven (no empty
    heartbeat), so "sensor chain up" is now read from the recorder's
    explicit /contact/obstacle_rock sensor_chain_publishers rows, not from
    the presence of empty n_points=0 rows. A Contacts message means only
    that a physical contact occurred. A trace with no contact rows at all
    is still 'unknown', never silently "no collision".

This offline script deliberately has NO ROS imports (it never needs a
sourced ROS environment) — it works purely from the CSV files
experiment_recorder.py already wrote.

Usage:
  python3 analyse_experiment.py <experiment_output_dir> [--out <dir>]
"""
import argparse
import csv
import glob
import math
import os
from collections import defaultdict

THETA_CMD = 0.01               # commanded-value "zero" threshold (unchanged from the historical experiment)
THETA_LIN_STOPPED = 0.02       # m/s — provisional pending pilot P1
THETA_ANG_STOPPED = 0.05       # rad/s — provisional pending pilot P1
THETA_LIN_MOVING = 0.03        # m/s
THETA_ANG_MOVING = 0.06        # rad/s
STOP_DEBOUNCE_SAMPLES = 4
DEADMAN_TIMEOUT_FLOOR_S = 0.45   # below this, a stop cannot be the 0.5s AUTO_TIMEOUT branch
ROBOT_COLLISION_KEYWORDS = ('turtlebot3', 'waffle', 'base_footprint', 'base_link', 'base_scan', 'wheel')


# ── Raw-CSV plumbing ────────────────────────────────────────────────────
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
    """topic's rows -> [{'sim_t':.., 'sample_id':.., field:value, ...}, ...],
    time-ordered, one dict per sample_id (atomicity — every row sharing a
    sample_id came from the same source message)."""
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
    """Pulls 'key=value' out of a space-separated /experiment/event value
    string, e.g. 'intervention_trigger distance=1.234 ...' -> '1.234'.
    Only correct for single-token (no-space) values."""
    for tok in text.split():
        if tok.startswith(key + '='):
            return tok.split('=', 1)[1]
    return None


def parse_kv_to_end(text, key):
    """Like parse_kv, but for a field whose value is the REST OF THE STRING
    and may itself contain spaces/commas/parens (e.g. run_experiment.py's
    'teleop_done result=done timeout (fallback timeouts: X,Y)' — the value
    is everything after 'result=', not just the first token). parse_kv would
    silently truncate this to 'done'."""
    marker = key + '='
    idx = text.find(marker)
    if idx == -1:
        return None
    return text[idx + len(marker):]


def nearest_pose(pose_samples, t):
    """pose_samples: group_by_sample(rows, '/pose_map') output. Returns the
    (x, y) of the sample nearest in time to t (first at-or-after t if one
    exists, else the last sample before t)."""
    if not pose_samples:
        return None
    after = [d for d in pose_samples if d['sim_t'] >= t]
    d = after[0] if after else pose_samples[-1]
    if 'pos_x' not in d or 'pos_y' not in d:
        return None
    return float(d['pos_x']), float(d['pos_y'])


def debounced_stop_time(odom_samples, t0, debounce=STOP_DEBOUNCE_SAMPLES):
    """First sim_t at/after t0 where BOTH |lin_x| and |ang_z| stay under
    their stopped thresholds for `debounce` consecutive /odom samples."""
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
    """Last /odom sample strictly before t0 -- 'was the robot moving right
    before the event' (item 13, criterion #1)."""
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
    """First raw /mode (or /current_mode) sample equal to `value`, strictly
    after after_t. Using the RAW TOPIC trace (not a derived /experiment/event
    line) as the authoritative timestamp, per the second independent
    review — an event that says "I sent it" is not the same evidence as the
    topic actually carrying it."""
    for d in mode_samples:
        if d['sim_t'] > after_t and d.get('data') == value:
            return d['sim_t']
    return None


def nearest_sample_at_or_before(samples, t):
    before = [d for d in samples if d['sim_t'] <= t]
    return before[-1] if before else None


def nearest_sample_at_or_after(samples, t):
    after = [d for d in samples if d['sim_t'] >= t]
    return after[0] if after else None


def auto_retention_proven(mode_requests, current_mode_samples, t_start, t_end):
    """Positive-evidence AUTO-retention check (Phase B1-fix3 blocker #2).
    /current_mode is only ~1 Hz -- a window with zero samples in it must
    NEVER be treated as proof of anything (the old mode_holds_between()
    vacuously returned True on an empty window). Returns True only when
    ALL of the following hold; 'unknown' (never silently True) if there is
    not enough positive evidence:

      A. the nearest /current_mode sample AT OR BEFORE t_start is 'auto'
         (positive evidence AUTO was actually in effect at/just before the
         window opened -- not merely "nothing said otherwise")
      B. no raw /mode REQUEST for a non-auto mode lands in (t_start, t_end]
      C. no /current_mode SAMPLE within (t_start, t_end] contradicts auto
      D. the nearest /current_mode sample AT OR AFTER t_end (if any) is
         also consistent with auto
    """
    before = nearest_sample_at_or_before(current_mode_samples, t_start)
    if before is None or before.get('data') != 'auto':
        return 'unknown'
    for d in mode_requests:
        if t_start < d['sim_t'] <= t_end and d.get('data') != 'auto':
            return False
    within = [d for d in current_mode_samples if t_start < d['sim_t'] <= t_end]
    for d in within:
        if d.get('data') != 'auto':
            return False
    after = nearest_sample_at_or_after(current_mode_samples, t_end)
    if after is not None and after.get('data') != 'auto':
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
        # RUNTIME EVENT-TRACE FIX (2026-09-05): explicit, diagnostic fallback.
        # trial_start is a one-shot /experiment/event message; before the
        # recorder-discovery handshake in run_experiment.py it could be lost
        # to a DDS startup race, leaving a trace with trial_end but no
        # trial_start (this function returned condition=None -> UNKNOWN, no
        # metrics). trial_end is emitted from run_experiment.py's finally:
        # block, carries the SAME condition= field, and is published seconds
        # later with discovery long complete, so it is a sound secondary
        # source for the CONDITION LABEL ONLY. This is NOT inference from the
        # filename -- it is the same authoritative field read from a sibling
        # event on the same topic -- and condition_source flags it loudly
        # ('trial_end_fallback') rather than applying it silently.
        condition = parse_kv(end[-1]['value'], 'condition')
        if condition is not None:
            condition_source = 'trial_end_fallback'
    return condition, outcome, reason, condition_source


def waypoint_events(rows):
    starts = events(rows, '/experiment/event', value_prefix='waypoint_start')
    ends = events(rows, '/experiment/event', value_prefix='waypoint_end')
    return starts, ends


# ── Condition A ──────────────────────────────────────────────────────────
def analyse_condition_a(rows, result):
    starts, ends = waypoint_events(rows)
    n_succ = sum(1 for e in ends if 'status=SUCCEEDED' in e['value'])
    result['waypoint_success_count'] = n_succ
    result['waypoint_total_count'] = len(ends)
    if starts and ends:
        result['mission_completion_time_s'] = round(ends[-1]['sim_t'] - starts[0]['sim_t'], 4)
    result['mission_success'] = (result.get('outcome') == 'SUCCESS')


# ── Condition B ──────────────────────────────────────────────────────────
def analyse_condition_b(rows, result):
    odom = group_by_sample(rows, '/odom')
    pose_map = group_by_sample(rows, '/pose_map')
    cmd_vel = group_by_sample(rows, '/cmd_vel')             # FINAL output — see blocker #5
    mode_topic = group_by_sample(rows, '/mode')              # raw requests — see blocker #4/#5
    starts, ends = waypoint_events(rows)

    # blocker #7: intervention distance, straight from the trigger event.
    trig = events(rows, '/experiment/event', value_prefix='intervention_trigger')
    if trig:
        d = parse_kv(trig[0]['value'], 'distance')
        if d is not None:
            result['intervention_distance_m'] = round(float(d), 4)

    # blocker #4: t_manual_request = first RAW /mode publication requesting
    # 'manual' (not the later mode_confirmed event).
    t_manual_request = first_mode_value(mode_topic, 'manual')
    manual_confirmed_evt = events(rows, '/experiment/event', value_prefix='mode_confirmed manual')
    if manual_confirmed_evt:
        result['t_manual_confirmed_s'] = round(manual_confirmed_evt[0]['sim_t'], 4)

    if t_manual_request is not None:
        result['t_manual_request_s'] = round(t_manual_request, 4)

        t_manual_output_response = first_twist_below(cmd_vel, t_manual_request)
        if t_manual_output_response is not None:
            result['auto_to_manual_command_response_s'] = round(
                t_manual_output_response - t_manual_request, 4)

        t_phys_stop = debounced_stop_time(odom, t_manual_request)
        if t_phys_stop is not None:
            result['physical_stopping_time_s'] = round(t_phys_stop - t_manual_request, 4)
            p0 = nearest_pose(pose_map, t_manual_request)
            p1 = nearest_pose(pose_map, t_phys_stop)
            if p0 and p1:
                result['physical_stopping_distance_m'] = round(math.hypot(p1[0] - p0[0], p1[1] - p0[1]), 4)

        # blocker #5: t_auto_request = first RAW /mode 'auto' AFTER the
        # manual request (skips the initial 'auto' sent at trial start).
        t_auto_request = first_mode_value(mode_topic, 'auto', after_t=t_manual_request)
        auto_confirmed_evt = [e for e in events(rows, '/experiment/event', value_prefix='mode_confirmed auto')
                               if e['sim_t'] > t_manual_request]
        if auto_confirmed_evt:
            result['t_auto_confirmed_s'] = round(auto_confirmed_evt[0]['sim_t'], 4)

        if t_auto_request is not None:
            result['t_auto_request_s'] = round(t_auto_request, 4)

            # blocker #6: manual manoeuvre duration from explicit scripted-
            # teleop markers, not the mode-request span.
            teleop_start = events(rows, '/experiment/event', value_prefix='teleop_start')
            teleop_done = events(rows, '/experiment/event', value_prefix='teleop_done')
            if teleop_start and teleop_done:
                result['manual_manoeuvre_duration_s'] = round(
                    teleop_done[-1]['sim_t'] - teleop_start[0]['sim_t'], 4)
                result['teleop_done_result'] = (parse_kv_to_end(teleop_done[-1]['value'], 'result')
                                                 or teleop_done[-1]['value'])
            phase_events = events(rows, '/teleop_sequence/phase')
            result['teleop_phase_marker_count'] = len(phase_events)

            # blocker #5: resume command measured from the FINAL /cmd_vel,
            # never /cmd_vel_auto (which can keep publishing under MANUAL).
            t_resume_cmd = first_twist_above(cmd_vel, t_auto_request)
            if t_resume_cmd is not None:
                result['manual_to_auto_command_response_s'] = round(t_resume_cmd - t_auto_request, 4)

            t_resume_motion = first_moving_time(odom, t_auto_request)
            if t_resume_motion is not None:
                result['motion_resume_latency_s'] = round(t_resume_motion - t_auto_request, 4)

            succeeded_after = [e for e in ends if e['sim_t'] >= t_auto_request and 'status=SUCCEEDED' in e['value']]
            if succeeded_after:
                result['mission_recovery_time_s'] = round(succeeded_after[-1]['sim_t'] - t_auto_request, 4)

    if starts and ends:
        result['mission_completion_time_s'] = round(ends[-1]['sim_t'] - starts[0]['sim_t'], 4)

    # blocker #15: distinguish "no sensor" from "no collision".
    analyse_collision(rows, result)

    # Phase B1-fix3 (blocker #4): Condition B's SCIENTIFIC success requires
    # ALL of: collision sensor available, robot_rock_collision is False,
    # scripted bypass + manual return-to-centre completed, AUTO restored,
    # autonomous recovery succeeded, mission completed. Reaching the final
    # waypoint is NOT sufficient by itself if the robot hit the rock along
    # the way -- a run_experiment.py outcome=SUCCESS does not by itself mean
    # scientific success here (unlike Condition A/C, where it does).
    runner_ok = (result.get('outcome') == 'SUCCESS')
    sensor_avail = result.get('collision_sensor_available')
    collided = result.get('robot_rock_collision')

    if sensor_avail is not True:
        result['mission_success'] = False
        result['scientific_failure_reason'] = 'collision_sensor_unavailable'
    elif collided is True:
        result['mission_success'] = False
        result['scientific_failure_reason'] = 'robot_rock_collision'
    elif not runner_ok:
        result['mission_success'] = False
        result['scientific_failure_reason'] = classify_condition_b_failure(
            result.get('reason') or '', result.get('teleop_done_result'))
    else:
        result['mission_success'] = True


def classify_condition_b_failure(reason, teleop_done_result):
    """Maps a run_experiment.py FAIL reason (or the teleop_sequence result,
    for finer detail) onto the stable trials_index.csv vocabulary (blocker
    #7). Never discards the raw reason -- it stays in `reason`/`teleop_done_result`
    as separate fields; this is only the coarse, stable bucket."""
    if reason.startswith('teleop_sequence_'):
        RECENTRE_PHASES = ('TURN_TO_CENTRE', 'ADVANCE_TO_CENTRE', 'REALIGN_NORTH')
        if teleop_done_result and any(p in teleop_done_result for p in RECENTRE_PHASES):
            return 'manual_recentre_failed'
        return 'manual_bypass_failed'
    if reason.startswith('resume_'):
        return 'auto_recovery_failed'
    if reason.startswith('waypoint_'):
        return 'navigation_failed'
    return reason or 'unknown_failure'


def _safe_int(text, default=0):
    try:
        return int(float(text))
    except (TypeError, ValueError):
        return default


def analyse_collision(rows, result):
    contact_rows = events(rows, '/contact/obstacle_rock')

    # RUNTIME CONDITION B READINESS FIX (2026-09-05): the gz-sim Harmonic
    # contact sensor is event-driven -- an untouched but correctly-spawned
    # rock emits NO Contacts messages, so "no contact rows" no longer means
    # "sensor never came up". The recorder now writes explicit
    # sensor_chain_publishers rows (1 Hz, change-only): >=1 => the
    # contact_bridge / gz-sensor chain was live at that time.
    chain_rows = [r for r in contact_rows if r['field'] == 'sensor_chain_publishers']
    chain_ever_up = any(_safe_int(r['value']) >= 1 for r in chain_rows)
    pairs_rows = [r for r in contact_rows if r['field'] == 'pairs']

    if chain_rows:
        result['collision_sensor_available'] = bool(chain_ever_up)
    elif contact_rows:
        # Older trace: has contact rows but no chain marker. Any contact row
        # existing at all still implies the chain was up when it was written.
        result['collision_sensor_available'] = True
    else:
        # No rows at all -- an older trace predating this instrumentation,
        # or a trial where the chain genuinely never came up. NOT the same
        # as "observed, no collision".
        result['collision_sensor_available'] = 'unknown'
        result['robot_rock_collision'] = 'unknown'
        return

    if result['collision_sensor_available'] is not True:
        # chain marker present but never showed a publisher -> cannot speak
        # to whether a collision occurred.
        result['robot_rock_collision'] = 'unknown'
        return

    robot_rock = False
    n_pairs_total = 0
    for r in pairs_rows:
        # Phase B1-fix3 (blocker #3): a single message can report MULTIPLE
        # contacts, recorded as "rock~ground;rock~robot" — split on ';'
        # first, THEN split each individual pair on '~'. The old code split
        # the whole string once on '~', so "rock~ground;rock~robot" became
        # names=['rock', 'ground;rock', 'robot'] and was silently discarded
        # (len(names) != 2) or, worse, could misparse a robot-identifying
        # second pair as part of the first.
        for pair in r['value'].split(';'):
            names = pair.split('~')
            if len(names) != 2:
                continue
            n_pairs_total += 1
            a, b = names[0].strip().lower(), names[1].strip().lower()
            if 'obstacle_rock' not in a and 'obstacle_rock' not in b:
                continue  # e.g. rock~ground -- not a robot collision
            other = b if 'obstacle_rock' in a else a
            if any(k in other for k in ROBOT_COLLISION_KEYWORDS):
                robot_rock = True
    result['robot_rock_collision'] = robot_rock
    result['contact_pair_events_recorded'] = n_pairs_total


# ── Condition C ──────────────────────────────────────────────────────────
def analyse_condition_c(rows, result):
    odom = group_by_sample(rows, '/odom')
    pose_map = group_by_sample(rows, '/pose_map')
    cmd_vel = group_by_sample(rows, '/cmd_vel')               # FINAL output
    cmd_vel_auto = group_by_sample(rows, '/cmd_vel_auto')
    current_mode = group_by_sample(rows, '/current_mode')

    requested = events(rows, '/experiment/event', value_prefix='gate_close_requested')
    confirmed = events(rows, '/experiment/event', value_prefix='gate_close_confirmed')
    warn = [r for r in events(rows, '/rosout', field='arbitration_node')
            if 'No /cmd_vel_auto received' in r['value']]

    chain_ok = []      # list of (criterion, bool_or_'unknown')
    fail_reasons = []

    if requested:
        result['t_gate_close_requested_s'] = round(requested[0]['sim_t'], 4)

    if not confirmed:
        result['safety_stop_success'] = False
        result['causal_failure_reason'] = result.get('reason') or 'gate_close_not_confirmed'
        return
    t_confirmed = confirmed[0]['sim_t']
    result['t_gate_close_confirmed_s'] = round(t_confirmed, 4)

    # blocker #8: t_loss = timestamp of the LAST /cmd_vel_auto message
    # BEFORE confirmed closure (from the raw topic trace), not the
    # confirmation event's own timestamp.
    t_last_auto = last_twist_before(cmd_vel_auto, t_confirmed)
    if t_last_auto is None:
        # Fall back to the value run_experiment.py already logged in the
        # gate_close_confirmed event, if the raw topic trace is unavailable.
        parsed = parse_kv(confirmed[0]['value'], 'last_auto_cmd_sim_t')
        t_last_auto = float(parsed) if parsed not in (None, 'none') else None
    if t_last_auto is None:
        result['safety_stop_success'] = False
        result['causal_failure_reason'] = 'no_cmd_vel_auto_before_close'
        return
    t_loss = t_last_auto
    result['t_loss_s'] = round(t_loss, 4)

    # criterion 4 (blocker #6): no /cmd_vel_auto AFTER confirmed closure.
    leaked = any_twist_after(cmd_vel_auto, t_confirmed) or result.get('reason') == 'gate_leak_after_close'
    chain_ok.append(('no_leak_after_close', not leaked))
    if leaked:
        fail_reasons.append('gate_leak_after_close')

    # criterion 1: robot moving before failure.
    speed = speed_just_before(odom, t_loss)
    moving_before = (speed is not None and
                      (abs(speed[0]) > THETA_LIN_MOVING or abs(speed[1]) > THETA_ANG_MOVING))
    chain_ok.append(('moving_before_failure', moving_before))
    if not moving_before:
        fail_reasons.append('not_moving_before_failure')

    # criterion 2: freshness at injection, from run_experiment's own
    # pre_gate_state event (already enforced live; re-asserted here).
    pre_gate = events(rows, '/experiment/event', value_prefix='pre_gate_state')
    fresh_ok = 'unknown'
    if pre_gate:
        age = parse_kv(pre_gate[0]['value'], 'last_auto_cmd_age_s')
        nz = parse_kv(pre_gate[0]['value'], 'last_auto_nonzero')
        if age is not None:
            result['command_age_at_injection_s'] = round(float(age), 4)
            fresh_ok = float(age) < 0.2 and nz == 'True'
    chain_ok.append(('command_fresh_and_nonzero_at_injection', fresh_ok))

    # criterion 5: mode remained AUTO from loss to physical stop (computed below).
    # criterion 6: timeout evidence.
    later_warns = sorted(r['sim_t'] for r in warn if r['sim_t'] >= t_loss)
    t_timeout_event = later_warns[0] if later_warns else None
    chain_ok.append(('timeout_evidence_observed', t_timeout_event is not None))
    if t_timeout_event is not None:
        result['t_timeout_event_s'] = round(t_timeout_event, 4)
    else:
        fail_reasons.append('timeout_not_observed')

    # criterion 7: final /cmd_vel safety zero after the timeout event.
    search_from = t_timeout_event if t_timeout_event is not None else t_loss
    t_safety_zero = first_twist_below(cmd_vel, search_from)
    zero_after_loss = t_safety_zero is not None and t_safety_zero > t_loss
    chain_ok.append(('safety_zero_observed', zero_after_loss))
    if not zero_after_loss:
        fail_reasons.append('safety_zero_not_observed')
    if t_safety_zero is not None:
        result['t_safety_zero_s'] = round(t_safety_zero, 4)
        result['deadman_command_response_s'] = round(t_safety_zero - t_loss, 4)
        # Still reported for continuity with the historical/earlier metric name.
        result['deadman_response_time_s'] = result['deadman_command_response_s']
        result['deadman_timeout_branch_confirmed'] = (
            result['deadman_command_response_s'] >= DEADMAN_TIMEOUT_FLOOR_S)

    # criterion 8: physical stop AFTER the safety zero (not merely after loss).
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

    # criterion 5 (blocker #1/#2): AUTO-retention from t_loss to the physical
    # stop, from POSITIVE multi-source evidence (auto_retention_proven) --
    # never vacuously True just because no /current_mode sample happened to
    # fall in the window. A runtime deadman_not_in_auto verdict (the
    # injection itself did not happen while AUTO) short-circuits straight to
    # False; otherwise re-derive independently from the raw trace.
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

    # criterion 9: event ordering valid.
    order_ok = True
    if t_timeout_event is not None and t_safety_zero is not None:
        order_ok = order_ok and (t_loss <= t_timeout_event <= t_safety_zero)
    if t_safety_zero is not None and t_physical_stop is not None:
        order_ok = order_ok and (t_loss < t_safety_zero <= t_physical_stop)
    chain_ok.append(('event_ordering_valid', order_ok))
    if not order_ok:
        fail_reasons.append('invalid_event_order')

    # criterion 10: Nav2 cancelled only after measurement (blocker #13-#10) —
    # verified from the trace via the explicit marker run_experiment.py logs
    # immediately before nav.cancelTask(), rather than trusted from code
    # structure alone.
    cancel_evt = events(rows, '/experiment/event', value_prefix='post_measurement_nav2_cancel_requested')
    cancel_ok = 'unknown'
    if cancel_evt and t_physical_stop is not None:
        cancel_ok = cancel_evt[0]['sim_t'] >= t_physical_stop
    elif cancel_evt and t_physical_stop is None:
        cancel_ok = False  # cancel happened but we never confirmed a stop first
    chain_ok.append(('nav2_cancelled_after_measurement', cancel_ok))
    if cancel_ok is False:
        fail_reasons.append('nav2_cancelled_before_measurement_complete')

    # criteria 3, 4 already covered (gate confirmed to get here; leak above).
    chain_ok.append(('gate_close_confirmed', True))

    result['causal_chain'] = ';'.join(f'{name}={val}' for name, val in chain_ok)
    all_true = all(v is True for _, v in chain_ok)
    result['safety_stop_success'] = all_true
    if not all_true:
        result['causal_failure_reason'] = ','.join(fail_reasons) if fail_reasons else 'unknown_criterion_not_true'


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
              f'(EXPERIMENT_PROTOCOL.md / analyse_condition_c)')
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
        n_avail = sum(1 for r in intervention if r.get('collision_sensor_available') is True)
        n_hit = sum(1 for r in intervention if r.get('robot_rock_collision') is True)
        n_unknown = sum(1 for r in intervention if r.get('collision_sensor_available') == 'unknown')
        print(f'intervention: collision sensor available in {n_avail}/{len(intervention)} trials '
              f'({n_unknown} unknown — no contact rows recorded); '
              f'robot-rock collision confirmed in {n_hit}')


if __name__ == '__main__':
    main()
