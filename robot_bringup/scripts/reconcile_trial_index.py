#!/usr/bin/env python3
"""
reconcile_trial_index.py — runtime/scientific bookkeeping reconciliation for
trials_index_v2.csv (FINAL DATA-INDEX RECONCILIATION pass).

Motivation
----------
run_experiment_trials.sh records a trial's RUNTIME outcome the moment the
trial process exits (runtime_status=SUCCESS means "run_experiment.py exited
0" — i.e. every live, in-trial check it enforces passed). That is NOT the
same claim as "this trial is scientifically valid" — analyse_experiment.py's
OFFLINE causal-chain / collision-aware checks (auto_retention_proven(),
analyse_collision(), the 10-point Condition C chain, Condition B's
collision-aware success gate) can still find, after the fact, that a
runtime-SUCCESS trial should not count as a scientific pass (e.g.
timeout_not_observed, safety_zero_not_observed, invalid_event_order,
auto_retention_not_proven, robot_rock_collision, collision_sensor_unavailable
— see EXPERIMENT_PROTOCOL.md §8/§13).

Both verdicts are kept, permanently, as two separate columns
(runtime_status, scientific_status) — this script never overwrites
runtime_status. It only ever fills in scientific_status/analysis_complete
for rows the offline analyser has not yet reconciled, and only ever writes
failure_reason/raw_reason for a runtime_status=SUCCESS row (which are blank
to begin with on such a row -- a non-SUCCESS row's own runtime reason is
never touched, see ANALYSABLE_RUNTIME_STATUSES below).

A runtime-SUCCESS row can land in one of three final-or-provisional states,
each with its own failure_reason meaning:
  - analysis COMPLETED and PASSED: scientific_status=PASS, analysis_complete
    =true, failure_reason='' (cleared, even if a prior pass left a
    provisional note there -- see reconcile_row()).
  - analysis COMPLETED and FAILED: scientific_status=FAIL, analysis_complete
    =true, failure_reason=the offline scientific reason (e.g.
    timeout_not_observed, robot_rock_collision).
  - analysis could NOT be completed (event trace not on disk yet, or the
    analyser itself raised): scientific_status=UNKNOWN, analysis_complete
    =false (retryable on a later pass), failure_reason=a stable marker
    ('event_trace_missing' or 'analysis_failed') distinct from a genuine
    scientific failure reason, with the full detail in raw_reason. This
    state is always provisional: whatever the row ends up with once
    analysis_complete flips true (PASS/FAIL/UNKNOWN-uninterpretable)
    overwrites it outright, never appends to it.

This module has NO ROS imports (same discipline as analyse_experiment.py) —
it works purely from the CSV files already on disk, plus analyse_experiment
itself (also ROS-free) imported by file path.

Schema
------
trials_index_v2.csv columns (see INDEX_V2_HEADER):
    attempt_id, condition, trial_num, attempt_num,
    runtime_status,        SUCCESS | FAILED | TIMEOUT | LAUNCH_FAILED
    scientific_status,     PENDING | PASS | FAIL | UNKNOWN | NOT_APPLICABLE
    analysis_complete,     'true' | 'false'
    exit_code, failure_reason, raw_reason, event_csv, log_file, started_at

failure_reason / raw_reason semantics (unchanged column names, reconciled
meaning): if runtime_status != SUCCESS, these hold whatever
run_experiment_trials.sh's map_failure_reason() derived at trial-exit time,
exactly as before this pass. If runtime_status == SUCCESS and
scientific_status becomes FAIL, these are filled in with the offline
scientific failure reason (failure_reason = the stable-vocabulary primary
reason, raw_reason = the full untruncated detail, e.g. the complete
causal_chain fail-reason list for Condition C) -- a runtime-SUCCESS row's
failure_reason/raw_reason are otherwise blank, so this never clobbers a
runtime-time value with a different meaning.

Old-schema safety (blocker: "FINAL DATA-INDEX RECONCILIATION" item 5/6):
this script NEVER appends to or rewrites a CSV whose header does not
exactly match INDEX_V2_HEADER. See ensure_v2_index_path() / validate_v2_header().
The pre-existing trials_index.csv (schema:
attempt_id,condition,trial_num,attempt_num,status,exit_code,failure_reason,
raw_reason,event_csv,log_file,started_at -- Phase B1-fix3, no runtime/
scientific split) is a DIFFERENT, incompatible schema; it is left
completely untouched by this script and by run_experiment_trials.sh, which
now targets trials_index_v2.csv instead.

Usage:
  python3 reconcile_trial_index.py <trials_index_v2.csv>
    Reconciles every row with analysis_complete != 'true' in place
    (atomic rewrite: tmp file + os.replace). Safe to call after every
    single trial attempt -- already-reconciled rows are left untouched,
    so repeated calls over a growing index are idempotent and cheap.
"""
import csv
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import analyse_experiment as ax  # noqa: E402  (ROS-free, see module docstring)

INDEX_V2_HEADER = [
    'attempt_id', 'condition', 'trial_num', 'attempt_num',
    'runtime_status', 'scientific_status', 'analysis_complete',
    'exit_code', 'failure_reason', 'raw_reason',
    'event_csv', 'log_file', 'started_at',
]

# Runtime statuses for which an event trace is worth analysing at all. A
# LAUNCH_FAILED/TIMEOUT attempt may have no event_csv, or a truncated one
# that never reached a trial_start/trial_end pair -- there is nothing
# scientific to reconcile against a trial that never ran to completion at
# the runtime level, so these are marked NOT_APPLICABLE without ever
# invoking the offline analyser.
ANALYSABLE_RUNTIME_STATUSES = ('SUCCESS',)


class SchemaError(Exception):
    """Raised when a CSV's header does not match INDEX_V2_HEADER."""


def validate_v2_header(header):
    return list(header) == INDEX_V2_HEADER


def versioned_sibling_path(path):
    """trials_index.csv -> trials_index_v2.csv ; trials_index_v2.csv (if
    somehow already wrong-schema) -> trials_index_v2_v2.csv. Used only to
    SUGGEST a safe alternate path when the caller's requested path exists
    with an incompatible header -- never returns a path that already
    exists with content, so a fresh header can always be written there."""
    base, ext = os.path.splitext(path)
    candidate = f'{base}_v2{ext}'
    n = 2
    while os.path.exists(candidate):
        with open(candidate, newline='') as f:
            existing_header = next(csv.reader(f), [])
        if validate_v2_header(existing_header):
            return candidate
        n += 1
        candidate = f'{base}_v{n}{ext}'
    return candidate


def ensure_v2_index_path(requested_path):
    """Returns a path SAFE to create/append V2 rows to, and a boolean
    'created_fresh'. Never mutates or deletes anything.

    - path does not exist                      -> (requested_path, True)
    - path exists, header == INDEX_V2_HEADER    -> (requested_path, False)
    - path exists, header is anything else      -> (versioned sibling, ...)
      (item 5/6: old-schema index files are left completely untouched;
      a clearly versioned new file is used instead, per instruction to
      prefer a new file whenever there is any ambiguity)
    """
    if not os.path.exists(requested_path):
        return requested_path, True
    with open(requested_path, newline='') as f:
        header = next(csv.reader(f), [])
    if validate_v2_header(header):
        return requested_path, False
    safe_path = versioned_sibling_path(requested_path)
    sys.stderr.write(
        f'[reconcile] NOTE: {requested_path} has an incompatible/older '
        f'schema (header={header}); leaving it untouched and using '
        f'{safe_path} instead.\n')
    return safe_path, (not os.path.exists(safe_path))


def read_index(path):
    with open(path, newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = [dict(zip(header, r)) for r in reader]
    return header, rows


def write_index_atomic(path, rows, header=INDEX_V2_HEADER):
    """Atomic replace (tmp file + os.replace) -- same discipline as
    experiment_recorder.py's own atomic-write ethos: a crash mid-write
    must never leave trials_index_v2.csv truncated or half-written."""
    tmp_path = path + '.tmp'
    with open(tmp_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=header)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, '') for k in header})
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp_path, path)


def scientific_verdict(result):
    """result: analyse_experiment.analyse_trial()'s return dict.
    Returns (scientific_status, failure_reason, raw_reason).
    failure_reason/raw_reason are '' when scientific_status is not FAIL."""
    condition = result.get('condition')

    if condition == 'reference':
        ok = result.get('mission_success')
        if ok is True:
            return 'PASS', '', ''
        if ok is False:
            reason = result.get('reason') or 'unknown_failure'
            return 'FAIL', reason, reason
        return 'UNKNOWN', '', ''

    if condition == 'intervention':
        ok = result.get('mission_success')
        if ok is True:
            return 'PASS', '', ''
        if ok is False:
            reason = result.get('scientific_failure_reason') or 'unknown_failure'
            return 'FAIL', reason, reason
        return 'UNKNOWN', '', ''

    if condition == 'deadman':
        ok = result.get('safety_stop_success')
        if ok is True:
            return 'PASS', '', ''
        if ok is False:
            raw = result.get('causal_failure_reason') or 'unknown_criterion_not_true'
            primary = raw.split(',')[0]
            return 'FAIL', primary, raw
        return 'UNKNOWN', '', ''

    # condition not identified from the trial's own trial_start event --
    # nothing in analyse_experiment.py can classify this; not retryable.
    return 'UNKNOWN', '', ''


def reconcile_row(row):
    """Mutates `row` in place. Returns True if it changed anything (used
    only for the summary count -- write_index_atomic rewrites every row
    regardless, so a no-op reconcile is always safe to call repeatedly)."""
    if row.get('analysis_complete') == 'true':
        return False

    runtime_status = row.get('runtime_status', '')
    if runtime_status not in ANALYSABLE_RUNTIME_STATUSES:
        # item 3 corollary: a runtime FAIL/TIMEOUT/LAUNCH_FAILED trial
        # stays exactly that -- scientific analysis is not meaningful for
        # a trial that never completed at the runtime level, and its
        # existing runtime failure_reason/raw_reason are left untouched.
        row['scientific_status'] = 'NOT_APPLICABLE'
        row['analysis_complete'] = 'true'
        return True

    event_csv = row.get('event_csv', '')
    if not event_csv or not os.path.exists(event_csv):
        # Trace not on disk (yet, or ever). analysis_complete stays 'false'
        # so a later reconcile pass can retry once/if it appears -- this is
        # "analysis could not be completed" (item 5), not a scientific
        # verdict, so scientific_status is UNKNOWN rather than FAIL, but the
        # reason is still recorded (a stable marker distinct from the
        # scientific-failure vocabulary) so the index doesn't silently read
        # as "nothing wrong yet" while the trace is missing.
        row['scientific_status'] = 'UNKNOWN'
        row['analysis_complete'] = 'false'
        row['failure_reason'] = 'event_trace_missing'
        row['raw_reason'] = f'event_trace_missing: {event_csv or "(no event_csv path recorded)"}'
        return True

    try:
        result = ax.analyse_trial(event_csv)
    except Exception as exc:  # noqa: BLE001 -- one bad trace must not abort the whole index
        sys.stderr.write(f'[reconcile] {row.get("attempt_id")}: analyser raised '
                          f'{type(exc).__name__}: {exc} -- leaving unreconciled\n')
        # Same "could not complete" case as above (item 5), but the trace
        # DOES exist and the analyser was actually invoked and failed on
        # it -- a different, more concrete situation than "not written
        # yet", so it gets its own stable reason.
        row['scientific_status'] = 'UNKNOWN'
        row['analysis_complete'] = 'false'
        row['failure_reason'] = 'analysis_failed'
        row['raw_reason'] = f'analysis_failed: {type(exc).__name__}: {exc}'
        return True

    status, failure_reason, raw_reason = scientific_verdict(result)
    row['scientific_status'] = status
    row['analysis_complete'] = 'true'
    # Always OVERWRITE failure_reason/raw_reason with this pass's result,
    # never append: the only way a row reaches this point with something
    # already in those columns is a previous pass leaving a PROVISIONAL
    # 'event_trace_missing'/'analysis_failed' note (analysis_complete was
    # 'false', hence not caught by the early-return guard at the top of
    # this function) -- a stale provisional note must never survive
    # alongside, or worse concatenated onto, a now-definitive verdict
    # (including a bare PASS, whose failure_reason is '' and must end up
    # that way even if the row previously read 'event_trace_missing').
    row['failure_reason'] = failure_reason
    row['raw_reason'] = raw_reason
    return True


def reconcile_index(path):
    """Validates `path`'s header (raises SchemaError rather than touching
    an incompatible file), reconciles every not-yet-complete row, and
    rewrites the file atomically. Returns a dict of summary counts."""
    header, rows = read_index(path)
    if not validate_v2_header(header):
        raise SchemaError(
            f'{path} header does not match INDEX_V2_HEADER; refusing to '
            f'touch it. Expected {INDEX_V2_HEADER}, got {header}.')

    # Row identification (item 7): reconcile_row() already keys strictly off
    # each row's OWN event_csv field, never "the last row" or any other
    # positional guess, so a duplicate attempt_id cannot make this function
    # update the wrong row. This is a belt-and-suspenders surfacing of that
    # situation, not a correctness dependency -- if it ever legitimately
    # fires (it shouldn't: run_experiment_trials.sh's attempt_id is
    # <condition>_<trial_num>_att<attempt_num>, unique per attempt), it says
    # something upstream produced a duplicate, worth a human's attention.
    seen_at = {}
    for i, row in enumerate(rows):
        aid = row.get('attempt_id')
        if aid in seen_at:
            sys.stderr.write(
                f'[reconcile] WARNING: duplicate attempt_id {aid!r} at rows '
                f'{seen_at[aid]} and {i} -- each is still reconciled '
                f'independently against its own event_csv, not merged.\n')
        else:
            seen_at[aid] = i

    changed = 0
    counts = {'PASS': 0, 'FAIL': 0, 'UNKNOWN': 0, 'NOT_APPLICABLE': 0, 'PENDING': 0}
    for row in rows:
        if reconcile_row(row):
            changed += 1
    for row in rows:
        counts[row.get('scientific_status') or 'PENDING'] = \
            counts.get(row.get('scientific_status') or 'PENDING', 0) + 1

    write_index_atomic(path, rows)
    return {'total_rows': len(rows), 'rows_changed_this_pass': changed, **counts}


def main():
    if len(sys.argv) != 2:
        sys.stderr.write('Usage: python3 reconcile_trial_index.py <trials_index_v2.csv>\n')
        sys.exit(2)
    path = sys.argv[1]
    if not os.path.exists(path):
        sys.stderr.write(f'[reconcile] {path} does not exist -- nothing to reconcile.\n')
        sys.exit(0)
    try:
        summary = reconcile_index(path)
    except SchemaError as exc:
        sys.stderr.write(f'[reconcile] SCHEMA REJECTED: {exc}\n')
        sys.exit(2)
    print(f'[reconcile] {path}: {summary}')


if __name__ == '__main__':
    main()
