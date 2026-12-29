#!/usr/bin/env python3
"""
Add the analysis result of each trial to trials_index_v2.csv.

A trial gets two results, kept in separate columns:

  runtime_status     whether run_experiment.py finished successfully. Written
                     by run_experiment_trials.sh and never changed here.
  scientific_status  whether the recording passes the checks in
                     analyse_experiment.py. Filled in by this script.

A run can finish and still fail the analysis, for example because the robot
touched a rock or because the timeout warning was never logged.

For a run that finished, the outcome is one of:
  PASS     the analysis passed; failure_reason is empty.
  FAIL     the analysis failed; failure_reason says why.
  UNKNOWN  the recording is missing ('event_trace_missing') or could not be
           read ('analysis_failed'). analysis_complete stays false and the row
           is tried again next time.
A run that did not finish is marked NOT_APPLICABLE and keeps its own reason.

Columns (INDEX_V2_HEADER):
    attempt_id, condition, trial_num, attempt_num,
    runtime_status,        SUCCESS | FAILED | TIMEOUT | LAUNCH_FAILED
    scientific_status,     PENDING | PASS | FAIL | UNKNOWN | NOT_APPLICABLE
    analysis_complete,     'true' | 'false'
    exit_code, failure_reason, raw_reason, event_csv, log_file, started_at

failure_reason is a short standard name and raw_reason is the full detail.

A file with different columns, such as the older trials_index.csv, is never
changed. No ROS installation is needed.

Usage:
  python3 reconcile_trial_index.py <trials_index_v2.csv>
    Updates every row that has not been analysed yet. It can be run as often as
    needed, because finished rows are skipped.
"""
import csv
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import analyse_experiment as ax  # noqa: E402

INDEX_V2_HEADER = [
    'attempt_id', 'condition', 'trial_num', 'attempt_num',
    'runtime_status', 'scientific_status', 'analysis_complete',
    'exit_code', 'failure_reason', 'raw_reason',
    'event_csv', 'log_file', 'started_at',
]

# Only attempts that ran to the end are analysed. The others may have no
# recording or an incomplete one, so they are marked NOT_APPLICABLE.
ANALYSABLE_RUNTIME_STATUSES = ('SUCCESS',)


class SchemaError(Exception):
    """The file does not have the expected columns."""


def validate_v2_header(header):
    return list(header) == INDEX_V2_HEADER


def versioned_sibling_path(path):
    """Suggest another file name when the requested one has different columns,
    for example trials_index.csv becomes trials_index_v2.csv. Never returns a
    file that already has content.
    """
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
    """Return (path, created_fresh), where path is safe to add rows to.

    - The file does not exist: use the requested path.
    - It exists with the right columns: use it.
    - It exists with other columns: leave it alone and use a new file name.
    Nothing is changed or deleted here.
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
    """Write to a temporary file and then swap it in, so that a crash cannot
    leave a half-written index.
    """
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
    """Turn the result of analyse_trial() into (scientific_status,
    failure_reason, raw_reason). The two reasons are empty unless the status is
    FAIL.
    """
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

    # The condition could not be read from the recording, and trying again
    # would not change that.
    return 'UNKNOWN', '', ''


def reconcile_row(row):
    """Update one row in place. Returns True if anything changed, which is used
    only for the summary.
    """
    if row.get('analysis_complete') == 'true':
        return False

    runtime_status = row.get('runtime_status', '')
    if runtime_status not in ANALYSABLE_RUNTIME_STATUSES:
        # The attempt did not run to the end, so there is nothing to analyse.
        # The reasons already recorded are kept.
        row['scientific_status'] = 'NOT_APPLICABLE'
        row['analysis_complete'] = 'true'
        return True

    event_csv = row.get('event_csv', '')
    if not event_csv or not os.path.exists(event_csv):
        # The recording is missing. This is not a failed trial, only one that
        # has not been analysed, so the status is UNKNOWN. analysis_complete
        # stays false and the row is tried again next time.
        row['scientific_status'] = 'UNKNOWN'
        row['analysis_complete'] = 'false'
        row['failure_reason'] = 'event_trace_missing'
        row['raw_reason'] = f'event_trace_missing: {event_csv or "(no event_csv path recorded)"}'
        return True

    try:
        result = ax.analyse_trial(event_csv)
    except Exception as exc:  # noqa: BLE001 (one bad recording must not stop the rest)
        sys.stderr.write(f'[reconcile] {row.get("attempt_id")}: analyser raised '
                          f'{type(exc).__name__}: {exc} -- leaving unreconciled\n')
        # The recording exists but the analysis could not process it. This gets
        # its own reason, separate from a missing recording.
        row['scientific_status'] = 'UNKNOWN'
        row['analysis_complete'] = 'false'
        row['failure_reason'] = 'analysis_failed'
        row['raw_reason'] = f'analysis_failed: {type(exc).__name__}: {exc}'
        return True

    status, failure_reason, raw_reason = scientific_verdict(result)
    row['scientific_status'] = status
    row['analysis_complete'] = 'true'
    # Replace any earlier reason. A row that reaches this point may still carry
    # 'event_trace_missing' or 'analysis_failed' from a previous pass, and that
    # no longer applies.
    row['failure_reason'] = failure_reason
    row['raw_reason'] = raw_reason
    return True


def reconcile_index(path):
    """Update every unfinished row in the file and save it. Raises SchemaError
    if the columns are not the expected ones. Returns the summary counts.
    """
    header, rows = read_index(path)
    if not validate_v2_header(header):
        raise SchemaError(
            f'{path} header does not match INDEX_V2_HEADER; refusing to '
            f'touch it. Expected {INDEX_V2_HEADER}, got {header}.')

    # Attempt IDs should be unique, so a duplicate points to a problem in
    # run_experiment_trials.sh. It is reported for someone to check. Each row
    # is matched to its own recording, so a duplicate cannot cause the wrong
    # row to be updated.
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
