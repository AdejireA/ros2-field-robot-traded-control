#!/usr/bin/env python3
"""
test_reconcile_trial_index.py — synthetic smoke test for
reconcile_trial_index.py (FINAL DATA-INDEX RECONCILIATION pass).

Hand-builds event-trace CSVs in the same flat schema experiment_recorder.py
writes (sample_id, sim_t, wall_t, topic, field, value, header_stamp,
frame_id, child_frame_id) — exactly the offline-testing methodology already
used for analyse_experiment.py (no ROS runtime involved; see
PROJECT_JOURNEY.md). NOT a pilot or trial run.

Covers the six cases (A-F) the FINAL DATA-INDEX RECONCILIATION instruction
asks for by name:
  A. runtime SUCCESS + scientific SUCCESS -> final scientific_status PASS.
  B. runtime SUCCESS + scientific FAIL(timeout_not_observed) ->
     runtime_status stays SUCCESS, scientific_status becomes FAIL, the
     failure reason is preserved.
  C. runtime SUCCESS + analysis cannot complete (event trace missing, or
     the analyser itself raises on a malformed trace) -> scientific_status
     UNKNOWN, analysis_complete false, both sub-cases distinguishable via
     failure_reason ('event_trace_missing' vs 'analysis_failed'); a PASS
     verdict that arrives on a later pass clears that provisional reason.
  D. runtime FAIL(navigation_failed) -> the runtime failure_reason is
     preserved untouched, and the offline analyser is never invoked
     (scientific_status=NOT_APPLICABLE).
  E. an old-schema index is rejected/versioned safely -- never mutated.
  F. the correct row is reconciled when multiple attempts of the same
     trial exist -- no cross-contamination between attempt_num rows.

Run directly:  python3 test_reconcile_trial_index.py
Exit code 0 iff every case passes.
"""
import csv
import os
import shutil
import sys
import tempfile

_SCRIPTS = os.path.normpath(os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
if _SCRIPTS not in sys.path:
    sys.path.insert(0, _SCRIPTS)
import reconcile_trial_index as rti  # noqa: E402

FAILED = []


def check(label, condition):
    status = 'PASS' if condition else 'FAIL'
    print(f'[{status}] {label}')
    if not condition:
        FAILED.append(label)


def write_csv(path, rows):
    header = ['sample_id', 'sim_t', 'wall_t', 'topic', 'field', 'value',
              'header_stamp', 'frame_id', 'child_frame_id']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=header)
        w.writeheader()
        for r in rows:
            row = {k: '' for k in header}
            row.update(r)
            w.writerow(row)


def ev(sid, t, topic, field, value):
    return {'sample_id': sid, 'sim_t': t, 'wall_t': t, 'topic': topic,
            'field': field, 'value': value}


def build_deadman_trace_timeout_not_observed(path):
    """Condition C: causal chain fails ONLY on 'timeout_evidence_observed'
    (no /rosout warning row present) -- every other criterion engineered
    to pass, so the resulting causal_failure_reason is unambiguously just
    'timeout_not_observed'."""
    rows = []
    rows += [
        ev(1, 0.0, '/experiment/event', 'value', 'trial_start condition=deadman'),
        ev(2, 0.0, '/mode', 'data', 'auto'),
        ev(3, 0.0, '/current_mode', 'data', 'auto'),
        ev(4, 4.9, '/odom', 'lin_x', '0.30'),
        ev(4, 4.9, '/odom', 'ang_z', '0.00'),
        ev(5, 4.98, '/cmd_vel_auto', 'linear_x', '0.30'),
        ev(5, 4.98, '/cmd_vel_auto', 'angular_z', '0.00'),
        ev(6, 5.0, '/experiment/event', 'value', 'gate_close_requested'),
        ev(7, 5.0, '/experiment/event', 'value',
           'pre_gate_state last_auto_cmd_age_s=0.05 last_auto_nonzero=True'),
        ev(8, 5.05, '/experiment/event', 'value',
           'gate_close_confirmed last_auto_cmd_sim_t=4.98 mode=auto'),
        # deliberately NO /rosout arbitration_node "No /cmd_vel_auto received" row
        ev(9, 5.5, '/cmd_vel', 'linear_x', '0.00'),
        ev(9, 5.5, '/cmd_vel', 'angular_z', '0.00'),
        ev(10, 5.6, '/odom', 'lin_x', '0.00'), ev(10, 5.6, '/odom', 'ang_z', '0.00'),
        ev(11, 5.7, '/odom', 'lin_x', '0.00'), ev(11, 5.7, '/odom', 'ang_z', '0.00'),
        ev(12, 5.8, '/odom', 'lin_x', '0.00'), ev(12, 5.8, '/odom', 'ang_z', '0.00'),
        ev(13, 5.9, '/odom', 'lin_x', '0.00'), ev(13, 5.9, '/odom', 'ang_z', '0.00'),
        ev(14, 6.0, '/experiment/event', 'value', 'trial_end outcome=SUCCESS reason='),
    ]
    write_csv(path, rows)


def build_reference_trace_pass(path):
    # MISSION EXTENSION (2026-09-06): a passing Condition A trace now also
    # needs C4 completion + RTH (final `home` waypoint + `home_reached`
    # within tolerance) -- analyse_condition_a requires all of these.
    rows = [
        ev(1, 0.0, '/experiment/event', 'value', 'trial_start condition=reference'),
        ev(2, 0.0, '/experiment/event', 'value', 'waypoint_start label=corridor1_join'),
        ev(3, 10.0, '/experiment/event', 'value',
           'waypoint_end corridor1_join status=SUCCEEDED'),
        ev(4, 40.0, '/experiment/event', 'value',
           'waypoint_end corridor4_south_finish status=SUCCEEDED'),
        ev(5, 55.0, '/experiment/event', 'value',
           'waypoint_end home status=SUCCEEDED'),
        ev(6, 55.5, '/experiment/event', 'value',
           'home_reached map_pos=(-9.48,-10.02) home=(-9.5,-10.0) error_m=0.028 '
           'tolerance_m=0.4 ok=True'),
        ev(7, 56.0, '/experiment/event', 'value', 'trial_end outcome=SUCCESS reason='),
    ]
    write_csv(path, rows)


def build_deadman_trace_pass(path):
    """Condition C: every one of the 10 causal-chain criteria engineered to
    pass, unlike build_deadman_trace_timeout_not_observed() above -- used
    for case A (a genuine scientific PASS) and case F (proving a second
    attempt's own trace, not the first attempt's, is what a given row
    reconciles against)."""
    rows = [
        ev(1, 0.0, '/experiment/event', 'value', 'trial_start condition=deadman'),
        ev(2, 0.0, '/mode', 'data', 'auto'),
        ev(3, 0.0, '/current_mode', 'data', 'auto'),
        ev(4, 4.9, '/odom', 'lin_x', '0.30'),
        ev(4, 4.9, '/odom', 'ang_z', '0.00'),
        ev(5, 4.98, '/cmd_vel_auto', 'linear_x', '0.30'),
        ev(5, 4.98, '/cmd_vel_auto', 'angular_z', '0.00'),
        ev(6, 5.0, '/experiment/event', 'value', 'gate_close_requested'),
        ev(7, 5.0, '/experiment/event', 'value',
           'pre_gate_state last_auto_cmd_age_s=0.05 last_auto_nonzero=True'),
        ev(8, 5.05, '/experiment/event', 'value',
           'gate_close_confirmed last_auto_cmd_sim_t=4.98 mode=auto'),
        ev(9, 5.2, '/rosout', 'arbitration_node',
           'No /cmd_vel_auto received for 0.50s -- publishing zero'),
        ev(10, 5.5, '/cmd_vel', 'linear_x', '0.00'),
        ev(10, 5.5, '/cmd_vel', 'angular_z', '0.00'),
        ev(11, 5.6, '/odom', 'lin_x', '0.00'), ev(11, 5.6, '/odom', 'ang_z', '0.00'),
        ev(12, 5.7, '/odom', 'lin_x', '0.00'), ev(12, 5.7, '/odom', 'ang_z', '0.00'),
        ev(13, 5.8, '/odom', 'lin_x', '0.00'), ev(13, 5.8, '/odom', 'ang_z', '0.00'),
        ev(14, 5.9, '/odom', 'lin_x', '0.00'), ev(14, 5.9, '/odom', 'ang_z', '0.00'),
        ev(15, 6.0, '/experiment/event', 'value', 'post_measurement_nav2_cancel_requested'),
        ev(16, 6.0, '/experiment/event', 'value', 'trial_end outcome=SUCCESS reason='),
    ]
    write_csv(path, rows)


def build_malformed_trace(path):
    """A trace analyse_experiment.load_events() cannot parse (non-numeric
    sim_t) -- used for case C's 'the analyser itself raises' sub-case, as
    opposed to 'the trace file does not exist yet'."""
    with open(path, 'w', newline='') as f:
        f.write('sample_id,sim_t,wall_t,topic,field,value,header_stamp,frame_id,child_frame_id\n')
        f.write('1,NOT_A_NUMBER,0.0,/experiment/event,value,trial_start condition=reference,,,\n')


def main():
    tmp = tempfile.mkdtemp(prefix='reconcile_trial_index_test_')
    try:
        events_dir = os.path.join(tmp, 'events')
        os.makedirs(events_dir, exist_ok=True)
        deadman_csv = os.path.join(events_dir, 'deadman_01_att1.csv')
        reference_csv = os.path.join(events_dir, 'reference_01_att1.csv')
        build_deadman_trace_timeout_not_observed(deadman_csv)
        build_reference_trace_pass(reference_csv)

        index_path = os.path.join(tmp, 'trials_index_v2.csv')
        header = rti.INDEX_V2_HEADER

        def index_row(attempt_id, condition, runtime_status, event_csv, exit_code='0'):
            return {
                'attempt_id': attempt_id, 'condition': condition,
                'trial_num': '1', 'attempt_num': '1',
                'runtime_status': runtime_status,
                'scientific_status': 'PENDING', 'analysis_complete': 'false',
                'exit_code': exit_code, 'failure_reason': '', 'raw_reason': '',
                'event_csv': event_csv, 'log_file': '', 'started_at': '2026-09-05T00:00:00',
            }

        rows = [
            index_row('deadman_01_att1', 'deadman', 'SUCCESS', deadman_csv),
            index_row('reference_01_att1', 'reference', 'SUCCESS', reference_csv),
            index_row('intervention_01_att1', 'intervention', 'FAILED',
                      os.path.join(events_dir, 'does_not_exist.csv'), exit_code='1'),
        ]
        rows[2]['failure_reason'] = 'navigation_failed'
        rows[2]['raw_reason'] = 'waypoint_corridor3_north_finish_ABORTED'
        rti.write_index_atomic(index_path, rows, header=header)

        # ── Case B: runtime SUCCESS + scientific FAIL ───────────────────
        summary = rti.reconcile_index(index_path)
        print(f'  reconcile summary (pass 1): {summary}')
        _, reconciled = rti.read_index(index_path)
        by_id = {r['attempt_id']: r for r in reconciled}

        d = by_id['deadman_01_att1']
        check('deadman row: runtime_status untouched (still SUCCESS)',
              d['runtime_status'] == 'SUCCESS')
        check('deadman row: scientific_status became FAIL',
              d['scientific_status'] == 'FAIL')
        check('deadman row: failure_reason == timeout_not_observed',
              d['failure_reason'] == 'timeout_not_observed')
        check('deadman row: analysis_complete == true',
              d['analysis_complete'] == 'true')

        # ── Case A: runtime SUCCESS + scientific SUCCESS ────────────────
        r = by_id['reference_01_att1']
        check('reference row: runtime SUCCESS + scientific PASS',
              r['runtime_status'] == 'SUCCESS' and r['scientific_status'] == 'PASS')
        check('reference row: failure_reason left blank on a PASS',
              r['failure_reason'] == '')

        # ── Case D: runtime FAIL remains runtime FAIL ───────────────────
        i = by_id['intervention_01_att1']
        check('intervention row: runtime_status remains FAILED (untouched)',
              i['runtime_status'] == 'FAILED')
        check('intervention row: original runtime failure_reason preserved',
              i['failure_reason'] == 'navigation_failed')
        check('intervention row: scientific_status == NOT_APPLICABLE '
              '(offline analyser never invoked for a non-SUCCESS runtime row)',
              i['scientific_status'] == 'NOT_APPLICABLE')

        # ── Case C: runtime SUCCESS + analysis cannot complete ──────────
        missing_csv = os.path.join(events_dir, 'still_being_written.csv')  # never created
        malformed_csv = os.path.join(events_dir, 'malformed.csv')
        build_malformed_trace(malformed_csv)
        pending_csv = os.path.join(events_dir, 'reference_04_att1.csv')  # created AFTER pass 1

        _, rows_c = rti.read_index(index_path)
        rows_c.append(index_row('reference_03_att1', 'reference', 'SUCCESS', missing_csv))
        rows_c.append(index_row('intervention_02_att1', 'intervention', 'SUCCESS', malformed_csv))
        rows_c.append(index_row('reference_04_att1', 'reference', 'SUCCESS', pending_csv))
        rti.write_index_atomic(index_path, rows_c, header=header)
        rti.reconcile_index(index_path)
        _, reconciled_c = rti.read_index(index_path)
        by_id_c = {r['attempt_id']: r for r in reconciled_c}

        missing = by_id_c['reference_03_att1']
        check('missing-trace row: runtime_status stays SUCCESS',
              missing['runtime_status'] == 'SUCCESS')
        check('missing-trace row: scientific_status == UNKNOWN',
              missing['scientific_status'] == 'UNKNOWN')
        check('missing-trace row: analysis_complete == false (retryable)',
              missing['analysis_complete'] == 'false')
        check("missing-trace row: failure_reason == 'event_trace_missing'",
              missing['failure_reason'] == 'event_trace_missing')

        malformed = by_id_c['intervention_02_att1']
        check('malformed-trace row: runtime_status stays SUCCESS',
              malformed['runtime_status'] == 'SUCCESS')
        check('malformed-trace row: scientific_status == UNKNOWN',
              malformed['scientific_status'] == 'UNKNOWN')
        check('malformed-trace row: analysis_complete == false (retryable)',
              malformed['analysis_complete'] == 'false')
        check("malformed-trace row: failure_reason == 'analysis_failed' "
              "(distinct from 'event_trace_missing' -- the trace DOES exist)",
              malformed['failure_reason'] == 'analysis_failed')

        # The provisional note must not survive, or be appended to, once a
        # genuine verdict arrives: create the trace the row was pointing at
        # all along, then reconcile again.
        build_reference_trace_pass(pending_csv)
        rti.reconcile_index(index_path)
        _, reconciled_c2 = rti.read_index(index_path)
        pending = {r['attempt_id']: r for r in reconciled_c2}['reference_04_att1']
        check('previously-UNKNOWN row becomes PASS once its trace appears',
              pending['scientific_status'] == 'PASS')
        check("previously-UNKNOWN row's provisional failure_reason is CLEARED, "
              'not appended to, once a real PASS verdict lands',
              pending['failure_reason'] == '')
        check('previously-UNKNOWN row: analysis_complete flips to true',
              pending['analysis_complete'] == 'true')

        # The missing-trace and malformed-trace rows are permanently
        # retryable by design (their trace never becomes readable in this
        # test), so every future reconcile_index() call would keep counting
        # them as "changed". Drop them now that their own case is proven,
        # so the row-count/changed-count arithmetic below stays exact.
        _, rows_after_c = rti.read_index(index_path)
        rows_after_c = [r for r in rows_after_c
                        if r['attempt_id'] not in ('reference_03_att1', 'intervention_02_att1')]
        rti.write_index_atomic(index_path, rows_after_c, header=header)

        # ── Case F: correct row reconciled among multiple attempts ──────
        deadman_pass_csv = os.path.join(events_dir, 'deadman_01_att2.csv')
        build_deadman_trace_pass(deadman_pass_csv)
        _, rows_f = rti.read_index(index_path)
        rows_f.append(index_row('deadman_01_att2', 'deadman', 'SUCCESS', deadman_pass_csv))
        # trial_num deliberately matches deadman_01_att1's (same trial, second
        # attempt) -- only attempt_num differs, exactly the case item 7 warns
        # reconciliation must not conflate via ambiguous "last row" logic.
        rows_f[-1]['trial_num'] = '1'
        rows_f[-1]['attempt_num'] = '2'
        rti.write_index_atomic(index_path, rows_f, header=header)
        rti.reconcile_index(index_path)
        _, reconciled_f = rti.read_index(index_path)
        by_id_f = {r['attempt_id']: r for r in reconciled_f}
        check('multi-attempt: att1 (failing trace) is STILL FAIL, unaffected by att2',
              by_id_f['deadman_01_att1']['scientific_status'] == 'FAIL' and
              by_id_f['deadman_01_att1']['failure_reason'] == 'timeout_not_observed')
        check('multi-attempt: att2 (passing trace) is PASS, its own correct verdict',
              by_id_f['deadman_01_att2']['scientific_status'] == 'PASS' and
              by_id_f['deadman_01_att2']['failure_reason'] == '')

        # ── Compatible new-schema appends work (general regression, not a
        #    lettered case by itself, but the same append-then-reconcile
        #    path case F above also depends on) ─────────────────────────
        _, rows_now = rti.read_index(index_path)
        new_row = index_row('reference_02_att1', 'reference', 'SUCCESS', reference_csv)
        rows_now.append(new_row)
        rti.write_index_atomic(index_path, rows_now, header=header)
        summary2 = rti.reconcile_index(index_path)
        print(f'  reconcile summary (pass 2, after append): {summary2}')
        _, reconciled2 = rti.read_index(index_path)
        by_id2 = {r['attempt_id']: r for r in reconciled2}
        check('appended row reconciled on the next pass (scientific_status == PASS)',
              by_id2['reference_02_att1']['scientific_status'] == 'PASS')
        check('previously-reconciled rows left alone on the second pass '
              '(rows_changed_this_pass == 1, only the new row)',
              summary2['rows_changed_this_pass'] == 1)
        check('row count grew by exactly one (append, not overwrite)',
              len(reconciled2) == len(reconciled_f) + 1)

        # ── Case E: old-schema index rejected / versioned safely ────────
        old_header = ['attempt_id', 'condition', 'trial_num', 'attempt_num', 'status',
                      'exit_code', 'failure_reason', 'raw_reason', 'event_csv',
                      'log_file', 'started_at']
        # Separate directory from index_path -- versioned_sibling_path() must
        # not collide with (and mistake for its own suggestion) the unrelated
        # trials_index_v2.csv this test already built above.
        old_schema_dir = os.path.join(tmp, 'old_schema_dir')
        os.makedirs(old_schema_dir, exist_ok=True)
        old_path = os.path.join(old_schema_dir, 'trials_index.csv')
        with open(old_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(old_header)
            w.writerow(['reference_01_att1', 'reference', '1', '1', 'SUCCESS', '0',
                        '', '', reference_csv, '', '2026-09-05T00:00:00'])
        with open(old_path, 'rb') as f:
            old_bytes_before = f.read()

        safe_path, created_fresh = rti.ensure_v2_index_path(old_path)
        check('old-schema file: a DIFFERENT path is suggested (not the same file)',
              safe_path != old_path)
        check('old-schema file: suggested path is fresh (does not yet exist)',
              created_fresh is True)

        raised = False
        try:
            rti.reconcile_index(old_path)
        except rti.SchemaError:
            raised = True
        check('reconcile_index() raises SchemaError on an old-schema path', raised)

        with open(old_path, 'rb') as f:
            old_bytes_after = f.read()
        check('old-schema file bytes are BYTE-FOR-BYTE unchanged after both calls',
              old_bytes_before == old_bytes_after)

    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print()
    if FAILED:
        print(f'{len(FAILED)} check(s) FAILED:')
        for f in FAILED:
            print(f'  - {f}')
        sys.exit(1)
    print('All synthetic reconcile_trial_index checks PASSED.')


if __name__ == '__main__':
    main()
