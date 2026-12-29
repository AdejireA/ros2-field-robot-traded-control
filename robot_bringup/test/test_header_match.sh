#!/bin/bash
#
# test_header_match.sh — synthetic test for header_match.sh's
# header_matches() (RUNTIME SMOKE BUG 4: CRLF-vs-LF header comparison).
#
# No ROS, no simulation, no trial run -- pure string comparison, same
# offline-testing discipline as test_reconcile_trial_index.py.
#
# Run directly: ./test_header_match.sh
# Exit code 0 iff every case passes.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=../scripts/header_match.sh
source "$HERE/../scripts/header_match.sh"

EXPECTED="attempt_id,condition,trial_num,attempt_num,runtime_status,scientific_status,analysis_complete,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"

failed=0

check() {
    local label="$1" got="$2" want="$3"
    if [ "$got" = "$want" ]; then
        echo "[PASS] $label"
    else
        echo "[FAIL] $label (got '$got', want '$want')"
        failed=$((failed + 1))
    fi
}

# Case: LF header (the exact string this script itself writes with
# `echo "$INDEX_V2_HEADER" > "$INDEX_CSV"`) -> accepted.
lf_header="$EXPECTED"
if header_matches "$lf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "LF header is accepted" "$result" "accepted"

# Case: CRLF header (the exact real-world case this bug was found against --
# the same columns, but with a trailing carriage return `head -n 1` leaves
# on the captured line) -> accepted.
crlf_header="${EXPECTED}"$'\r'
if header_matches "$crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "CRLF header is accepted" "$result" "accepted"

# Case: CRLF header, but genuinely wrong (a real schema difference, not just
# a line-ending difference) -> still rejected. Proves the CR-stripping fix
# didn't accidentally loosen the check beyond line endings.
wrong_crlf_header="attempt_id,condition,trial_num,attempt_num,status,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"$'\r'
if header_matches "$wrong_crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "wrong header (even with CRLF) is rejected" "$result" "rejected"

# Case: LF header, genuinely wrong (old Rev 5 schema, no CR at all) -> rejected.
wrong_lf_header="attempt_id,condition,trial_num,attempt_num,status,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"
if header_matches "$wrong_lf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "wrong header (LF) is rejected" "$result" "rejected"

# Case: right columns, wrong ORDER (still a genuine schema difference, not a
# line-ending issue) -> rejected, even with CRLF.
reordered_crlf_header="condition,attempt_id,trial_num,attempt_num,runtime_status,scientific_status,analysis_complete,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"$'\r'
if header_matches "$reordered_crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "reordered columns (even with CRLF) are rejected" "$result" "rejected"

echo ""
if [ "$failed" -gt 0 ]; then
    echo "$failed check(s) FAILED"
    exit 1
fi
echo "All header_matches() checks PASSED."
