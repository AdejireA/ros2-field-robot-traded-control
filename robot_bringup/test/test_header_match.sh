#!/bin/bash
# Tests header_matches() in header_match.sh. No ROS needed.
#
# Run:  ./test_header_match.sh   (exit 0 if all pass)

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

# Right header: accepted.
lf_header="$EXPECTED"
if header_matches "$lf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "LF header is accepted" "$result" "accepted"

# Right header with Windows line endings: accepted.
crlf_header="${EXPECTED}"$'\r'
if header_matches "$crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "CRLF header is accepted" "$result" "accepted"

# Wrong columns with Windows line endings: rejected.
wrong_crlf_header="attempt_id,condition,trial_num,attempt_num,status,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"$'\r'
if header_matches "$wrong_crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "wrong header (even with CRLF) is rejected" "$result" "rejected"

# Wrong columns: rejected.
wrong_lf_header="attempt_id,condition,trial_num,attempt_num,status,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"
if header_matches "$wrong_lf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "wrong header (LF) is rejected" "$result" "rejected"

# Right columns in the wrong order: rejected.
reordered_crlf_header="condition,attempt_id,trial_num,attempt_num,runtime_status,scientific_status,analysis_complete,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"$'\r'
if header_matches "$reordered_crlf_header" "$EXPECTED"; then result=accepted; else result=rejected; fi
check "reordered columns (even with CRLF) are rejected" "$result" "rejected"

echo ""
if [ "$failed" -gt 0 ]; then
    echo "$failed check(s) FAILED"
    exit 1
fi
echo "All header_matches() checks PASSED."
