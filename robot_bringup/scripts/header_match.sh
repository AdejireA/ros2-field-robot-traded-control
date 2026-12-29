#!/bin/bash
# Compares the header row of trials_index_v2.csv with the expected one.
#
# Some editors save files with Windows line endings (CRLF), which leaves an
# invisible character at the end of the header. The header would then look
# different even though the columns are right. header_matches() removes that
# one character before comparing. Any other difference still counts as a
# mismatch.
#
# Used by run_experiment_trials.sh and test_header_match.sh.
header_matches() {
    local existing="$1" expected="$2"
    existing="${existing%$'\r'}"
    [ "$existing" = "$expected" ]
}
