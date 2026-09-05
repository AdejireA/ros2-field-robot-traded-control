#!/bin/bash
#
# header_match.sh — shared trials_index_v2.csv header-comparison helper.
#
# RUNTIME SMOKE BUG 4 (2026-09-05): the real trials_index_v2.csv on disk had
# a trailing CRLF ('\r\n') line ending on its header row, rather than the
# LF-only ('\n') convention run_experiment_trials.sh's own
# `echo "$INDEX_V2_HEADER" > "$INDEX_CSV"` always produces -- something else
# (an editor, an IDE auto-save) must have re-saved the file with CRLF
# endings after the fact. `head -n 1` only ever splits on '\n', so the
# captured header line kept its trailing '\r', which made an otherwise
# byte-for-byte-identical header compare as "different" from
# INDEX_V2_HEADER and incorrectly trip the incompatible-schema guard
# (FATAL, refusing to append) even though the schema was actually correct.
#
# header_matches() strips exactly one trailing CR before comparing -- a
# CRLF-vs-LF line-ending difference is not a genuine schema difference and
# must never be treated as one. It does nothing else: no trimming of
# interior whitespace, no case-folding, no column reordering -- a
# genuinely different header (wrong columns, wrong order, extra or missing
# fields, or any difference beyond a single trailing CR) is still rejected
# exactly as before.
#
# Sourced (not executed) by run_experiment_trials.sh and by
# test_header_match.sh, so there is exactly one implementation of this
# comparison to keep correct.
header_matches() {
    local existing="$1" expected="$2"
    existing="${existing%$'\r'}"
    [ "$existing" = "$expected" ]
}
