#!/bin/bash
#
# Trial runner for the Phase B redesigned experiment (run_experiment.py).
# Full-stack relaunch between every trial — the S1 reset strategy chosen in
# EXPERIMENT_REDESIGN.md §9.4 / EXPERIMENT_PROTOCOL.md §12.
#
# Unlike run_trials.sh, EVERY ATTEMPT (not just the final outcome) is
# appended to trials_index_v2.csv — a failed attempt is never silently
# discarded (Phase B0/B1 instruction). Readiness is checked with
# reset_trial.py (waits for actual subsystem state), not a fixed sleep.
#
# trials_index_v2.csv keeps runtime_status (this script's own live verdict)
# and scientific_status (reconcile_trial_index.py's offline-analyser
# verdict, run automatically after every attempt) as two SEPARATE columns
# — a runtime SUCCESS can still end up scientific_status=FAIL. See
# reconcile_trial_index.py and EXPERIMENT_PROTOCOL.md for the distinction.
#
# Usage:
#   ./run_experiment_trials.sh <condition> <start> <end> [output_subdir]
#   condition:      reference | intervention | deadman
#   output_subdir:  pilots/<name>  or  final   (relative to experiment_output/)
#
# Pilot examples (see EXPERIMENT_PROTOCOL.md §12 — DO NOT run 30x3 final
# trials without an explicit instruction to do so):
#   ./run_experiment_trials.sh reference    1 3 pilots/p7_reference
#   ./run_experiment_trials.sh deadman      1 5 pilots/p4_deadman
#   ./run_experiment_trials.sh intervention 1 5 pilots/p5_intervention

set -u

# ROS setup scripts may reference unset variables; restore nounset afterwards.
source_ros_env() {
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$HOME/ros2_ws/install/setup.bash" 2>/dev/null || true
    set -u
}

CONDITION="${1:?condition required: reference|intervention|deadman}"
START="${2:-1}"
END="${3:-1}"
OUT_SUBDIR="${4:-pilots/tmp}"

REPO="$HOME/ros2_ws/src/ros2-farm-scout-FYP"
RUN_SCRIPT="$REPO/robot_bringup/scripts/run_experiment.py"
RESET_SCRIPT="$REPO/robot_bringup/scripts/reset_trial.py"
RECONCILE_SCRIPT="$REPO/robot_bringup/scripts/reconcile_trial_index.py"
# RUNTIME SMOKE BUG 4: header_matches() (CRLF-tolerant comparison) --
# see header_match.sh for why this exists.
# shellcheck source=./header_match.sh
source "$REPO/robot_bringup/scripts/header_match.sh"
OUT_ROOT="$HOME/ros2_ws/experiment_output/$OUT_SUBDIR"
EVENTS_DIR="$OUT_ROOT/events"
LOGS_DIR="$OUT_ROOT/logs"
# FINAL DATA-INDEX RECONCILIATION: this is a NEW, versioned schema (adds
# runtime_status/scientific_status/analysis_complete -- see
# reconcile_trial_index.py) and is INCOMPATIBLE with the older
# trials_index.csv (status/exit_code/failure_reason/... only, Phase
# B1-fix3). Per instruction, an incompatible schema change gets a clearly
# versioned new file rather than migrated/appended-to in place; any
# trials_index.csv from earlier runs is left completely untouched.
INDEX_CSV="$HOME/ros2_ws/experiment_output/trials_index_v2.csv"
INDEX_V2_HEADER="attempt_id,condition,trial_num,attempt_num,runtime_status,scientific_status,analysis_complete,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"
# MISSION EXTENSION (2026-09-06): the route grew from 3 corridors (stop at
# C3 north) to a full 4-corridor serpentine scout + RTH -- ~117 m of driving
# vs. ~55 m before, and Condition B now runs TWO interventions. At
# nav2_params.yaml's max_vel_x 0.35 m/s (realistically ~0.25 m/s average
# with accel/decel/turns/alignment settles) a full A/B mission is ~8-11 min
# of sim time, longer in wall-clock if RTF < 1. TRIAL_TIMEOUT raised 300 ->
# 1200 s so a legitimately-completing full mission is not killed as a
# timeout. Condition C still stops at its Corridor-2 measurement (~2 min)
# and is unaffected by the larger cap.
TRIAL_TIMEOUT=1200
LAUNCH_TIMEOUT=120
READY_TIMEOUT=90

mkdir -p "$EVENTS_DIR" "$LOGS_DIR" "$(dirname "$INDEX_CSV")"

if [ ! -f "$INDEX_CSV" ]; then
    echo "$INDEX_V2_HEADER" > "$INDEX_CSV"
else
    # Defensive header check (item 5): refuse to append rows onto a file
    # at this path that isn't actually this schema (e.g. hand-edited, or
    # left over from an incompatible future/past version) rather than
    # silently writing misaligned columns. header_matches() (header_match.sh)
    # tolerates a CRLF-vs-LF line-ending difference on the header row
    # (RUNTIME SMOKE BUG 4) without weakening the check otherwise -- a
    # genuinely different header is still rejected.
    existing_header=$(head -n 1 "$INDEX_CSV")
    if ! header_matches "$existing_header" "$INDEX_V2_HEADER"; then
        echo "[runner] FATAL: $INDEX_CSV exists with an unexpected header:"
        echo "  found:    $existing_header"
        echo "  expected: $INDEX_V2_HEADER"
        echo "[runner] Refusing to append. Move/rename the existing file, or point"
        echo "[runner] OUT_SUBDIR/INDEX_CSV somewhere new, and re-run."
        exit 1
    fi
fi

# Every appended row's scientific_status starts PENDING / analysis_complete
# false; reconcile_trial_index.py (called after every attempt, below) fills
# these in from the offline analyser without ever touching runtime_status.
append_index_row() {
    echo "$1,$CONDITION,$2,$3,$4,PENDING,false,$5,$6,$7,$8,$9,${10}" >> "$INDEX_CSV"
    python3 "$RECONCILE_SCRIPT" "$INDEX_CSV"
}

# Stable failure_reason vocabulary (blocker #7). Maps whatever specific
# reason string reset_trial.py/run_experiment.py actually produced onto one
# of these buckets for cross-trial aggregation; the exact detail is never
# discarded (kept verbatim in raw_reason). NOTE: run_experiment.py's own
# live exit code never emits robot_rock_collision/collision_sensor_unavailable
# itself (it doesn't watch the contact topic) -- those two only appear as
# analyse_experiment.py's offline `scientific_failure_reason` for Condition B
# (see EXPERIMENT_PROTOCOL.md); they are listed here so the vocabulary is
# consistent end-to-end and so this mapping is a no-op if that ever changes.
map_failure_reason() {
    local raw="$1"
    case "$raw" in
        "") echo "" ;;
        # RUNTIME READINESS HARDENING (2026-09-05): reset_trial.py's AMCL
        # readiness checks are named POSITIVELY (amcl_active, ...) like every
        # other check in that file, but the failure-reason vocabulary here is
        # deliberately phrased as the negative condition that caused the
        # failure -- amcl_not_active, localization_stale,
        # initial_pose_position_mismatch, initial_pose_heading_mismatch,
        # map_to_odom_missing -- so a reader of trials_index_v2.csv sees what
        # actually went wrong, not just which internal check's name it was.
        amcl_active) echo "amcl_not_active" ;;
        amcl_nomotion_service_available) echo "amcl_nomotion_service_unavailable" ;;
        amcl_nomotion_update_ok) echo "amcl_nomotion_update_failed" ;;
        amcl_fresh_pose_received) echo "amcl_fresh_update_timeout" ;;
        initial_pose_position_ok) echo "initial_pose_position_mismatch" ;;
        initial_pose_heading_ok) echo "initial_pose_heading_mismatch" ;;
        map_to_odom_transform_present) echo "map_to_odom_missing" ;;
        no_competing_static_map_to_odom) echo "competing_map_to_odom_publisher" ;;
        rock_absent_as_expected|rock_contact_bridge_up|rock_spawn_confirmed) echo "rock_spawn_failed" ;;
        # MISSION EXTENSION (2026-09-06): two Condition B rocks -> per-rock readiness keys
        rock_c1_contact_bridge_up|rock_c3_contact_bridge_up|rock_c1_spawn_confirmed|rock_c3_spawn_confirmed) echo "rock_spawn_failed" ;;
        # MISSION EXTENSION (2026-09-06): RTH failure family
        home_position_mismatch) echo "home_position_mismatch" ;;
        waypoint_rth_*|waypoint_home_*|rth_incomplete|rth_failed) echo "rth_waypoint_failed" ;;
        # per-instance B1_/B2_ prefixes (run_experiment.py) -- specific first
        B1_resume_*|B2_resume_*) echo "auto_recovery_failed" ;;
        B1_trigger_never_fired_*|B2_trigger_never_fired_*) echo "navigation_failed" ;;
        # CONDITION B NAV2 LIFECYCLE FIX (2026-09-06): monitored-leg goal
        # cancellation could not be confirmed at the trigger -> fail closed
        # before any MANUAL takeover. An orchestration failure, not a manual
        # or autonomous manoeuvre failure.
        B1_nav_cancel_timeout|B2_nav_cancel_timeout) echo "nav_cancel_timeout" ;;
        B1_teleop_sequence_outer_timeout|B2_teleop_sequence_outer_timeout) echo "teleop_sequence_outer_timeout" ;;
        B1_teleop_sequence_*|B2_teleop_sequence_*) echo "manual_bypass_failed" ;;
        B1_*|B2_*) echo "manual_bypass_failed" ;;
        experiment_recorder_up|recorder_file_open) echo "recorder_not_ready" ;;
        recorder_path_matches) echo "recorder_path_mismatch" ;;
        gate_leak_after_close) echo "gate_leak_after_close" ;;
        deadman_not_in_auto) echo "deadman_not_in_auto" ;;
        mode_changed_during_deadman) echo "mode_changed_during_deadman" ;;
        auto_retention_not_proven) echo "auto_retention_not_proven" ;;
        timeout_not_observed) echo "timeout_not_observed" ;;
        safety_zero_not_observed) echo "safety_zero_not_observed" ;;
        physical_stop_not_observed) echo "physical_stop_not_observed" ;;
        invalid_event_order) echo "invalid_event_order" ;;
        robot_rock_collision) echo "robot_rock_collision" ;;
        collision_sensor_unavailable) echo "collision_sensor_unavailable" ;;
        teleop_sequence_*) echo "manual_bypass_failed" ;;
        resume_*) echo "auto_recovery_failed" ;;
        waypoint_*|gate_trigger_never_fired_*|trigger_never_fired_*) echo "navigation_failed" ;;
        map_fingerprint_available|correct_map_loaded) echo "map_fingerprint_unavailable" ;;
        # CONDITION B TELEOP COMMAND-AUTHORITY FIX (2026-09-06, §24.14):
        # scripted-teleop readiness family -- teleop_sequence must be the sole
        # /cmd_vel_teleop publisher and keyboard_teleop must be absent.
        teleop_sequence_up|teleop_sequence_idle|keyboard_teleop_absent|teleop_exclusive_publisher) echo "scripted_teleop_not_exclusive" ;;
        *readiness*|bt_navigator_launch_timeout|stale_process_survived_teardown|gate_close_not_confirmed|no_safety_stop_observed) echo "readiness_failed" ;;
        *) echo "unknown_failure" ;;
    esac
}

# CSV-safety: raw_reason can legitimately contain commas (e.g.
# teleop_sequence.py's fallback-timeout phase list is comma-joined) or
# parentheses -- this script's CSV rows are unquoted throughout, so commas
# are replaced with ';' before writing. Nothing is dropped, only re-punctuated.
csv_safe() {
    echo "$1" | tr ',' ';' | tr -d '"'
}

# RUNTIME SMOKE BUG (2026-09-05, first real Condition A attempt): "run_experiment"
# is a substring of THIS SCRIPT's own filename, run_experiment_trials.sh --
# pkill -f "run_experiment" therefore matched this runner's own command line
# and killed it before launch/readiness ever ran. Fixed by using the specific
# pattern "scripts/run_experiment\.py" below, which matches the actual live
# process (run_experiment_trials.sh always invokes it as
# "python3 <repo>/robot_bringup/scripts/run_experiment.py ...", see RUN_SCRIPT
# above) but cannot match "scripts/run_experiment_trials.sh" (no literal
# ".py" immediately follows "run_experiment" there -- see the self-audit
# below). Every other PROC_LIST entry was re-checked against this runner's
# own command line and confirmed NOT to be a substring of it.
# URGENT BATCH RUNNER HARD-CLEAN PATCH (2026-09-07): the process families
# below mirror the operator's manual hard-clean sequence that has repeatedly
# recovered a wedged stack between smoke runs (a leftover Nav2/AMCL or Gazebo
# process makes the next attempt see "Detected jump back in time. Clearing TF
# buffer." and fail readiness with tf_map_to_base_link). run_experiment.py
# and reset_trial.py are matched by their SPECIFIC "scripts/<name>\.py"
# pattern (never bare "run_experiment", which is a substring of THIS script's
# own name -- see the 2026-09-05 self-kill bug above); "ros2 launch" is
# handled separately in kill_all() so self-exclusion applies.
PROC_LIST=("gz sim" "gz-sim" "ruby.*gz" "gzserver" "gzclient" "rviz2" "nav2"
           "parameter_bridge" "ros_gz" "amcl" "bt_navigator"
           "controller_server" "planner_server" "map_server" "lifecycle_manager"
           "robot_state_publisher" "slam_toolbox" "smoother_server" "waypoint_follower"
           "behavior_server" "velocity_smoother" "arbitration_node" "keyboard_teleop"
           "cmd_vel_gate" "experiment_recorder" "teleop_sequence"
           "scripts/run_experiment\.py" "scripts/reset_trial\.py"
           "spawn_obstacle_rock" "contact_bridge" "static_transform_publisher")

# Single regex (pgrep -f) covering the same critical families, used by
# check_no_stale_processes() to verify the hard clean actually worked.
STALE_PROC_RE="gz sim|gz-sim|ruby.*gz|parameter_bridge|ros_gz|amcl|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|lifecycle_manager|waypoint_follower|velocity_smoother|map_server|robot_state_publisher|arbitration_node|cmd_vel_gate|experiment_recorder|teleop_sequence|keyboard_teleop|spawn_obstacle_rock|contact_bridge|scripts/run_experiment\.py|scripts/reset_trial\.py"

# Defensive self-protection (belt-and-suspenders, not a substitute for the
# specific patterns above): no matter what PROC_LIST ever contains, this
# script's own PID ($$) and its parent shell's PID ($PPID) are excluded from
# every signal sent here, so a future accidental self-matching substring
# cannot repeat this bug. $$ / $PPID are stable across the command
# substitution/pipeline below (bash does not rebind them in subshells).
safe_pkill() {
    local sig="$1" pattern="$2" pids
    pids=$(pgrep -f "$pattern" 2>/dev/null | grep -vx -e "$$" -e "$PPID" || true)
    if [ -n "$pids" ]; then
        # shellcheck disable=SC2086
        kill "$sig" $pids 2>/dev/null || true
    fi
}

# URGENT BATCH RUNNER HARD-CLEAN PATCH (2026-09-07): every attempt now starts
# from the operator's proven hard-clean baseline -- SIGKILL (not SIGTERM) the
# whole process family straight away, then restart the ROS 2 daemon so the
# next `ros2 node list` / discovery starts from a clean graph. This does NOT
# redesign process handling: it still goes through safe_pkill() (which always
# excludes $$ and $PPID -- see above), and "ros2 launch" is still killed
# separately so it can never match this runner.
kill_all() {
    # 1. SIGKILL all ROS/Gazebo experiment processes (matches the operator's
    #    `pkill -9 -f ...` sequence).
    for proc in "${PROC_LIST[@]}"; do
        safe_pkill -9 "$proc"
    done
    safe_pkill -9 "ros2 launch"

    # 2. give the OS a moment to reap them.
    sleep 5

    # 3. restart the ROS 2 daemon (clean discovery graph for the next stack).
    if command -v ros2 >/dev/null 2>&1; then
        ros2 daemon stop >/dev/null 2>&1 || true
        sleep 2
        ros2 daemon start >/dev/null 2>&1 || true
    else
        set +u
        source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true
        set -u
        if command -v ros2 >/dev/null 2>&1; then
            ros2 daemon stop >/dev/null 2>&1 || true
            sleep 2
            ros2 daemon start >/dev/null 2>&1 || true
        else
            echo "[runner] WARNING: ros2 not on PATH in kill_all(); skipped daemon restart"
        fi
    fi

    # 4. last-ditch: if Gazebo somehow clung on, wait and SIGKILL again.
    if pgrep -f "gz sim|gz-sim|ruby.*gz" > /dev/null 2>&1; then
        echo "[runner] WARNING: Gazebo still alive after hard clean, extra wait..."
        sleep 10
        safe_pkill -9 "gz sim"
        safe_pkill -9 "gz-sim"
        safe_pkill -9 "ruby.*gz"
        sleep 5
    fi
}

# Phase B1-fix blocker #13 + HARD-CLEAN PATCH (2026-09-07): confirm the hard
# clean above actually left nothing from the critical ROS/Gazebo families
# running before the next attempt launches a fresh stack on top of it.
# Returns non-zero (and prints every survivor) rather than silently
# proceeding -- the caller then records the attempt as
# stale_process_survived_teardown and does NOT launch the next stack.
check_no_stale_processes() {
    local survivors
    survivors=$(pgrep -fa "$STALE_PROC_RE" 2>/dev/null | grep -v "run_experiment_trials.sh" || true)
    if [ -n "$survivors" ]; then
        echo "[runner] STALE PROCESSES SURVIVED TEARDOWN:"
        echo "$survivors"
        return 1
    fi
    return 0
}

launch_and_wait() {
    local event_csv="$1"
    local spawn_rock="$2"
    source_ros_env

    ros2 launch robot_bringup experiment.launch.py \
        "event_csv_path:=$event_csv" \
        "spawn_rock:=$spawn_rock" \
        "scripted_teleop:=true" &
    LAUNCH_PID=$!
    disown $LAUNCH_PID
    echo "[runner] Launch PID: $LAUNCH_PID (spawn_rock=$spawn_rock)"

    local elapsed=0
    while [ $elapsed -lt $LAUNCH_TIMEOUT ]; do
        if ros2 node list 2>/dev/null | grep -q "bt_navigator"; then
            break
        fi
        sleep 3
        elapsed=$((elapsed + 3))
    done
    if [ $elapsed -ge $LAUNCH_TIMEOUT ]; then
        echo "[runner] ERROR: bt_navigator did not appear within ${LAUNCH_TIMEOUT}s"
        LAST_FAILURE_REASON="bt_navigator_launch_timeout"
        return 1
    fi

    echo "[runner] bt_navigator present, running readiness checks..."
    # Phase B1-fix2 (blocker #2): readiness must POSITIVELY confirm the rock
    # is present for Condition B and ABSENT for A/C, not just assume the
    # launch argument took effect.
    local expect_rock="no"
    if [ "$spawn_rock" = "true" ]; then
        expect_rock="yes"
    fi
    local ready_output
    ready_output=$(python3 "$RESET_SCRIPT" --experiment --scripted-teleop \
        --expect-rock "$expect_rock" --event-csv-path "$event_csv" \
        --timeout "$READY_TIMEOUT" 2>&1)
    echo "$ready_output"
    if echo "$ready_output" | grep -q "^READY$"; then
        echo "[runner] readiness checks passed"
        LAST_FAILURE_REASON=""
        return 0
    else
        LAST_FAILURE_REASON=$(echo "$ready_output" | grep -o "first_failure=.*" | head -1 | sed 's/^first_failure=//')
        LAST_FAILURE_REASON="${LAST_FAILURE_REASON:-readiness_failed_unknown_check}"
        echo "[runner] readiness checks FAILED ($LAST_FAILURE_REASON)"
        return 1
    fi
}

# URGENT BATCH RUNNER HARD-CLEAN PATCH (2026-09-07), SCOPED CHANGE 2 --
# attempt-number provenance. run_one_trial() used to hard-start every trial at
# attempt=1, so re-running e.g. `reference 2 3 final` would OVERWRITE
# reference_02_att1.csv / reference_02_att2.csv from the earlier interrupted
# run. That is unacceptable for formal data. This helper reports the next
# UNUSED absolute attempt number for a trial_id, as (max existing attempt
# number + 1), scanning three sources:
#   - trials_index_v2.csv  (indexed attempts, any runtime_status)
#   - $EVENTS_DIR/<trial_id>_att<N>.csv   (event CSVs, incl. un-indexed
#     interrupted attempts)
#   - $LOGS_DIR/<trial_id>_att<N>.log     (log files)
# so a partially-written, never-indexed attempt still reserves its number.
# Dirs/index are parameters (default to the globals) purely so the numbering
# logic is unit-testable offline -- see test_next_attempt_num.sh.
next_attempt_num() {
    local trial_id="$1"
    local index_csv="${2:-$INDEX_CSV}"
    local events_dir="${3:-$EVENTS_DIR}"
    local logs_dir="${4:-$LOGS_DIR}"
    local max=0 n aid rest f base

    if [ -f "$index_csv" ]; then
        while IFS=',' read -r aid rest; do
            case "$aid" in
                "${trial_id}_att"*)
                    n="${aid##*_att}"
                    case "$n" in
                        ''|*[!0-9]*) ;;
                        *) [ "$n" -gt "$max" ] && max="$n" ;;
                    esac
                    ;;
            esac
        done < "$index_csv"
    fi

    for f in "$events_dir/${trial_id}_att"*.csv "$logs_dir/${trial_id}_att"*.log; do
        [ -e "$f" ] || continue
        base="${f##*/}"
        base="${base%.*}"
        n="${base##*_att}"
        case "$n" in
            ''|*[!0-9]*) ;;
            *) [ "$n" -gt "$max" ] && max="$n" ;;
        esac
    done

    echo "$((max + 1))"
}

run_one_trial() {
    local trial_num="$1"
    local trial_id
    trial_id=$(printf "%s_%02d" "$CONDITION" "$trial_num")

    # SCOPED CHANGE 2: never reuse an attempt number. Start at the next
    # unused absolute attempt for this trial_id, and interpret max_attempts
    # as "up to 3 NEW attempts in THIS invocation" (not a lifetime cap of 3
    # attempts ever) -- a resumed trial that already has att1/att2 recorded
    # gets att3/att4/att5 here, and prior files are never touched.
    local first_attempt
    first_attempt=$(next_attempt_num "$trial_id")
    local attempt=$((first_attempt - 1))
    local new_attempt=0
    local max_attempts=3

    if [ "$first_attempt" -gt 1 ]; then
        echo "[runner] $trial_id: prior attempts exist; resuming at att${first_attempt} (never overwriting att1..att$((first_attempt - 1)))"
    fi

    while [ $new_attempt -lt $max_attempts ]; do
        attempt=$((attempt + 1))
        new_attempt=$((new_attempt + 1))
        local attempt_id="${trial_id}_att${attempt}"
        local event_csv="$EVENTS_DIR/${attempt_id}.csv"
        local log_file="$LOGS_DIR/${attempt_id}.log"
        local started_at
        started_at=$(date -Iseconds)

        echo ""
        echo "============================================"
        echo "[runner] $attempt_id (new attempt $new_attempt/$max_attempts this run; absolute att${attempt})"
        echo "============================================"

        kill_all
        if ! check_no_stale_processes; then
            append_index_row "$attempt_id" "$trial_num" "$attempt" "LAUNCH_FAILED" "" \
                "stale_process_survived_teardown" "stale_process_survived_teardown" \
                "$event_csv" "$log_file" "$started_at"
            continue
        fi

        # Phase B1-fix blocker #1: the rock is only spawned for Condition B
        # (intervention) trials — Condition A/C run the shared route
        # completely unobstructed.
        local spawn_rock="false"
        if [ "$CONDITION" = "intervention" ]; then
            spawn_rock="true"
        fi

        if ! launch_and_wait "$event_csv" "$spawn_rock"; then
            local mapped
            mapped=$(map_failure_reason "$LAST_FAILURE_REASON")
            append_index_row "$attempt_id" "$trial_num" "$attempt" "LAUNCH_FAILED" "" \
                "$mapped" "$(csv_safe "$LAST_FAILURE_REASON")" \
                "$event_csv" "$log_file" "$started_at"
            continue
        fi

        source_ros_env

        timeout $TRIAL_TIMEOUT python3 "$RUN_SCRIPT" \
            --condition "$CONDITION" \
            --trial-id "$trial_id" \
            > "$log_file" 2>&1
        local exit_code=$?

        # Phase B1-fix3 (blocker #7): pull run_experiment.py's own semantic
        # reason out of its RESULT line (it always prints one, success or
        # not) rather than reducing everything to a bare exit code.
        local raw_reason
        raw_reason=$(grep "RESULT condition=" "$log_file" | tail -1 | sed -n 's/.*reason=//p')
        local mapped_reason
        mapped_reason=$(map_failure_reason "$raw_reason")

        if [ $exit_code -eq 0 ]; then
            # runtime_status=SUCCESS only means run_experiment.py's own live
            # checks passed -- failure_reason/raw_reason stay blank here;
            # append_index_row's reconcile_trial_index.py call runs the
            # OFFLINE analyser immediately after and may still set
            # scientific_status=FAIL (with its own failure_reason/raw_reason)
            # against this same row without ever touching runtime_status.
            append_index_row "$attempt_id" "$trial_num" "$attempt" "SUCCESS" "0" \
                "" "" "$event_csv" "$log_file" "$started_at"
            echo "[runner] $attempt_id runtime SUCCESS (see $INDEX_CSV for scientific_status)"
            return 0
        elif [ $exit_code -eq 124 ]; then
            append_index_row "$attempt_id" "$trial_num" "$attempt" "TIMEOUT" "124" \
                "trial_timeout" "trial_timeout_${TRIAL_TIMEOUT}s" \
                "$event_csv" "$log_file" "$started_at"
            echo "[runner] $attempt_id TIMED OUT"
        else
            mapped_reason="${mapped_reason:-unknown_failure}"
            append_index_row "$attempt_id" "$trial_num" "$attempt" "FAILED" "$exit_code" \
                "$mapped_reason" "$(csv_safe "$raw_reason")" \
                "$event_csv" "$log_file" "$started_at"
            echo "[runner] $attempt_id FAILED (exit $exit_code, reason=$mapped_reason, raw=$raw_reason)"
        fi
    done

    echo "[runner] $trial_id: all $max_attempts new attempts this run (att${first_attempt}..att${attempt}) recorded as non-success in trials_index_v2.csv"
    return 1
}

# Test hook (HARD-CLEAN PATCH 2026-09-07): sourcing this script with
# RUN_EXPERIMENT_TRIALS_LIB_ONLY=1 loads the function definitions
# (next_attempt_num, map_failure_reason, kill_all, ...) for offline unit
# tests and then returns BEFORE the banner / trial loop. No effect on normal
# execution (the variable is unset, so the guard is a no-op).
if [ "${RUN_EXPERIMENT_TRIALS_LIB_ONLY:-0}" = "1" ]; then
    return 0
fi

echo "================================================================"
echo "[runner] Phase B experiment trial runner (PID: $$)"
echo "[runner] Condition: $CONDITION | Trials: $START to $END | out: $OUT_SUBDIR"
echo "[runner] Every attempt recorded in $INDEX_CSV (no silent retries)"
echo "[runner] $(date)"
echo "================================================================"

passed=0
failed=0
for i in $(seq "$START" "$END"); do
    if run_one_trial "$i"; then
        passed=$((passed + 1))
    else
        failed=$((failed + 1))
    fi
done

kill_all

echo ""
echo "================================================================"
echo "[runner] DONE — $passed/$((passed + failed)) trials succeeded"
echo "[runner] Index: $INDEX_CSV"
echo "[runner] Events: $EVENTS_DIR"
echo "================================================================"
