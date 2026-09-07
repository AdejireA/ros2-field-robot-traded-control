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
PROC_LIST=("gz sim" "gzserver" "gzclient" "rviz2" "ruby" "nav2" "bt_navigator"
           "controller_server" "planner_server" "map_server" "lifecycle_manager"
           "robot_state_publisher" "slam_toolbox" "smoother_server" "waypoint_follower"
           "behavior_server" "velocity_smoother" "arbitration_node" "keyboard_teleop"
           "cmd_vel_gate" "experiment_recorder" "teleop_sequence" "scripts/run_experiment\.py"
           "spawn_obstacle_rock" "contact_bridge" "static_transform_publisher")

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

kill_all() {
    for proc in "${PROC_LIST[@]}"; do
        safe_pkill -TERM "$proc"
    done
    safe_pkill -TERM "ros2 launch"
    sleep 10
    for proc in "gz sim" "gzserver" "gzclient" "rviz2" "ruby"; do
        safe_pkill -9 "$proc"
    done
    safe_pkill -9 "ros2 launch"
    sleep 5
    if pgrep -f "gz sim" > /dev/null 2>&1; then
        echo "[runner] WARNING: Gazebo still alive, extra wait..."
        sleep 10
        safe_pkill -9 "gz sim"
        sleep 5
    fi
}

# Phase B1-fix blocker #13: confirm teardown actually left nothing running
# before the next attempt launches a fresh stack on top of stale processes.
# Returns non-zero (and names the survivor) rather than silently proceeding.
check_no_stale_processes() {
    local survivors
    survivors=$(pgrep -fa "gz sim|cmd_vel_gate|experiment_recorder|teleop_sequence|keyboard_teleop|arbitration_node|bt_navigator" 2>/dev/null | grep -v "run_experiment_trials.sh" || true)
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

run_one_trial() {
    local trial_num="$1"
    local trial_id
    trial_id=$(printf "%s_%02d" "$CONDITION" "$trial_num")
    local attempt=0
    local max_attempts=3

    while [ $attempt -lt $max_attempts ]; do
        attempt=$((attempt + 1))
        local attempt_id="${trial_id}_att${attempt}"
        local event_csv="$EVENTS_DIR/${attempt_id}.csv"
        local log_file="$LOGS_DIR/${attempt_id}.log"
        local started_at
        started_at=$(date -Iseconds)

        echo ""
        echo "============================================"
        echo "[runner] $attempt_id (attempt $attempt/$max_attempts)"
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

    echo "[runner] $trial_id: all $max_attempts attempts recorded as non-success in trials_index_v2.csv"
    return 1
}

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
