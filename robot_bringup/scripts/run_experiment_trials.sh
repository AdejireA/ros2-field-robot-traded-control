#!/bin/bash
# Runs trials of one condition, one after another.
#
# Everything is restarted for each trial: the simulator, Nav2 and the robot's
# nodes. reset_trial.py then checks that they are all ready, and
# run_experiment.py drives the trial. Every attempt is added to
# trials_index_v2.csv, including failed ones.
#
# The index has two results per attempt. runtime_status says whether the run
# finished, and scientific_status says whether the recording passed the
# analysis. A run can finish and still fail the analysis; see
# reconcile_trial_index.py.
#
# Usage:
#   ./run_experiment_trials.sh <condition> <start> <end> [output_subdir]
#   condition:      reference | intervention | deadman  (Conditions A, B, C)
#   output_subdir:  pilots/<name>  or  final   (relative to experiment_output/)
#
# Examples:
#   ./run_experiment_trials.sh reference    1 3 pilots/p7_reference
#   ./run_experiment_trials.sh deadman      1 5 pilots/p4_deadman
#   ./run_experiment_trials.sh intervention 1 5 pilots/p5_intervention

set -u

# The ROS setup scripts use unset variables, so allow them while sourcing.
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

# Repository folder, found from this script's own location, so it can have any
# name.
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
if [ ! -f "$REPO/robot_bringup/scripts/run_experiment.py" ]; then
    echo "ERROR: run this script from the cloned repository (robot_bringup/scripts/)." >&2
    exit 1
fi
RUN_SCRIPT="$REPO/robot_bringup/scripts/run_experiment.py"
RESET_SCRIPT="$REPO/robot_bringup/scripts/reset_trial.py"
RECONCILE_SCRIPT="$REPO/robot_bringup/scripts/reconcile_trial_index.py"
# Compares header rows; see header_match.sh.
# shellcheck source=./header_match.sh
source "$REPO/robot_bringup/scripts/header_match.sh"
OUT_ROOT="$HOME/ros2_ws/experiment_output/$OUT_SUBDIR"
EVENTS_DIR="$OUT_ROOT/events"
LOGS_DIR="$OUT_ROOT/logs"
# Index of all attempts. An older trials_index.csv has different columns and is
# left alone.
INDEX_CSV="$HOME/ros2_ws/experiment_output/trials_index_v2.csv"
INDEX_V2_HEADER="attempt_id,condition,trial_num,attempt_num,runtime_status,scientific_status,analysis_complete,exit_code,failure_reason,raw_reason,event_csv,log_file,started_at"
# Time limit for one trial, in real seconds. A full trial in Condition A or B
# is about 117 m of driving, or 8 to 11 minutes of simulation time, and takes
# longer if the simulator runs slower than real time. Condition C ends in
# Corridor 2, after about 2 minutes.
TRIAL_TIMEOUT=1200
LAUNCH_TIMEOUT=120
READY_TIMEOUT=90

mkdir -p "$EVENTS_DIR" "$LOGS_DIR" "$(dirname "$INDEX_CSV")"

if [ ! -f "$INDEX_CSV" ]; then
    echo "$INDEX_V2_HEADER" > "$INDEX_CSV"
else
    # Do not add rows to a file whose columns are different, because the values
    # would end up under the wrong headings. A difference in line endings alone
    # is accepted.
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

# Add one row to the index. The analysis result starts as PENDING, and
# reconcile_trial_index.py fills it in after the attempt. It never changes
# runtime_status.
append_index_row() {
    echo "$1,$CONDITION,$2,$3,$4,PENDING,false,$5,$6,$7,$8,$9,${10}" >> "$INDEX_CSV"
    python3 "$RECONCILE_SCRIPT" "$INDEX_CSV"
}

# Map a detailed failure reason to one of a small set of names, so that
# failures can be counted across trials. The detailed text is kept in
# raw_reason.
#
# robot_rock_collision and collision_sensor_unavailable come only from the
# later analysis, because run_experiment.py does not watch the contact sensors.
map_failure_reason() {
    local raw="$1"
    case "$raw" in
        "") echo "" ;;
        # The checks in reset_trial.py are named after what should be true
        # (amcl_active). The index records what went wrong (amcl_not_active).
        amcl_active) echo "amcl_not_active" ;;
        amcl_nomotion_service_available) echo "amcl_nomotion_service_unavailable" ;;
        amcl_nomotion_update_ok) echo "amcl_nomotion_update_failed" ;;
        amcl_fresh_pose_received) echo "amcl_fresh_update_timeout" ;;
        initial_pose_position_ok) echo "initial_pose_position_mismatch" ;;
        initial_pose_heading_ok) echo "initial_pose_heading_mismatch" ;;
        map_to_odom_transform_present) echo "map_to_odom_missing" ;;
        no_competing_static_map_to_odom) echo "competing_map_to_odom_publisher" ;;
        rock_absent_as_expected|rock_contact_bridge_up|rock_spawn_confirmed) echo "rock_spawn_failed" ;;
        # One pair of checks for each rock
        rock_c1_contact_bridge_up|rock_c3_contact_bridge_up|rock_c1_spawn_confirmed|rock_c3_spawn_confirmed) echo "rock_spawn_failed" ;;
        # Return home
        home_position_mismatch) echo "home_position_mismatch" ;;
        waypoint_rth_*|waypoint_home_*|rth_incomplete|rth_failed) echo "rth_waypoint_failed" ;;
        # Reasons that start with B1_ or B2_, most specific first
        B1_resume_*|B2_resume_*) echo "auto_recovery_failed" ;;
        B1_trigger_never_fired_*|B2_trigger_never_fired_*) echo "navigation_failed" ;;
        # Nav2 did not confirm that its goal was cancelled, so the takeover did
        # not start.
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
        # Checks on the scripted operator
        teleop_sequence_up|teleop_sequence_idle|keyboard_teleop_absent|teleop_exclusive_publisher) echo "scripted_teleop_not_exclusive" ;;
        *readiness*|bt_navigator_launch_timeout|stale_process_survived_teardown|gate_close_not_confirmed|no_safety_stop_observed) echo "readiness_failed" ;;
        *) echo "unknown_failure" ;;
    esac
}

# Values in the index are not quoted, so a comma inside a reason would split it
# into two columns. Replace commas with semicolons.
csv_safe() {
    echo "$1" | tr ',' ';' | tr -d '"'
}

# Processes to stop before each attempt. A Nav2, AMCL or Gazebo process left
# over from the last attempt makes the next one fail its readiness checks.
#
# The names are matched against full command lines. "run_experiment" on its own
# would also match this script (run_experiment_trials.sh) and stop it, so the
# Python scripts are listed with their folder and the .py ending. "ros2 launch"
# is handled in kill_all().
PROC_LIST=("gz sim" "gz-sim" "ruby.*gz" "gzserver" "gzclient" "rviz2" "nav2"
           "parameter_bridge" "ros_gz" "amcl" "bt_navigator"
           "controller_server" "planner_server" "map_server" "lifecycle_manager"
           "robot_state_publisher" "slam_toolbox" "smoother_server" "waypoint_follower"
           "behavior_server" "velocity_smoother" "arbitration_node" "keyboard_teleop"
           "cmd_vel_gate" "experiment_recorder" "teleop_sequence"
           "scripts/run_experiment\.py" "scripts/reset_trial\.py"
           "spawn_obstacle_rock" "contact_bridge" "static_transform_publisher")

# The same processes as one search pattern, used to check that they have all
# stopped.
STALE_PROC_RE="gz sim|gz-sim|ruby.*gz|parameter_bridge|ros_gz|amcl|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|lifecycle_manager|waypoint_follower|velocity_smoother|map_server|robot_state_publisher|arbitration_node|cmd_vel_gate|experiment_recorder|teleop_sequence|keyboard_teleop|spawn_obstacle_rock|contact_bridge|scripts/run_experiment\.py|scripts/reset_trial\.py"

# Stop the processes that match a pattern, but never this script ($$) or the
# shell that started it ($PPID).
safe_pkill() {
    local sig="$1" pattern="$2" pids
    pids=$(pgrep -f "$pattern" 2>/dev/null | grep -vx -e "$$" -e "$PPID" || true)
    if [ -n "$pids" ]; then
        # shellcheck disable=SC2086
        kill "$sig" $pids 2>/dev/null || true
    fi
}

# Stop everything from the last attempt at once (SIGKILL), then restart the ROS
# 2 daemon. The daemon remembers which nodes were running, so a restart clears
# the old ones.
kill_all() {
    # 1. Stop all ROS and Gazebo processes.
    for proc in "${PROC_LIST[@]}"; do
        safe_pkill -9 "$proc"
    done
    safe_pkill -9 "ros2 launch"

    # 2. Give the system a moment to clear them.
    sleep 5

    # 3. Restart the ROS 2 daemon.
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

    # 4. If Gazebo is still running, wait and stop it again.
    if pgrep -f "gz sim|gz-sim|ruby.*gz" > /dev/null 2>&1; then
        echo "[runner] WARNING: Gazebo still alive after hard clean, extra wait..."
        sleep 10
        safe_pkill -9 "gz sim"
        safe_pkill -9 "gz-sim"
        safe_pkill -9 "ruby.*gz"
        sleep 5
    fi
}

# Check that nothing from the last attempt is still running. Prints anything
# that is and returns non-zero. The attempt is then recorded as
# stale_process_survived_teardown and nothing new is started.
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
    # Confirm that the rocks are really there for Condition B, and really
    # absent for A and C.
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

# Next unused attempt number for a trial, so that running a trial again never
# overwrites earlier data. It is one more than the highest number found in the
# index, the event files (<trial_id>_att<N>.csv) and the log files
# (<trial_id>_att<N>.log). An interrupted attempt that never reached the index
# is therefore counted too.
#
# The folders can be passed as arguments so that test_next_attempt_num.sh can
# test this without running a trial.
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

    # Start from the next unused number. max_attempts counts new attempts in
    # this run, so a trial that already has att1 and att2 continues with att3.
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

        # Only Condition B has rocks.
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

        # Take the reason from the RESULT line that run_experiment.py prints.
        # It says more than the exit code.
        local raw_reason
        raw_reason=$(grep "RESULT condition=" "$log_file" | tail -1 | sed -n 's/.*reason=//p')
        local mapped_reason
        mapped_reason=$(map_failure_reason "$raw_reason")

        if [ $exit_code -eq 0 ]; then
            # SUCCESS here means that the run finished. The analysis called by
            # append_index_row can still mark the trial as failed in
            # scientific_status.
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

# For tests: with RUN_EXPERIMENT_TRIALS_LIB_ONLY=1 the functions above are
# loaded and no trials are run.
if [ "${RUN_EXPERIMENT_TRIALS_LIB_ONLY:-0}" = "1" ]; then
    return 0
fi

echo "================================================================"
echo "[runner] Experiment trial runner (PID: $$)"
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
