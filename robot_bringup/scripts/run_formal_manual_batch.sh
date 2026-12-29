#!/usr/bin/env bash

# Lightweight formal-trial runner.
#
# Usage:
#   ./robot_bringup/scripts/run_formal_manual_batch.sh A 4 20
#
# This intentionally launches a completely fresh experiment stack
# for EVERY trial.

set -u

# Repository root, found from this script's own location, so the clone can have
# any folder name (readlink follows the links of a --symlink-install build).
REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../.." && pwd)"
if [ ! -f "$REPO/robot_bringup/scripts/run_experiment.py" ]; then
    echo "ERROR: run this script from the cloned repository (robot_bringup/scripts/)." >&2
    exit 1
fi
WS="$HOME/ros2_ws"

OUT="$WS/experiment_output/final_manual"
EVENTS="$OUT/events"
LOGS="$OUT/logs"
LAUNCH_LOGS="$OUT/launch_logs"

COND="${1:-}"
START="${2:-}"
END="${3:-}"

if [[ -z "$COND" || -z "$START" || -z "$END" ]]; then
    echo "Usage: $0 A|B|C START END"
    echo "Example: $0 A 4 20"
    exit 2
fi

case "$COND" in
    A)
        CONDITION="reference"
        SPAWN_ROCK="false"
        ;;
    B)
        CONDITION="intervention"
        SPAWN_ROCK="true"
        ;;
    C)
        CONDITION="deadman"
        SPAWN_ROCK="false"
        ;;
    *)
        echo "ERROR: condition must be A, B or C"
        exit 2
        ;;
esac

mkdir -p "$EVENTS" "$LOGS" "$LAUNCH_LOGS"

set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

# ------------------------------------------------------------
# HARD CLEAN
# ------------------------------------------------------------

hard_clean() {
    echo
    echo "============================================================"
    echo " HARD CLEAN"
    echo "============================================================"

    # IMPORTANT:
    # Do NOT use pkill patterns that can match this batch script itself.

    pkill -9 -f "gz sim" 2>/dev/null || true
    pkill -9 -f "gz-sim" 2>/dev/null || true
    pkill -9 -f "ruby.*gz" 2>/dev/null || true

    pkill -9 -f "ros2 launch" 2>/dev/null || true

    pkill -9 -f "parameter_bridge" 2>/dev/null || true
    pkill -9 -f "ros_gz" 2>/dev/null || true

    pkill -9 -f "amcl" 2>/dev/null || true
    pkill -9 -f "bt_navigator" 2>/dev/null || true
    pkill -9 -f "controller_server" 2>/dev/null || true
    pkill -9 -f "planner_server" 2>/dev/null || true
    pkill -9 -f "smoother_server" 2>/dev/null || true
    pkill -9 -f "behavior_server" 2>/dev/null || true
    pkill -9 -f "lifecycle_manager" 2>/dev/null || true
    pkill -9 -f "waypoint_follower" 2>/dev/null || true
    pkill -9 -f "velocity_smoother" 2>/dev/null || true
    pkill -9 -f "map_server" 2>/dev/null || true

    pkill -9 -f "robot_state_publisher" 2>/dev/null || true

    pkill -9 -f "arbitration_node" 2>/dev/null || true
    pkill -9 -f "cmd_vel_gate" 2>/dev/null || true
    pkill -9 -f "experiment_recorder" 2>/dev/null || true
    pkill -9 -f "teleop_sequence" 2>/dev/null || true
    pkill -9 -f "keyboard_teleop" 2>/dev/null || true

    # Deliberately NOT:
    #   pkill -f "run_experiment"
    #
    # because this script is named run_formal_manual_batch.sh and we
    # don't want another self-kill situation.

    sleep 5

    ros2 daemon stop >/dev/null 2>&1 || true
    sleep 2
    ros2 daemon start >/dev/null 2>&1 || true

    sleep 3

    echo "[batch] cleanup complete"
}

# ------------------------------------------------------------
# CHECK FOR OBVIOUS SURVIVORS
# ------------------------------------------------------------

check_clean() {

    SURVIVORS="$(
        pgrep -fa \
        "gz sim|gz-sim|ruby.*gz|amcl|bt_navigator|controller_server|planner_server|smoother_server|behavior_server|experiment_recorder|arbitration_node|teleop_sequence" \
        2>/dev/null || true
    )"

    # pgrep may see the shell command containing the search pattern.
    # Remove our own batch script from the report.
    SURVIVORS="$(echo "$SURVIVORS" | grep -v "run_formal_manual_batch.sh" || true)"

    if [[ -n "$SURVIVORS" ]]; then
        echo
        echo "ERROR: stale ROS/Gazebo processes remain:"
        echo "$SURVIVORS"
        return 1
    fi

    return 0
}

# ------------------------------------------------------------
# WAIT FOR RECORDER / STACK
# ------------------------------------------------------------


wait_for_nav2_active() {
    echo "[batch] waiting for Nav2 to become ACTIVE..."

    for _ in $(seq 1 60); do
        state="$(ros2 lifecycle get /bt_navigator 2>/dev/null || true)"

        if echo "$state" | grep -q "^active"; then
            echo "[batch] bt_navigator ACTIVE"
            return 0
        fi

        sleep 2
    done

    echo "ERROR: bt_navigator did not become ACTIVE within 120 s"

    echo "[batch] lifecycle snapshot:"
    ros2 lifecycle get /map_server 2>/dev/null || true
    ros2 lifecycle get /amcl 2>/dev/null || true
    ros2 lifecycle get /controller_server 2>/dev/null || true
    ros2 lifecycle get /bt_navigator 2>/dev/null || true

    return 1
}

wait_for_stack() {

    echo "[batch] waiting for experiment stack..."

    # Give launch time to create Gazebo, Nav2 and recorder.
    for _ in $(seq 1 60); do

        if ros2 node list 2>/dev/null | grep -q "/experiment_recorder"; then
            echo "[batch] experiment_recorder discovered"
            return 0
        fi

        sleep 2
    done

    echo "ERROR: experiment stack did not become ready within 120 s"
    return 1
}

# ------------------------------------------------------------
# INITIAL CLEAN
# ------------------------------------------------------------

cd "$REPO" || exit 1

hard_clean

if ! check_clean; then
    echo "ABORTING before first trial."
    exit 1
fi

# ------------------------------------------------------------
# TRIAL LOOP
# ------------------------------------------------------------

for N in $(seq "$START" "$END"); do

    NUM=$(printf "%02d" "$N")
    TRIAL_ID="${COND}_${NUM}"

    EVENT_CSV="$EVENTS/${TRIAL_ID}.csv"
    RUN_LOG="$LOGS/${TRIAL_ID}.log"
    LAUNCH_LOG="$LAUNCH_LOGS/${TRIAL_ID}_launch.log"

    echo
    echo "################################################################"
    echo "#"
    echo "#   FORMAL TRIAL: $TRIAL_ID"
    echo "#   CONDITION:    $CONDITION"
    echo "#   EVENT CSV:    $EVENT_CSV"
    echo "#"
    echo "################################################################"
    echo

    # Never silently overwrite an existing formal dataset.
    if [[ -e "$EVENT_CSV" || -e "$RUN_LOG" ]]; then
        echo "ERROR: output already exists for $TRIAL_ID."
        echo "Refusing to overwrite a formal trial."
        echo
        echo "EVENT: $EVENT_CSV"
        echo "LOG:   $RUN_LOG"
        exit 1
    fi

    # --------------------------------------------------------
    # Fresh experiment stack
    # --------------------------------------------------------

    echo "[batch] launching fresh stack for $TRIAL_ID"

    ros2 launch robot_bringup experiment.launch.py \
        spawn_rock:="$SPAWN_ROCK" \
        scripted_teleop:=true \
        event_csv_path:="$EVENT_CSV" \
        >"$LAUNCH_LOG" 2>&1 &

    LAUNCH_PID=$!

    echo "[batch] launch PID=$LAUNCH_PID"

    if ! wait_for_stack; then
        echo
        echo "STACK START FAILURE: $TRIAL_ID"
        echo "Launch log:"
        echo "  $LAUNCH_LOG"

        hard_clean
        exit 1
    fi

    # Extra settling time.
    echo "[batch] allowing ROS/Nav2 discovery to settle..."
    sleep 5

    # Recorder presence does NOT prove Nav2 lifecycle bringup completed.
    # Do not start run_experiment.py until bt_navigator is actually active.
    if ! wait_for_nav2_active; then
        echo
        echo "NAV2 START FAILURE: $TRIAL_ID"
        echo "Launch log:"
        echo "  $LAUNCH_LOG"

        hard_clean
        exit 1
    fi

    # --------------------------------------------------------
    # Run exactly ONE experiment
    # --------------------------------------------------------

    echo
    echo "[batch] starting $TRIAL_ID"
    echo

    set +e

    python3 robot_bringup/scripts/run_experiment.py \
        --condition "$CONDITION" \
        --trial-id "$TRIAL_ID" \
        2>&1 | tee "$RUN_LOG"

    RUN_RC=${PIPESTATUS[0]}

    set -e

    echo
    echo "[batch] run_experiment exit code = $RUN_RC"

    # --------------------------------------------------------
    # Determine result from the actual RESULT line
    # --------------------------------------------------------

    RESULT_LINE="$(grep '\[run_experiment\] RESULT' "$RUN_LOG" | tail -n 1 || true)"

    echo "[batch] $RESULT_LINE"

    if [[ "$RUN_RC" -ne 0 ]] || ! echo "$RESULT_LINE" | grep -q "outcome=SUCCESS"; then

        echo
        echo "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
        echo " TRIAL FAILED: $TRIAL_ID"
        echo "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!"
        echo
        echo "The batch WILL NOT continue automatically."
        echo
        echo "Run log:"
        echo "  $RUN_LOG"
        echo
        echo "Launch log:"
        echo "  $LAUNCH_LOG"

        hard_clean

        exit 1
    fi

    echo
    echo "============================================================"
    echo " SUCCESS: $TRIAL_ID"
    echo "============================================================"

    # --------------------------------------------------------
    # Kill this entire stack before next trial
    # --------------------------------------------------------

    hard_clean

    if ! check_clean; then
        echo
        echo "ERROR: cleanup verification failed after $TRIAL_ID."
        echo "NOT launching $((N + 1))."
        exit 1
    fi

    echo
    echo "[batch] $TRIAL_ID safely completed."
    echo "[batch] preparing next trial..."
    echo

done

echo
echo "################################################################"
echo "#"
echo "#   ALL REQUESTED $COND TRIALS COMPLETED SUCCESSFULLY"
echo "#"
echo "################################################################"

hard_clean

exit 0
