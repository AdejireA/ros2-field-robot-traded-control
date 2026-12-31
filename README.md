# ros2-field-robot-traded-control

Simulation of a crop-row scouting robot that an operator can take over at any
time, and that stops if its autonomous commands are lost. Final Year Project,
Department of Electrical and Electronics Engineering, Federal University of
Technology, Akure (FUTA).

A TurtleBot3 Waffle drives a fixed route through a maize field in Gazebo
Harmonic, using ROS 2 Jazzy and Nav2. One node, `arbitration_node`, decides
whether the operator or Nav2 controls the robot. It is the only node that
publishes `/cmd_vel`, the topic that moves the robot. The repository holds that
node, the simulated field, and the programs that ran and analysed 60 trials.

This is a simulation study. It is not a field trial or a safety certification.

## How it works

```
 keyboard_teleop or teleop_sequence          Nav2
              │                                │
              │                          cmd_vel_gate   (experiment only)
              │ /cmd_vel_teleop                │ /cmd_vel_auto
              └──────────►  arbitration_node  ◄┘
               /mode ─────►        │
                                   │ /cmd_vel
                                   ▼
                             Gazebo robot
```

- **Manual mode** forwards `/cmd_vel_teleop` and ignores Nav2. The robot starts
  in this mode.
- **Autonomous mode** forwards `/cmd_vel_auto` and ignores the operator.
- Switching from autonomous to manual sends one stop command straight away.
- In autonomous mode, if no command has arrived for 0.5 s, the node commands a
  stop. The check runs at 20 Hz. Manual mode has no such timeout; the manual
  command nodes send zeros when idle.
- The mode is set by publishing `auto` or `manual` on `/mode`. The current mode
  is published once per second on `/current_mode`.

All velocity topics use `geometry_msgs/TwistStamped`.

| Package | Contents |
|---|---|
| `mode_arbitration` | `arbitration_node` |
| `teleop_node` | `keyboard_teleop`, manual driving from the keyboard |
| `farm_world` | The field and the rock used in Condition B |
| `nav2_config` | Nav2 and AMCL parameters |
| `robot_bringup` | Launch files, experiment and analysis scripts, tests |
| `robot_description` | An earlier custom robot model, not used in the experiment |

## Install

Ubuntu 24.04, ROS 2 Jazzy (desktop) and Gazebo Harmonic are needed.

```bash
sudo apt install \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-slam-toolbox ros-jazzy-ros-gz ros-jazzy-joint-state-publisher \
  python3-numpy python3-pil python3-matplotlib

mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/AdejireA/ros2-field-robot-traded-control.git
git clone https://github.com/FieldRobotEvent/virtual_maize_field.git   # maize models

cd ~/ros2_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# Write the field map to ~/ros2_ws/src/nav2_config/maps/ (once)
python3 src/ros2-field-robot-traded-control/robot_bringup/scripts/generate_farm_map.py
```

Source both `setup.bash` files in every new terminal. The batch scripts expect
the workspace at `~/ros2_ws`. For a map stored elsewhere, pass
`map_file:=/path/to/farm_map.yaml` to the launch files.

## Drive the robot

```bash
# Terminal 1: field, robot, Nav2 and arbitration
ros2 launch robot_bringup full_system.launch.py

# Terminal 2: drive with w/a/s/d or the arrow keys, k to quit
ros2 run teleop_node keyboard_teleop
```

To let Nav2 drive instead:

```bash
ros2 topic pub /mode std_msgs/msg/String "data: 'auto'" --once
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: -6.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

## The experiment

The field is 22 m by 24 m. Five planted ridges leave four corridors. A mission
has 15 waypoints: the robot drives each corridor once and returns to its start.
The route and the field dimensions are in `experiment_common.py`.

| Condition | Script name | What happens |
|---|---|---|
| A | `reference` | Undisturbed mission |
| B | `intervention` | A rock that is not on the map blocks Corridors 1 and 3. At each one the Nav2 goal is cancelled, manual mode is requested, `teleop_sequence` drives around the rock, and Nav2 resumes |
| C | `deadman` | In Corridor 2, while the robot is moving, `cmd_vel_gate` stops forwarding Nav2 commands. The trial ends when the robot has stopped |

Conditions A, B and C each have 20 accepted trials, and the whole stack was restarted before
every trial. In Condition B a program takes the operator's place so that every
takeover follows the same procedure. It uses the same topic as the keyboard.

Ten attempts were rejected and repeated, nine in Condition A and one in
Condition C. In eight the navigation software did not finish starting. In one
the simulator froze partway, and in one the computer lost power.

### Results

Mean ± sample standard deviation, in simulation time.

| Measure | Result |
|---|---|
| Successful trials | 20/20 in each condition |
| Mission time, A | 388.73 ± 1.49 s |
| Mission time, B | 431.57 ± 3.08 s |
| Takeovers without recorded rock contact | 40/40 |
| Manual request to rest | 0.021 ± 0.006 s |
| Nav2 commands issued after the manual request | 80, none forwarded |
| Bypass duration | 31.10 ± 1.30 s |
| Autonomy request to motion | 1.10 ± 0.25 s |
| Command loss to zero command | 0.527 ± 0.018 s |
| Command loss to rest | 0.553 ± 0.018 s |
| Distance after command loss | 0.177 ± 0.020 m (estimated pose), 0.177 ± 0.008 m (odometry) |

One row per trial is in
[`results/final/trial_summary.csv`](results/final/trial_summary.csv). The top of
[`analyse_experiment.py`](robot_bringup/scripts/analyse_experiment.py) defines
the columns. The raw recordings of all 60 trials and the ten rejected attempts are
in the [`raw-data`](https://github.com/AdejireA/ros2-field-robot-traded-control/releases/tag/raw-data)
release.

### Follow-up conditions

These two were added after the 60 trials and run on 31 December 2026, with 20
accepted trials each.

| Condition | Script name | What happens |
|---|---|---|
| D | `active_goal` | Same as B, but the Nav2 goal is not cancelled. Nav2 keeps sending commands while `teleop_sequence` drives, and the arbitration node has to block them |
| E | `manual_loss` | Beside the rock in Corridor 1, `teleop_sequence` stops sending commands without a final zero. The manual timeout has to stop the robot, and the trial ends there |

The arbitration node now has a manual timeout, set by the `manual_timeout`
parameter (0.5 s, 0 = off). It also discards a leftover manual command at the
start of each takeover. `experiment.launch.py` turns the timeout off by default,
as it was for A, B and C. The batch script turns it on for E only.

| Measure | Result |
|---|---|
| D: Nav2 commands issued during manual control, 40 takeovers | 27,697, none forwarded |
| D: manual request to rest | 0.024 ± 0.006 s |
| D: autonomy request to first Nav2 command | 0.030 ± 0.016 s |
| D: mission time | 429.29 ± 2.84 s |
| E: last manual command to zero command | 0.546 ± 0.016 s |
| E: last manual command to rest | 0.568 ± 0.018 s |
| E: distance after the last manual command (odometry) | 0.098 ± 0.003 m |

Five attempts were rejected and repeated. In two the navigation software did not
finish starting, and in two the computer lost its network connection. The fifth,
in D, was a failure of the bypass itself: `teleop_sequence` ran out of time about
3 cm short of its target. Counting it, 20 of 21 missions in D succeeded.

One row per accepted trial is in
[`results/followup/trial_summary.csv`](results/followup/trial_summary.csv). The
raw recordings, including the rejected attempts, are in the
[`raw-data-followup`](https://github.com/AdejireA/ros2-field-robot-traded-control/releases/tag/raw-data-followup)
release.

### Run it

Quick check, first corridor only. It exits with code 3 and is not a trial:

```bash
# Terminal 1
ros2 launch robot_bringup experiment.launch.py event_csv_path:=/tmp/check/events/check_01.csv

# Terminal 2, once `ros2 lifecycle get /bt_navigator` prints "active"
cd ~/ros2_ws/src/ros2-field-robot-traded-control
python3 robot_bringup/scripts/run_experiment.py --condition reference \
  --trial-id CHECK_01 --stop-after-waypoint corridor1_north_end
```

Full set, as used for the 60 trials:

```bash
./robot_bringup/scripts/run_formal_manual_batch.sh A 1 20
./robot_bringup/scripts/run_formal_manual_batch.sh B 1 20
./robot_bringup/scripts/run_formal_manual_batch.sh C 1 20
```

Follow-up conditions, starting with two pilot trials of each:

```bash
PILOT=1 ./robot_bringup/scripts/run_formal_manual_batch.sh D 1 2
PILOT=1 ./robot_bringup/scripts/run_formal_manual_batch.sh E 1 2
./robot_bringup/scripts/run_formal_manual_batch.sh D 1 20
./robot_bringup/scripts/run_formal_manual_batch.sh E 1 20
```

They are saved in `followup_active_goal` and `followup_manual_loss`, and pilot
trials in folders starting with `pilot_`, all under
`~/ros2_ws/experiment_output/`.

**The batch script force-stops every Gazebo, Nav2 and `ros2 launch` process on
the computer before each trial.** Output for A, B
and C goes to `~/ros2_ws/experiment_output/final_manual/`. The script does not overwrite an
existing trial, and it stops at the first failure.

`run_experiment_trials.sh` is an alternative runner with stricter readiness
checks and an index of every attempt. It was not used for the 60 trials.

### Analyse it

These steps do not need ROS:

```bash
python3 robot_bringup/scripts/analyse_experiment.py ~/ros2_ws/experiment_output/final_manual
python3 robot_bringup/scripts/plot_results.py   # charts from results/final/trial_summary.csv
```

The analysis writes `trial_summary.csv` to an `analysis` folder inside the
output directory. Copy it to `results/final/` to plot new data.

## Tests

```bash
cd robot_bringup/test
python3 test_handback_metrics.py
python3 test_followup_metrics.py
python3 test_reconcile_trial_index.py
./test_header_match.sh

# These import ROS packages, so source ROS and the workspace first
python3 test_experiment_launch_teleop_authority.py
python3 test_run_experiment_teardown.py
python3 test_run_intervention_nav_cancel.py
python3 test_teleop_sequence_fail_closed.py
python3 test_followup_conditions.py
```

## Limitations

- Nav2 plans on the saved map only. The live obstacle layer is off because the
  maize rows interfered with it, so Nav2 does not avoid anything missing from
  the map.
- A waypoint counts as reached within 0.25 m and 0.25 rad.
- `full_system.launch.py` places the robot with a fixed transform, which drifts
  on long routes. `experiment.launch.py` uses AMCL.
- Processes left over from an interrupted run can break the next launch. Check
  with `pgrep -af "gz sim"` and `pgrep -af nav2`.

## Earlier version

The tag `paper-experiments` marks the repository before it was tidied. It
includes an older evaluation from August that is not part of the results above,
and an earlier trial summary. Two hand-back timing measures in that summary were
misleading: one mostly measured the once-per-second mode status, and the other
counted the end of the manual turn as autonomous motion. They have been replaced
by the `autonomy_request_to_*` columns. The recorded trials are the same.

## License

Apache License 2.0. See [LICENSE](LICENSE).
