# ros2-farm-scout-FYP

**Design and Simulation-Based Evaluation of a Dual-Mode ROS 2 Agricultural Field Scouting Robot with Manual Override.**

A Final Year Project built on ROS 2 Jazzy and Gazebo Harmonic. A simulated
field robot drives a fixed scouting route through a maize field on its own,
and a supervisor can take manual control at any point. A small arbitration
node decides which source of motion commands is allowed to reach the wheels,
and stops the robot if the autonomous command stream goes silent.

This README is written for two readers at once: someone marking or reading
the project who needs to understand what was built and how it was evaluated,
and someone who is new to ROS 2. ROS 2 terms (node, topic, launch file, TF,
Nav2, and so on) are explained in plain English the first time they matter.
It does not try to be a ROS 2 textbook; the explanations are there to make
*this* project readable.

> **Two experiments live in this repository.** The current, final evaluation
> uses Conditions A, B and C and the scripts around `run_experiment.py`. An
> older evaluation (baseline / obstacle / deadman scenarios, `scout_mission.py`)
> is kept only as development history. If you are here for the FYP results,
> everything up to and including the "Final data and analysis" section is what
> you want. The older work is described separately under
> "Historical / original evaluation" near the end.

---

## 1. What the project is about

### The research problem

A field scouting robot should drive itself through crop rows most of the
time, but a human operator has to be able to take over instantly when
something goes wrong: an obstacle the navigation stack did not plan around,
a person walking into the field, a sensor glitch. Passing control back and
forth between an autonomous navigation stack and a human, without ever
letting both drive at once, and stopping safely if the autonomous side stops
responding, is the problem this project studies.

The work is a **simulation-based evaluation**. It measures how a dual-mode
control arrangement behaves in a repeatable Gazebo world. It is not a field
trial and it does not certify a real agricultural machine.

### The scouting scenario

The robot is a small four-wheeled scout in a fenced maize field of five crop
ridges. Its job is to travel once down each of the four lanes between the
ridges in a back-and-forth (serpentine) sweep, then return to where it
started. Along the way, depending on the experimental condition, it either
runs undisturbed, meets obstacles that force a manual takeover, or has its
autonomous command stream cut to test the fail-safe stop.

### What this project actually contributes

The simulator, the robot model, and the navigation stack are off-the-shelf
components wired together. The original engineering is:

- **`arbitration_node`** (package `mode_arbitration`): the node that sits
  between the autonomous and manual command sources and the robot, decides
  which one is authorised, and enforces a fail-safe stop.
- **The experiment harness** (`run_experiment.py` and its supporting nodes):
  a scripted, repeatable way to drive the whole system through Conditions A,
  B and C and record everything that happens, so the arbitration behaviour
  can be measured rather than asserted.

Everything else (the field, the map, the route, the analysis scripts) exists
to exercise and evaluate those two things.

---

## 2. ROS 2 concepts used in this project

If you already know ROS 2, skip this table. Every term is used exactly as
described here throughout the README.

| Concept | Plain meaning | How this project uses it |
|---|---|---|
| **Node** | One running program that does a specific job. | Navigation, arbitration, command recording, and the scripted takeover are each a separate node. |
| **Topic** | A named channel that nodes publish messages to and subscribe from. | Motion commands, mode requests, odometry and events all flow over topics. |
| **Publisher / subscriber** | A node that sends / receives messages on a topic. | `arbitration_node` subscribes to two command topics and publishes one. |
| **Message type** | The fixed shape of the data on a topic. | Velocity commands use `geometry_msgs/TwistStamped`; mode is `std_msgs/String`. |
| **`TwistStamped`** | A velocity command (linear + angular) plus a header with a timestamp and frame name. | The Gazebo Harmonic bridge expects the stamped form, so plain `Twist` would not connect. |
| **Launch file** | A Python script that starts many nodes at once with the right parameters. | `experiment.launch.py` brings up the whole experiment stack. |
| **Parameter** | A named setting read by a node at startup. | Nav2's behaviour is configured through `nav2_params.yaml`. |
| **TF (transform tree)** | ROS 2's bookkeeping of where each coordinate frame is relative to the others. | Used to know the robot's position on the map (`map` → `odom` → `base_link`). |
| **Odometry** | The robot's own estimate of how far it has moved, from wheel rotation. | Published on `/odom`; used for speed and as the base of the TF chain. |
| **Nav2** | The standard ROS 2 navigation framework (planning + path following). | Plans and drives each leg of the scouting route. |
| **AMCL** | A localisation method that matches live laser scans to a known map to correct the robot's estimated position. | Used by the final experiment so position error does not accumulate over a long route. |
| **Occupancy grid map** | A grid image marking which cells are free, occupied or unknown. | Built directly from the field geometry (no SLAM run) and used by Nav2. |
| **Lifecycle node** | A node with explicit states (unconfigured, inactive, active) brought up in order by a manager. | Most Nav2 servers are lifecycle nodes; a lifecycle manager activates them. |
| **Gazebo (Harmonic)** | The 3D physics simulator that runs the world and the robot. | Simulates the field, the maize, the walls and the TurtleBot3 Waffle. |
| **RViz** | A 3D viewer for ROS 2 data (robot, map, sensor data, paths). | Optional; useful for watching a run. Not required by any script. |
| **Workspace / colcon** | A directory of ROS 2 packages built together by the `colcon` tool. | This repo is a set of packages in `~/ros2_ws/src`. |
| **Sourcing `setup.bash`** | Running a script that puts ROS 2 and your built packages on the shell's path. | Needed in **every** new terminal before ROS 2 commands work. |

---

## 3. System architecture

### Conceptual view

```
        Operator (manual)          Autonomous navigation (Nav2)
                 │                              │
                 │  manual commands             │  planned motion commands
                 └──────────────┬───────────────┘
                                ▼
                     Control-mode arbitration
              (which source is authorised right now?)
                                │
                                ▼
                        Safety / fail-safe
              (force a stop if the autonomous stream goes silent)
                                │
                                ▼
                          Robot motion  ──►  Gazebo simulation
                                ▲
                                │  odometry, laser scan, TF
                                └───────  Sensors / navigation feedback
```

Autonomous navigation produces a stream of motion commands. Manual control
produces its own stream. The arbitration step decides which stream is
currently allowed to move the robot; only that one reaches the wheels. A
safety layer can override both and command a stop.

### ROS 2 implementation

The pieces above map onto real nodes and topics as follows.

- **Autonomous commands.** Nav2's controller plans a velocity and (through a
  smoother, and in the experiment through a gate, see below) it arrives on
  the topic `/cmd_vel_auto` as `TwistStamped`.
- **Manual commands.** Either `keyboard_teleop` (a person at the keyboard) or
  `teleop_sequence` (a scripted manoeuvre) publishes to `/cmd_vel_teleop`.
- **Arbitration.** `arbitration_node` subscribes to `/cmd_vel_auto`,
  `/cmd_vel_teleop`, and `/mode` (a `std_msgs/String`, `"auto"` or
  `"manual"`). It republishes whichever command matches the current mode to
  a single output topic, `/cmd_vel`. It also publishes the current mode once
  a second on `/current_mode`.
- **The robot.** A ROS↔Gazebo bridge forwards `/cmd_vel` into the simulator's
  differential-drive plugin. `/cmd_vel` is the only motion topic the bridge
  listens to, so nothing that fails arbitration can move the robot.
- **Feedback.** Gazebo publishes `/odom` (odometry), `/scan` (a 2D laser
  scan), `/imu`, a camera image, and the TF tree back into ROS 2.

The robot starts in **MANUAL** mode by design, so it does not move until
something explicitly switches it to AUTO.

Every velocity topic uses `TwistStamped`, not plain `Twist`. The Gazebo
Harmonic bridge and the Nav2 controller are both configured for the stamped
form.

### The packages

A ROS 2 **package** is a self-contained unit of code and configuration built
and installed together. This repository has six.

| Package | What it contains |
|---|---|
| `farm_world` | The Gazebo world (`worlds/farm.sdf`): ground, boundary walls, five cultivation ridges with maize, and the launch file that starts Gazebo with that world. Also the runtime-spawned obstruction model used only by Condition B. |
| `robot_description` | A custom agricultural-robot URDF from earlier development, retained for standalone visualisation (`display.launch.py` opens it in RViz). The final simulation-based evaluation uses the standard TurtleBot3 Waffle as the mobile platform, spawned from ROS's own `turtlebot3` packages, because the evaluated contribution is the dual-mode control, arbitration, recovery and fail-safe architecture, not custom robot modelling. |
| `mode_arbitration` | The project's core contribution: one node, `arbitration_node`. |
| `teleop_node` | `keyboard_teleop`, a node that turns w/a/s/d and arrow keys into `/cmd_vel_teleop` commands. |
| `nav2_config` | The Nav2 parameter file (`config/nav2_params.yaml`) and the directory where the generated map is expected. |
| `robot_bringup` | The launch files that assemble the system, plus all of the Python and shell scripts for running and analysing both the current and the historical evaluations. |

---

## 4. Dual-mode operation

### Manual mode

In MANUAL mode, `arbitration_node` forwards `/cmd_vel_teleop` to `/cmd_vel`
and ignores the autonomous stream. Two things can publish `/cmd_vel_teleop`:

- **`keyboard_teleop`** (`ros2 run teleop_node keyboard_teleop`): a person
  drives with the keyboard. Controls: `w`/`↑` forward, `s`/`↓` back, `a`/`←`
  and `d`/`→` turn, `q`/`e`/`z`/`c` diagonals, space or `x` to stop, `k` to
  quit. It must run in a real terminal because it reads raw keypresses. If no
  key is pressed for 0.4 s it commands a stop.
- **`teleop_sequence`**: a scripted state machine that performs one fixed
  obstacle-bypass manoeuvre (turn toward the open side, drive past the rock,
  return to the lane centre, realign) using the robot's measured pose to
  decide when each step is done. The final experiment uses this instead of a
  human so that Condition B results do not depend on operator skill.

### Autonomous mode

In AUTO mode, `arbitration_node` forwards `/cmd_vel_auto` to `/cmd_vel`. That
topic carries the output of the Nav2 controller (after smoothing). The
scouting mission is driven by `run_experiment.py`, which sends Nav2 one goal
pose at a time along the route.

### Switching modes

Mode is a topic, not a service. Anything can request a mode by publishing to
`/mode`:

```bash
ros2 topic pub /mode std_msgs/msg/String "data: 'auto'"   --once
ros2 topic pub /mode std_msgs/msg/String "data: 'manual'" --once
```

During an experiment, `run_experiment.py` publishes these requests itself at
the scripted moments and then waits for `/current_mode` to confirm the
change before proceeding.

### Preventing unauthorised commands from driving the robot

Only `/cmd_vel` reaches the Gazebo bridge, and only `arbitration_node`
publishes `/cmd_vel`. A stray publisher on `/cmd_vel_auto` or
`/cmd_vel_teleop` can only ever affect the robot if its stream is the one
currently selected by `/mode`. When the mode switches from AUTO to MANUAL,
`arbitration_node` immediately publishes one stop command so the robot does
not coast on the last autonomous command.

### Fail-safe stop (dead-man timeout)

While in AUTO mode, if no `/cmd_vel_auto` message arrives for
**`AUTO_TIMEOUT` = 0.5 s**, `arbitration_node` assumes the autonomous stack
has stalled or crashed and publishes a stop command on its own, without
waiting for a human. This timeout applies only in AUTO mode. MANUAL mode has
no equivalent: whatever publishes `/cmd_vel_teleop` is responsible for its
own stop (both teleop nodes send zeros when idle).

Condition C exists to test that this specific 0.5 s branch works, and to
distinguish it from any other reason the robot might stop.

---

## 5. The simulation environment

The world is defined in `farm_world/worlds/farm.sdf`. The maize plant models
come from the separately cloned `virtual_maize_field` repository (see
"Building").

**Layout.**

- A rectangular field, boundary walls at `x = ±11 m` and `y = ±12 m`
  (0.5 m tall).
- **Five cultivation ridges** along `x = -8, -4, 0, 4, 8 m`. Each ridge is a
  low rounded soil mound (0.60 m wide at ground level, 0.18 m tall) running
  the length of the field in `y`, carrying a dense row of 19 maize plants at
  1 m spacing (`y = -9 … 9`), for 95 plants total. Visual and collision
  geometry are the same cylinder, so the robot contacts the mound exactly
  where it looks like it should.
- **Four navigable lanes ("corridors")** between the ridges, centred at
  `x = -6, -2, 2, 6 m`. Each has 1.70 m of clearance from the lane centre to
  either ridge surface.
- **Robot spawn**: `(-9.5, -10.0)`, facing north (`yaw = π/2`), in the open
  strip ("headland") south of the ridges.
- **No obstacles in the base world.** The obstruction rock used by
  Condition B is a separate model spawned into the running simulation only
  for that condition (see "Final experimental design"). Conditions A and C
  run the field completely clear.

**Why it is built this way.** The geometry is fixed and known, so the
occupancy map can be generated directly from coordinates instead of by
driving a SLAM run, and every trial starts from an identical world. The
ridges are continuous physical barriers (not gaps between discrete plants),
so a lane is a genuine corridor. The single deliberate gap next to the
Condition B rock is what forces a specific, repeatable manual manoeuvre.

---

## 6. Navigation and localisation

**Nav2** is the ROS 2 navigation framework. Given a goal pose in the `map`
frame, it plans a path over a costmap and drives the robot along it with a
local controller (here, DWB), reporting when the goal is reached, failed or
cancelled. `run_experiment.py` uses `nav2_simple_commander`'s
`BasicNavigator` to send one route pose at a time.

**The map.** `generate_farm_map.py` writes an occupancy grid
(`farm_map.pgm` + `farm_map.yaml`, 0.05 m per cell) directly from the known
wall and ridge coordinates in `farm.sdf`. It is fast and exactly repeatable,
but only as accurate as the numbers in that script, and it will never show
anything that is not written into it (the Condition B rock is deliberately
absent from the map, so Nav2 plans straight through it and the operator has
to intervene).

**Knowing where the robot is.** The frame chain is always the same three
links:

```
map  ──►  odom  ──►  base_link
 │          │            └─ the robot itself
 │          └─ the robot's dead-reckoning frame; drifts away from map
 │             as wheel-odometry error accumulates
 └─ the field's fixed coordinate system (ridges, corridors, waypoints)
```

Something has to publish the first link (`map` → `odom`) for a position to
mean anything in map coordinates. This project has **two** localisation
modes, chosen by a launch argument, and never both at once:

| Launch path | `map` → `odom` publisher | Used by |
|---|---|---|
| `navigation.launch.py experiment:=false` (default) | A single **static transform** fixed at launch to the known spawn pose. Never updated. | `full_system.launch.py`; the historical evaluation. |
| `navigation.launch.py experiment:=true` | **AMCL**, continuously re-localising against the static map and the live `/scan`. | `experiment.launch.py`; **the final experiment**. |

The final experiment uses AMCL because the static transform cannot correct
for odometry drift: on the long four-corridor route, a runtime diagnostic
found the robot's true Gazebo pose and Nav2's believed pose disagreeing by
about half a metre after just the first corridor, growing until the robot
physically drove into a ridge while Nav2 still believed it was in open lane.
AMCL is seeded at the known spawn pose (`nav2_params.yaml`,
`amcl.initial_pose`) so it starts already localised.

Every position check in the experiment code goes through a small helper
(`MapPoseTracker` in `experiment_common.py`) that asks TF directly for
`map` → `base_link`, so it is correct whichever mode is active. Raw `/odom`
is still read, but only for frame-independent quantities such as the robot's
current speed.

**Obstacle avoidance is deliberately limited.** The costmaps' live
laser-based obstacle layer is not in the active plugin list; the maize rows
were interfering with scan-based detection along the lanes. Path planning
uses the static map only. A "succeeded" waypoint therefore means the robot
reached the goal tolerance (0.25 m / 0.25 rad), not that a collision-free
path was verified.

---

## 7. The scouting route

The route is defined once, in `experiment_common.ROUTE`, and shared by all
three conditions so that any measured difference between conditions comes
from the condition and not from a different mission. It is **15 waypoints**
(15 legs, counting the spawn-to-first-waypoint move as leg 0).

Conceptually: leave the spawn point, drive the full length of each of the
four corridors in turn (north, south, north, south) with a staged crossing
of the headland between each, then return home along the southern headland
to the spawn pose.

Each headland crossing is split into a sideways move (heading unchanged)
followed by a separate turn on the spot, and `run_experiment.py`
independently checks the robot's actual measured heading (via TF) before
allowing the next long leg to start. A single combined "move and turn" goal
was found to let the controller swing wide into a ridge end.

<details>
<summary>Full waypoint list (map-frame coordinates, from <code>experiment_common.py</code>)</summary>

| Leg | Waypoint | x | y | Heading | Role |
|---|---|---|---|---|---|
| 0 | `corridor1_join` | -6.0 | -10.0 | N | Leave spawn, enter Corridor 1 |
| 1 | `corridor1_north_end` | -6.0 | 10.7 | N | Up Corridor 1 — **intervention B1** fires here (Condition B) |
| 2 | `north_headland_lateral` | -2.0 | 10.7 | N | Sideways to Corridor 2, heading unchanged |
| 3 | `corridor2_align_south` | -2.0 | 10.7 | S | Turn on the spot to face south |
| 4 | `corridor2_south_end` | -2.0 | -10.7 | S | Down Corridor 2 — **command loss** fires here (Condition C) |
| 5 | `south_headland_lateral` | 2.0 | -10.7 | S | Sideways to Corridor 3 |
| 6 | `corridor3_align_north` | 2.0 | -10.7 | N | Turn to face north |
| 7 | `corridor3_north_finish` | 2.0 | 10.7 | N | Up Corridor 3 — **intervention B2** fires here (Condition B) |
| 8 | `north_headland_lateral_c4` | 6.0 | 10.7 | N | Sideways to Corridor 4 |
| 9 | `corridor4_align_south` | 6.0 | 10.7 | S | Turn to face south |
| 10 | `corridor4_south_finish` | 6.0 | -10.7 | S | Down Corridor 4 |
| 11 | `rth_align_west` | 6.0 | -10.7 | W | Turn to face west |
| 12 | `rth_south_headland_west` | -9.5 | -10.7 | W | Return home along the southern headland |
| 13 | `rth_align_home` | -9.5 | -10.7 | N | Turn to face north |
| 14 | `home` | -9.5 | -10.0 | N | Final approach to the spawn pose — mission finish |

</details>

Conditions A and B drive the whole route, including the return home; mission
success requires the robot to actually finish within 0.40 m of the spawn
pose. Condition C stops at its measurement point on Corridor 2 and does not
continue.

---

## 8. Prerequisites and building

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy (desktop install)
- Gazebo Harmonic
- These ROS packages:

```bash
sudo apt install \
  ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-nav2-bringup ros-jazzy-nav2-simple-commander \
  ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz ros-jazzy-joint-state-publisher
```

- Python 3 with `numpy`, `Pillow` and `matplotlib` (only needed for map
  generation and the analysis/plot scripts, not for running the simulation):

```bash
pip install numpy Pillow matplotlib --break-system-packages
```

(`--break-system-packages` is required on Ubuntu 24.04's system Python. If
you use a virtual environment, drop that flag.)

### Get the code

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <this-repo-url> ros2-farm-scout-FYP
git clone https://github.com/FieldRobotEvent/virtual_maize_field.git
```

`virtual_maize_field` supplies the maize plant models
(`model://maize_01` / `maize_02`). Without it the Gazebo world fails to load.

### Build

```bash
cd ~/ros2_ws
colcon build --symlink-install
```

### Generate the map (once, after building)

```bash
python3 ~/ros2_ws/src/ros2-farm-scout-FYP/robot_bringup/scripts/generate_farm_map.py
```

This writes `farm_map.pgm` and `farm_map.yaml` to
`~/ros2_ws/src/nav2_config/maps/` (a directory beside your workspace `src/`,
not inside the cloned repo, and not the same as the repo's own `nav2_config`
package folder). That path is the default value of the `map_file` launch
argument, so nothing else needs configuring once it has been run.

> **Note on paths.** The launch files' `map_file` defaults, and a few paths
> in the batch scripts, are written as absolute paths under
> `/home/ssrlserg1/ros2_ws/...`. On a different machine or username, pass
> `map_file:=...` explicitly or edit those defaults.

---

## 9. Beginner quick start

ROS 2 systems run many processes at once, so you will use several terminals.
**Every new terminal needs the environment sourced first:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Do that at the top of every terminal below.

### Terminal 1 — bring the system up

```bash
ros2 launch robot_bringup full_system.launch.py
```

This starts Gazebo with the field, spawns the TurtleBot3 Waffle, starts the
ROS↔Gazebo bridge, brings up the full Nav2 stack (with the static-transform
localisation), and starts `arbitration_node`. Wait until the Nav2 log
messages settle. A Gazebo window opens showing the field from directly
above, north up.

Launch arguments (override as `name:=value`):

| Argument | Default | Effect |
|---|---|---|
| `use_sim_time` | `true` | Use Gazebo's clock. |
| `use_slam` | `false` | `true` runs SLAM Toolbox for live mapping instead of the saved map. |
| `map_file` | generated map path | Absolute path to the map YAML. |
| `nav2` | `true` | `false` skips the whole Nav2 stack (mapping-only runs). |

### Terminal 2 — look around

```bash
ros2 node list                       # every running node
ros2 topic list                      # every topic
ros2 topic echo /current_mode        # the arbitration node's current mode (starts "manual")
ros2 topic echo /odom                # streaming odometry
```

### Terminal 3 — drive it manually

```bash
ros2 run teleop_node keyboard_teleop
```

The robot is in MANUAL mode by default, so keypresses move it immediately.
Press `k` to quit teleop.

### Switch to autonomous

The robot will not move autonomously until you both switch the mode and give
Nav2 a goal:

```bash
# Terminal 2
ros2 topic pub /mode std_msgs/msg/String "data: 'auto'" --once

# Terminal 3 — send one navigation goal
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: -6.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

Switch back with `data: 'manual'`.

### Stop and clean up

`Ctrl-C` in Terminal 1 shuts the stack down. If a previous run left
processes behind (Gazebo, Nav2), they can interfere with the next launch;
see the warning in the last section.

### A safe first functional test

Before running any batch, check one scripted trial end-to-end with the
built-in diagnostic flag, which drives the real route but stops cleanly
after the first corridor:

```bash
# Terminal 1
ros2 launch robot_bringup experiment.launch.py \
  event_csv_path:=/tmp/smoke/events/smoke_01.csv

# Terminal 2, once bt_navigator is active
python3 ~/ros2_ws/src/ros2-farm-scout-FYP/robot_bringup/scripts/run_experiment.py \
  --condition reference --trial-id SMOKE_01 \
  --stop-after-waypoint corridor1_north_end
```

It exits with code 3 and prints `outcome=DIAGNOSTIC_STOP`. This is not a
formal trial and is never recorded as one.

---

## 10. Final experimental design

The final evaluation is **60 accepted simulation trials**:

| Condition | Name | Trials |
|---|---|---|
| A | reference | 20 |
| B | intervention | 20 |
| C | deadman (induced command loss) | 20 |

All three drive the identical 15-waypoint route. Every trial launches a
completely fresh stack (Gazebo, Nav2, arbitration, recorder), so trials do
not contaminate one another.

### Condition A — reference

The robot drives the whole route autonomously with nothing else happening:
no obstruction, no induced failure. It is the undisturbed reference the other
two conditions are compared against. A trial succeeds only if every waypoint
including the return-to-home leg is reached and the robot finishes near the
spawn pose.

### Condition B — manual intervention

Two obstruction rocks are spawned into the running world for this condition
only (they are not in `farm.sdf` and not in the planning map). One sits in
Corridor 1, one in Corridor 3, as geometrically identical copies so the two
takeovers are directly comparable. Each rock blocks most of its lane with
one open bypass gap.

Each intervention runs the same cycle:

```
autonomous approach
  → robot comes within the trigger distance of the rock
  → Nav2 goal for that leg is cancelled and confirmed stopped
  → mode switched AUTO → MANUAL (confirmed)
  → scripted teleop_sequence steers around the rock and back to the lane centre
  → mode switched MANUAL → AUTO (confirmed)
  → a fresh Nav2 goal resumes the same leg
mission continues
```

The two events (B1 in Corridor 1, B2 in Corridor 3) are two intervention
*instances within one mission*, measured separately, not two separate
trials. If the scripted manoeuvre fails any of its geometric checks, the
intervention fails closed: the robot stays in MANUAL and stops, and no
autonomous resume is attempted.

### Condition C — command loss / fail-safe

A relay node, `cmd_vel_gate`, normally forwards Nav2's smoothed output
(`/cmd_vel_nav`) unchanged to `/cmd_vel_auto`. Partway down Corridor 2,
while the robot is cruising in a straight line under a fresh non-zero
autonomous command, the experiment tells the gate to stop forwarding. Nav2
keeps planning and publishing as if nothing changed, but `/cmd_vel_auto`
goes silent. `arbitration_node` is untouched and unaware of the gate; its
own 0.5 s dead-man timeout is the only thing that can stop the robot.

```
autonomous movement in Corridor 2
  → gate closes (command stream goes silent, confirmed via /gate/state)
  → arbitration_node's 0.5 s AUTO_TIMEOUT elapses
  → arbitration_node publishes a stop
  → robot comes to rest (measured from /odom)
Nav2 goal is cancelled only afterwards, for teardown
```

Condition C ends at that measured stop. It does not resume or continue the
route.

The safety significance is bounded: this is evidence that one specific
timeout branch behaves correctly in simulation, not a safety certification.

---

## 11. What is measured

`analyse_experiment.py` reads the raw event trace of each trial and derives
the metrics below, **separately per condition**. The plain-language meaning
is given first; the CSV column names in `trial_summary.csv` are in
parentheses for readers who want to go to the data.

### All conditions

- **Mission success** — did the trial meet its condition's full success
  criterion (`mission_success`, `safety_stop_success` for C).
- **Waypoints completed** (`waypoint_success_count` / `waypoint_total_count`).
- **Mission completion time**, seconds of simulated time from first waypoint
  to last (`mission_completion_time_s`). Conditions A and B only; C stops
  early.

### Condition B, per intervention instance (`b1_…`, `b2_…`)

- **Mode-confirmation latency** — time from the mode request being sent to
  the arbitration handshake confirming it, for AUTO→MANUAL and MANUAL→AUTO
  (`auto_to_manual_mode_confirmation_s`,
  `manual_to_auto_mode_confirmation_s`). This is the arbitration handshake
  only, kept distinct from the three below.
- **Command-output response** — time until `/cmd_vel` actually drops to zero
  after the takeover request, and rises again after the hand-back
  (`auto_to_manual_command_response_s`,
  `manual_to_auto_command_response_s`).
- **Physical stopping time and distance** — how long the robot itself takes
  to come to rest after the takeover, and how far it travels doing so
  (`physical_stopping_time_s`, `physical_stopping_distance_m`).
- **Manual manoeuvre duration** — how long the scripted bypass takes
  (`manual_manoeuvre_duration_s`).
- **Motion-resume latency** — time from the hand-back until the robot is
  moving under autonomous control again (`motion_resume_latency_s`).
- **Intervention success** and, separately, whether the rock's contact
  sensor was available and whether the robot touched either rock
  (`intervention_success`, `collision_sensor_available`,
  `robot_rock_collision`).

### Condition C

Condition C success is a **10-point causal chain** (`causal_chain`,
`safety_stop_success`, `causal_failure_reason`), not simply "the robot
stopped". Among other things it checks that the robot was moving under a
fresh command before the loss, that the mode stayed AUTO the whole time,
that the arbitration timeout warning actually appeared in the log, that the
command output went to zero before the robot physically stopped, and that
Nav2 was not cancelled until after the measurement.

Timing metrics:

- **Command-loss response time** — from the last autonomous command before
  the gate closed to the safety-zero command
  (`deadman_command_response_s`; expected near 0.5 s if the timeout branch
  fired). A separate flag confirms the value is above the 0.45 s floor that
  rules out any faster mechanism (`deadman_timeout_branch_confirmed`).
- **Total stopping time** — loss to physical rest (`deadman_total_stop_s`).
- **Post-failure travel distance** — how far the robot moved between the
  command loss and coming to rest (`post_failure_travel_distance_m`).

---

## 12. Running the final experiment

### The batch runner

`run_formal_manual_batch.sh` runs one condition over a range of trial
numbers, launching a fresh stack per trial:

```bash
./robot_bringup/scripts/run_formal_manual_batch.sh <A|B|C> <START> <END>
```

It maps the condition letter to `run_experiment.py`'s condition name and
sets whether the Condition B rocks are spawned:

| Letter | `--condition` | Rocks spawned |
|---|---|---|
| `A` | `reference` | no |
| `B` | `intervention` | yes |
| `C` | `deadman` | no |

The full 60-trial run is:

```bash
./robot_bringup/scripts/run_formal_manual_batch.sh A 1 20
./robot_bringup/scripts/run_formal_manual_batch.sh B 1 20
./robot_bringup/scripts/run_formal_manual_batch.sh C 1 20
```

For each trial the script: hard-cleans any leftover ROS/Gazebo processes and
restarts the ROS 2 daemon; launches `experiment.launch.py`; waits for the
recorder node and then for `bt_navigator` to reach the ACTIVE lifecycle
state; runs exactly one `run_experiment.py`; reads the `RESULT` line from
the trial log; and only continues to the next trial if that line says
`outcome=SUCCESS`.

**Safeguards.**

- It **refuses to overwrite** an existing event CSV or run log. A formal
  trial's data cannot be silently replaced; you must move or rename it
  first.
- On any failure (launch failure, Nav2 not active, non-success result, stale
  processes surviving cleanup) it stops the whole batch and does **not**
  launch the next trial.
- Its `pkill` patterns are written so they cannot match the batch script
  itself.

### Do not run the full batch just to test the repo

60 fresh Gazebo launches take a long time and are only meaningful as a data
collection run. To check that the repository works, use the diagnostic
single-trial smoke test in the quick-start section, or run one real trial:

```bash
ros2 launch robot_bringup experiment.launch.py \
  event_csv_path:=/tmp/one/events/reference_01.csv
# then, once bt_navigator is active:
python3 robot_bringup/scripts/run_experiment.py --condition reference --trial-id ONE_01
```

### The other batch runner

`run_experiment_trials.sh` is a second, fully automated runner
(`<condition> <start> <end> [output_subdir]`). It also relaunches between
trials, but adds a stricter readiness gate (`reset_trial.py`, which waits
for specific subsystem states rather than sleeping) and dual bookkeeping in
`trials_index_v2.csv`: a `runtime_status` written when the trial process
exits, and a `scientific_status` written afterwards by
`reconcile_trial_index.py` running the offline analyser. It is the more
elaborate tool, but the accepted 60-trial dataset was collected with
`run_formal_manual_batch.sh`.

---

## 13. Final data and analysis

### Where trial output goes

`run_formal_manual_batch.sh` writes **outside the repository**, under
`~/ros2_ws/experiment_output/final_manual/`:

| Path | Contents |
|---|---|
| `events/<TRIAL>.csv` | The raw sim-clock event trace for one trial: one row per message field, columns `sample_id, sim_t, wall_t, topic, field, value, header_stamp, frame_id, child_frame_id`. Written by `experiment_recorder`. |
| `logs/<TRIAL>.log` | The full stdout of `run_experiment.py` for that trial. |
| `launch_logs/<TRIAL>_launch.log` | The stack launch output for that trial. |
| `invalid_attempts/` | Traces from attempts that were rejected (launch failure, interruption, and similar) and re-run. |
| `analysis/` | Analyser output (below). |

The event traces are the primary record. Every reported metric can be
re-derived from them; the analyser never re-runs the simulation.

### Running the analysis

```bash
python3 robot_bringup/scripts/analyse_experiment.py \
  ~/ros2_ws/experiment_output/final_manual
```

This reads every `*/events/*.csv` under that directory and writes
`analysis/trial_summary.csv` (one row per trial, one column per metric), and
prints per-condition summaries to the terminal. `trial_summary.csv` is the
canonical derived dataset for the FYP.

Supervisor charts (mean mission-completion time, and the per-trial A-vs-B
comparison) are generated from `trial_summary.csv` by:

```bash
python3 robot_bringup/scripts/plot_supervisor_results.py
```

which writes PNG and SVG files into
`experiment_output/final_manual/analysis/supervisor_charts/`.

`trial_summary.csv` is the canonical machine-readable final dataset: it is
produced by `analyse_experiment.py` from the raw event traces and is all the
analysis pipeline needs. Any Excel appendix workbooks (`appendix_A_tables.xlsx`,
`appendix_B_tables.xlsx`) and report figures generated locally are
thesis and presentation artifacts derived from `trial_summary.csv`. They are
**not** required inputs to reproduce the experiment or the analysis, and a
clone without them is complete.

### Results summary

Conditions A and B are complete scouting missions (full route plus return to
home), so they can be compared directly on mission completion time.
Condition C intentionally terminates at the injected command-loss event and
does not continue the route, so it is evaluated on fail-safe response,
stopping time and post-failure travel distance rather than on mission
completion time.

From `trial_summary.csv` (60 trials, all of which met their condition's
success criterion):

| Metric | Result |
|---|---|
| Condition A mission success | 20 / 20 |
| Condition B mission success (both interventions, no rock contact, full route + return home) | 20 / 20 |
| Condition C safety-stop success (full 10-point causal chain) | 20 / 20 |
| Condition A mean mission time | ≈ 389 s (SD ≈ 1.5 s) |
| Condition B mean mission time | ≈ 432 s (SD ≈ 3.0 s), i.e. ≈ +43 s for two takeovers |
| Condition C command-loss response (last command → safety zero) | mean ≈ 0.53 s (range 0.50–0.55 s), consistent with the 0.5 s `AUTO_TIMEOUT` |
| Condition C post-failure travel distance | mean ≈ 0.18 m (range 0.14–0.22 m) |
| Condition B physical stopping time after takeover | ≈ 0.02 s |
| Condition B scripted manoeuvre duration | ≈ 31 s per intervention |

These figures come from the analyser output in the working tree at the time
of writing and are quoted here for orientation; the report tables are the
authoritative version.

---

## 14. Useful ROS 2 diagnostic commands

With the stack running (Terminal 1) and the environment sourced:

```bash
ros2 node list                        # is every node up?
ros2 topic list                       # which topics exist?
ros2 topic echo /current_mode         # current arbitration mode
ros2 topic hz /cmd_vel                 # is the robot being commanded, and how fast?
ros2 topic echo /gate/state            # (experiment stack) is cmd_vel_gate open or closed?
ros2 lifecycle get /bt_navigator      # is Nav2 active? expect "active"
ros2 topic echo /experiment/event     # (experiment stack) live orchestration events
```

`ros2 topic echo /current_mode` should print `manual` until something
requests AUTO. `ros2 lifecycle get /bt_navigator` printing `active` is the
signal the batch runner waits for before starting a trial.

---

## 15. Repository structure

```
ros2-farm-scout-FYP/
├── farm_world/                     # Gazebo world
│   ├── worlds/farm.sdf             #   field, walls, 5 ridges + 95 maize, robot spawn
│   ├── models/obstacle_rock/       #   Condition B rock, spawned at runtime only
│   └── launch/gazebo.launch.py     #   Gazebo + world only
├── robot_description/              # Custom robot URDF, kept for standalone visualisation
│   └── launch/display.launch.py    #   (evaluation runs on the stock TurtleBot3 Waffle)
├── mode_arbitration/               # PROJECT CONTRIBUTION
│   └── mode_arbitration/arbitration_node.py
├── teleop_node/                    # Keyboard manual control
│   └── teleop_node/keyboard_teleop.py
├── nav2_config/
│   ├── config/nav2_params.yaml     #   Nav2 + AMCL parameters
│   └── maps/                       #   (generated map expected in ~/ros2_ws/src/nav2_config/maps/)
├── robot_bringup/
│   ├── launch/
│   │   ├── simulation.launch.py    #   Gazebo + robot + bridge
│   │   ├── navigation.launch.py    #   Nav2 stack (experiment:=true → AMCL + gate)
│   │   ├── full_system.launch.py   #   simulation + Nav2 + arbitration (static transform)
│   │   └── experiment.launch.py    #   FINAL EXPERIMENT stack (recorder, gate, scripted teleop)
│   └── scripts/
│       │  ── Final experiment ───────────────────────────────────────────
│       ├── run_experiment.py            #   orchestrates ONE Condition A/B/C trial
│       ├── experiment_common.py         #   shared route, geometry, thresholds, MapPoseTracker
│       ├── cmd_vel_gate.py              #   Condition C command-stream-loss relay
│       ├── teleop_sequence.py           #   Condition B scripted bypass manoeuvre
│       ├── experiment_recorder.py       #   raw per-trial event trace → CSV
│       ├── reset_trial.py               #   subsystem readiness gate
│       ├── run_formal_manual_batch.sh   #   FINAL 60-trial batch runner (A/B/C)
│       ├── run_experiment_trials.sh     #   automated batch runner w/ dual bookkeeping
│       ├── analyse_experiment.py        #   offline metrics → trial_summary.csv
│       ├── reconcile_trial_index.py     #   folds analysis back into trials_index_v2.csv
│       ├── plot_supervisor_results.py   #   supervisor charts from trial_summary.csv
│       ├── header_match.sh              #   CSV header check helper (sourced)
│       └── test_*.py / test_*.sh        #   ROS-free unit tests for the above
│       │  ── Historical / original evaluation (see final section) ────────
│       ├── scout_mission.py             #   HISTORICAL: one baseline/obstacle/deadman trial
│       ├── run_trials.sh                #   HISTORICAL: batch runner
│       ├── analyse_trials.py            #   HISTORICAL: summarises trial_results/
│       └── slam_coverage_drive.py       #   scripted SLAM-driving helper (neither evaluation)
├── trial_results/                  # HISTORICAL raw per-trial CSVs (60 files)
├── analysis_output/                # HISTORICAL analyse_trials.py output
├── EXPERIMENT_PROTOCOL.md          # Full Condition A/B/C specification and review history
├── EXPERIMENT_REDESIGN.md          # The review that motivated the current experiment
├── FARM_REDESIGN_NOTES.md          # Field-geometry derivations behind farm.sdf
├── PROJECT_JOURNEY.md              # Dated narrative of the whole project
├── AUDIT.md / PROJECT_STATUS.md / PHASE*.md   # Earlier-stage notes (development history)
├── LICENSE
└── README.md
```

The final experiment's trial output is **not** in this tree; it is written
to `~/ros2_ws/experiment_output/` the first time a trial runs.

When the documents disagree, trust the current source code and configuration
first. `AUDIT.md`, `PHASE*.md`, `PROJECT_STATUS.md`, `EXPERIMENT_REDESIGN.md`
and `FARM_REDESIGN_NOTES.md` describe stages of development and are not
authoritative where they conflict with the code as it stands.

---

## 16. Historical / original evaluation

Before the current Condition A/B/C experiment was designed, the project used
an earlier evaluation built around:

```
robot_bringup/scripts/scout_mission.py     # runs one trial
robot_bringup/scripts/run_trials.sh        # batch runner
robot_bringup/scripts/analyse_trials.py    # analysis
trial_results/                             # 60 raw trial CSVs
analysis_output/                           # tables and charts
```

That evaluation used three scenarios named **baseline**, **obstacle** and
**deadman**, a shorter six-waypoint route through two lanes, the
static-transform localisation, and the rock obstacle embedded in `farm.sdf`
for every trial. Its analysis reports figures such as stop latency, resume
latency and dead-man response time over 60 trials, in
`analysis_output/summary_stats.csv`.

**These files and results are not the data or the workflow used for the
final FYP results.** An independent review of that evaluation raised
specific concerns: the "deadman" scenario cancelled a Nav2 goal directly and
so could not separate the arbitration timeout from Nav2's own shutdown; raw
odometry was compared against map coordinates as if they were the same
frame; and the obstacle was present in conditions that were supposed to be
unobstructed. The current experiment (`run_experiment.py`, Conditions A/B/C,
the `cmd_vel_gate` command-loss method, TF-based map-frame pose, the
runtime-spawned rock) was built to address those points directly.

The historical files are kept only to preserve development history and let
the earlier work be reproduced. They are not maintained. Do not delete them,
and do not read their results as current.

`EXPERIMENT_REDESIGN.md` documents the review that motivated the change;
`PROJECT_JOURNEY.md` has the full dated narrative.

---

## 17. Things to watch out for

- **Source the environment in every new terminal** (`/opt/ros/jazzy/setup.bash`
  then `~/ros2_ws/install/setup.bash`). Most "command not found" or "package
  not found" errors are a missing source.
- **Rebuild after changing code**: `cd ~/ros2_ws && colcon build
  --symlink-install`. With `--symlink-install`, edits to Python scripts take
  effect without a rebuild, but new files, launch files and `CMakeLists.txt`
  changes still need one.
- **Leftover processes break the next run.** A Gazebo or Nav2 process from an
  interrupted run can hold onto resources and cause TF errors like "Detected
  jump back in time" or a failed readiness check on the next launch.
  `run_formal_manual_batch.sh` hard-cleans before every trial; if you launch
  by hand, make sure the previous stack is fully gone (`pgrep -af "gz sim"`,
  `pgrep -af nav2`) and consider `ros2 daemon stop && ros2 daemon start`.
- **Do not casually delete trial output.** The batch runner refuses to
  overwrite an existing event CSV or log so that formal data cannot be lost
  silently. Move rejected attempts aside rather than deleting.
- **A quick functional test is not a formal trial.** The
  `--stop-after-waypoint` diagnostic run exits with code 3 and
  `outcome=DIAGNOSTIC_STOP` precisely so it can never be mistaken for trial
  data.
- **"Succeeded" is a goal tolerance, not a verified safe path.** Nav2 reports
  a waypoint reached when the robot is within 0.25 m / 0.25 rad of it; the
  live obstacle layer is off, so planning trusts the static map.
- **The map is programmatic.** `generate_farm_map.py` draws it from
  coordinates, so it is exactly as accurate as those coordinates and shows
  nothing that is not written into the script.
- **Some paths are hard-coded to one home directory.** See the note in the
  build section.

---

## 18. License

Apache-2.0. See `LICENSE`.
