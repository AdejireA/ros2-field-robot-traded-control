"""
Experiment launch — Phase B redesigned experiment stack.

simulation.launch.py (Gazebo + robot + bridge) + arbitration_node
(unmodified) + navigation.launch.py with experiment:=true (Nav2 output
routed through cmd_vel_gate instead of straight to cmd_vel_auto — see that
file's docstring for the full wiring and the "smoother auto-echo" fix)
PLUS, new for this phase:
  - cmd_vel_gate        — Condition C command-stream-loss injection
  - experiment_recorder — sim-clock raw event trace -> event_csv_path
  - keyboard_teleop     — human/diagnostic teleop, launched ONLY when
                           scripted_teleop:=false (CONDITION B TELEOP
                           COMMAND-AUTHORITY FIX 2026-09-06, §24.14). It
                           publishes zeros to /cmd_vel_teleop at 10 Hz for
                           its whole lifetime when it has no interactive TTY
                           (launched from a launch file, stdin is not a
                           terminal), so leaving it up alongside
                           teleop_sequence gave /cmd_vel_teleop multiple
                           competing publishers and diluted the scripted
                           command stream (B_SMOKE_05: commanded −0.35 rad/s,
                           achieved ~0.02 rad/s effective). In the scripted
                           experiment (scripted_teleop:=true, the default)
                           teleop_sequence is the SOLE /cmd_vel_teleop
                           publisher.
  - teleop_sequence      — scripted Condition B manoeuvre (scripted_teleop:=true)
  - obstacle_rock_c1 + obstacle_rock_c3 spawn + their two contact bridges —
                           spawn_rock:=true ONLY (Phase B1-fix blocker #1 +
                           MISSION EXTENSION 2026-09-06: the rocks are not in
                           farm.sdf, so Conditions A/C run the shared route
                           completely unobstructed; Condition B spawns BOTH
                           rocks for its two intervention instances B1/B2)

Arguments:
  use_sim_time    (default true)
  event_csv_path  (REQUIRED for a real trial; has a tmp/ default so the
                    launch file is still runnable stand-alone for smoke
                    testing)
  scripted_teleop (default true)  — launch teleop_sequence.py
  spawn_rock      (default false) — spawn obstacle_rock + bridge its contact
                    sensor; set true for Condition B (intervention) trials
                    only. Leave false for Condition A (reference) and
                    Condition C (deadman).
  map_file, nav2                  — forwarded to navigation.launch.py

Quick-start (Condition C — no rock):
  ros2 launch robot_bringup experiment.launch.py \\
      event_csv_path:=$HOME/ros2_ws/experiment_output/pilots/p4_deadman/events/deadman_01.csv

Quick-start (Condition B — spawns the rock):
  ros2 launch robot_bringup experiment.launch.py spawn_rock:=true \\
      event_csv_path:=$HOME/ros2_ws/experiment_output/pilots/p5_intervention/events/intervention_01.csv

  # Terminal 2, once bt_navigator is up:
  python3 robot_bringup/scripts/run_experiment.py --condition deadman --trial-id C_01
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    event_csv_path = LaunchConfiguration('event_csv_path')
    scripted_teleop = LaunchConfiguration('scripted_teleop', default='true')
    spawn_rock = LaunchConfiguration('spawn_rock', default='false')
    map_file = LaunchConfiguration('map_file')
    nav2 = LaunchConfiguration('nav2', default='true')

    bringup_share = FindPackageShare('robot_bringup')
    farm_world_share = FindPackageShare('farm_world')
    rock_model_path = PathJoinSubstitution(
        [farm_world_share, 'models', 'obstacle_rock', 'model.sdf'])

    # Phase B1-fix blocker #1: obstacle_rock is spawned into the running
    # world ONLY when spawn_rock:=true (Condition B), at the exact pose the
    # geometry in EXPERIMENT_PROTOCOL.md §3 was derived for. Three-aisle
    # redesign: relocated to CORRIDOR 3 (was x=-6.85 on Corridor 1) -- see
    # experiment_common.OBSTRUCTION_CENTER, the single source of truth these
    # arguments must keep matching. RUNTIME CONDITION B GEOMETRY REDESIGN
    # (2026-09-05): centre x 1.15 -> 1.30 as the rock widened 1.3 m -> 2.0 m
    # (west face flush against ridge r2 at x=0.30; span x in [0.30, 2.30]).
    #
    # RUNTIME CONDITION B FIX (2026-09-05): the first Condition B readiness
    # run found NO obstacle_rock in Gazebo -- `gz model --list` empty, the
    # contact topic present but with zero publishers. Root cause: `create`
    # was started with no `-world`, so it first has to query
    # `/gazebo/worlds`. farm.sdf pulls in 95 maize meshes + ridges/walls, so
    # for the first ~10-30 s of a launch that service either is not up yet
    # or answers with an EMPTY world list; ros_gz_sim `create` treats an
    # empty list as fatal ("Failed to get world names.", exit -1) and does
    # NOT retry it -- the spawner dies and the rock is silently never
    # created (a non-required Node exiting does not tear the launch down).
    # Fix: pass `-world farm_world` explicitly (the name really is
    # farm_world -- see farm.sdf `<world name="farm_world">`). With the
    # world known, `create` skips the `/gazebo/worlds` query entirely and
    # goes straight to its OTHER loop -- `while (rclcpp::ok())` around
    # `/world/farm_world/create`, 5 s per attempt, retried until the service
    # exists -- which DOES wait correctly for a slow world. The 10 s timer
    # (was 5 s, now matching the Nav2 delay below) just avoids a burst of
    # pointless early retries; `create`'s own retry loop is what actually
    # guarantees the spawn once Gazebo has finished loading.
    # MISSION EXTENSION (2026-09-06, EXPERIMENT_PROTOCOL.md §24): Condition B
    # now has TWO intervention obstructions in one mission -- B1 in Corridor 1
    # and B2 in Corridor 3. They reuse the SAME model.sdf geometry but MUST
    # be spawned under DISTINCT Gazebo entity names, because gz-sim scopes a
    # contact sensor's topic by the entity name -- distinct names give two
    # distinct contact topics with no SDF change. These entity names + poses
    # must stay in sync with experiment_common.INTERVENTIONS (the single
    # source of truth); the launch file can't import that module from
    # share/, so the values are mirrored here with this note.
    #   B1  obstacle_rock_c1  x=-6.70  (CORRIDOR1_X -6.0 + offset -0.70)
    #   B2  obstacle_rock_c3  x= 1.30  (CORRIDOR3_X  2.0 + offset -0.70)
    ROCKS = [
        ('obstacle_rock_c1', '-6.70'),
        ('obstacle_rock_c3', '1.30'),
    ]

    def _contact_topic(entity):
        return (f'/world/farm_world/model/{entity}/link/link'
                f'/sensor/rock_contact/contact')

    spawn_rock_actions = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_{entity}',
                output='screen',
                arguments=['-world', 'farm_world',
                           '-file', rock_model_path, '-name', entity,
                           '-x', xstr, '-y', '0.0', '-z', '0.15'],
                condition=IfCondition(spawn_rock),
            )
            for entity, xstr in ROCKS
        ],
    )

    # Contact-sensor bridges (blocker #12, collision evidence) — one per rock,
    # gated the same way. Each topic simply never exists if the rocks were
    # never spawned.
    contact_bridges = [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name=f'contact_bridge_{entity.split("_")[-1]}',
            output='screen',
            arguments=[
                _contact_topic(entity) + '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(spawn_rock),
        )
        for entity, _ in ROCKS
    ]

    # ── 1. Simulation (Gazebo + robot + bridge) ───────────────────────────
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, 'launch', 'simulation.launch.py'])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # ── 2. Mode-arbitration node (UNMODIFIED, unaware of the gate) ────────
    arbitration = Node(
        package='mode_arbitration',
        executable='arbitration_node',
        name='arbitration_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ── 3. Command-stream gate (Condition C) ───────────────────────────────
    gate = Node(
        package='robot_bringup',
        executable='cmd_vel_gate',
        name='cmd_vel_gate',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # ── 4. Experiment recorder — raw sim-clock event trace ────────────────
    recorder = Node(
        package='robot_bringup',
        executable='experiment_recorder',
        name='experiment_recorder',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'event_csv_path': event_csv_path}],
    )

    # ── 5. Keyboard teleop — human/diagnostic ONLY (scripted_teleop:=false) ─
    # CONDITION B TELEOP COMMAND-AUTHORITY FIX (2026-09-06, §24.14): gated
    # OFF for the scripted experiment. keyboard_teleop publishes a 10 Hz
    # zero-Twist stream to /cmd_vel_teleop whenever it lacks an interactive
    # TTY (i.e. always, when launched from a launch file), so running it next
    # to teleop_sequence makes /cmd_vel_teleop a multi-publisher topic and
    # arbitration_node forwards whichever sample arrived last -- the scripted
    # angular command gets diluted by zeros. In scripted mode teleop_sequence
    # must be the SOLE publisher (reset_trial.py now enforces this:
    # keyboard_teleop_absent + teleop_exclusive_publisher).
    keyboard = Node(
        package='teleop_node',
        executable='keyboard_teleop',
        name='keyboard_teleop',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=UnlessCondition(scripted_teleop),
    )

    # ── 6. Scripted teleop sequence (Condition B) ──────────────────────────
    teleop_sequence = Node(
        package='robot_bringup',
        executable='teleop_sequence',
        name='teleop_sequence',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(scripted_teleop),
    )

    # ── 7. Navigation stack, experiment:=true (routed through the gate) ───
    navigation = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([bringup_share, 'launch', 'navigation.launch.py'])
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'use_slam': 'false',
                    'map_file': map_file,
                    'nav2': nav2,
                    'experiment': 'true',
                }.items(),
            )
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'event_csv_path',
            default_value=os.path.expanduser(
                '~/ros2_ws/experiment_output/pilots/tmp/events/trial.csv'),
            description='Absolute path for the raw sim-clock event trace (REQUIRED for a real trial)'),
        DeclareLaunchArgument('scripted_teleop', default_value='true',
                              description='true = launch teleop_sequence.py for Condition B'),
        DeclareLaunchArgument('spawn_rock', default_value='false',
                              description='true = spawn BOTH Condition B obstruction rocks '
                                          '(obstacle_rock_c1, obstacle_rock_c3) + their '
                                          'contact bridges (Condition B / intervention only)'),
        DeclareLaunchArgument(
            'map_file',
            default_value=os.path.expanduser(
                '~/ros2_ws/src/nav2_config/maps/farm_map.yaml')),
        DeclareLaunchArgument('nav2', default_value='true'),
        simulation,
        arbitration,
        gate,
        recorder,
        keyboard,
        teleop_sequence,
        spawn_rock_actions,
        *contact_bridges,
        navigation,
    ])
