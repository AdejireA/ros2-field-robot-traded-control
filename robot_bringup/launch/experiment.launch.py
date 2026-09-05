"""
Experiment launch — Phase B redesigned experiment stack.

simulation.launch.py (Gazebo + robot + bridge) + arbitration_node
(unmodified) + navigation.launch.py with experiment:=true (Nav2 output
routed through cmd_vel_gate instead of straight to cmd_vel_auto — see that
file's docstring for the full wiring and the "smoother auto-echo" fix)
PLUS, new for this phase:
  - cmd_vel_gate        — Condition C command-stream-loss injection
  - experiment_recorder — sim-clock raw event trace -> event_csv_path
  - keyboard_teleop     — always launched (manual/diagnostic use; the
                           historical full_system.launch.py never launched
                           it — see PROJECT_JOURNEY.md / AUDIT.md)
  - teleop_sequence      — scripted Condition B manoeuvre (scripted_teleop:=true)
  - obstacle_rock spawn + its contact bridge — spawn_rock:=true ONLY
                           (Phase B1-fix blocker #1: the rock is no longer
                           embedded in farm.sdf, so Conditions A/C run the
                           shared route completely unobstructed by default;
                           pass spawn_rock:=true for Condition B trials)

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
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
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
    spawn_rock_action = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                name='spawn_obstacle_rock',
                output='screen',
                arguments=['-world', 'farm_world',
                           '-file', rock_model_path, '-name', 'obstacle_rock',
                           '-x', '1.30', '-y', '0.0', '-z', '0.15'],
                condition=IfCondition(spawn_rock),
            )
        ],
    )

    # Contact-sensor bridge (blocker #12, collision evidence) — only
    # meaningful when the rock exists, so gated the same way. The topic
    # simply never exists if the rock was never spawned.
    contact_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='contact_bridge',
        output='screen',
        arguments=[
            '/world/farm_world/model/obstacle_rock/link/link/sensor/rock_contact/contact'
            '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(spawn_rock),
    )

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

    # ── 5. Keyboard teleop — always available (manual/diagnostic, P6) ─────
    keyboard = Node(
        package='teleop_node',
        executable='keyboard_teleop',
        name='keyboard_teleop',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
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
            default_value='/home/ssrlserg1/ros2_ws/experiment_output/pilots/tmp/events/trial.csv',
            description='Absolute path for the raw sim-clock event trace (REQUIRED for a real trial)'),
        DeclareLaunchArgument('scripted_teleop', default_value='true',
                              description='true = launch teleop_sequence.py for Condition B'),
        DeclareLaunchArgument('spawn_rock', default_value='false',
                              description='true = spawn obstacle_rock + its contact bridge '
                                          '(Condition B / intervention only)'),
        DeclareLaunchArgument(
            'map_file',
            default_value='/home/ssrlserg1/ros2_ws/src/nav2_config/maps/farm_map.yaml'),
        DeclareLaunchArgument('nav2', default_value='true'),
        simulation,
        arbitration,
        gate,
        recorder,
        keyboard,
        teleop_sequence,
        spawn_rock_action,
        contact_bridge,
        navigation,
    ])
