"""
Navigation launch — Nav2 stack with static map->odom transform, AMCL, or SLAM Toolbox.

Arguments:
  use_slam   (default false) — true = online SLAM, false = a saved map + localisation
                                (see `experiment` below for which localisation)
  map_file   (default '')    — absolute path to map YAML (only used when use_slam=false)
  use_sim_time (default true)
  nav2       (default true)  — false = skip the full Nav2 stack (controller/planner/
                                bt_navigator/behavior/waypoint_follower/smoother/
                                localisation) entirely; only slam_toolbox (if
                                use_slam=true) is brought up, under its own minimal
                                lifecycle manager. For mapping-only runs (e.g.
                                slam_coverage_drive.py, which drives via direct
                                /cmd_vel_teleop and never touches Nav2) — saves the
                                CPU/RAM the unused Nav2 stack would otherwise cost.

RUNTIME LOCALIZATION FIX (2026-09-05): when use_slam=false, WHICH localisation
publishes map->odom now depends on `experiment` (see below) -- exactly one of
the two, never both:
  experiment=false (default, the ORIGINAL 60-trial evaluation harness) — a
    static map->odom transform fixed to the known spawn pose, UNCHANGED,
    byte-for-byte, from before this fix (historical reproducibility).
  experiment=true (Phase B) — nav2_amcl instead: continuously re-localises
    map->odom against the existing static map and /scan, rather than a
    single value fixed at t=0. See PROJECT_JOURNEY.md for the runtime
    evidence (~0.55 m map-vs-Gazebo disagreement after one corridor,
    growing to a physical ridge collision the static transform could not
    see) that motivated this. amcl's own parameters (initial pose,
    frames, particle counts) live in nav2_params.yaml.

Nav2 controller output is remapped (default, experiment:=false — unchanged
since the original 60-trial experiment):
  /cmd_vel          →  /cmd_vel_auto
  /cmd_vel_smoothed →  /cmd_vel_auto
so that the mode_arbitration node controls final robot velocity.

  experiment (default false) — Phase B1. When true, reroutes Nav2's output
  through cmd_vel_gate instead of straight to cmd_vel_auto:
    /cmd_vel          →  /cmd_vel_nav_raw   (controller_server, unsmoothed)
    /cmd_vel_nav_raw  →  velocity_smoother input
    /cmd_vel_smoothed →  /cmd_vel_nav       (smoother output — cmd_vel_gate's input)
  This also fixes a latent wiring issue found during the Phase B0/B1 audit:
  in the DEFAULT (experiment:=false) wiring, velocity_smoother's INPUT is
  never remapped, so it subscribes to its relative default topic 'cmd_vel'
  — which is arbitration_node's OUTPUT, not controller_server's. In AUTO
  mode arbitration republishes at 20 Hz regardless of source, so the
  smoother echoes a smoothed copy of arbitration's own output back into
  /cmd_vel_auto continuously — a feedback loop that can refresh
  arbitration's _last_auto_time even after the real Nav2 controller has
  gone silent. This is left UNCHANGED for experiment:=false (byte-for-byte
  historical reproducibility); experiment:=true gives velocity_smoother an
  explicit, non-arbitration input so cmd_vel_gate can produce genuine
  silence. See EXPERIMENT_PROTOCOL.md §7 / PROJECT_JOURNEY.md (Phase B1).

Prerequisites:
  sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    use_sim_time_str = LaunchConfiguration('use_sim_time').perform(context)
    use_slam_str      = LaunchConfiguration('use_slam').perform(context)
    map_file          = LaunchConfiguration('map_file').perform(context)
    nav2_str          = LaunchConfiguration('nav2').perform(context)
    experiment_str    = LaunchConfiguration('experiment').perform(context)

    use_sim_time = use_sim_time_str.lower() in ('true', '1')
    use_slam     = use_slam_str.lower() in ('true', '1')
    nav2_enabled = nav2_str.lower() in ('true', '1')
    experiment   = experiment_str.lower() in ('true', '1')

    params_file = PathJoinSubstitution(
        [FindPackageShare('nav2_config'), 'config', 'nav2_params.yaml']
    )

    common = [params_file, {'use_sim_time': use_sim_time}]

    if not nav2_enabled:
        # Mapping-only path: skip the full Nav2 stack entirely (not used by
        # slam_coverage_drive.py, which drives via direct /cmd_vel_teleop and
        # never touches Nav2/static map->odom transform) — only slam_toolbox goes up, if requested,
        # under its own minimal lifecycle manager so it still reaches ACTIVE.
        light_nodes = []
        if use_slam:
            light_nodes.append(
                LifecycleNode(
                    package='slam_toolbox',
                    executable='async_slam_toolbox_node',
                    name='slam_toolbox',
                    namespace='',
                    output='screen',
                    parameters=common,
                )
            )
            light_nodes.append(
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_slam_only',
                    namespace='',
                    output='screen',
                    parameters=[
                        {'use_sim_time': use_sim_time},
                        {'autostart': True},
                        {'bond_timeout': 0.0},
                        {'node_names': ['slam_toolbox']},
                    ],
                )
            )
        return light_nodes

    # ── Shared Nav2 nodes (always active) ────────────────────────────────────
    nav2_nodes = []

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            namespace='',
            output='screen',
            parameters=common,
            # Default: arbitration node controls /cmd_vel_auto directly.
            # experiment:=true: route through cmd_vel_gate first (see docstring).
            remappings=[('cmd_vel', 'cmd_vel_nav_raw' if experiment else 'cmd_vel_auto')],
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            namespace='',
            output='screen',
            parameters=common,
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            namespace='',
            output='screen',
            parameters=common,
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            namespace='',
            output='screen',
            parameters=common,
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            namespace='',
            output='screen',
            parameters=common,
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            namespace='',
            output='screen',
            parameters=common,
        )
    )

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            namespace='',
            output='screen',
            parameters=common,
            # Default (experiment:=false): input left on its relative default
            # ('cmd_vel', which resolves to arbitration_node's OUTPUT — see the
            # docstring's "latent wiring issue" note); output remapped to
            # cmd_vel_auto, unchanged since the original 60-trial experiment.
            # experiment:=true: input explicitly wired to the raw (unsmoothed)
            # controller output so the smoother is decoupled from arbitration's
            # output, and its smoothed output becomes cmd_vel_nav (the gate's
            # input) instead of cmd_vel_auto directly.
            remappings=(
                [('cmd_vel', 'cmd_vel_nav_raw'), ('cmd_vel_smoothed', 'cmd_vel_nav')]
                if experiment else
                [('cmd_vel_smoothed', 'cmd_vel_auto')]
            ),
        )
    )

    # ── Localisation: static map->odom transform + map_server OR slam_toolbox ──
    if use_slam:
        nav2_nodes.append(
            LifecycleNode(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                namespace='',
                output='screen',
                parameters=common,
            )
        )
        managed = [
            'slam_toolbox',
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
        ]
        lm_name = 'lifecycle_manager_slam'
    else:
        map_params = [params_file, {'use_sim_time': use_sim_time}]
        if map_file:
            map_params.append({'yaml_filename': map_file})

        nav2_nodes.append(
            LifecycleNode(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                namespace='',
                output='screen',
                parameters=map_params,
            )
        )

        # RUNTIME LOCALIZATION FIX (2026-09-05): map->odom authority is now
        # EXACTLY ONE of two mutually exclusive publishers, chosen by
        # `experiment`, never both:
        #
        #   experiment:=false (default, the ORIGINAL 60-trial evaluation
        #   harness, full_system.launch.py / scout_mission.py) -- UNCHANGED,
        #   byte-for-byte: the static map->odom transform below, fixed to
        #   the known spawn pose. This project's own established principle
        #   (see this file's other experiment:=false branches, and
        #   EXPERIMENT_PROTOCOL.md) is that the original evaluation's
        #   results must remain historically reproducible; the drift this
        #   fix addresses was only ever observed and only ever mattered for
        #   Phase B's own long, multi-corridor missions.
        #
        #   experiment:=true (Phase B, experiment.launch.py) -- the static
        #   transform below is NOT launched at all; nav2_amcl publishes
        #   map->odom instead (amcl.tf_broadcast: true, nav2_params.yaml),
        #   continuously corrected against the existing static map and the
        #   existing /scan, rather than a single value fixed at t=0.
        #
        # Root cause this replaces (see PROJECT_JOURNEY.md for the full
        # runtime evidence): the static transform is correct only at the
        # instant it is published. It never re-reads /scan or the map
        # again, so every metre of uncorrected wheel-odometry drift after
        # that instant is added directly, unchanged, straight into Nav2's
        # belief of the robot's map-frame pose -- confirmed by the ~0.55 m
        # map-vs-Gazebo disagreement after only Corridor 1, growing to the
        # robot physically climbing a crop ridge while Nav2 still believed
        # it was on the Corridor 3 centreline. AMCL corrects this
        # continuously by re-localising against the map/scan match, which
        # is exactly the mechanism a static transform has none of.
        if experiment:
            nav2_nodes.append(
                LifecycleNode(
                    package='nav2_amcl',
                    executable='amcl',
                    name='amcl',
                    namespace='',
                    output='screen',
                    parameters=common,
                )
            )
        else:
            # Static map->odom transform (replaces AMCL for simulation).
            # Spawn at map (-9.5, -10.0) yaw=90deg, odom starts at (0,0,0) yaw=0.
            nav2_nodes.append(
                Node(
                    package='tf2_ros',
                    executable='static_transform_publisher',
                    name='map_to_odom',
                    namespace='',
                    output='screen',
                    arguments=['--x', '-9.5', '--y', '-10.0', '--z', '0',
                               '--roll', '0', '--pitch', '0', '--yaw', '1.5708',
                               '--frame-id', 'map', '--child-frame-id', 'odom'],
                    parameters=[{'use_sim_time': use_sim_time}],
                )
            )

        # amcl (experiment:=true only) is listed immediately after
        # map_server -- nav2_lifecycle_manager activates managed nodes in
        # list order, and amcl needs map_server already ACTIVE (publishing
        # /map, transient-local) before it can localise against it. It is
        # a LifecycleNode like the others here -- it must be under the
        # SAME lifecycle manager to ever reach ACTIVE at all; the
        # static_transform_publisher it replaces was a plain Node (never
        # lifecycle-managed), so the rest of this list is otherwise
        # unchanged from the experiment:=false case.
        managed = ['map_server'] + (['amcl'] if experiment else []) + [
            'controller_server',
            'smoother_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
            'velocity_smoother',
        ]
        lm_name = 'lifecycle_manager'

    # ── Lifecycle manager ─────────────────────────────────────────────────────
    nav2_nodes.append(
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name=lm_name,
            namespace='',
            output='screen',
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': True},
                {'bond_timeout': 0.0},
                {'node_names': managed},
            ],
        )
    )

    return nav2_nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use /clock from simulation'),
        DeclareLaunchArgument('use_slam', default_value='false',
                              description='true=SLAM Toolbox, false=static map->odom transform + saved map'),
        DeclareLaunchArgument('map_file',
                              default_value=os.path.expanduser(
                                  '~/ros2_ws/src/nav2_config/maps/farm_map.yaml'),
                              description='Absolute path to map YAML for the static-transform localisation mode'),
        DeclareLaunchArgument('nav2', default_value='true',
                              description='false = skip the full Nav2 stack, slam_toolbox only'),
        DeclareLaunchArgument('experiment', default_value='false',
                              description='true = route Nav2 output through cmd_vel_gate '
                                          '(cmd_vel_nav) for the Phase B experiment instead of '
                                          'straight to cmd_vel_auto; see docstring'),
        OpaqueFunction(function=launch_setup),
    ])
