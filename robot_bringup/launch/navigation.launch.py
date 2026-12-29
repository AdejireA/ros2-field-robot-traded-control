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

When use_slam=false, `experiment` selects what publishes map->odom. It is always
exactly one of the two:
  experiment=false (default, used by full_system.launch.py): a static
    map->odom transform fixed to the known spawn pose.
  experiment=true (used by experiment.launch.py): nav2_amcl, which keeps
    correcting map->odom from the saved map and /scan. On the long experiment
    route the static transform was not good enough: odometry drift reached
    about 0.55 m after one corridor and later led to a ridge collision. AMCL's
    parameters are in nav2_params.yaml.

Nav2 controller output is remapped (default, experiment:=false):
  /cmd_vel          →  /cmd_vel_auto
  /cmd_vel_smoothed →  /cmd_vel_auto
so that the mode_arbitration node controls final robot velocity.

  experiment (default false) — when true, reroutes Nav2's output
  through cmd_vel_gate instead of straight to cmd_vel_auto:
    /cmd_vel          →  /cmd_vel_nav_raw   (controller_server, unsmoothed)
    /cmd_vel_nav_raw  →  velocity_smoother input
    /cmd_vel_smoothed →  /cmd_vel_nav       (smoother output — cmd_vel_gate's input)
  This also avoids a feedback loop present in the default wiring. There,
  velocity_smoother's input is not remapped, so it subscribes to 'cmd_vel',
  which is arbitration_node's OUTPUT and not the controller's. In AUTO mode the
  smoother then echoes arbitration's own output back into /cmd_vel_auto, which
  can keep refreshing arbitration's _last_auto_time after the real Nav2
  controller has gone silent and so mask a command loss. With experiment:=true
  the smoother has its own input, so closing cmd_vel_gate gives real silence.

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
            # cmd_vel_auto (default wiring).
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

        # Exactly one node publishes map->odom, chosen by `experiment`:
        #
        #   experiment:=false (default, full_system.launch.py): the static
        #   transform below, fixed to the known spawn pose.
        #
        #   experiment:=true (experiment.launch.py): nav2_amcl
        #   (amcl.tf_broadcast: true in nav2_params.yaml).
        #
        # The static transform is right only at the start. Odometry drift after
        # that goes straight into the map-frame pose: about 0.55 m after
        # Corridor 1, and later the robot climbed a crop ridge while Nav2 still
        # placed it on the Corridor 3 centreline. AMCL corrects the drift by
        # matching /scan against the map.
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
                                          '(cmd_vel_nav) for the experiment instead of '
                                          'straight to cmd_vel_auto; see docstring'),
        OpaqueFunction(function=launch_setup),
    ])
