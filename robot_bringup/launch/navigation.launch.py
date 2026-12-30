"""
Start Nav2, the ROS 2 navigation system.

Arguments:
  use_slam     (default false)  true = build a map while driving,
                                false = use a saved map
  map_file     (default '')     full path to the saved map's YAML file
  use_sim_time (default true)
  nav2         (default true)   false = start only slam_toolbox, for mapping
  experiment   (default false)  true = the setup used in the experiment
  route_recovery (default false) true = with experiment:=true, also send Nav2's
                                recovery moves (spin, back up) to the
                                arbitration node; see below

With a saved map, `experiment` also decides how the robot's position on the map
is found:
  false  a fixed transform set to the known starting point
  true   AMCL, which keeps correcting the position from the laser scan. On the
         long experiment route the fixed transform was not accurate enough: the
         error reached about 0.55 m after one corridor and later led to a
         collision with a ridge.

Nav2's velocity commands do not go straight to the robot. Default:
  controller and smoother  ->  /cmd_vel_auto  ->  arbitration node

With experiment:=true they pass through the gate first:
  controller  ->  /cmd_vel_nav_raw  ->  velocity smoother
              ->  /cmd_vel_nav      ->  cmd_vel_gate
              ->  /cmd_vel_auto     ->  arbitration node

The default has a known weakness. The smoother listens to /cmd_vel, which is
the arbitration node's own output, so in AUTO it can send old commands back to
/cmd_vel_auto after Nav2 has gone silent and hide the loss. In the experiment
setup the smoother listens to Nav2 only, so closing the gate gives real silence.

Recovery moves come from a separate Nav2 program, behavior_server. By default
it sends them on /cmd_vel as plain Twist messages, a different type from the one
the robot reads (TwistStamped), so they have no effect. That was the setup for
Conditions A, B and C. In Condition D Nav2 keeps its goal during a takeover and
may start a recovery, so route_recovery:=true sends those moves through the same
chain as every other Nav2 command, where the arbitration node can block them.

Install once:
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
    recovery_str      = LaunchConfiguration('route_recovery').perform(context)

    use_sim_time = use_sim_time_str.lower() in ('true', '1')
    use_slam     = use_slam_str.lower() in ('true', '1')
    nav2_enabled = nav2_str.lower() in ('true', '1')
    experiment   = experiment_str.lower() in ('true', '1')
    route_recovery = experiment and recovery_str.lower() in ('true', '1')

    params_file = PathJoinSubstitution(
        [FindPackageShare('nav2_config'), 'config', 'nav2_params.yaml']
    )

    common = [params_file, {'use_sim_time': use_sim_time}]

    if not nav2_enabled:
        # Mapping only: skip Nav2 and start just slam_toolbox, if it was asked
        # for. slam_coverage_drive.py drives the robot directly and does not
        # need Nav2. slam_toolbox still needs a lifecycle manager, the node
        # that switches other nodes on in order.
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

    # Nav2 nodes
    nav2_nodes = []

    nav2_nodes.append(
        LifecycleNode(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            namespace='',
            output='screen',
            parameters=common,
            # Default: send commands to the arbitration node. Experiment: send
            # them to the smoother and the gate first.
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
            parameters=common + (
                [{'enable_stamped_cmd_vel': True}] if route_recovery else []),
            remappings=[('cmd_vel', 'cmd_vel_nav_raw')] if route_recovery else [],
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
            # The velocity smoother limits how quickly the commanded speed can
            # change. Remapping decides which topics it reads and writes.
            #
            # Default: it reads 'cmd_vel', which is also the arbitration node's
            # output (see the note in the docstring), and writes cmd_vel_auto.
            # Experiment: it reads Nav2's raw commands and writes cmd_vel_nav,
            # which goes through the gate before reaching the arbitration node.
            remappings=(
                [('cmd_vel', 'cmd_vel_nav_raw'), ('cmd_vel_smoothed', 'cmd_vel_nav')]
                if experiment else
                [('cmd_vel_smoothed', 'cmd_vel_auto')]
            ),
        )
    )

    # Position on the map: saved map or SLAM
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

        # The robot's position on the map depends on the map-to-odometry
        # transform, and only one node may publish it:
        #
        # - Default: the fixed transform below, set to the known starting
        #   point.
        # - Experiment: AMCL, which matches the laser scan to the map.
        #
        # The fixed transform is right only at the start, because wheel
        # odometry drifts as the robot drives. The error was about 0.55 m after
        # Corridor 1, and later the robot climbed a ridge while Nav2 still
        # placed it in the middle of Corridor 3. AMCL corrects for the drift.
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
            # Fixed transform. The robot starts at (-9.5, -10.0) on the map,
            # facing north, while odometry starts at zero.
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

        # The lifecycle manager switches nodes on in this order. AMCL needs the
        # map, so it comes straight after map_server.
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

    # Lifecycle manager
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
        DeclareLaunchArgument('route_recovery', default_value='false',
                              description='true = with experiment:=true, send Nav2 recovery '
                                          'moves through the arbitration node (Condition D)'),
        OpaqueFunction(function=launch_setup),
    ])
