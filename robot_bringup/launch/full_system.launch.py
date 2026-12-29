"""
Start the whole system for normal use.

Starts:
  1. the Gazebo farm world and the robot
  2. the bridge that passes messages between Gazebo and ROS 2
  3. Nav2, with a saved map or with SLAM (building a map while driving)
  4. the arbitration node, which passes either the autonomous or the manual
     commands to the robot

Keyboard control needs a real terminal, so start it separately:
  ros2 run teleop_node keyboard_teleop

Arguments:
  use_sim_time  (default true)
  use_slam      (default false)   true = SLAM, false = saved map
  map_file      (default ~/ros2_ws/src/nav2_config/maps/farm_map.yaml)
  nav2          (default true)    false = skip Nav2, for mapping only

Examples:
  # Terminal 1: start everything, with SLAM for the first run
  source ~/ros2_ws/install/setup.bash
  ros2 launch robot_bringup full_system.launch.py use_slam:=true

  # Or, for mapping only (slam_coverage_drive.py), leave Nav2 out
  ros2 launch robot_bringup full_system.launch.py use_slam:=true nav2:=false

  # Terminal 2: switch to autonomous control
  ros2 topic pub /mode std_msgs/msg/String "data: 'auto'"

  # Terminal 3: send Nav2 a goal
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{'pose': {'header': {'frame_id': 'map'}, 'pose': {'position': {'x': 4.0, 'y': 2.0}, 'orientation': {'w': 1.0}}}}"

  # Switch back to manual control
  ros2 topic pub /mode std_msgs/msg/String "data: 'manual'"

Install once:
  sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \\
                   ros-jazzy-joint-state-publisher
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    use_slam     = LaunchConfiguration('use_slam',     default='false')
    map_file     = LaunchConfiguration('map_file')
    nav2         = LaunchConfiguration('nav2',         default='true')

    bringup_share = FindPackageShare('robot_bringup')

    # 1. Simulation (Gazebo + robot + bridge)
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, 'launch', 'simulation.launch.py'])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # 2. Navigation. Started after a delay so that Gazebo is already sending
    #    laser scans, odometry and coordinate frames.
    navigation = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [bringup_share, 'launch', 'navigation.launch.py']
                    )
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'use_slam':     use_slam,
                    'map_file':     map_file,
                    'nav2':         nav2,
                }.items(),
            )
        ],
    )

    # 3. Mode-arbitration node
    arbitration = Node(
        package='mode_arbitration',
        executable='arbitration_node',
        name='arbitration_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_slam',     default_value='false',
                              description='true=SLAM Toolbox, false=static transform localization + map'),
        DeclareLaunchArgument('map_file',
                              default_value=os.path.expanduser(
                                  '~/ros2_ws/src/nav2_config/maps/farm_map.yaml'),
                              description='Absolute path to map YAML (static transform localization mode)'),
        DeclareLaunchArgument('nav2', default_value='true',
                              description='false = skip the full Nav2 stack, slam_toolbox only'),
        simulation,
        arbitration,
        navigation,
    ])
