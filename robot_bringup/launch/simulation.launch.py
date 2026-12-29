"""
Start the simulated farm (Gazebo Harmonic) with the TurtleBot3 Waffle robot.

Topics available afterwards:
  /scan              laser scan
  /odom              odometry: position and speed from the wheels
  /imu               accelerometer and gyroscope
  /camera/image_raw  front camera
  /tf                coordinate frames
  /cmd_vel           velocity commands to the robot
  /joint_states      wheel positions
"""

import os

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    # Robot description (URDF), needed to work out where each part of the robot
    # is.
    tb3_urdf = '/opt/ros/jazzy/share/turtlebot3_description/urdf/turtlebot3_waffle.urdf'

    # xacro turns the template into a plain URDF.
    robot_description = Command(['xacro ', tb3_urdf])

    world_file = PathJoinSubstitution(
        [FindPackageShare('farm_world'), 'worlds', 'farm.sdf']
    )

    # Gazebo Harmonic
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']
            )
        ),
        launch_arguments={'gz_args': ['-r ', world_file]}.items(),
    )

    # robot_state_publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description, 'use_sim_time': use_sim_time}
        ],
    )

    # Bridge between ROS and Gazebo topics. The symbol gives the direction:
    #   @  both ways
    #   ]  ROS to Gazebo
    #   [  Gazebo to ROS
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        arguments=[
            # Velocity commands. The bridge drops the timestamp, which Gazebo
            # does not use.
            '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist',
            # Odometry
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # Laser scan
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            # Camera
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # IMU
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            # Coordinate frames
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Wheel positions, needed by robot_state_publisher
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            # Simulation clock
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle'),
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            '/opt/ros/jazzy/share/turtlebot3_gazebo/models',
        ),
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            os.path.expanduser('~/ros2_ws/src/virtual_maize_field/models'),
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gz_sim,
        rsp,
        bridge,
    ])
