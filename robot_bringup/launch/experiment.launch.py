"""
Start everything needed for the experiment (Conditions A to E).

A launch file starts several ROS 2 programs (nodes) together. This one starts:
  - the simulator, the robot and the arbitration node
  - Nav2, with its commands passing through the gate (navigation.launch.py
    with experiment:=true)
  - cmd_vel_gate, which cuts the command stream in Condition C
  - experiment_recorder, which saves the trial to event_csv_path
  - teleop_sequence, the scripted operator for Conditions B, D and E
  - keyboard_teleop instead of teleop_sequence, if scripted_teleop:=false
  - the two rocks and their contact sensors, if spawn_rock:=true

Only one source of manual commands is started, because two would send
conflicting commands on the same topic.

Arguments:
  use_sim_time    (default true)
  event_csv_path  file for the recording. Set it for every real trial; the
                  default is only for trying the launch file out.
  scripted_teleop (default true)   use the scripted operator
  spawn_rock      (default false)  add the rocks; true for Conditions B, D and E
  manual_timeout  (default 0.0)    seconds without a manual command before the
                  arbitration node stops the robot; 0 = off. It was off for
                  Conditions A to C, stays off for D, and is 0.5 for E.
  route_recovery  (default false)  passed on to navigation.launch.py; true for
                  Condition D
  map_file, nav2                   passed on to navigation.launch.py

Condition C (no rock):
  ros2 launch robot_bringup experiment.launch.py \\
      event_csv_path:=$HOME/ros2_ws/experiment_output/pilots/p4_deadman/events/deadman_01.csv

Condition B (with the rocks):
  ros2 launch robot_bringup experiment.launch.py spawn_rock:=true \\
      event_csv_path:=$HOME/ros2_ws/experiment_output/pilots/p5_intervention/events/intervention_01.csv

Then, in a second terminal once Nav2 is ready:
  python3 robot_bringup/scripts/run_experiment.py --condition deadman --trial-id C_01
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    event_csv_path = LaunchConfiguration('event_csv_path')
    scripted_teleop = LaunchConfiguration('scripted_teleop', default='true')
    spawn_rock = LaunchConfiguration('spawn_rock', default='false')
    map_file = LaunchConfiguration('map_file')
    nav2 = LaunchConfiguration('nav2', default='true')
    manual_timeout = LaunchConfiguration('manual_timeout', default='0.0')
    route_recovery = LaunchConfiguration('route_recovery', default='false')

    bringup_share = FindPackageShare('robot_bringup')
    farm_world_share = FindPackageShare('farm_world')
    rock_model_path = PathJoinSubstitution(
        [farm_world_share, 'models', 'obstacle_rock', 'model.sdf'])

    # The two Condition B rocks, added to the simulation only with
    # spawn_rock:=true.
    #
    # Both use the same model but need different names, because Gazebo builds
    # each contact sensor's topic from the name. The names and positions must
    # match experiment_common.INTERVENTIONS, which cannot be imported here.
    #
    #   B1  obstacle_rock_c1  x = -6.70  (Corridor 1 at -6.0, offset -0.70)
    #   B2  obstacle_rock_c3  x =  1.30  (Corridor 3 at  2.0, offset -0.70)
    #
    # The world name is passed with -world. Without it the spawner first asks
    # Gazebo for a list of worlds and gives up if the list is empty, which
    # happens while this large world is still loading. With the name it keeps
    # trying until the world is ready. The 10 s delay only avoids a few early
    # attempts.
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

    # Pass each rock's contact messages from Gazebo to ROS 2, to detect
    # collisions. Started only when the rocks are.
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

    # 1. Simulation (Gazebo + robot + bridge)
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([bringup_share, 'launch', 'simulation.launch.py'])
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # 2. Arbitration node
    arbitration = Node(
        package='mode_arbitration',
        executable='arbitration_node',
        name='arbitration_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'manual_timeout': ParameterValue(manual_timeout, value_type=float),
        }],
    )

    # 3. Command-stream gate (Condition C)
    gate = Node(
        package='robot_bringup',
        executable='cmd_vel_gate',
        name='cmd_vel_gate',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # 4. Recorder
    recorder = Node(
        package='robot_bringup',
        executable='experiment_recorder',
        name='experiment_recorder',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'event_csv_path': event_csv_path}],
    )

    # 5. Keyboard control, for manual use only (scripted_teleop:=false)
    #
    # Not started for the scripted experiment. When keyboard_teleop has no
    # terminal to read from, it sends zero commands on /cmd_vel_teleop ten
    # times a second. These would mix with the scripted commands and slow the
    # robot down. reset_trial.py checks that it is not running.
    keyboard = Node(
        package='teleop_node',
        executable='keyboard_teleop',
        name='keyboard_teleop',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=UnlessCondition(scripted_teleop),
    )

    # 6. Scripted operator (Conditions B, D and E)
    teleop_sequence = Node(
        package='robot_bringup',
        executable='teleop_sequence',
        name='teleop_sequence',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(scripted_teleop),
    )

    # 7. Nav2, with its commands passing through the gate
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
                    'route_recovery': route_recovery,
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
        DeclareLaunchArgument('manual_timeout', default_value='0.0',
                              description='seconds without a manual command before the '
                                          'robot is stopped; 0 = off'),
        DeclareLaunchArgument('route_recovery', default_value='false',
                              description='true = send Nav2 recovery moves through the '
                                          'arbitration node (Condition D)'),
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
