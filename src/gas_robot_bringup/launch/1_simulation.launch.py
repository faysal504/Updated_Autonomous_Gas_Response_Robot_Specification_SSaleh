"""Part 1 - Simulation: Gazebo Classic world with a TurtleBot3 Waffle.

Starts:
  - gzserver                 physics and sensors (LiDAR, IMU, camera, diff-drive)
  - gzclient                 Gazebo 3D window
  - robot_state_publisher    publishes the robot's TF tree from its URDF
  - spawn_entity.py          places the robot in the world

Run:
  ros2 launch gas_robot_bringup 1_simulation.launch.py

Options (all optional):
  world:=/path/to/file.world   map layout (default: turtlebot3_world)
  x_pose:=-2.0 y_pose:=-0.5    robot start position in metres
  gui:=false                   no Gazebo 3D window (simulation still runs; lighter on the PC)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Simulation robot chosen in the specification. The TurtleBot3 launch files read it from
# the environment, so it is set here instead of requiring `export TURTLEBOT3_MODEL=...`.
ROBOT_MODEL = 'waffle'

# Seconds to wait for Gazebo before giving up on spawning the robot. The default (30 s)
# was too short on the first launch in VMware (see docs/development_environment.md).
SPAWN_TIMEOUT = '120'


def generate_launch_description():
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', ROBOT_MODEL),

        DeclareLaunchArgument(
            'world',
            default_value=os.path.join(tb3_gazebo_dir, 'worlds', 'turtlebot3_world.world'),
            description='Gazebo world file (map layout)'),
        DeclareLaunchArgument(
            'x_pose', default_value='-2.0',
            description='Robot start X position [m]'),
        DeclareLaunchArgument(
            'y_pose', default_value='-0.5',
            description='Robot start Y position [m]'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Open the Gazebo 3D window (false = lighter on the PC)'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
            launch_arguments={'world': world}.items()),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tb3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),

        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            arguments=[
                '-entity', ROBOT_MODEL,
                '-file', os.path.join(
                    tb3_gazebo_dir, 'models', 'turtlebot3_' + ROBOT_MODEL, 'model.sdf'),
                '-x', x_pose,
                '-y', y_pose,
                '-z', '0.01',
                '-timeout', SPAWN_TIMEOUT,
            ],
            output='screen'),
    ])
