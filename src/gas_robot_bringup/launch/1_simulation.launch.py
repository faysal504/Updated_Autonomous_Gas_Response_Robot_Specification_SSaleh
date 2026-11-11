"""Part 1 - Simulation: Gazebo Classic world with a TurtleBot3 Waffle.

Starts:
  - gzserver                 physics and sensors (LiDAR, IMU, camera, diff-drive)
  - gzclient                 Gazebo 3D window
  - robot_state_publisher    publishes the robot's TF tree from its URDF
  - spawn_entity.py          places the robot in the world

Run:
  ros2 launch gas_robot_bringup 1_simulation.launch.py

Options (all optional):
  world:=<name or path>        map layout (default: turtlebot3_world). A name without "/" is
                               looked up in this package's worlds/ folder and then in
                               turtlebot3_gazebo, e.g. world:=turtlebot3_world_closed_bay or
                               world:=turtlebot3_house. A full path to a .world file also works.
  x_pose:=-2.0 y_pose:=-0.5    robot start position in metres
  gui:=false                   no Gazebo 3D window (simulation still runs; lighter on the PC)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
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


def start_gzserver(context):
    """Resolve the 'world' option to an existing file and start the Gazebo server.

    Gazebo silently opens an empty world when the file does not exist (the robot spawns, the
    LiDAR sees nothing and no map appears), so a wrong name or path stops the launch here.
    """
    value = LaunchConfiguration('world').perform(context)
    if '/' in value:
        candidates = [os.path.expanduser(value)]
    else:
        name = value if value.endswith('.world') else value + '.world'
        candidates = [
            os.path.join(get_package_share_directory('gas_robot_bringup'), 'worlds', name),
            os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'worlds', name),
        ]
    for world in candidates:
        if os.path.isfile(world):
            break
    else:
        raise RuntimeError(
            f"World '{value}' not found. Looked for: " + ', '.join(candidates))

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items())]


def generate_launch_description():
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', ROBOT_MODEL),

        DeclareLaunchArgument(
            'world',
            default_value='turtlebot3_world',
            description='Gazebo world: a name (worlds/ of this package or of '
                        'turtlebot3_gazebo) or a full path to a .world file'),
        DeclareLaunchArgument(
            'x_pose', default_value='-2.0',
            description='Robot start X position [m]'),
        DeclareLaunchArgument(
            'y_pose', default_value='-0.5',
            description='Robot start Y position [m]'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Open the Gazebo 3D window (false = lighter on the PC)'),

        OpaqueFunction(function=start_gzserver),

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
