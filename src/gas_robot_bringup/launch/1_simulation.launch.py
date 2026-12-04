"""Part 1 - Simulation: Gazebo Classic world with the robot.

Starts:
  - gzserver                 physics and sensors (LiDAR, diff-drive; Waffle: also IMU, camera;
                             gas_robot: arm camera, M5.9 N)
  - gzclient                 Gazebo 3D window
  - robot_state_publisher    publishes the robot's TF tree from its URDF
  - spawn_entity.py          places the robot in the world

Run:
  ros2 launch gas_robot_bringup 1_simulation.launch.py

Options (all optional):
  robot:=waffle                which robot (default waffle):
                                 waffle    = TurtleBot3 Waffle (used for the M2-M5.8 results)
                                 gas_robot = the project's own robot from SolidWorks
                                             (models/gas_robot, urdf/gas_robot.urdf; M5.9):
                                             one body, LiDAR C1 at the front, arm fixed;
                                             always with the C1 LiDAR; arm camera
                                             /camera/image_raw (M5.9 N, D-016)
  world:=<name or path>        map layout (default: turtlebot3_world). A name without "/" is
                               looked up in this package's worlds/ folder and then in
                               turtlebot3_gazebo, e.g. world:=turtlebot3_world_closed_bay or
                               world:=turtlebot3_house. A full path to a .world file also works.
  x_pose:=-2.0 y_pose:=-0.5    robot start position in metres
  yaw:=0.0                     robot start heading in radians (M9.5: random start poses)
  gui:=false                   no Gazebo 3D window (simulation still runs; lighter on the PC)
  lidar:=c1                    LiDAR of the simulated robot (default c1):
                                 c1  = RPLIDAR C1 specification, the project's real LiDAR:
                                       10 Hz, 500 samples (0.72 deg), range 0.05-12 m; raw
                                       scan on /scan_raw, /scan from scan_body_filter (drops
                                       readings within 0.25 m: robot body)
                                       (models/turtlebot3_waffle_c1 in this package)
                                 lds = original TurtleBot3 LDS: 5 Hz, 360 samples, 0.12-3.5 m
                                       (used for the M2-M5.5 test results)
  lidar_max_range:=3.5         lidar:=c1 only: maximum range [m] instead of 12 (the C1 value),
                               e.g. to repeat results recorded with 3.5 m
  odom:=gazebo                 who knows how the robot moved (default gazebo):
                                 gazebo = Gazebo publishes /odom and TF odom -> base_footprint
                                          (perfect: the true pose)
                                 none   = like the real TS100 (no encoders, no IMU): no odom
                                          TF; the true pose is only published on
                                          /odom_ground_truth, for measuring errors. Use with
                                          3_slam_hector.launch.py odom:=hector
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals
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


def spawn_robot(context):
    """Place the robot in the world (Waffle: with the LiDAR chosen by the 'lidar' option)."""
    robot = LaunchConfiguration('robot').perform(context)
    lidar = LaunchConfiguration('lidar').perform(context)
    if robot == 'gas_robot':
        if lidar != 'c1':
            raise RuntimeError('robot:=gas_robot always has the C1 LiDAR; remove lidar:=' + lidar)
        model = os.path.join(get_package_share_directory('gas_robot_bringup'),
                             'models', 'gas_robot', 'model.sdf')
    elif robot != 'waffle':
        raise RuntimeError(f"robot:={robot} is not known. Use robot:=waffle or robot:=gas_robot.")
    elif lidar == 'c1':
        model = os.path.join(get_package_share_directory('gas_robot_bringup'),
                             'models', 'turtlebot3_' + ROBOT_MODEL + '_c1', 'model.sdf')
    elif lidar == 'lds':
        model = os.path.join(get_package_share_directory('turtlebot3_gazebo'),
                             'models', 'turtlebot3_' + ROBOT_MODEL, 'model.sdf')
    else:
        raise RuntimeError(f"lidar:={lidar} is not known. Use lidar:=c1 or lidar:=lds.")

    lidar_range = LaunchConfiguration('lidar_max_range').perform(context)
    if lidar_range:
        if lidar != 'c1':
            raise RuntimeError('lidar_max_range:= only works with lidar:=c1')
        with open(model) as f:
            sdf = f.read()
        old = '<max>12.0</max>'
        if sdf.count(old) != 1:
            raise RuntimeError(f'lidar_max_range: "{old}" not found once in {model}')
        sdf = sdf.replace(old, f'<max>{float(lidar_range):.1f}</max>')
        tmp = tempfile.NamedTemporaryFile('w', suffix='_range.sdf', delete=False)
        tmp.write(sdf)
        tmp.close()
        model = tmp.name

    odom = LaunchConfiguration('odom').perform(context)
    if odom == 'none':
        # Same model, but the diff-drive plugin publishes no TF and sends the true pose on
        # /odom_ground_truth instead of /odom. Written to a temporary file for spawning.
        with open(model) as f:
            sdf = f.read()
        tf_on = '<publish_odom_tf>true</publish_odom_tf>'
        plugin = 'filename="libgazebo_ros_diff_drive.so">'
        if sdf.count(tf_on) != 1 or sdf.count(plugin) != 1:
            raise RuntimeError(f'odom:=none: diff-drive plugin not recognised in {model}')
        sdf = sdf.replace(tf_on, '<publish_odom_tf>false</publish_odom_tf>')
        # the ROS 2 plugin always publishes "odom"; rename it with a remapping in its <ros>
        ros_end = sdf.index('</ros>', sdf.index(plugin))
        sdf = (sdf[:ros_end] + '  <remapping>odom:=odom_ground_truth</remapping>\n      '
               + sdf[ros_end:])
        tmp = tempfile.NamedTemporaryFile('w', suffix='_no_odom.sdf', delete=False)
        tmp.write(sdf)
        tmp.close()
        model = tmp.name
    elif odom != 'gazebo':
        raise RuntimeError(f"odom:={odom} is not known. Use odom:=gazebo or odom:=none.")

    actions = []
    if lidar == 'c1':
        # The C1 model publishes /scan_raw; this node removes readings within 0.25 m (robot
        # body; false 0.13 m readings of Gazebo with a 12 m range) and publishes /scan.
        actions.append(Node(
            package='gas_robot_bringup',
            executable='scan_body_filter',
            name='scan_body_filter',
            parameters=[{'use_sim_time': True}] + (
                # gas_robot: remove readings inside its outline and the arm-base sector (D-015)
                [os.path.join(get_package_share_directory('gas_robot_bringup'),
                              'config', 'gas_robot.yaml')] if robot == 'gas_robot' else []),
            output='screen'))

    return actions + [Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', robot,
            '-file', model,
            '-x', LaunchConfiguration('x_pose').perform(context),
            '-y', LaunchConfiguration('y_pose').perform(context),
            '-z', '0.01',
            '-Y', LaunchConfiguration('yaw').perform(context),
            '-timeout', SPAWN_TIMEOUT,
        ],
        output='screen')]


def generate_launch_description():
    tb3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    with open(os.path.join(bringup_dir, 'urdf', 'gas_robot.urdf')) as f:
        gas_robot_urdf = f.read()

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', ROBOT_MODEL),
        # lets Gazebo find model://gas_robot/meshes/... of models/gas_robot
        AppendEnvironmentVariable('GAZEBO_MODEL_PATH', os.path.join(bringup_dir, 'models')),

        DeclareLaunchArgument(
            'robot', default_value='waffle',
            description='waffle (TurtleBot3 Waffle) or gas_robot (the project robot from '
                        'SolidWorks, models/gas_robot)'),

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
            'yaw', default_value='0.0',
            description='Robot start heading [rad]'),
        DeclareLaunchArgument(
            'gui', default_value='true',
            description='Open the Gazebo 3D window (false = lighter on the PC)'),
        DeclareLaunchArgument(
            'odom', default_value='gazebo',
            description='gazebo: perfect odometry from Gazebo; none: no odometry (true pose '
                        'only on /odom_ground_truth)'),
        DeclareLaunchArgument(
            'lidar_max_range', default_value='',
            description='lidar:=c1 only: LiDAR max range [m] instead of 12 (C1)'),
        DeclareLaunchArgument(
            'lidar', default_value='c1',
            description='Simulated LiDAR: c1 (RPLIDAR C1 specification) or lds (TurtleBot3 LDS)'),

        OpaqueFunction(function=start_gzserver),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')),
            condition=IfCondition(LaunchConfiguration('gui'))),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tb3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
            condition=LaunchConfigurationEquals('robot', 'waffle')),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'use_sim_time': True, 'robot_description': gas_robot_urdf}],
            output='screen',
            condition=LaunchConfigurationEquals('robot', 'gas_robot')),

        OpaqueFunction(function=spawn_robot),
    ])
