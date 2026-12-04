"""Part 8 - Localization on a saved map (M9.5, phase 2): the robot is put anywhere in a place it
mapped before (Part 7); the operator gives its rough pose with RViz "2D Pose Estimate" and AMCL
refines it on the saved map. Then Part 4 (Nav2) and Part 6 (button) work on that map.

Starts:
  - map_server       the saved map (maps/generated/<name>/map.yaml) on /map, frame "map"
  - amcl             localization on it from the LiDAR; publishes map -> odom; takes the
                     operator's pose from /initialpose (RViz "2D Pose Estimate")
  - hector_mapping   only as LIDAR ODOMETRY (no wheel encoders, no IMU on the robot): scan
                     matching in its own fresh map ("hector_map", topic /hector/map, not used
                     for navigation); it does not publish TF and does not listen to RViz
  - hector_odometry  odom -> base_footprint and /odom from Hector's pose (as Part 3 odom:=hector)
Nav2 then plans on the saved map (static layer) and adds what the LiDAR sees now (obstacle
layer: chairs that appear, move or go away), as in the other parts.

Start Part 1 first (robot:=gas_robot odom:=none, the same world, any start pose), then:
  ros2 launch gas_robot_bringup 8_localization.launch.py map:=m95_house
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button
  -> in RViz: "2D Pose Estimate", click where the robot is and drag in its direction
  ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot
  ros2 launch gas_robot_bringup 6_qr_button.launch.py qr_file:=m95_house

Options:
  map:=<name or path>   folder in maps/generated/ (or a map .yaml / folder path)
  params_file:=...      Nav2 parameters (AMCL section); default config/nav2_params.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

MAPS = os.path.expanduser('~/gas_response_robot/maps/generated')


def map_yaml(value):
    path = os.path.expanduser(value)
    if '/' not in value:
        path = os.path.join(MAPS, value)
    if os.path.isdir(path):
        path = os.path.join(path, 'map.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(f'map:={value}: {path} not found (save it in Part 7 first)')
    return path


def start(context):
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    yaml_file = map_yaml(LaunchConfiguration('map').perform(context))
    print(f'[8_localization] map: {yaml_file}')
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file').perform(context),
        param_rewrites={'laser_max_range': '12.0'},       # RPLIDAR C1 (AMCL only)
        convert_types=True)
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'localization_launch.py')),
            launch_arguments={'map': yaml_file, 'use_sim_time': 'true',
                              'params_file': params, 'autostart': 'true'}.items()),
        Node(
            package='hector_mapping', executable='hector_mapping_node', name='hector_mapping',
            parameters=[os.path.join(bringup_dir, 'config', 'hector_mapping.yaml'),
                        {'use_sim_time': True, 'map_frame': 'hector_map',
                         'pub_map_odom_transform': False}],
            remappings=[('map', 'hector/map'), ('map_metadata', 'hector/map_metadata'),
                        ('dynamic_map', 'hector/dynamic_map'),
                        # RViz "2D Pose Estimate" is for AMCL; Hector must not jump with it
                        ('initialpose', 'hector/initialpose')],
            output='screen'),
        Node(
            package='gas_robot_bringup', executable='hector_odometry', name='hector_odometry',
            parameters=[{'use_sim_time': True}], output='screen'),
    ]


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='m95_house',
                              description='saved map: folder name in maps/generated/ or a path'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameter file (AMCL section)'),
        OpaqueFunction(function=start),
    ])
