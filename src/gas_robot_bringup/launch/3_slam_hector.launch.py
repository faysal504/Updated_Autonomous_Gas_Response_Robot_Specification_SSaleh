"""Part 3 - SLAM with Hector SLAM: build a map from the LiDAR alone, without odometry.

Alternative to 3_slam.launch.py (SLAM Toolbox). Run one of the two, never both.

Starts:
  - hector_mapping (hector_mapping_node)   reads /scan, publishes /map and /slam_out_pose;
                                            the pose comes from scan matching only
  with odom:=external (default):
      hector_mapping also publishes map -> odom; odom -> base_footprint comes from elsewhere
      (Gazebo in the simulation)
  with odom:=hector (robot without wheel odometry - the real TS100; simulation with odom:=none):
  - static_transform_publisher             map -> odom, fixed identity
  - hector_odometry (this package)          odom -> base_footprint and /odom from Hector's pose

Start Part 1 first. To see the map, run Part 2 with the SLAM layout:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam

Run:
  ros2 launch gas_robot_bringup 3_slam_hector.launch.py
  ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector   # with Part 1 odom:=none

Options (all optional):
  hector_params_file:=/path/to/file.yaml   Hector parameters (default: config/hector_mapping.yaml)
  odom:=external|hector                    who provides odom -> base_footprint (see above)

The map starts at the robot's start pose: in the map frame the robot starts at (0, 0) facing x,
whatever its position in the Gazebo world.

Save the map (in another terminal, while this runs):
  ros2 run nav2_map_server map_saver_cli -f ~/gas_response_robot/maps/generated/<name>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    odom_from_hector = PythonExpression(["'", LaunchConfiguration('odom'), "' == 'hector'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            'hector_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'hector_mapping.yaml'),
            description='Hector SLAM parameter file'),
        DeclareLaunchArgument(
            'odom', default_value='external',
            description='external: odom -> base_footprint from elsewhere (Gazebo); '
                        'hector: from Hector (no wheel odometry)'),

        Node(
            package='hector_mapping',
            executable='hector_mapping_node',
            name='hector_mapping',
            parameters=[
                LaunchConfiguration('hector_params_file'),
                {'use_sim_time': True,
                 # with odom:=hector, map -> odom is the fixed identity below
                 'pub_map_odom_transform': PythonExpression(
                     ["'", LaunchConfiguration('odom'), "' != 'hector'"])},
            ],
            output='screen'),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_identity',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(odom_from_hector)),

        Node(
            package='gas_robot_bringup',
            executable='hector_odometry',
            name='hector_odometry',
            parameters=[{'use_sim_time': True}],
            output='screen',
            condition=IfCondition(odom_from_hector)),
    ])
