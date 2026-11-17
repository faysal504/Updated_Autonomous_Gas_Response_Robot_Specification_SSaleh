"""Part 3 - SLAM with Hector SLAM: build a map from the LiDAR alone, without odometry.

Alternative to 3_slam.launch.py (SLAM Toolbox). Run one of the two, never both.

Starts:
  - hector_mapping (hector_mapping_node)   reads /scan, publishes /map and the map -> odom
                                            transform; the pose comes from scan matching only

Start Part 1 first. To see the map, run Part 2 with the SLAM layout:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam

Run:
  ros2 launch gas_robot_bringup 3_slam_hector.launch.py

Options (all optional):
  hector_params_file:=/path/to/file.yaml   Hector parameters (default: config/hector_mapping.yaml)

The map starts at the robot's start pose: in the map frame the robot starts at (0, 0) facing x,
whatever its position in the Gazebo world.

Save the map (in another terminal, while this runs):
  ros2 run nav2_map_server map_saver_cli -f ~/gas_response_robot/maps/generated/<name>
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'hector_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'hector_mapping.yaml'),
            description='Hector SLAM parameter file'),

        Node(
            package='hector_mapping',
            executable='hector_mapping_node',
            name='hector_mapping',
            parameters=[
                LaunchConfiguration('hector_params_file'),
                {'use_sim_time': True},
            ],
            output='screen'),
    ])
