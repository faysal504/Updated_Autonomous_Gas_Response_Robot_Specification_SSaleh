"""Part 3 - SLAM: build a map with SLAM Toolbox (decision D-005).

Starts:
  - slam_toolbox (async_slam_toolbox_node)   reads /scan and the odom TF, publishes /map
                                              and the map -> odom transform

Start Part 1 first. To see the map, run Part 2 with the SLAM layout:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam

Run:
  ros2 launch gas_robot_bringup 3_slam.launch.py

Options (all optional):
  slam_params_file:=/path/to/file.yaml   SLAM parameters (default: config/slam_toolbox_mapping.yaml)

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
            'slam_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'slam_toolbox_mapping.yaml'),
            description='SLAM Toolbox parameter file'),

        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[
                LaunchConfiguration('slam_params_file'),
                {'use_sim_time': True},
            ],
            output='screen'),
    ])
