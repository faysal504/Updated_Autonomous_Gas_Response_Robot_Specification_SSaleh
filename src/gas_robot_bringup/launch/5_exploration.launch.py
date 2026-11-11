"""Part 5 - Exploration: the robot explores an unknown place by itself.

Starts (frontier_exploration_ros2, decision D-008):
  - frontier_explorer    finds frontiers (borders between known free space and unknown space)
                         on the SLAM map, sends them to Nav2 one after another, and returns to
                         the recorded start pose when no frontiers remain

Start Part 1, Part 3 (SLAM) and Part 4 (Nav2) first. RViz with the navigation layout shows the
map growing:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation

The robot starts moving as soon as this launch file runs.

Run:
  ros2 launch gas_robot_bringup 5_exploration.launch.py

Options (all optional):
  params_file:=/path/to/file.yaml   exploration parameters (default: config/exploration_params.yaml)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    explorer_dir = get_package_share_directory('frontier_exploration_ros2')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'exploration_params.yaml'),
            description='Frontier exploration parameter file'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(explorer_dir, 'launch', 'frontier_explorer.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': LaunchConfiguration('params_file'),
            }.items()),
    ])
