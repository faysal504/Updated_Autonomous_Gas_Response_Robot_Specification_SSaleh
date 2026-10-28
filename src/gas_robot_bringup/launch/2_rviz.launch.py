"""Part 2 - Visualisation: RViz showing what ROS sees.

RViz does not simulate anything; it only displays ROS data. Start Part 1 first.

Displays (from rviz/simulation.rviz):
  - Grid           reference grid
  - TF             coordinate frames (odom, base_footprint, base_scan, ...)
  - LaserScan      LiDAR points from /scan
  - Odometry       pose estimates from /odom
  - RobotModel     3D robot model from /robot_description

Run:
  ros2 launch gas_robot_bringup 2_rviz.launch.py

Options (all optional):
  rviz_config:=/path/to/file.rviz   use a different display layout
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
            'rviz_config',
            default_value=os.path.join(bringup_dir, 'rviz', 'simulation.rviz'),
            description='RViz display configuration file'),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            # Gazebo stamps its data with simulation time, so RViz must use it too.
            parameters=[{'use_sim_time': True}],
            output='screen'),
    ])
