"""Part 3 (combined) - Hector gives the robot's motion, SLAM Toolbox builds the map.

For a robot without wheel odometry and without an IMU (the real TS100) in a large building:

  - hector_mapping (hector_mapping_node)   scan matching; its pose is the robot's odometry.
                                            Its own map goes to /hector_map (frame hector_map),
                                            not to /map, and it publishes no TF.
  - hector_odometry (this package)          TF odom -> base_footprint and /odom from Hector's pose
  - slam_toolbox (async_slam_toolbox_node)  builds /map from /scan using that odometry, publishes
                                            map -> odom; its map grows with the explored area and
                                            it corrects drift when the robot comes back to a
                                            place it has seen (loop closure)

Start Part 1 with odom:=none first (no odometry from Gazebo), e.g.
  ros2 launch gas_robot_bringup 1_simulation.launch.py odom:=none world:=big_building x_pose:=-10.0 y_pose:=0.0
Then:
  ros2 launch gas_robot_bringup 3_slam_combined.launch.py
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation

Run instead of 3_slam.launch.py / 3_slam_hector.launch.py, never together with them.

Options (all optional):
  hector_params_file:=/path/to/file.yaml   Hector parameters (default: config/hector_mapping.yaml)
  slam_params_file:=/path/to/file.yaml     SLAM Toolbox parameters
                                           (default: config/slam_toolbox_mapping.yaml)

Both maps start at the robot's start pose: in map the robot starts at (0, 0) facing x.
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
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(bringup_dir, 'config', 'slam_toolbox_mapping.yaml'),
            description='SLAM Toolbox parameter file'),

        Node(
            package='hector_mapping',
            executable='hector_mapping_node',
            name='hector_mapping',
            parameters=[
                LaunchConfiguration('hector_params_file'),
                {'use_sim_time': True,
                 'map_frame': 'hector_map',
                 'pub_map_odom_transform': False},
            ],
            remappings=[('map', 'hector_map'),
                        ('map_metadata', 'hector_map_metadata'),
                        ('dynamic_map', 'hector_dynamic_map')],
            output='screen'),

        Node(
            package='gas_robot_bringup',
            executable='hector_odometry',
            name='hector_odometry',
            parameters=[{'use_sim_time': True}],
            output='screen'),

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
