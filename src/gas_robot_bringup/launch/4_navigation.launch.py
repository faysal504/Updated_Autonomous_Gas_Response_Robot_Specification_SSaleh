"""Part 4 - Navigation: Nav2 drives the robot to a goal while avoiding obstacles.

Starts (nav2_bringup navigation_launch.py, Humble):
  - planner_server       plans a path on the global costmap (map from SLAM)
  - controller_server    follows the path, reacting to obstacles in the local costmap
  - smoother_server      smooths the planned path
  - behavior_server      recovery behaviours (spin, back up, wait)
  - bt_navigator         behaviour tree that runs a "navigate to pose" request
  - waypoint_follower    follows a list of goals
  - velocity_smoother    limits speed/acceleration, publishes /cmd_vel
  - lifecycle_manager    starts the nodes above in order

Start Part 1 and Part 3 (SLAM) first. Then RViz with the navigation layout:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation
and use the "Nav2 Goal" button to click a goal on the map.

Run:
  ros2 launch gas_robot_bringup 4_navigation.launch.py

Options (all optional):
  params_file:=/path/to/file.yaml   Nav2 parameters (default: config/nav2_params.yaml)
  bt_xml:=/path/to/tree.xml         behaviour tree for navigate-to-pose
                                    (default: behavior_trees/navigate_backup_first.xml)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    # Put the behaviour-tree path into the parameter file (Nav2 needs a full path there).
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        param_rewrites={'default_nav_to_pose_bt_xml': LaunchConfiguration('bt_xml')},
        convert_types=True)

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameter file'),
        DeclareLaunchArgument(
            'bt_xml',
            default_value=os.path.join(bringup_dir, 'behavior_trees', 'navigate_backup_first.xml'),
            description='Behaviour tree for navigate-to-pose'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': params,
                'autostart': 'true',
            }.items()),
    ])
