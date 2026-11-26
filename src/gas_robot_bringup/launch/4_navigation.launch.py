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
  robot:=waffle|gas_robot           robot shape (default waffle). gas_robot = the project robot
                                    (M5.9, D-015): footprint from config/gas_robot.yaml in both
                                    costmaps and inflation_radius 0.50 m (>= its padded
                                    circumscribed radius 0.46 m); the rest of nav2_params.yaml
                                    is unchanged. Use the same robot as in Part 1.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
import yaml
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


# Nav2 values that depend on the robot's shape, for robot:=gas_robot (others as nav2_params.yaml)
GAS_ROBOT_INFLATION_RADIUS = 0.50


def start_nav2(context):
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    robot = LaunchConfiguration('robot').perform(context)

    source = LaunchConfiguration('params_file').perform(context)
    if robot == 'gas_robot':
        # Copy of the parameter file with the shape values of the project robot in the local and
        # global costmap (written here: RewrittenYaml would turn the footprint string into a list).
        with open(os.path.join(bringup_dir, 'config', 'gas_robot.yaml')) as f:
            shape = yaml.safe_load(f)['scan_body_filter']['ros__parameters']
        with open(source) as f:
            nav2 = yaml.safe_load(f)
        for costmap in ('local_costmap', 'global_costmap'):
            p = nav2[costmap][costmap]['ros__parameters']
            p['footprint'] = shape['footprint']
            p['inflation_layer']['inflation_radius'] = GAS_ROBOT_INFLATION_RADIUS
        tmp = tempfile.NamedTemporaryFile('w', suffix='_nav2_gas_robot.yaml', delete=False)
        yaml.safe_dump(nav2, tmp)
        tmp.close()
        source = tmp.name
    elif robot != 'waffle':
        raise RuntimeError(f"robot:={robot} is not known. Use robot:=waffle or robot:=gas_robot.")

    # Put the behaviour-tree path into the parameter file (Nav2 needs a full path there).
    params = RewrittenYaml(
        source_file=source,
        param_rewrites={'default_nav_to_pose_bt_xml': LaunchConfiguration('bt_xml')},
        convert_types=True)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_dir, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'params_file': params,
            'autostart': 'true',
        }.items())]


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(bringup_dir, 'config', 'nav2_params.yaml'),
            description='Nav2 parameter file'),
        DeclareLaunchArgument(
            'bt_xml',
            default_value=os.path.join(bringup_dir, 'behavior_trees', 'navigate_backup_first.xml'),
            description='Behaviour tree for navigate-to-pose'),
        DeclareLaunchArgument(
            'robot', default_value='waffle',
            description='waffle or gas_robot (footprint and inflation of the project robot)'),

        OpaqueFunction(function=start_nav2),
    ])
