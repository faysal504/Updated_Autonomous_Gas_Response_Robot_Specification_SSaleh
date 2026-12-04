"""Part 2 - Visualisation: RViz showing what ROS sees.

RViz does not simulate anything; it only displays ROS data. Start Part 1 first.

Layouts (rviz/<layout>.rviz):
  simulation   Grid, TF, LaserScan, Odometry, RobotModel; fixed frame odom   (Parts 1-2)
  slam         same + Map (/map); fixed frame map                           (Part 3)
  navigation   Nav2 view: map, costmaps, planned path, Nav2 panel and
               "Nav2 Goal" button (from nav2_bringup); fixed frame map      (Part 4)
  button       navigation + camera image with the QR codes outlined, codes seen,
               given button position, approach goal and final pose          (Part 6)

Run:
  ros2 launch gas_robot_bringup 2_rviz.launch.py                       # simulation layout
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam          # with the SLAM map
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation    # click goals for Nav2
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button        # Part 6 (QR button)

Options (all optional):
  layout:=simulation|slam|navigation|button choose a layout from rviz/
  rviz_config:=/path/to/file.rviz    use any other layout file (overrides layout)
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')

    return LaunchDescription([
        DeclareLaunchArgument(
            'layout', default_value='simulation',
            description='RViz layout name in rviz/ (simulation, slam, navigation, button)'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution(
                [bringup_dir, 'rviz', [LaunchConfiguration('layout'), '.rviz']]),
            description='RViz display configuration file'),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            # Gazebo stamps its data with simulation time, so RViz must use it too.
            parameters=[{'use_sim_time': True}],
            output='screen'),
    ])
