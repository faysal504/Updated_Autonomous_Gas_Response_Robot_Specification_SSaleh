"""Part 7 - Mapping run: drive the robot by hand through the whole place; the map is built and
the target QR code's position is recorded (M9.5, phase 1).

Starts:
  - qr_detector   reads the QR codes in the camera image (as in Part 6)
  - qr_mapper     puts every reading of the target code ("gas emergency button") on the map and,
                  on request, saves the map and the code's position:
                  maps/generated/<name>/map.yaml + map.pgm + qr_target.yaml

Start first: Part 1 (robot:=gas_robot odom:=none), Part 3 Hector (odom:=hector) and RViz
(layout:=button shows the map, the camera image and the recorded code). Then drive with the
keyboard in another terminal (see docs/teleop.md; keep turning slow, Hector loses its pose above
1.0 rad/s):
  ros2 run teleop_twist_keyboard teleop_twist_keyboard     (or turtlebot3_teleop teleop_keyboard)

Drive through every room, along its walls: the map is built from the LiDAR only; the camera
just checks for QR codes in passing, and the centre of the target code is recorded whenever
it comes into view (readings from up to 1.5 m preferred, up to 2 m otherwise). The operator
does not need to know where the code is. Then save:
  ros2 service call /qr_mapper/save std_srvs/srv/Trigger

Run:
  ros2 launch gas_robot_bringup 7_mapping_qr.launch.py name:=turtle1

Options: name:=<folder> (default mapping), detector_rate:=2.0 (QR images read per second).
On a loaded PC start Part 1 with gui:=false (RViz shows the robot, the map and the camera).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    name = LaunchConfiguration('name').perform(context)
    out = os.path.join(os.path.expanduser('~/gas_response_robot/maps/generated'), name)
    params = os.path.join(bringup_dir, 'config', 'qr_button.yaml')
    print(f'[7_mapping_qr] output: {out}')
    return [
        # fewer images read per second than in Part 6: the code only needs to be read while
        # the operator stands in front of it, and the VM's CPU is short (M9.5: Hector lost its
        # pose twice in mapping runs with a load of 9-16 on 4 cores)
        Node(package='gas_robot_bringup', executable='qr_detector', name='qr_detector',
             parameters=[params, {'max_rate': float(
                 LaunchConfiguration('detector_rate').perform(context))}],
             output='screen'),
        Node(package='gas_robot_bringup', executable='qr_mapper', name='qr_mapper',
             parameters=[{'use_sim_time': True, 'output_dir': out}], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='mapping',
                              description='folder name in maps/generated/ for the saved map'),
        DeclareLaunchArgument('detector_rate', default_value='2.0',
                              description='QR images read per second (CPU)'),
        OpaqueFunction(function=start),
    ])
