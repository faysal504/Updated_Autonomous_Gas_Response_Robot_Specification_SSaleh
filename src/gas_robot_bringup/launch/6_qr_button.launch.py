"""Part 6 - Go to the gas-shutoff button: drive to its known position, find its QR code with the
camera and stand square in front of it (M5.9 N, decision D-016).

In this phase the button is shown by a QR code with the text "gas emergency button"; codes with
other texts are decoys. The robot is told where the button is (target_x, target_y).

Starts:
  - qr_detector       reads QR codes in /camera/image_raw, measures the target code's position
  - button_approach   Nav2 to an approach pose in front of the button, search with the camera,
                      then alignment: square to the wall, code straight ahead, camera
                      final_distance (0.30 m) from the code. Result on /button_approach/status

Start Part 1 (robot:=gas_robot odom:=none), Part 3 (Hector, odom:=hector) and Part 4 (Nav2,
robot:=gas_robot) first, and RViz with the button layout to watch the camera and the codes:
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button

The robot starts moving as soon as this launch file runs.

Run (house with the QR plates, robot started at (-4.0, 4.0)):
  ros2 launch gas_robot_bringup 6_qr_button.launch.py target_x:=-0.125 target_y:=3.0

On a map saved by Part 7 (M9.5, phase 2, with Part 8 localization), the position comes from
the mapping run instead:
  ros2 launch gas_robot_bringup 6_qr_button.launch.py qr_file:=m95_house

Options:
  qr_file:=<name or path>     maps/generated/<name>/qr_target.yaml (or a path): the code's
                              position and facing direction on the saved map (frame map);
                              replaces target_x / target_y / target_yaw / coordinates
  target_x:=  target_y:=      position of the code on the wall [m] (required without qr_file)
  coordinates:=world          world: Gazebo world coordinates; converted to the Hector map with
                              start_x / start_y (Hector's map starts at the robot's start pose,
                              heading 0). map: already in the map frame (real robot)
  start_x:=-4.0 start_y:=4.0  the robot's start position in the world (coordinates:=world only;
                              same values as Part 1 x_pose / y_pose)
  target_yaw:=                direction the code faces [rad] in the same coordinates, if known;
                              empty (default) = found from the map
  params_file:=...            default config/qr_button.yaml
"""

import json
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_nodes(context):
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    params = LaunchConfiguration('params_file').perform(context)

    def number(name, default=None):
        value = LaunchConfiguration(name).perform(context).strip()
        if not value:
            if default is None:
                raise RuntimeError(f'{name}:= is required (see the top of this launch file)')
            return default
        return float(value)

    qr_file = LaunchConfiguration('qr_file').perform(context).strip()
    if qr_file:
        path = os.path.expanduser(qr_file)
        if '/' not in qr_file:
            path = os.path.join(os.path.expanduser('~/gas_response_robot/maps/generated'),
                                qr_file)
        if os.path.isdir(path):
            path = os.path.join(path, 'qr_target.yaml')
        with open(path) as f:
            qr = yaml.safe_load(f)
        tx, ty, tyaw = float(qr['x']), float(qr['y']), float(qr['yaw'])
        frame = 'map'
        print(f'[6_qr_button] target from {path}')
    else:
        tx, ty = number('target_x'), number('target_y')
        tyaw = number('target_yaw', float('nan'))
        frame = LaunchConfiguration('coordinates').perform(context)
    if qr_file:
        pass
    elif frame == 'world':
        sx, sy = number('start_x'), number('start_y')
        tx, ty = tx - sx, ty - sy
    elif frame != 'map':
        raise RuntimeError(f'coordinates:={frame} is not known. Use world or map.')

    with open(os.path.join(bringup_dir, 'config', 'gas_robot.yaml')) as f:
        footprint = yaml.safe_load(f)['scan_body_filter']['ros__parameters']['footprint']
    json.loads(footprint)       # must be a JSON list of [x, y] points

    print(f'[6_qr_button] target in the map frame: ({tx:.3f}, {ty:.3f})'
          + ('' if math.isnan(tyaw) else f', facing {math.degrees(tyaw):.0f} deg'))
    return [
        Node(package='gas_robot_bringup', executable='qr_detector', name='qr_detector',
             parameters=[params], output='screen'),
        Node(package='gas_robot_bringup', executable='button_approach', name='button_approach',
             parameters=[params, {'target_x': tx, 'target_y': ty, 'target_yaw': tyaw,
                                  'footprint': footprint}],
             output='screen'),
    ]


def generate_launch_description():
    bringup_dir = get_package_share_directory('gas_robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('qr_file', default_value='',
                              description='qr_target.yaml of a mapping run (Part 7): name in '
                                          'maps/generated/ or path'),
        DeclareLaunchArgument('target_x', default_value='',
                              description='code position x [m] (required)'),
        DeclareLaunchArgument('target_y', default_value='',
                              description='code position y [m] (required)'),
        DeclareLaunchArgument('target_yaw', default_value='',
                              description='direction the code faces [rad]; empty = from the map'),
        DeclareLaunchArgument('coordinates', default_value='world',
                              description='world (Gazebo, uses start_x/start_y) or map'),
        DeclareLaunchArgument('start_x', default_value='-4.0',
                              description='robot start x in the world (as Part 1 x_pose)'),
        DeclareLaunchArgument('start_y', default_value='4.0',
                              description='robot start y in the world (as Part 1 y_pose)'),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(bringup_dir, 'config', 'qr_button.yaml'),
            description='parameters of qr_detector and button_approach'),
        OpaqueFunction(function=start_nodes),
    ])
