#!/usr/bin/env python3
"""M5.9 N stage C test: how well the camera reads and measures a QR plate (no driving).

The robot stands still. The script puts one plate (models/qr_gas_button) in front of the
camera at many places one after another (delete + spawn in Gazebo), waits, collects what
nodes/qr_detector.py reports for 3 s and compares it with the true place of the plate:
  - read rate: images with the target read / images received
  - position error of the code centre [m] (3D) and its components along / across the view
  - facing-direction error [deg]: angle between the measured and the true wall normal

The true camera pose = the robot's true pose (/odom_ground_truth of Part 1 odom:=none, the
world pose) + the fixed camera mounting of urdf/gas_robot.urdf (read from TF).

Usage (development PC; Part 1 robot:=gas_robot odom:=none, and qr_detector running):
  ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none \\
      world:=turtlebot3_house_closed x_pose:=-4.0 y_pose:=4.0
  ros2 run gas_robot_bringup qr_detector --ros-args -p use_sim_time:=true
  python3 scripts/qr_detection_test.py test_results/qr_button/detection.csv
Places: camera-to-plate distance 0.3 .. 3.0 m; plate turned 0 / 30 / 50 / 65 deg; plate at
the side of the image; target with a decoy 0.5 m beside it (column at_decoy: target readings
measured nearer the decoy than the target - must be 0). Free space in front of the robot is
needed (house start (-4.0, 4.0)
looking along +x: 3.7 m to the wall).
"""

import csv
import json
import math
import os
import sys
import time

import rclpy
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                     'gas_robot_bringup', 'models', 'qr_gas_button', 'model.sdf')
PLATE_HEIGHT = 0.40      # centre of the code above the floor [m]
THICKNESS = 0.005        # the code is on the front face, 5 mm in front of the model origin

# (camera-to-plate distance [m], sideways offset of the plate [m] (+ left),
#  plate turned [deg] (0 = facing the camera; + = turned to the robot's left))
PLACES = [(d, 0.0, 0.0) for d in (0.3, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0)]
PLACES += [(d, 0.0, a) for d in (0.5, 1.0, 1.5) for a in (30.0, -30.0, 50.0, 65.0)]
PLACES += [(1.0, 0.45, 0.0), (1.0, -0.45, 0.0), (0.5, 0.2, 0.0), (1.5, 0.7, 0.0)]
PLACES = [p + (None,) for p in PLACES]
# target and a decoy side by side (decoy 0.5 m to the right): the target must never be measured
# at the decoy's place (bug found in M5.9 N: with several codes the WeChat reader gave every text
# the same corners)
PLACES += [(d, 0.25, 0.0, -0.25) for d in (0.75, 1.0, 1.5, 2.0)]
DECOY = os.path.join(os.path.dirname(MODEL), '..', 'qr_fire_extinguisher', 'model.sdf')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Test(Node):
    def __init__(self):
        super().__init__('qr_detection_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = None
        self.dets = []
        self.listen = False
        self.create_subscription(Odometry, 'odom_ground_truth', self.on_truth, 10)
        self.create_subscription(String, 'qr/detections', self.on_det, 10)
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.delete = self.create_client(DeleteEntity, '/delete_entity')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

    def on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation))

    def on_det(self, msg):
        if self.listen:
            self.dets.append(json.loads(msg.data))

    def call(self, client, req):
        client.wait_for_service(timeout_sec=10.0)
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        return fut.result()

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: qr_detection_test.py <output.csv>')
    rclpy.init()
    n = Test()
    with open(MODEL) as f:
        xml = f.read()
    with open(DECOY) as f:
        decoy_xml = f.read()
    n.wait(2.0)
    while n.truth is None:
        n.wait(0.5)
    # camera mounting in base_footprint (urdf): optical frame axes, position
    t = None
    while t is None:
        try:
            t = n.tf.lookup_transform('base_footprint', 'camera_optical_frame', rclpy.time.Time())
        except Exception:
            n.wait(0.5)
    cam = (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
    print(f'camera {cam[0]:.3f} {cam[1]:.3f} {cam[2]:.3f} in base_footprint', flush=True)

    rows = []
    last = None
    last_decoy = None
    for i, (dist, side, turn, decoy_side) in enumerate(PLACES):
        # the robot creeps slowly in Gazebo (about 1 deg per minute, no command): its true pose
        # is read again for every place
        rx, ry, rz, ryaw = n.truth
        c, s = math.cos(ryaw), math.sin(ryaw)
        # plate place in the robot frame -> world; the plate faces the robot when turn = 0
        px_r, py_r = cam[0] + dist, side
        pyaw = ryaw + math.pi + math.radians(turn)
        wx = rx + c * px_r - s * py_r
        wy = ry + s * px_r + c * py_r
        if last:
            req = DeleteEntity.Request()
            req.name = last
            n.call(n.delete, req)
        # a new name every time: spawning right after deleting the same name can fail
        last = f'qr_test_{i + 1}'
        req = SpawnEntity.Request()
        req.name, req.xml = last, xml
        req.initial_pose.position.x, req.initial_pose.position.y = wx, wy
        req.initial_pose.position.z = PLATE_HEIGHT
        req.initial_pose.orientation.z = math.sin(pyaw / 2)
        req.initial_pose.orientation.w = math.cos(pyaw / 2)
        res = n.call(n.spawn, req)
        if res is None or not res.success:
            print(f'place {i + 1}: spawn failed: {res.status_message if res else "no answer"}')
        if last_decoy:
            req = DeleteEntity.Request()
            req.name = last_decoy
            n.call(n.delete, req)
            last_decoy = None
        if decoy_side is not None:
            last_decoy = f'qr_decoy_{i + 1}'
            dwx = rx + c * px_r - s * decoy_side
            dwy = ry + s * px_r + c * decoy_side
            req = SpawnEntity.Request()
            req.name, req.xml = last_decoy, decoy_xml
            req.initial_pose.position.x, req.initial_pose.position.y = dwx, dwy
            req.initial_pose.position.z = PLATE_HEIGHT
            req.initial_pose.orientation.z = math.sin(pyaw / 2)
            req.initial_pose.orientation.w = math.cos(pyaw / 2)
            n.call(n.spawn, req)
        n.wait(2.0)
        n.dets, n.listen = [], True
        n.wait(3.0)
        n.listen = False
        rx, ry, rz, ryaw = n.truth          # pose while the images were taken
        c, s = math.cos(ryaw), math.sin(ryaw)
        cam_w = (rx + c * cam[0] - s * cam[1], ry + s * cam[0] + c * cam[1], rz + cam[2])
        # true code centre (front face) and outward normal in the camera optical frame
        fx, fy = wx + THICKNESS * math.cos(pyaw), wy + THICKNESS * math.sin(pyaw)
        dxw, dyw, dzw = fx - cam_w[0], fy - cam_w[1], PLATE_HEIGHT - cam_w[2]
        bx, by = c * dxw + s * dyw, -s * dxw + c * dyw     # in the robot's axes
        true_opt = (-by, -dzw, bx)                         # optical: x right, y down, z fwd
        nxw, nyw = math.cos(pyaw), math.sin(pyaw)          # true outward normal
        nbx, nby = c * nxw + s * nyw, -s * nxw + c * nyw
        true_n = (-nby, 0.0, nbx)
        hits = [d for img in n.dets for d in img if d['target']]
        row = {'place': i + 1, 'distance_m': dist, 'side_m': side, 'turn_deg': turn,
               'decoy_side_m': '' if decoy_side is None else decoy_side,
               'images': len(n.dets), 'read': len(hits),
               'read_rate': round(len(hits) / len(n.dets), 2) if n.dets else 0.0}
        if hits:
            e = [(h['x'] - true_opt[0], h['y'] - true_opt[1], h['z'] - true_opt[2]) for h in hits]
            err3 = [math.sqrt(a * a + b * b + cc * cc) for a, b, cc in e]
            row.update({
                'err_mean_m': round(sum(err3) / len(err3), 4),
                'err_max_m': round(max(err3), 4),
                'err_along_m': round(sum(x[2] for x in e) / len(e), 4),
                'err_across_m': round(sum(x[0] for x in e) / len(e), 4),
                'normal_err_deg': round(sum(math.degrees(math.acos(max(-1.0, min(1.0,
                    h['nx'] * true_n[0] + h['ny'] * true_n[1] + h['nz'] * true_n[2]))))
                    for h in hits) / len(hits), 2),
                'side_px': round(sum(h['side_px'] for h in hits) / len(hits), 1)})
            if decoy_side is not None:
                # the decoy is (side - decoy_side) further to the robot's right = optical +x
                shift = side - decoy_side
                row['at_decoy'] = sum(1 for h in hits if abs(h['x'] - (true_opt[0] + shift))
                                      < abs(h['x'] - true_opt[0]))
        decoys = sorted({d['text'] for img in n.dets for d in img if not d['target']})
        row['other_texts'] = ';'.join(decoys)
        rows.append(row)
        print(row, flush=True)

    for name in (last, last_decoy):
        if name:
            req = DeleteEntity.Request()
            req.name = name
            n.call(n.delete, req)
    keys = ['place', 'distance_m', 'side_m', 'turn_deg', 'decoy_side_m', 'images', 'read',
            'read_rate', 'err_mean_m', 'err_max_m', 'err_along_m', 'err_across_m',
            'normal_err_deg', 'side_px', 'at_decoy', 'other_texts']
    os.makedirs(os.path.dirname(os.path.abspath(sys.argv[1])), exist_ok=True)
    with open(sys.argv[1], 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print('saved', sys.argv[1])
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
