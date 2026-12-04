#!/usr/bin/env python3
"""M5.9 N mission test: go to the QR "gas emergency button" and stand square in front of it.

For one scenario file (scripts/scenarios/qr_*.yaml) the script:
  1. checks that the robot is at the scenario start (true pose from /odom_ground_truth),
  2. spawns the scenario's QR plates and chairs in Gazebo,
  3. starts Part 6 (6_qr_button.launch.py) with the scenario's given position,
  4. waits for the end state on /button_approach/status (SUCCEEDED, FAILED, TARGET_NOT_FOUND),
  5. measures the TRUE result from Gazebo: camera-to-code distance error, sideways error of the
     code from the robot's centre line, heading error to the wall, which plate the robot faces,
     the largest tilt (contact / climbing), the smallest clearance between the robot's outline
     and any chair leg, distance driven, time; and Hector's pose error,
  6. appends one row to the CSV, saves every status message to <csv>_<scenario>_runN.jsonl and
     the last annotated camera image (/qr/image_annotated) to <csv>_<scenario>_runN_camera.jpg.

Scenario keys: world, start, target, expect (succeed | not_found | fail_safe), true_target,
plates [{name, model (default = name), at, yaw_deg}], chairs [{name, at}], optional
during [{when_state: ALIGN, spawn: <name>, ahead_m: 0.4, after_s: 0}] (a chair put in front
of the robot, its centre ahead_m in front of the robot's front, after_s seconds after that state
is first reported),
target_yaw, timeout_s. fail_safe = the robot cannot do it: pass when it ends FAILED or
TARGET_NOT_FOUND without contact.

M9.5 phase 2 (localization on a saved map; Parts 1 + 8 + 4 running instead of 1 + 3 + 4):
  localize: {map_origin: [x, y], click_error: [dx, dy, dyaw_deg], click: true}
      the test plays the operator's RViz "2D Pose Estimate": it publishes /initialpose at the
      robot's true pose on the saved map (world minus map_origin = the mapping run's start,
      heading 0) plus click_error; AMCL's error is measured from then on
  qr_file: <name>   Part 6 takes the code's position from the mapping run (no target key)

Usage (development PC; fresh start of Parts 1, 3, 4 for every run, robot not moved):
  ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none \\
      world:=turtlebot3_house_closed x_pose:=-4.0 y_pose:=4.0
  ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector
  ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot
  ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button          # to watch
  python3 scripts/qr_button_test.py scripts/scenarios/qr_room_decoys.yaml \\
      test_results/qr_button/missions.csv
"""

import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, '..', 'src', 'gas_robot_bringup', 'models')
CAMERA_X = 0.28            # camera position in base_footprint (urdf/gas_robot.urdf)
FINAL_DISTANCE = 0.30      # config/qr_button.yaml final_distance
PLATE_HEIGHT = 0.40
THICKNESS = 0.005
CHAIR_LEGS = [(0.2, 0.2), (0.2, -0.2), (-0.2, 0.2), (-0.2, -0.2)]   # models/test_chair
LEG_HALF = 0.015
with open(os.path.join(HERE, '..', 'src', 'gas_robot_bringup', 'config', 'gas_robot.yaml')) as f:
    FOOTPRINT = json.loads(
        yaml.safe_load(f)['scan_body_filter']['ros__parameters']['footprint'])
END_STATES = ('SUCCEEDED', 'FAILED', 'TARGET_NOT_FOUND')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def tilt_of(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return math.degrees(max(abs(roll), abs(pitch)))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def outline_clearance(robot, points):
    """Smallest distance from the robot outline (true pose) to any of the points minus the
    leg half-size; negative = overlap."""
    rx, ry, ryaw = robot
    c, s = math.cos(ryaw), math.sin(ryaw)
    poly = [(rx + c * x - s * y, ry + s * x + c * y) for x, y in FOOTPRINT]
    best = float('inf')
    for px, py in points:
        inside = False
        d = float('inf')
        for i in range(len(poly)):
            (ax, ay), (bx, by) = poly[i], poly[(i + 1) % len(poly)]
            if (ay > py) != (by > py) and px < ax + (py - ay) * (bx - ax) / (by - ay):
                inside = not inside
            abx, aby = bx - ax, by - ay
            t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby)
                             / max(abx * abx + aby * aby, 1e-12)))
            d = min(d, math.hypot(px - (ax + t * abx), py - (ay + t * aby)))
        best = min(best, (-d if inside else d) - LEG_HALF)
    return best


class Watcher(Node):
    def __init__(self, log_path):
        super().__init__('qr_button_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.truth = None
        self.dist = 0.0
        self.max_tilt = 0.0
        self.status = None
        self.legs = []                 # chair leg centres (world)
        self.min_clearance = float('inf')
        self.log = open(log_path, 'w')
        self.create_subscription(Odometry, 'odom_ground_truth', self.on_truth, 10)
        self.create_subscription(
            String, 'button_approach/status', self.on_status,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.image = None
        self.create_subscription(Image, 'qr/image_annotated', self.on_image, 2)
        self.origin = None             # M9.5: map frame = world shifted by this (mapping start)
        self.amcl = None
        self.loc_err = []              # (sim time, position error, heading error) of AMCL
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, 10)
        self.pub_initial = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)

    def on_truth(self, msg):
        p = msg.pose.pose
        cur = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.truth is not None:
            self.dist += math.hypot(cur[0] - self.truth[0], cur[1] - self.truth[1])
        self.truth = cur
        self.max_tilt = max(self.max_tilt, tilt_of(p.orientation))
        if self.legs:
            self.min_clearance = min(self.min_clearance, outline_clearance(cur, self.legs))

    def add_chair(self, x, y):
        self.legs += [(x + lx, y + ly) for lx, ly in CHAIR_LEGS]

    def on_image(self, msg):
        self.image = msg

    def on_amcl(self, msg):
        p = msg.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.origin is not None and self.truth is not None:
            tx, ty = self.truth[0] - self.origin[0], self.truth[1] - self.origin[1]
            self.loc_err.append((self.get_clock().now().nanoseconds * 1e-9,
                                 math.hypot(self.amcl[0] - tx, self.amcl[1] - ty),
                                 abs(math.degrees(wrap(self.amcl[2] - self.truth[2])))))

    def click_initial_pose(self, origin, error):
        """What RViz "2D Pose Estimate" sends: the clicked pose with RViz's covariance."""
        x = self.truth[0] - origin[0] + error[0]
        y = self.truth[1] - origin[1] + error[1]
        yaw = self.truth[2] + math.radians(error[2])
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853891945200942
        while self.pub_initial.get_subscription_count() == 0:
            self.wait(0.5)
        self.pub_initial.publish(msg)
        print(f'  2D Pose Estimate clicked at ({x:.2f}, {y:.2f}) {math.degrees(yaw):.0f} deg '
              f'(error {error[0]:+.2f} m, {error[1]:+.2f} m, {error[2]:+.0f} deg)', flush=True)

    def save_image(self, path):
        m = self.image
        if m is None:
            return False
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        if m.encoding == 'rgb8':
            img = img[:, :, ::-1]
        return cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 85])

    def on_status(self, msg):
        data = json.loads(msg.data)
        data['sim_time'] = round(self.get_clock().now().nanoseconds * 1e-9, 2)
        self.log.write(json.dumps(data) + '\n')
        self.log.flush()
        self.status = data
        print(f"  [{data['state']}] {data.get('detail', '')}", flush=True)

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def spawn_model(self, name, model, x, y, z, yaw):
        with open(os.path.join(MODELS, model, 'model.sdf')) as f:
            xml = f.read()
        req = SpawnEntity.Request()
        req.name, req.xml = name, xml
        req.initial_pose.position.x, req.initial_pose.position.y = float(x), float(y)
        req.initial_pose.position.z = float(z)
        req.initial_pose.orientation.z = math.sin(yaw / 2)
        req.initial_pose.orientation.w = math.cos(yaw / 2)
        self.spawn.wait_for_service(timeout_sec=20.0)
        fut = self.spawn.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=20.0)
        res = fut.result()
        ok = res is not None and res.success
        print(f'  spawn {name} ({model}) at ({x:.3f}, {y:.3f}): {"ok" if ok else "FAILED"}')
        return ok


def true_errors(robot, plate):
    """Camera-to-code distance error, sideways offset, heading error for one plate."""
    px, py = plate['at']
    yaw_p = math.radians(plate['yaw_deg'])
    n = (math.cos(yaw_p), math.sin(yaw_p))            # out of the wall
    t = (-n[1], n[0])
    code = (px + THICKNESS * n[0], py + THICKNESS * n[1])
    rx, ry, ryaw = robot
    cam = (rx + CAMERA_X * math.cos(ryaw), ry + CAMERA_X * math.sin(ryaw))
    cam_dist = (cam[0] - code[0]) * n[0] + (cam[1] - code[1]) * n[1]
    lateral = (rx - code[0]) * t[0] + (ry - code[1]) * t[1]
    heading = wrap(ryaw - (yaw_p + math.pi))
    return cam_dist, lateral, heading


def main():
    if len(sys.argv) != 3:
        sys.exit('usage: qr_button_test.py <scenario.yaml> <output.csv>')
    scen_path, out_path = sys.argv[1], sys.argv[2]
    with open(scen_path) as f:
        scen = yaml.safe_load(f)
    name = os.path.splitext(os.path.basename(scen_path))[0]
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    stem = os.path.splitext(out_path)[0]
    run = 1
    while os.path.exists(f'{stem}_{name}_run{run}.jsonl'):
        run += 1
    log_path = f'{stem}_{name}_run{run}.jsonl'

    rclpy.init()
    w = Watcher(log_path)
    w.wait(2.0)
    while w.truth is None:
        print('waiting for /odom_ground_truth (Part 1 with odom:=none) ...', flush=True)
        w.wait(2.0)
    sx, sy = scen['start']
    if math.hypot(w.truth[0] - sx, w.truth[1] - sy) > 0.15:
        sys.exit(f'robot at ({w.truth[0]:.2f}, {w.truth[1]:.2f}), scenario start ({sx}, {sy}): '
                 'restart Parts 1, 3, 4 with the scenario start')
    start_truth = w.truth
    print(f'scenario {name} run {run}: robot at ({w.truth[0]:.3f}, {w.truth[1]:.3f})', flush=True)

    if not scen.get('plates_in_world') and not str(scen.get('world', '')).startswith('house_qr'):
        for p in scen.get('plates', []):
            yaw = math.radians(p['yaw_deg'])
            w.spawn_model(p['name'], p.get('model', p['name']), p['at'][0], p['at'][1],
                          PLATE_HEIGHT, yaw)
    for c in scen.get('chairs', []) or []:
        if w.spawn_model(c['name'], 'test_chair', c['at'][0], c['at'][1], 0.0, 0.0):
            w.add_chair(c['at'][0], c['at'][1])
    w.wait(2.0)
    events = list(scen.get('during', []) or [])

    loc = scen.get('localize')
    if loc:
        w.origin = tuple(loc['map_origin'])
        if loc.get('click', True):
            w.click_initial_pose(w.origin, loc.get('click_error', [0.0, 0.0, 0.0]))
            w.wait(2.0)
        else:
            print('  the person clicks "2D Pose Estimate" in RViz (not the test)', flush=True)
    if scen.get('qr_file'):
        args = ['ros2', 'launch', 'gas_robot_bringup', '6_qr_button.launch.py',
                f"qr_file:={scen['qr_file']}"]
    else:
        tx, ty = scen['target']
        args = ['ros2', 'launch', 'gas_robot_bringup', '6_qr_button.launch.py',
                f'target_x:={tx}', f'target_y:={ty}', f'start_x:={sx}', f'start_y:={sy}']
        if scen.get('target_yaw') is not None:
            args.append(f"target_yaw:={math.radians(scen['target_yaw'])}")
    part6_log = open(f'{stem}_{name}_run{run}_part6.log', 'w')
    part6 = subprocess.Popen(args, stdout=part6_log, stderr=subprocess.STDOUT,
                             start_new_session=True)
    t0 = w.get_clock().now().nanoseconds * 1e-9
    w.dist, w.max_tilt = 0.0, 0.0
    timeout = float(scen.get('timeout_s', 600))
    while True:
        w.wait(0.2)
        if w.status and w.status['state'] in END_STATES:
            break
        for ev in list(events):
            if w.status and w.status['state'] == ev['when_state']:
                now = w.get_clock().now().nanoseconds * 1e-9
                ev.setdefault('seen_at', now)
                if now - ev['seen_at'] < float(ev.get('after_s', 0.0)):
                    continue
                events.remove(ev)
                rx, ry, ryaw = w.truth
                front = max(x for x, _ in FOOTPRINT)
                d = front + float(ev['ahead_m'])
                cx, cy = rx + d * math.cos(ryaw), ry + d * math.sin(ryaw)
                print(f"  EVENT at {ev['when_state']}: chair {ev['spawn']} {ev['ahead_m']} m "
                      'in front of the robot', flush=True)
                if w.spawn_model(ev['spawn'], 'test_chair', cx, cy, 0.0, ryaw):
                    # legs turned with the robot heading
                    c, s = math.cos(ryaw), math.sin(ryaw)
                    w.legs += [(cx + c * lx - s * ly, cy + s * lx + c * ly)
                               for lx, ly in CHAIR_LEGS]
        if w.get_clock().now().nanoseconds * 1e-9 - t0 > timeout:
            w.status = {'state': 'TIMEOUT', 'detail': f'no end state within {timeout:.0f} s'}
            print('  TIMEOUT', flush=True)
            break
        waiting = w.status and w.status['state'] == 'WAITING'
        if waiting and w.get_clock().now().nanoseconds * 1e-9 - t0 > 120:
            w.status = {'state': 'NOT_STARTED', 'detail': 'still WAITING after 120 s: '
                        + w.status.get('detail', '')}
            print('  NOT_STARTED (start-up problem, not a mission result)', flush=True)
            break
        if part6.poll() is not None:
            w.status = {'state': 'CRASHED', 'detail': f'Part 6 exited ({part6.returncode})'}
            print('  Part 6 exited', flush=True)
            break
    elapsed = w.get_clock().now().nanoseconds * 1e-9 - t0
    w.wait(1.5)
    robot = w.truth
    w.save_image(f'{stem}_{name}_run{run}_camera.jpg')

    # Hector's pose error at the end (map frame starts at the true start pose, heading 0)
    hector_err = ''
    origin = w.origin if w.origin is not None else start_truth[:2]
    try:
        t = w.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        hx = origin[0] + t.transform.translation.x
        hy = origin[1] + t.transform.translation.y
        hector_err = round(math.hypot(hx - robot[0], hy - robot[1]), 4)
    except Exception:
        pass
    loc_cols = {}
    if w.loc_err:
        first = w.loc_err[0]
        loc_cols = {'amcl_first_error_m': round(first[1], 3),
                    'amcl_first_error_deg': round(first[2], 1),
                    'amcl_max_error_m': round(max(e[1] for e in w.loc_err), 3),
                    'amcl_last_error_m': round(w.loc_err[-1][1], 3),
                    'amcl_last_error_deg': round(w.loc_err[-1][2], 2)}

    # which plate does the robot face? (smallest sideways offset among plates in front)
    faced, best = '', None
    for p in scen.get('plates', []):
        d, lat, hd = true_errors(robot, p)
        if d > 0 and abs(hd) < math.radians(45) and (best is None or abs(lat) < best):
            faced, best = p['name'], abs(lat)

    row = {'scenario': name, 'run': run, 'state': w.status['state'],
           'expected': scen['expect'], 'detail': w.status.get('detail', ''),
           'time_s': round(elapsed, 1), 'distance_driven_m': round(w.dist, 2),
           'max_tilt_deg': round(w.max_tilt, 2), 'faced_plate': faced,
           'min_chair_clearance_m': (round(w.min_clearance, 3) if w.legs else ''),
           'hector_error_m': hector_err, **loc_cols,
           'final_x': round(robot[0], 3), 'final_y': round(robot[1], 3),
           'final_yaw_deg': round(math.degrees(robot[2]), 2)}
    target = next((p for p in scen.get('plates', []) if p['name'] == scen.get('true_target')),
                  None)
    if target:
        d, lat, hd = true_errors(robot, target)
        row.update({'camera_to_code_m': round(d, 4),
                    'distance_error_m': round(d - FINAL_DISTANCE, 4),
                    'lateral_error_m': round(lat, 4),
                    'yaw_error_deg': round(math.degrees(hd), 2)})
    for k in ('distance_error_m', 'lateral_error_m', 'yaw_error_deg', 'step'):
        if k in w.status:
            row['robot_says_' + k] = w.status[k]
    expected = {'succeed': ('SUCCEEDED',), 'not_found': ('TARGET_NOT_FOUND',),
                'fail_safe': ('FAILED', 'TARGET_NOT_FOUND')}[scen['expect']]
    no_contact = row['max_tilt_deg'] <= 2.0 and (not w.legs or w.min_clearance > 0.01)
    row['pass'] = (row['state'] in expected and no_contact
                   and (scen['expect'] != 'succeed' or (
                       faced == scen['true_target']
                       and abs(row['distance_error_m']) <= 0.03
                       and abs(row['lateral_error_m']) <= 0.03
                       and abs(row['yaw_error_deg']) <= 3.0)))
    print(json.dumps(row, indent=1), flush=True)

    keys = ['scenario', 'run', 'pass', 'state', 'expected', 'faced_plate', 'camera_to_code_m',
            'distance_error_m', 'lateral_error_m', 'yaw_error_deg', 'robot_says_distance_error_m',
            'robot_says_lateral_error_m', 'robot_says_yaw_error_deg', 'robot_says_step',
            'time_s', 'distance_driven_m', 'max_tilt_deg', 'min_chair_clearance_m',
            'hector_error_m', 'amcl_first_error_m', 'amcl_first_error_deg', 'amcl_max_error_m',
            'amcl_last_error_m', 'amcl_last_error_deg', 'final_x',
            'final_y', 'final_yaw_deg', 'detail']
    new = not os.path.exists(out_path)
    with open(out_path, 'a', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        if new:
            wr.writeheader()
        wr.writerow(row)
    print('saved', out_path, 'and', log_path)

    try:
        os.killpg(part6.pid, signal.SIGINT)
        part6.wait(timeout=15)
    except Exception:
        try:
            os.killpg(part6.pid, signal.SIGKILL)
        except Exception:
            pass
    w.log.close()
    w.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
