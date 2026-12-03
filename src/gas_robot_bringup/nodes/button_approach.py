#!/usr/bin/env python3
"""Drive to the gas-shutoff button (a QR code in this phase) and stand square in front of it.

M5.9 N, decision D-016. The robot is given the position of the button on the map (target_x,
target_y; in the simulation: world coordinates minus the start pose, see Part 6). It:

  1. APPROACH  Nav2 drives to an approach pose `approach_distance` in front of the button,
               avoiding obstacles. "In front" = on the free side of the wall the button is on;
               the wall direction comes from the SLAM map around the given position and is
               updated while the map grows (until the wall is mapped: the side facing the robot).
  2. SEARCH    if the camera does not see the target code, the robot turns in place (left,
               right, then a full turn) until it does; otherwise TARGET_NOT_FOUND.
  3. ALIGN     visual alignment without Nav2 (Nav2 keeps obstacles 0.50 m away; the robot must
               come closer): stop, measure, move, measure again ... until the robot faces the
               wall square, the code is straight ahead (on the robot's centre line) and the
               camera is `final_distance` from the code.
               - code position: camera (qr_detector, about 1 cm accurate within 1.25 m)
               - wall direction: LiDAR, a straight line fitted to the wall around the code (the
                 code alone gives the facing direction only to 5-10 deg when seen head-on)
               - moves: turn, drive straight, turn (slow; checked against the LiDAR: never
                 closer than `safety_margin` to anything)
  4. DONE      SUCCEEDED (within the tolerances) or FAILED / TARGET_NOT_FOUND, with the reason.

Subscribes: /qr/target_pose (qr_detector), /scan, /map, TF map -> base_footprint
Publishes:  /cmd_vel (only in SEARCH and ALIGN, when Nav2 has no goal)
            /button_approach/status   std_msgs/String, JSON {"state", "detail", ...}
                                      (transient local: late subscribers get the last one)
            /button_approach/markers  RViz: given position, approach goal, final pose
Uses:       Nav2 action navigate_to_pose

Parameters: see declare_parameter calls below (defaults in config/qr_button.yaml).
"""

import json
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rot_of(q):
    """3x3 rotation matrix of a quaternion message."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class MissionError(Exception):
    """Ends the mission with a state and a reason."""

    def __init__(self, state, detail):
        super().__init__(detail)
        self.state = state
        self.detail = detail


class ButtonApproach(Node):
    def __init__(self):
        super().__init__('button_approach')
        p = self.declare_parameter
        self.target = (float(p('target_x', 0.0).value), float(p('target_y', 0.0).value))
        self.target_yaw = float(p('target_yaw', float('nan')).value)   # facing dir, if known
        self.approach_distance = float(p('approach_distance', 1.0).value)
        self.final_distance = float(p('final_distance', 0.30).value)
        self.pre_final_extra = float(p('pre_final_extra', 0.25).value)
        self.tol_lateral = float(p('tolerance_lateral', 0.02).value)
        self.tol_distance = float(p('tolerance_distance', 0.02).value)
        self.tol_yaw = math.radians(float(p('tolerance_yaw_deg', 2.0).value))
        self.max_align_steps = int(p('max_align_steps', 8).value)
        self.safety_margin = float(p('safety_margin', 0.05).value)
        self.turn_margin = float(p('turn_margin', 0.03).value)
        self.turn_speed = float(p('turn_speed', 0.35).value)
        self.drive_speed = float(p('drive_speed', 0.10).value)
        self.search_speed = float(p('search_speed', 0.30).value)
        self.see_timeout = float(p('see_timeout', 1.0).value)
        self.plate_thickness = float(p('plate_thickness', 0.005).value)
        self.wall_window = float(p('wall_window', 0.6).value)
        self.free_radius = float(p('approach_free_radius', 0.45).value)
        self.nav_attempts = int(p('nav_attempts', 4).value)
        fp = p('footprint', '[[0.37, 0.2], [0.37, -0.2], [-0.18, -0.2], [-0.18, 0.2]]').value
        self.footprint = np.array(json.loads(fp), dtype=float)
        self.turn_radius = float(np.max(np.linalg.norm(self.footprint, axis=1)))
        self.front_x = float(np.max(self.footprint[:, 0]))

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.scan_xy = None           # latest scan as points in base_footprint [N x 2]
        self.scan_tf = None           # base_footprint <- scan frame (x, y, yaw), fixed
        self.grid = None
        self.cam_rot = None           # base_footprint <- camera optical frame (fixed)
        self.cam_pos = None
        self.detections = []          # (sim time, position in base [3], normal in base [3])
        self.lock = threading.Lock()

        self.create_subscription(PoseStamped, 'qr/target_pose', self.on_target, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        # volatile: matches a map publisher with either durability (Hector republishes the map
        # every few seconds)
        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_status = self.create_publisher(
            String, 'button_approach/status',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_markers = self.create_publisher(MarkerArray, 'button_approach/markers', 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.result = {}

    # ------------------------------------------------------------------ inputs
    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        if self.scan_tf is None:
            try:
                t = self.tf.lookup_transform('base_footprint', msg.header.frame_id, Time())
            except Exception:
                return
            self.scan_tf = (t.transform.translation.x, t.transform.translation.y,
                            yaw_of(t.transform.rotation))
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        r, a = r[ok], a[ok] + self.scan_tf[2]
        self.scan_xy = np.stack([self.scan_tf[0] + r * np.cos(a),
                                 self.scan_tf[1] + r * np.sin(a)], axis=1)

    def on_map(self, msg):
        self.grid = msg

    def on_target(self, msg):
        if self.cam_rot is None:
            return
        pos = self.cam_rot @ np.array([msg.pose.position.x, msg.pose.position.y,
                                       msg.pose.position.z]) + self.cam_pos
        normal = self.cam_rot @ rot_of(msg.pose.orientation)[:, 0]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self.lock:
            self.detections.append((stamp, pos, normal))
            self.detections = self.detections[-50:]

    # ------------------------------------------------------------------ helpers
    def status(self, state, detail='', **extra):
        data = {'state': state, 'detail': detail}
        data.update(extra)
        self.result = data
        self.pub_status.publish(String(data=json.dumps(data)))
        self.get_logger().info(f'[{state}] {detail}' + (f' {extra}' if extra else ''))

    def sleep(self, seconds):
        """Wait in simulation time."""
        end = self.now_s() + seconds
        while rclpy.ok() and self.now_s() < end:
            time.sleep(0.01)

    def robot_pose(self):
        """(x, y, yaw) of base_footprint in map (latest)."""
        t = self.tf.lookup_transform('map', 'base_footprint', Time())
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_of(t.transform.rotation))

    def to_map(self, pose, x, y):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * x - s * y, pose[1] + s * x + c * y

    def to_base(self, pose, x, y):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = x - pose[0], y - pose[1]
        return c * dx + s * dy, -s * dx + c * dy

    def stop(self):
        for _ in range(3):
            try:
                self.pub_cmd.publish(Twist())
            except Exception:       # ROS already shut down (Ctrl+C)
                return
            time.sleep(0.02)

    def cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)

    def seen_recently(self, seconds=None):
        seconds = self.see_timeout if seconds is None else seconds
        with self.lock:
            return bool(self.detections) and self.now_s() - self.detections[-1][0] <= seconds

    def footprint_distance(self, pts):
        """Distance of each point from the robot outline (0 inside)."""
        out = np.full(len(pts), np.inf)
        n = len(self.footprint)
        for i in range(n):
            a, b = self.footprint[i], self.footprint[(i + 1) % n]
            ab = b - a
            t = np.clip(((pts - a) @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
            d = np.linalg.norm(pts - (a + t[:, None] * ab), axis=1)
            out = np.minimum(out, d)
        return out

    def blocked(self, direction):
        """True when something is within safety_margin of the outline on the side we move to."""
        pts = self.scan_xy
        if pts is None:
            return True
        side = pts[:, 0] * direction > 0
        if not np.any(side):
            return False
        return bool(np.min(self.footprint_distance(pts[side])) < self.safety_margin)

    def turn_is_free(self, angle):
        """True when the robot outline, turning in place by `angle` [rad], stays turn_margin
        away from every LiDAR point (the outline is checked every 3 deg of the turn). Only the
        area the outline really sweeps counts: the robot is long and its arm side sticks out,
        so a full circle (0.41 m) would forbid turns that are safe."""
        pts = self.scan_xy
        if pts is None:
            return False
        pts = pts[np.linalg.norm(pts, axis=1) < self.turn_radius + self.turn_margin]
        if len(pts) == 0:
            return True
        for th in np.linspace(0.0, angle, max(2, int(abs(angle) / math.radians(3)) + 2)):
            c, s = math.cos(th), math.sin(th)
            # the points as seen from the robot after it has turned by th
            q = np.stack([c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]],
                         axis=1)
            if np.min(self.footprint_distance(q)) < self.turn_margin:
                return False
        return True

    # ------------------------------------------------------------------ motion
    def turn_to(self, yaw_map, timeout=60.0):
        """Turn in place to a heading: the short way if its swept area is free, else the long
        way round; FAILED if neither is free."""
        e = wrap(yaw_map - self.robot_pose()[2])
        if abs(e) < math.radians(0.5):
            return
        if self.turn_is_free(e):
            total = e
        elif self.turn_is_free(e - math.copysign(2 * math.pi, e)):
            total = e - math.copysign(2 * math.pi, e)
            self.get_logger().info(f'turn of {math.degrees(e):.0f} deg blocked: turning '
                                   f'{math.degrees(total):.0f} deg the other way')
        else:
            raise MissionError('FAILED', f'no room to turn {math.degrees(e):.0f} deg in place '
                               '(LiDAR)')
        self.turn_by(total, timeout)

    def turn_by(self, total, timeout=60.0):
        """Turn in place by `total` [rad] (may be more than half a turn)."""
        last = self.robot_pose()[2]
        done = 0.0
        end = self.now_s() + timeout
        while rclpy.ok() and self.now_s() < end:
            yaw = self.robot_pose()[2]
            done += wrap(yaw - last)
            last = yaw
            e = total - done
            if abs(e) < math.radians(0.5):
                break
            w = math.copysign(min(self.turn_speed, max(0.06, 1.0 * abs(e))), e)
            self.cmd(0.0, w)
            time.sleep(0.05)
        self.stop()
        self.sleep(0.3)

    def drive_to(self, x_map, y_map, direction, timeout=60.0):
        """Straight drive (forward +1, backward -1) to a point; stops if something is close."""
        end = self.now_s() + timeout
        while rclpy.ok() and self.now_s() < end:
            pose = self.robot_pose()
            dx, dy = self.to_base(pose, x_map, y_map)
            along = dx * direction
            if along < 0.003:
                break
            if self.blocked(direction):
                self.stop()
                raise MissionError('FAILED', 'something too close while driving (LiDAR)')
            v = direction * min(self.drive_speed, max(0.03, 0.6 * along))
            heading_err = math.atan2(dy, dx) if direction > 0 else math.atan2(-dy, -dx)
            w = 1.5 * heading_err if along > 0.05 else 0.0
            self.cmd(v, max(-0.3, min(0.3, w)))
            time.sleep(0.05)
        self.stop()
        self.sleep(0.3)

    # ------------------------------------------------------------------ map / wall
    def wall_normal_from_map(self, pose):
        """Unit normal (map frame) of the wall at the target, pointing into the free side."""
        g = self.grid
        if g is None:
            return None
        res, w, h = g.info.resolution, g.info.width, g.info.height
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        data = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        tx, ty = self.target
        c0, r0 = int((tx - ox) / res), int((ty - oy) / res)
        k = int(0.40 / res) + 1
        rs = slice(max(r0 - k, 0), min(r0 + k + 1, h))
        cs = slice(max(c0 - k, 0), min(c0 + k + 1, w))
        rows, cols = np.nonzero(data[rs, cs] > 50)
        if len(rows) < 6:
            return None
        xs = ox + (cols + cs.start + 0.5) * res
        ys = oy + (rows + rs.start + 0.5) * res
        near = np.hypot(xs - tx, ys - ty) < 0.40
        if np.count_nonzero(near) < 6:
            return None
        pts = np.stack([xs[near], ys[near]], axis=1)
        pts = pts - pts.mean(axis=0)
        _, vecs = np.linalg.eigh(pts.T @ pts)
        d = vecs[:, 1]                     # wall direction
        n = np.array([-d[1], d[0]])

        def cell(x, y):
            c, r = int((x - ox) / res), int((y - oy) / res)
            return int(data[r, c]) if 0 <= c < w and 0 <= r < h else -1

        def free_score(nn):
            vals = [cell(tx + nn[0] * s, ty + nn[1] * s) for s in (0.3, 0.5, 0.7)]
            return sum(1 for v in vals if v == 0) - 2 * sum(1 for v in vals if v > 50)

        a, b = free_score(n), free_score(-n)
        if a == b:                          # undecided: the side facing the robot
            to_robot = np.array([pose[0] - tx, pose[1] - ty])
            return n if n @ to_robot >= 0 else -n
        return n if a > b else -n

    def cell_free_around(self, x, y, radius):
        """No occupied map cell within radius (unknown counts as free)."""
        g = self.grid
        if g is None:
            return True
        res, w, h = g.info.resolution, g.info.width, g.info.height
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        data = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        c0, r0, k = int((x - ox) / res), int((y - oy) / res), int(radius / res) + 1
        for r in range(max(r0 - k, 0), min(r0 + k + 1, h)):
            for c in range(max(c0 - k, 0), min(c0 + k + 1, w)):
                if data[r, c] > 50 and math.hypot(ox + (c + 0.5) * res - x,
                                                  oy + (r + 0.5) * res - y) < radius:
                    return False
        return True

    def approach_pose(self, pose, rejected):
        """(x, y, yaw, how the wall side was found) of the Nav2 goal in front of the target."""
        tx, ty = self.target
        if not math.isnan(self.target_yaw):
            n, how = np.array([math.cos(self.target_yaw), math.sin(self.target_yaw)]), 'given'
        else:
            n = self.wall_normal_from_map(pose)
            how = 'map'
            if n is None:
                v = np.array([pose[0] - tx, pose[1] - ty])
                n, how = v / max(np.linalg.norm(v), 1e-6), 'towards robot (wall not mapped yet)'
        t = np.array([-n[1], n[0]])
        candidates = []
        for extra in (0.0, 0.2, 0.4):
            for side in (0.0, 0.25, -0.25, 0.5, -0.5):
                p = np.array([tx, ty]) + n * (self.approach_distance + extra) + t * side
                candidates.append(p)
        for p in candidates:
            if any(math.hypot(p[0] - q[0], p[1] - q[1]) < 0.1 for q in rejected):
                continue
            if self.cell_free_around(p[0], p[1], self.free_radius):
                return (float(p[0]), float(p[1]), math.atan2(ty - p[1], tx - p[0]), how)
        p = candidates[0]
        return (float(p[0]), float(p[1]), math.atan2(ty - p[1], tx - p[0]), how + ', no free pose')

    # ------------------------------------------------------------------ markers
    def publish_markers(self, approach=None, final=None):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def marker(mid, kind, x, y, z, yaw, rgb, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.ns, m.id, m.type = 'button_approach', mid, kind
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.r, m.color.g, m.color.b = rgb
            m.color.a = 1.0
            return m

        arr.markers.append(marker(0, Marker.SPHERE, self.target[0], self.target[1], 0.4, 0.0,
                                  (1.0, 0.6, 0.0), (0.12, 0.12, 0.12)))
        if approach:
            arr.markers.append(marker(1, Marker.ARROW, approach[0], approach[1], 0.05,
                                      approach[2], (0.2, 0.4, 1.0), (0.35, 0.05, 0.05)))
        if final:
            arr.markers.append(marker(2, Marker.ARROW, final[0], final[1], 0.05, final[2],
                                      (0.0, 0.9, 0.2), (0.35, 0.05, 0.05)))
        self.pub_markers.publish(arr)

    # ------------------------------------------------------------------ mission steps
    def wait_ready(self):
        self.status('WAITING', 'for TF map -> base_footprint, camera mounting, scan, Nav2')
        started = time.time()
        last_report = started
        while rclpy.ok():
            missing = []
            try:
                self.robot_pose()
            except Exception:
                missing.append('TF map -> base_footprint (Part 3 Hector)')
            try:
                t = self.tf.lookup_transform('base_footprint', 'camera_optical_frame', Time())
                self.cam_rot = rot_of(t.transform.rotation)
                self.cam_pos = np.array([t.transform.translation.x, t.transform.translation.y,
                                         t.transform.translation.z])
            except Exception:
                missing.append('TF base_footprint -> camera_optical_frame (Part 1 gas_robot)')
            if self.scan_xy is None:
                missing.append('/scan')
            if not self.nav.wait_for_server(timeout_sec=1.0):
                missing.append('Nav2 navigate_to_pose (Part 4)')
            if not missing:
                return
            if time.time() - last_report > 15.0:
                last_report = time.time()
                self.status('WAITING', f'{time.time() - started:.0f} s, still missing: '
                            + ', '.join(missing))
            time.sleep(0.5)

    def nav_goal(self, goal):
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal[0], goal[1]
        msg.pose.pose.orientation.z = math.sin(goal[2] / 2)
        msg.pose.pose.orientation.w = math.cos(goal[2] / 2)
        fut = self.nav.send_goal_async(msg)
        while rclpy.ok() and not fut.done():
            time.sleep(0.02)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return None, None
        return handle, handle.get_result_async()

    def approach(self):
        rejected = []
        attempts = 0
        while attempts < self.nav_attempts:
            pose = self.robot_pose()
            goal = self.approach_pose(pose, rejected)
            self.publish_markers(approach=goal)
            self.status('APPROACH', f'Nav2 goal ({goal[0]:.2f}, {goal[1]:.2f}) heading '
                        f'{math.degrees(goal[2]):.0f} deg; wall side: {goal[3]}')
            handle, result = self.nav_goal(goal)
            if handle is None:
                attempts += 1
                rejected.append(goal)
                continue
            last_check = self.now_s()
            replaced = False
            while rclpy.ok() and not result.done():
                time.sleep(0.05)
                if self.now_s() - last_check < 2.0 or not math.isnan(self.target_yaw):
                    continue
                last_check = self.now_s()
                new = self.approach_pose(self.robot_pose(), rejected)
                moved = math.hypot(new[0] - goal[0], new[1] - goal[1])
                if moved > 0.25 or abs(wrap(new[2] - goal[2])) > math.radians(20):
                    self.get_logger().info(f'approach pose changed by {moved:.2f} m '
                                           f'(wall side: {new[3]}): new Nav2 goal')
                    handle.cancel_goal_async()
                    while rclpy.ok() and not result.done():
                        time.sleep(0.02)
                    replaced = True
                    break
            if replaced:
                continue
            status = result.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.status('APPROACH', 'approach pose reached')
                return True
            attempts += 1
            rejected.append(goal)
            self.get_logger().warn(f'Nav2 did not reach the approach pose (status {status}), '
                                   f'attempt {attempts} of {self.nav_attempts}')
        if self.seen_recently(3.0):
            self.status('APPROACH', 'approach pose not reached, but the code is in view')
            return True
        raise MissionError('FAILED', f'approach pose not reachable ({self.nav_attempts} tries)')

    def search(self):
        if self.seen_recently():
            return
        self.status('SEARCH', 'target code not in view: turning to look for it')
        pose = self.robot_pose()
        to_target = math.atan2(self.target[1] - pose[1], self.target[0] - pose[0])
        plan = [to_target, to_target + math.radians(40), to_target - math.radians(40)]
        plan += [to_target + math.radians(a) for a in (90, 180, 270, 360)]
        for heading in plan:
            if not self.turn_is_free(wrap(heading - self.robot_pose()[2])):
                self.get_logger().warn(f'no room to turn to {math.degrees(heading):.0f} deg: '
                                       'skipped')
                continue
            end = self.now_s() + 40.0
            while rclpy.ok() and self.now_s() < end:
                if self.seen_recently(0.5):
                    self.stop()
                    self.sleep(0.5)
                    self.status('SEARCH', 'target code found')
                    return
                e = wrap(heading - self.robot_pose()[2])
                if abs(e) < math.radians(2):
                    break
                self.cmd(0.0, math.copysign(min(self.search_speed, max(0.08, abs(e))), e))
                time.sleep(0.05)
            self.stop()
            self.sleep(0.8)                 # look while standing still
            if self.seen_recently(0.8):
                self.status('SEARCH', 'target code found')
                return
        raise MissionError('TARGET_NOT_FOUND', 'the target code was not seen near the given '
                           'position')

    def measure(self):
        """Code position, wall normal (base frame) and how the normal was found."""
        self.stop()
        self.sleep(0.6)                      # let the robot settle; skip images taken moving
        t0 = self.now_s()
        self.sleep(1.2)
        with self.lock:
            dets = [d for d in self.detections if d[0] >= t0]
        if len(dets) < 3:
            return None
        pos = np.median(np.array([d[1] for d in dets]), axis=0)
        cam_normal = np.mean(np.array([d[2] for d in dets]), axis=0)[:2]
        cam_normal /= max(np.linalg.norm(cam_normal), 1e-9)
        q = pos[:2]
        normal, how, wall_offset = cam_normal, 'camera', 0.0
        pts = self.scan_xy
        if pts is not None:
            near = pts[np.linalg.norm(pts - q, axis=1) < self.wall_window]
            for _ in range(3):              # line fit, dropping far points twice
                if len(near) < 10:
                    break
                c = near.mean(axis=0)
                _, vecs = np.linalg.eigh((near - c).T @ (near - c))
                n = np.array([-vecs[1, 1], vecs[0, 1]])
                dist = (near - c) @ n
                keep = np.abs(dist) < 0.03
                if np.all(keep):
                    break
                near = near[keep]
            if len(near) >= 10:
                c = near.mean(axis=0)
                _, vecs = np.linalg.eigh((near - c).T @ (near - c))
                n = np.array([-vecs[1, 1], vecs[0, 1]])
                if n @ cam_normal < 0:
                    n = -n
                rms = float(np.sqrt(np.mean(((near - c) @ n) ** 2)))
                if rms < 0.02 and n @ cam_normal > math.cos(math.radians(30)):
                    normal = n
                    how = f'LiDAR wall line ({len(near)} points, rms {rms * 1000:.0f} mm)'
                    # code plane = wall surface + plate thickness
                    wall_offset = float((c - q) @ n) + self.plate_thickness
        return q, normal, how, wall_offset, len(dets)

    def align(self):
        cam_x = float(self.cam_pos[0])
        for step in range(1, self.max_align_steps + 1):
            m = self.measure()
            if m is None:
                self.status('ALIGN', 'code lost: looking again')
                self.search()
                m = self.measure()
                if m is None:
                    raise MissionError('FAILED', 'the code was lost during alignment')
            q, n, how, wall_offset, count = m
            q_plane = q + n * wall_offset             # code centre on the code plane
            goal_dist = cam_x + self.final_distance   # base_footprint to the code plane
            # errors: robot position relative to the final pose, along the normal (+ = too
            # far from the wall) and along the wall; heading error
            tangent = np.array([-n[1], n[0]])
            rel = -q_plane                             # robot origin relative to the code
            e_dist = float(rel @ n) - goal_dist
            e_lat = float(rel @ tangent)
            yaw_goal = math.atan2(-n[1], -n[0])
            e_yaw = wrap(yaw_goal)
            code_dist = float(rel @ n) - cam_x
            info = dict(step=step, distance_error_m=round(e_dist, 4),
                        lateral_error_m=round(e_lat, 4),
                        yaw_error_deg=round(math.degrees(e_yaw), 2),
                        camera_to_code_m=round(code_dist, 4), images=count, normal=how)
            self.get_logger().info(f'align step {step}: {info}')
            if (abs(e_dist) <= self.tol_distance and abs(e_lat) <= self.tol_lateral
                    and abs(e_yaw) <= self.tol_yaw):
                return info
            # next pose in base frame: first a pose further out when still far, then the final
            extra = self.pre_final_extra if e_dist > self.pre_final_extra + 0.05 else 0.0
            goal_b = q_plane + n * (goal_dist + extra)
            pose = self.robot_pose()
            gx, gy = self.to_map(pose, goal_b[0], goal_b[1])
            gyaw = wrap(pose[2] + yaw_goal)
            self.publish_markers(final=(gx, gy, gyaw))
            self.status('ALIGN', f'step {step}: {"pre-final" if extra else "final"} pose; '
                        f'errors {e_dist * 100:+.1f} cm along, {e_lat * 100:+.1f} cm across, '
                        f'{math.degrees(e_yaw):+.1f} deg', **info)
            dist = math.hypot(goal_b[0], goal_b[1])
            if dist > 0.008:
                bearing = math.atan2(goal_b[1], goal_b[0])
                direction = 1
                if abs(bearing) > math.pi / 2:
                    direction, bearing = -1, wrap(bearing + math.pi)
                if abs(bearing) > math.radians(1.0) and dist > 0.02:
                    self.turn_to(wrap(pose[2] + bearing))
                self.drive_to(gx, gy, direction)
            self.turn_to(gyaw)
        raise MissionError('FAILED',
                           f'not within the tolerances after {self.max_align_steps} steps')

    def run(self):
        start = None
        try:
            self.wait_ready()
            start = self.now_s()
            self.publish_markers()
            self.approach()
            self.search()
            info = self.align()
            self.status('SUCCEEDED', 'robot square in front of the code', time_s=round(
                self.now_s() - start, 1), **info)
        except MissionError as e:
            self.stop()
            extra = {'time_s': round(self.now_s() - start, 1)} if start else {}
            self.status(e.state, e.detail, **extra)
        except Exception as e:     # unexpected: stop the robot and report
            self.stop()
            self.status('FAILED', f'internal error: {e!r}')
            raise


def main():
    rclpy.init()
    node = ButtonApproach()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        node.run()
        # stay alive so the last status and markers remain available
        while rclpy.ok():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
