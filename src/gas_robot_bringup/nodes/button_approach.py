#!/usr/bin/env python3
"""Drive to the gas-shutoff button (a QR code in this phase) and stand square in front of it.

M5.9 N, decision D-016. The robot is given the position of the button on the map (target_x,
target_y; in the simulation: world coordinates minus the start pose, see Part 6). It:

  1. APPROACH  Nav2 drives to an approach pose `approach_distance` in front of the button
               (closer, down to `min_approach_distance`, where there is no room), avoiding
               obstacles. "In front" = on the free side of the wall the button is on; the wall
               direction comes from the SLAM map around the position. Goals further than
               `far_goal_distance` (Nav2 aborted a 22 m goal) are reached waypoint by
               waypoint along an A* path on the SLAM map. The camera works all the time: as
               soon as it reads the target code, its measured position replaces the given one
               and Nav2 gets the corrected goal (LiDAR and camera together, Nav2 drives).
  2. SEARCH    if the camera does not see the target code, the robot turns in place (left,
               right, then a full turn); then it moves along the wall (wall_search_offsets,
               with Nav2) and looks again; otherwise TARGET_NOT_FOUND.
  3. ALIGN     measure, move, measure again ... until the robot faces the wall square, the
               code is straight ahead (on the robot's centre line) and the camera is
               `final_distance` from the code.
               - code position: camera (qr_detector, about 1 cm accurate within 1.25 m)
               - wall direction: LiDAR, a straight line fitted (RANSAC) to the wall the code
                 hangs on (the code alone gives the facing direction only to 5-10 deg when
                 seen head-on)
               - moves: direct and slow (turn - drive - turn, first to a pre-final pose
                 `pre_final_extra` further out, then the final one), every move checked
                 against the LiDAR. For big corrections (align_nav2_above_*), or when a direct
                 move is blocked or has no room to turn, Nav2 (LiDAR planner: obstacle
                 avoidance, replanning) brings the robot to the pre-final pose instead
  4. DONE      SUCCEEDED (within the tolerances) or FAILED / TARGET_NOT_FOUND, with the reason.

Subscribes: /qr/target_pose (qr_detector), /scan, /map, TF map -> base_footprint
Publishes:  /cmd_vel (only in SEARCH and ALIGN, when Nav2 has no goal)
            /button_approach/status   std_msgs/String, JSON {"state", "detail", ...}
                                      (transient local: late subscribers get the last one)
            /button_approach/markers  RViz: given position, approach goal, final pose
Uses:       Nav2 action navigate_to_pose

Parameters: see declare_parameter calls below (defaults in config/qr_button.yaml).
"""

import heapq
import json
import math
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Parameter as ParamMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty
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
        self.min_approach_distance = float(p('min_approach_distance', 0.45).value)
        self.no_progress_timeout = float(p('no_progress_timeout', 60.0).value)
        self.far_goal_distance = float(p('far_goal_distance', 8.0).value)
        self.waypoint_distance = float(p('waypoint_distance', 7.0).value)
        self.coarse_cell = float(p('coarse_cell', 0.2).value)
        self.coarse_inflation = float(p('coarse_inflation', 0.35).value)
        self.align_xy_tol = float(p('align_nav_xy_tolerance', 0.05).value)
        self.align_yaw_tol = float(p('align_nav_yaw_tolerance', 0.09).value)
        self.nav2_lateral = float(p('align_nav2_above_lateral', 0.30).value)
        self.nav2_yaw = math.radians(float(p('align_nav2_above_yaw_deg', 35.0).value))
        self.goal_checker = p('goal_checker', 'general_goal_checker').value
        self.nomotion_updates = int(p('localization_nomotion_updates', 15).value)
        offsets = p('wall_search_offsets', [0.7, -0.7, 1.4, -1.4]).value
        self.wall_search = [float(v) for v in offsets]
        self.wall_normal = None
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
        self.map_detections = []      # (sim time, position on the map [2], normal [2])
        self.camera_fix = None        # target position on the map measured by the camera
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
        # Nav2 goal tolerance is tightened during ALIGN only (and restored afterwards)
        self.set_params = self.create_client(SetParameters, 'controller_server/set_parameters')
        self.get_params = self.create_client(GetParameters, 'controller_server/get_parameters')
        # AMCL (Part 8, saved map): refine the operator's "2D Pose Estimate" before moving
        self.nomotion = self.create_client(Empty, 'request_nomotion_update')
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
        # the same detection on the map (TF at the image time: the robot may be driving)
        on_map = None
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id,
                                         Time.from_msg(msg.header.stamp))
            rot = rot_of(t.transform.rotation)
            p_map = rot @ np.array([msg.pose.position.x, msg.pose.position.y,
                                    msg.pose.position.z]) + np.array(
                [t.transform.translation.x, t.transform.translation.y,
                 t.transform.translation.z])
            n_map = rot @ rot_of(msg.pose.orientation)[:, 0]
            on_map = (stamp, p_map[:2], n_map[:2])
        except Exception:
            pass
        with self.lock:
            self.detections.append((stamp, pos, normal))
            self.detections = self.detections[-50:]
            if on_map is not None:
                self.map_detections.append(on_map)
                self.map_detections = self.map_detections[-30:]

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

    def clearance(self, direction):
        """Smallest distance from the outline to a LiDAR point on the side we move to."""
        pts = self.scan_xy
        if pts is None:
            return 0.0
        side = pts[:, 0] * direction > 0
        if not np.any(side):
            return float('inf')
        return float(np.min(self.footprint_distance(pts[side])))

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
            room = self.clearance(direction)
            if room < self.safety_margin:
                self.stop()
                raise MissionError('FAILED', 'something too close while driving (LiDAR)')
            # slow down near obstacles: at full speed the robot still moved 1-2 cm after the
            # last scan (hard test "sudden chair": stopped 2.2 cm from a chair leg)
            v = direction * min(self.drive_speed, max(0.03, 0.6 * along),
                                max(0.02, room - self.safety_margin))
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
        tx, ty = self.goal_position()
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

    def coarse_path(self, start, goal):
        """Path (list of (x, y) map points) from start to goal on the SLAM map, coarsened to
        `coarse_cell` cells: A* over free and unknown cells (unknown costs a little more),
        occupied cells grown by `coarse_inflation`. None when there is no way.

        Used for far goals: Nav2 aborted a goal 22 m away in the big building 4 times (first
        explained as the 20 m rolling costmap of D-010 - wrong, the global costmap covers the
        whole SLAM map since D-014; cause not checked), so it gets intermediate goals along this
        path."""
        g = self.grid
        if g is None:
            return None
        res, w, h = g.info.resolution, g.info.width, g.info.height
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        f = max(1, int(round(self.coarse_cell / res)))
        data = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        hc, wc = h // f, w // f
        blocks = data[:hc * f, :wc * f].reshape(hc, f, wc, f)
        occ = (blocks > 50).any(axis=(1, 3))
        unknown = (blocks < 0).all(axis=(1, 3))
        k = int(math.ceil(self.coarse_inflation / (res * f)))
        grown = occ.copy()
        for dr in range(-k, k + 1):
            for dc in range(-k, k + 1):
                if dr * dr + dc * dc <= k * k:
                    grown |= np.roll(np.roll(occ, dr, axis=0), dc, axis=1)
        cell = res * f

        def to_cell(x, y):
            return (min(max(int((y - oy) / cell), 0), hc - 1),
                    min(max(int((x - ox) / cell), 0), wc - 1))

        s, t = to_cell(*start), to_cell(*goal)
        for r, c in (s, t):                 # the robot and the goal stand in free space
            grown[max(r - 1, 0):r + 2, max(c - 1, 0):c + 2] = False
        dist = {s: 0.0}
        came = {}
        heap = [(0.0, s)]
        steps = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == t:
                break
            r, c = cur
            for dr, dc, cost in steps:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < hc and 0 <= nc < wc) or grown[nr, nc]:
                    continue
                nd = dist[cur] + cost * (1.3 if unknown[nr, nc] else 1.0)
                if nd < dist.get((nr, nc), float('inf')):
                    dist[(nr, nc)] = nd
                    came[(nr, nc)] = cur
                    heapq.heappush(heap, (nd + math.hypot(nr - t[0], nc - t[1]), (nr, nc)))
        if t not in dist:
            return None
        path = [t]
        while path[-1] != s:
            path.append(came[path[-1]])
        path.reverse()
        return [(ox + (c + 0.5) * cell, oy + (r + 0.5) * cell) for r, c in path]

    def waypoint_towards(self, pose, goal):
        """Intermediate Nav2 goal (x, y, yaw) at most `waypoint_distance` from the robot on the
        coarse path to goal, or None if there is no path."""
        path = self.coarse_path((pose[0], pose[1]), (goal[0], goal[1]))
        if path is None:
            return None
        best = 0
        for i, (x, y) in enumerate(path):
            if math.hypot(x - pose[0], y - pose[1]) <= self.waypoint_distance:
                best = i
        j = min(best + 3, len(path) - 1)
        x, y = path[best]
        yaw = math.atan2(path[j][1] - y, path[j][0] - x) if j > best else pose[2]
        return (float(x), float(y), yaw, 'waypoint on the coarse map path')

    def go_near(self, goal):
        """While the goal is further than far_goal_distance: drive with Nav2 from waypoint to
        waypoint along the coarse map path (replanned as the map grows)."""
        while rclpy.ok():
            pose = self.robot_pose()
            if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) <= self.far_goal_distance:
                return
            wp = self.waypoint_towards(pose, goal)
            if wp is None:
                raise MissionError('FAILED', 'no way to the button on the map')
            self.publish_markers(approach=wp)
            far = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
            self.status('APPROACH', f'far away ({far:.1f} m): waypoint ({wp[0]:.2f}, '
                        f'{wp[1]:.2f}) on the coarse map path')
            handle, result = self.nav_goal(wp)
            if handle is None:
                self.sleep(2.0)
                continue
            last = self.now_s()
            moved_at, moved_from = self.now_s(), pose
            while rclpy.ok() and not result.done():
                time.sleep(0.05)
                here = self.robot_pose()
                if math.hypot(here[0] - moved_from[0], here[1] - moved_from[1]) > 0.10:
                    moved_at, moved_from = self.now_s(), here
                stuck = self.now_s() - moved_at > self.no_progress_timeout
                near = math.hypot(goal[0] - here[0], goal[1] - here[1]) <= self.far_goal_distance
                new = None
                if self.now_s() - last > 4.0 and not stuck and not near:
                    last = self.now_s()
                    new = self.waypoint_towards(here, goal)
                if stuck or near or (new and math.hypot(new[0] - wp[0], new[1] - wp[1]) > 1.0):
                    handle.cancel_goal_async()
                    end = time.time() + 10.0
                    while rclpy.ok() and not result.done() and time.time() < end:
                        time.sleep(0.02)
                    break

    def update_camera_fix(self, max_age=5.0, min_count=3):
        """Target position on the map from the camera (median of recent readings), or None.
        Once the camera has read the target, it replaces the given position."""
        now = self.now_s()
        with self.lock:
            pts = [d[1] for d in self.map_detections if now - d[0] <= max_age]
        if len(pts) < min_count:
            return self.camera_fix
        pts = np.array(pts[-10:])
        med = np.median(pts, axis=0)
        good = pts[np.linalg.norm(pts - med, axis=1) < 0.10]
        if len(good) >= min_count:
            first = self.camera_fix is None
            self.camera_fix = good.mean(axis=0)
            if first:
                fx, fy = self.camera_fix
                off = math.hypot(fx - self.target[0], fy - self.target[1])
                self.status('APPROACH', f'target code seen by the camera at ({fx:.2f}, {fy:.2f}),'
                            f' {off:.2f} m from the given position: goals from the camera now')
        return self.camera_fix

    def goal_position(self):
        fix = self.update_camera_fix()
        return (float(fix[0]), float(fix[1])) if fix is not None else self.target

    def approach_pose(self, pose, rejected):
        """(x, y, yaw, how the wall side was found) of the Nav2 goal in front of the target."""
        tx, ty = self.goal_position()
        if not math.isnan(self.target_yaw):
            n, how = np.array([math.cos(self.target_yaw), math.sin(self.target_yaw)]), 'given'
        else:
            n = self.wall_normal_from_map(pose)
            how = 'map'
            if n is None and self.camera_fix is not None:
                with self.lock:
                    normals = [d[2] for d in self.map_detections[-10:]]
                v = np.mean(np.array(normals), axis=0)
                if np.linalg.norm(v) > 0.5:
                    n, how = v / np.linalg.norm(v), 'camera (wall not mapped yet)'
            if n is None:
                v = np.array([pose[0] - tx, pose[1] - ty])
                n, how = v / max(np.linalg.norm(v), 1e-6), 'towards robot (wall not mapped yet)'
        self.wall_normal = n
        t = np.array([-n[1], n[0]])
        # distances: the preferred one, further out, then closer (narrow places: a corridor
        # narrower than 1 m + the robot needs a pose closer to the wall)
        dists = [self.approach_distance + e for e in (0.0, 0.2, 0.4)]
        d = self.approach_distance - 0.1
        while d >= self.min_approach_distance - 1e-6:
            dists.append(d)
            d -= 0.05
        candidates = []
        for dist in dists:
            for side in (0.0, 0.25, -0.25, 0.5, -0.5):
                candidates.append(np.array([tx, ty]) + n * dist + t * side)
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
                self.refine_localization()
                return
            if time.time() - last_report > 15.0:
                last_report = time.time()
                self.status('WAITING', f'{time.time() - started:.0f} s, still missing: '
                            + ', '.join(missing))
            time.sleep(0.5)

    def refine_localization(self):
        """With AMCL running (Part 8): let it update without motion a few times, so the pose
        the operator clicked in RViz is refined before the robot moves (AMCL otherwise
        updates only after 0.25 m / 0.2 rad of motion)."""
        if not self.nomotion.wait_for_service(timeout_sec=1.0):
            return                       # SLAM (Part 3): nothing to refine
        before = self.robot_pose()
        for _ in range(self.nomotion_updates):
            fut = self.nomotion.call_async(Empty.Request())
            end = time.time() + 2.0
            while rclpy.ok() and not fut.done() and time.time() < end:
                time.sleep(0.02)
            self.sleep(0.4)
        after = self.robot_pose()
        self.status('WAITING', f'localization refined on the saved map: moved '
                    f'{math.hypot(after[0] - before[0], after[1] - before[1]) * 100:.1f} cm, '
                    f'{math.degrees(wrap(after[2] - before[2])):+.1f} deg')

    def nav_goal(self, goal):
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = goal[0], goal[1]
        msg.pose.pose.orientation.z = math.sin(goal[2] / 2)
        msg.pose.pose.orientation.w = math.cos(goal[2] / 2)
        fut = self.nav.send_goal_async(msg)
        end = time.time() + 10.0
        while rclpy.ok() and not fut.done() and time.time() < end:
            time.sleep(0.02)
        if not fut.done():
            # seen once in about 30 runs: no answer at all (the robot never moved for 600 s)
            self.get_logger().warn('Nav2 did not answer the goal request within 10 s')
            return None, None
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
            if math.hypot(goal[0] - pose[0], goal[1] - pose[1]) > self.far_goal_distance:
                self.go_near(goal)
                pose = self.robot_pose()
                goal = self.approach_pose(pose, rejected)
            self.publish_markers(approach=goal)
            self.status('APPROACH', f'Nav2 goal ({goal[0]:.2f}, {goal[1]:.2f}) heading '
                        f'{math.degrees(goal[2]):.0f} deg; wall side: {goal[3]}')
            handle, result = self.nav_goal(goal)
            if handle is None:
                attempts += 1
                self.sleep(2.0)
                continue
            # what this goal was based on (hysteresis: it is kept while these hold)
            basis_target = self.goal_position()
            basis_normal = None if self.wall_normal is None else self.wall_normal.copy()
            last_check = self.now_s()
            replaced = False
            moved_at, moved_from = self.now_s(), self.robot_pose()
            while rclpy.ok() and not result.done():
                time.sleep(0.05)
                here = self.robot_pose()
                if math.hypot(here[0] - moved_from[0], here[1] - moved_from[1]) > 0.10 or \
                        abs(wrap(here[2] - moved_from[2])) > 0.3:
                    moved_at, moved_from = self.now_s(), here
                elif self.now_s() - moved_at > self.no_progress_timeout:
                    self.get_logger().warn(f'no progress for {self.no_progress_timeout:.0f} s: '
                                           'cancelling the Nav2 goal')
                    handle.cancel_goal_async()
                    end = time.time() + 10.0
                    while rclpy.ok() and not result.done() and time.time() < end:
                        time.sleep(0.02)
                    break
                if self.now_s() - last_check < 2.0 or not math.isnan(self.target_yaw):
                    continue
                last_check = self.now_s()
                new = self.approach_pose(self.robot_pose(), rejected)
                if new[3].startswith('towards robot'):
                    # wall still not mapped: keep the first guess (it depends on where the
                    # robot is, so re-guessing while driving made Nav2 restart every 2 s)
                    continue
                # Keep the current goal while it is still valid. Re-choosing the "best" pose
                # every 2 s made the goal jump 1 m back and forth next to a chair (two poses
                # on the edge of the free test as the map cells near its legs changed): 52 new
                # Nav2 goals in 600 s and the robot oscillated (hard test "crowded", round 2).
                tx, ty = self.goal_position()
                target_moved = math.hypot(tx - basis_target[0], ty - basis_target[1]) > 0.25
                normal_turned = (basis_normal is not None and self.wall_normal is not None
                                 and float(basis_normal @ self.wall_normal)
                                 < math.cos(math.radians(20)))
                still_free = self.cell_free_around(goal[0], goal[1], self.free_radius - 0.05)
                if still_free and not target_moved and not normal_turned and \
                        not goal[3].startswith('towards robot'):
                    continue
                moved = math.hypot(new[0] - goal[0], new[1] - goal[1])
                if moved > 0.25 or abs(wrap(new[2] - goal[2])) > math.radians(20):
                    why = ('goal no longer free' if not still_free else
                           'code position moved' if target_moved else
                           'wall direction changed' if normal_turned else 'wall now mapped')
                    self.get_logger().info(f'approach pose changed by {moved:.2f} m ({why}, '
                                           f'wall side: {new[3]}): new Nav2 goal')
                    handle.cancel_goal_async()
                    end = time.time() + 10.0
                    while rclpy.ok() and not result.done() and time.time() < end:
                        time.sleep(0.02)
                    replaced = True
                    break
            if replaced:
                continue
            if not result.done():
                attempts += 1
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
        """Find the target code: turn and look; then, if the wall is known, move along it
        (wall_search_offsets) and look again. The given position can be wrong by more than
        the camera sees from the approach pose."""
        if self.seen_recently():
            return
        self.status('SEARCH', 'target code not in view: turning to look for it')
        if self.look_around(full_turn=True):
            return
        if self.wall_normal is not None:
            n = self.wall_normal
            t = np.array([-n[1], n[0]])
            base = np.array(self.goal_position()) + n * self.approach_distance
            for off in self.wall_search:
                p = base + t * off
                if not self.cell_free_around(p[0], p[1], self.free_radius):
                    continue
                goal = (float(p[0]), float(p[1]), math.atan2(-n[1], -n[0]), 'along wall')
                self.publish_markers(approach=goal)
                self.status('SEARCH', f'moving {off:+.1f} m along the wall to look again')
                handle, result = self.nav_goal(goal)
                if handle is None:
                    continue
                while rclpy.ok() and not result.done():
                    if self.seen_recently(0.5):
                        handle.cancel_goal_async()
                        end = time.time() + 10.0
                        while rclpy.ok() and not result.done() and time.time() < end:
                            time.sleep(0.02)
                        self.stop()
                        self.sleep(0.5)
                        self.status('SEARCH', 'target code found while moving along the wall')
                        return
                    time.sleep(0.05)
                if self.look_around(full_turn=False):
                    return
        raise MissionError('TARGET_NOT_FOUND', 'the target code was not seen near the given '
                           'position')

    def look_around(self, full_turn):
        """Turn in place and look: towards the target / wall, 40 deg left and right, and with
        full_turn once all the way round. True when the target code was seen."""
        pose = self.robot_pose()
        if self.wall_normal is not None:
            ahead = math.atan2(-self.wall_normal[1], -self.wall_normal[0])
        else:
            gx, gy = self.goal_position()
            ahead = math.atan2(gy - pose[1], gx - pose[0])
        plan = [ahead, ahead + math.radians(40), ahead - math.radians(40), ahead]
        if full_turn:
            plan += [ahead + math.radians(a) for a in (90, 180, 270, 360)]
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
                    return True
                e = wrap(heading - self.robot_pose()[2])
                if abs(e) < math.radians(2):
                    break
                self.cmd(0.0, math.copysign(min(self.search_speed, max(0.08, abs(e))), e))
                time.sleep(0.05)
            self.stop()
            self.sleep(0.8)                 # look while standing still
            if self.seen_recently(0.8):
                self.status('SEARCH', 'target code found')
                return True
        return False

    def measure(self):
        """Code position, wall normal (base frame) and how the normal was found."""
        self.stop()
        self.sleep(0.6)                      # let the robot settle; skip images taken moving
        t0 = self.now_s()
        self.sleep(1.5)                      # qr_detector reads about 4 images per second
        with self.lock:
            dets = [d for d in self.detections if d[0] >= t0]
        if len(dets) < 3:
            return None
        pos = np.median(np.array([d[1] for d in dets]), axis=0)
        cam_normal = np.mean(np.array([d[2] for d in dets]), axis=0)[:2]
        cam_normal /= max(np.linalg.norm(cam_normal), 1e-9)
        q = pos[:2]
        normal, how, wall_offset = cam_normal, 'camera', 0.0
        fit = self.wall_line(q, cam_normal)
        if fit is not None:
            c, n, count, rms = fit
            normal = n
            how = f'LiDAR wall line ({count} points, rms {rms * 1000:.0f} mm)'
            # code plane = wall surface + plate thickness
            wall_offset = float((c - q) @ n) + self.plate_thickness
        return q, normal, how, wall_offset, len(dets)

    def wall_line(self, q, cam_normal):
        """The wall the code hangs on, from the LiDAR (base frame): (point, unit normal towards
        the robot, inlier count, rms) or None.

        RANSAC: lines through pairs of LiDAR points near the code; only lines passing within
        0.10 m of the code and within 30 deg of the camera's facing direction count; the one
        with most points within 2 cm wins and is refined by a least-squares fit. In a corner the
        other wall is near the code too - it does not pass through the code, so it loses (a
        plain fit through all points gave a line between the two walls)."""
        pts = self.scan_xy
        if pts is None:
            return None
        near = pts[np.linalg.norm(pts - q, axis=1) < self.wall_window]
        if len(near) < 10:
            return None
        rng = np.random.default_rng(0)
        best = None
        for _ in range(150):
            i, j = rng.choice(len(near), 2, replace=False)
            d = near[j] - near[i]
            length = np.linalg.norm(d)
            if length < 0.05:
                continue
            n = np.array([-d[1], d[0]]) / length
            if n @ cam_normal < 0:
                n = -n
            if n @ cam_normal < math.cos(math.radians(30)):
                continue
            if abs((q - near[i]) @ n) > 0.10:
                continue
            inliers = np.abs((near - near[i]) @ n) < 0.02
            if best is None or inliers.sum() > best.sum():
                best = inliers
        if best is None or best.sum() < 10:
            return None
        sel = near[best]
        c = sel.mean(axis=0)
        _, vecs = np.linalg.eigh((sel - c).T @ (sel - c))
        n = np.array([-vecs[1, 1], vecs[0, 1]])
        if n @ cam_normal < 0:
            n = -n
        rms = float(np.sqrt(np.mean(((sel - c) @ n) ** 2)))
        if rms > 0.02 or n @ cam_normal < math.cos(math.radians(30)):
            return None
        return c, n, int(best.sum()), rms

    def set_goal_tolerance(self, xy, yaw):
        """Nav2 goal tolerance (controller_server goal checker), changed while running."""
        if not self.set_params.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('controller_server parameters not reachable')
            return False
        req = SetParameters.Request()
        for name, value in (('xy_goal_tolerance', xy), ('yaw_goal_tolerance', yaw)):
            req.parameters.append(ParamMsg(
                name=f'{self.goal_checker}.{name}',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE,
                                     double_value=float(value))))
        fut = self.set_params.call_async(req)
        end = time.time() + 5.0
        while rclpy.ok() and not fut.done() and time.time() < end:
            time.sleep(0.02)
        ok = fut.done() and fut.result() is not None and all(
            r.successful for r in fut.result().results)
        self.get_logger().info(f'Nav2 goal tolerance {xy:.3f} m / {math.degrees(yaw):.1f} deg: '
                               f'{"set" if ok else "NOT set"}')
        return ok

    def get_goal_tolerance(self):
        if not self.get_params.wait_for_service(timeout_sec=2.0):
            return None
        req = GetParameters.Request()
        req.names = [f'{self.goal_checker}.xy_goal_tolerance',
                     f'{self.goal_checker}.yaw_goal_tolerance']
        fut = self.get_params.call_async(req)
        end = time.time() + 5.0
        while rclpy.ok() and not fut.done() and time.time() < end:
            time.sleep(0.02)
        if not fut.done() or fut.result() is None or len(fut.result().values) != 2:
            return None
        return tuple(v.double_value for v in fut.result().values)

    def nav_to(self, goal):
        """Nav2 to a pose and wait; True when Nav2 reports success. Cancelled when the robot
        makes no progress for no_progress_timeout."""
        handle, result = self.nav_goal(goal)
        if handle is None:
            return False
        moved_at, moved_from = self.now_s(), self.robot_pose()
        while rclpy.ok() and not result.done():
            time.sleep(0.05)
            here = self.robot_pose()
            if math.hypot(here[0] - moved_from[0], here[1] - moved_from[1]) > 0.03 or \
                    abs(wrap(here[2] - moved_from[2])) > 0.1:
                moved_at, moved_from = self.now_s(), here
            elif self.now_s() - moved_at > self.no_progress_timeout:
                handle.cancel_goal_async()
                end = time.time() + 10.0
                while rclpy.ok() and not result.done() and time.time() < end:
                    time.sleep(0.02)
                return False
        return result.result().status == GoalStatus.STATUS_SUCCEEDED

    def back_off(self, distance):
        """Straight back by distance (LiDAR-checked), so Nav2 has room to turn."""
        pose = self.robot_pose()
        gx, gy = self.to_map(pose, -distance, 0.0)
        self.drive_to(gx, gy, -1)

    def direct_move(self, q_plane, n, goal_dist, e_dist, pose, gyaw, label, errors, info):
        """One direct correction: first to the pre-final pose when still far, then the final
        pose; turn - drive - turn, slow, every move checked against the LiDAR. A mostly
        sideways correction is done by backing off to the pre-final pose on a shallow slant
        (a big turn next to a wall put the side wall in front of the robot in a corner)."""
        extra = self.pre_final_extra if e_dist > self.pre_final_extra + 0.05 else 0.0
        goal_b = q_plane + n * (goal_dist + extra)
        if extra == 0.0 and math.hypot(goal_b[0], goal_b[1]) > 0.02:
            bearing = abs(math.atan2(goal_b[1], goal_b[0]))
            if min(bearing, math.pi - bearing) > math.radians(25):
                extra = self.pre_final_extra
                goal_b = q_plane + n * (goal_dist + extra)
        gx, gy = self.to_map(pose, goal_b[0], goal_b[1])
        self.publish_markers(final=(gx, gy, gyaw))
        self.status('ALIGN', f'{label}: {"pre-final" if extra else "final"} pose (direct); '
                    + errors, **info)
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

    def align(self):
        """Stand square in front of the code. Measure (camera + LiDAR wall), correct with
        direct slow moves (LiDAR-checked); for big corrections, or when a direct move is
        blocked / has no room to turn, Nav2 (LiDAR planner: obstacle avoidance, replanning)
        brings the robot to the pre-final pose instead. The Nav2 goal tolerance is set to
        align_nav_xy/yaw_tolerance meanwhile."""
        before = self.get_goal_tolerance() or (0.25, 0.25)
        self.set_goal_tolerance(self.align_xy_tol, self.align_yaw_tol)
        try:
            return self.align_steps()
        finally:
            try:
                self.set_goal_tolerance(*before)
            except Exception:
                pass

    def align_steps(self):
        cam_x = float(self.cam_pos[0])
        nav_failures = 0
        use_nav2 = False
        reapproach = 0
        for step in range(1, self.max_align_steps + 1):
            m = self.measure()
            if m is None:
                self.status('ALIGN', 'code lost: looking again')
                self.search()
                m = self.measure()
            while m is None and reapproach < 2 and \
                    self.update_camera_fix(max_age=30.0, min_count=2) is not None:
                # seen only from the side / too far to measure (hard test "far error": the
                # code 1.3 m beside the given position, read 2 times in 10 s): Nav2 goes in
                # front of where the camera saw it, then look and measure again
                reapproach += 1
                fx, fy = self.camera_fix
                self.status('ALIGN', f'code seen only from the side: Nav2 to a pose in front of '
                            f'where the camera saw it ({fx:.2f}, {fy:.2f})')
                self.approach()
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
            errors = (f'errors {e_dist * 100:+.1f} cm along, {e_lat * 100:+.1f} cm across, '
                      f'{math.degrees(e_yaw):+.1f} deg')
            pose = self.robot_pose()
            gyaw = wrap(pose[2] + yaw_goal)
            big = abs(e_lat) > self.nav2_lateral or abs(e_yaw) > self.nav2_yaw
            if not big and not use_nav2:
                # direct, slow moves (the way that gave the best results), LiDAR-checked
                try:
                    self.direct_move(q_plane, n, goal_dist, e_dist, pose, gyaw,
                                     f'step {step}', errors, info)
                    continue
                except MissionError as e:
                    if e.state != 'FAILED':
                        raise
                    # blocked or no room to turn: the LiDAR-based planner finds another way
                    self.get_logger().warn(f'direct move stopped ({e.detail}): Nav2 replans')
                    use_nav2 = True
                    continue
            use_nav2 = False
            # Nav2 (LiDAR: obstacle avoidance, replanning) to the pre-final pose on the code's
            # centre line: for big corrections and when the direct way is blocked
            goal_b = q_plane + n * (goal_dist + self.pre_final_extra)
            gx, gy = self.to_map(pose, goal_b[0], goal_b[1])
            self.publish_markers(final=(gx, gy, gyaw))
            self.status('ALIGN', f'step {step}: Nav2 to the pose in front of the code; '
                        + errors, **info)
            if not self.nav_to((gx, gy, gyaw, 'pre-final')):
                nav_failures += 1
                self.get_logger().warn(f'Nav2 did not reach the pose in front of the code '
                                       f'({nav_failures})')
                if nav_failures >= 3:
                    raise MissionError('FAILED', 'blocked: neither the direct way nor Nav2 '
                                       'reached the pose in front of the code')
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
