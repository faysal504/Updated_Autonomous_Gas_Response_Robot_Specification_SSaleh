#!/usr/bin/env python3
"""Record where the target QR code is while the place is being mapped (M9.5, phase 1).

The robot is driven by hand (keyboard teleop) through the whole place while Hector builds the
map and qr_detector reads the codes. Every reading of the target code ("gas emergency
button") is put on the map (TF at the image time). On request the node saves:

  <output_dir>/map.yaml, map.pgm      the SLAM map (nav2_map_server map_saver_cli)
  <output_dir>/qr_target.yaml         the target code on that map:
                                      x, y (centre of the code), yaw (direction it faces),
                                      readings, spread, frame

Position: median of the readings taken from at most `max_distance` (closer readings are more
accurate; the camera measured about 1 cm within 1.25 m); when the code was seen only from
further away during the scan, readings up to `fallback_distance` are used (2-4 cm error at
1.5-2 m). The camera only checks in passing: the robot is driven for the LiDAR map, not for the
code. Facing direction: the wall line in
the SLAM map around the code (occupied cells, least squares), pointing to the side the code
was seen from; the camera's own facing direction is the fallback (only 5-10 deg accurate).

Subscribes: /qr/target_pose (qr_detector), /map, TF map <- camera frame
Publishes:  /qr_mapper/markers (RViz: the recorded target), /qr_mapper/status (text)
Service:    /qr_mapper/save (std_srvs/Trigger)

Parameters: output_dir (default ~/gas_response_robot/maps/generated/mapping), max_distance
(1.5 m), fallback_distance (2.0 m), min_readings (5).
"""

import math
import os
import subprocess
import threading

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def rot_of(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class QrMapper(Node):
    def __init__(self):
        super().__init__('qr_mapper')
        default_dir = os.path.expanduser('~/gas_response_robot/maps/generated/mapping')
        out = self.declare_parameter('output_dir', default_dir).value
        self.output_dir = os.path.expanduser(out)
        self.max_distance = float(self.declare_parameter('max_distance', 1.5).value)
        self.fallback_distance = float(self.declare_parameter('fallback_distance', 2.0).value)
        self.min_readings = int(self.declare_parameter('min_readings', 5).value)
        self.readings = []        # (x, y, normal x, normal y, camera x, camera y, distance)
        self.grid = None
        self.used_distance = 0.0
        self.lock = threading.Lock()
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(PoseStamped, 'qr/target_pose', self.on_target, 10)
        self.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.pub_markers = self.create_publisher(MarkerArray, 'qr_mapper/markers', 10)
        self.pub_status = self.create_publisher(String, 'qr_mapper/status', 10)
        self.create_service(Trigger, 'qr_mapper/save', self.on_save)
        self.create_timer(2.0, self.report)
        self.last_count = 0
        self.get_logger().info(f'recording the target code; save with: ros2 service call '
                               f'/qr_mapper/save std_srvs/srv/Trigger  -> {self.output_dir}')

    def on_map(self, msg):
        self.grid = msg

    def on_target(self, msg):
        dist = math.sqrt(msg.pose.position.x ** 2 + msg.pose.position.y ** 2
                         + msg.pose.position.z ** 2)
        if dist > self.fallback_distance:
            return
        try:
            t = self.tf.lookup_transform('map', msg.header.frame_id,
                                         Time.from_msg(msg.header.stamp))
        except Exception:
            return
        rot = rot_of(t.transform.rotation)
        trans = np.array([t.transform.translation.x, t.transform.translation.y,
                          t.transform.translation.z])
        p = rot @ np.array([msg.pose.position.x, msg.pose.position.y,
                            msg.pose.position.z]) + trans
        n = rot @ rot_of(msg.pose.orientation)[:, 0]
        with self.lock:
            self.readings.append((p[0], p[1], n[0], n[1], trans[0], trans[1], dist))

    def estimate(self):
        """(x, y, yaw, readings, spread, how) of the target code, or None."""
        with self.lock:
            r = np.array(self.readings)
        if len(r) < self.min_readings:
            return None
        close = r[r[:, 6] <= self.max_distance]
        r = close if len(close) >= self.min_readings else r       # else up to fallback
        med = np.median(r[:, :2], axis=0)
        good = r[np.linalg.norm(r[:, :2] - med, axis=1) < 0.15]
        if len(good) < self.min_readings:
            return None
        pos = np.median(good[:, :2], axis=0)
        spread = float(np.percentile(np.linalg.norm(good[:, :2] - pos, axis=1), 90))
        self.used_distance = float(np.max(good[:, 6]))
        cam_n = good[:, 2:4].mean(axis=0)
        cam_n /= max(np.linalg.norm(cam_n), 1e-9)
        seen_from = good[:, 4:6].mean(axis=0) - pos
        n, how = self.wall_normal(pos, seen_from), 'map wall line'
        if n is None or n @ cam_n < math.cos(math.radians(30)):
            n, how = cam_n, 'camera'
        return (float(pos[0]), float(pos[1]), math.atan2(n[1], n[0]), len(good), spread, how)

    def wall_normal(self, pos, seen_from):
        g = self.grid
        if g is None:
            return None
        res, w, h = g.info.resolution, g.info.width, g.info.height
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        data = np.asarray(g.data, dtype=np.int16).reshape(h, w)
        c0, r0, k = int((pos[0] - ox) / res), int((pos[1] - oy) / res), int(0.3 / res) + 1
        rows, cols = np.nonzero(data[max(r0 - k, 0):r0 + k + 1, max(c0 - k, 0):c0 + k + 1] > 50)
        if len(rows) < 6:
            return None
        xs = ox + (cols + max(c0 - k, 0) + 0.5) * res
        ys = oy + (rows + max(r0 - k, 0) + 0.5) * res
        pts = np.stack([xs, ys], axis=1)
        pts = pts[np.linalg.norm(pts - pos, axis=1) < 0.3]
        if len(pts) < 6:
            return None
        c = pts.mean(axis=0)
        _, vecs = np.linalg.eigh((pts - c).T @ (pts - c))
        n = np.array([-vecs[1, 1], vecs[0, 1]])
        return n if n @ seen_from >= 0 else -n

    def report(self):
        est = self.estimate()
        with self.lock:
            count = len(self.readings)
        if est is None:
            text = f'target code: {count} readings (need {self.min_readings} close ones)'
        else:
            x, y, yaw, n, spread, how = est
            text = (f'target code at ({x:.3f}, {y:.3f}) facing {math.degrees(yaw):.0f} deg '
                    f'({n} readings from <= {self.used_distance:.2f} m, 90 % within '
                    f'{spread * 100:.1f} cm, direction: {how})')
            self.publish_marker(x, y, yaw)
        self.pub_status.publish(String(data=text))
        if count != self.last_count:
            self.get_logger().info(text)
            self.last_count = count

    def publish_marker(self, x, y, yaw):
        arr = MarkerArray()
        shapes = ((Marker.CUBE, 0.4, (0.02, 0.2, 0.2)), (Marker.ARROW, 0.05, (0.4, 0.05, 0.05)))
        for i, (kind, z, scale) in enumerate(shapes):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type = 'qr_target', i, kind
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color.g, m.color.a = 1.0, 1.0
            arr.markers.append(m)
        self.pub_markers.publish(arr)

    def on_save(self, request, response):
        est = self.estimate()
        os.makedirs(self.output_dir, exist_ok=True)
        map_base = os.path.join(self.output_dir, 'map')
        ok_map = subprocess.run(
            ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', map_base,
             '--ros-args', '-p', 'use_sim_time:=true'],
            capture_output=True, text=True, timeout=60).returncode == 0
        if est is None:
            response.success = False
            response.message = (f'map saved: {ok_map}; target code NOT saved: fewer than '
                                f'{self.min_readings} readings within '
                                f'{self.fallback_distance} m')
            return response
        x, y, yaw, n, spread, how = est
        data = {'frame': 'map', 'x': round(x, 4), 'y': round(y, 4),
                'yaw': round(yaw, 4), 'yaw_deg': round(math.degrees(yaw), 1),
                'readings': n, 'spread_90_m': round(spread, 4), 'direction_from': how,
                'farthest_reading_m': round(self.used_distance, 2),
                'map': 'map.yaml',
                'note': 'centre of the target QR code on the wall, in the frame of map.yaml; '
                        'yaw = direction the code faces (into the room)'}
        with open(os.path.join(self.output_dir, 'qr_target.yaml'), 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False)
        response.success = ok_map
        response.message = (f'map saved: {ok_map}; target code at ({x:.3f}, {y:.3f}) facing '
                            f'{math.degrees(yaw):.0f} deg -> {self.output_dir}')
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = QrMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
