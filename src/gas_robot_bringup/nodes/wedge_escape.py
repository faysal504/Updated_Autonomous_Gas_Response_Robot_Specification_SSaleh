#!/usr/bin/env python3
"""Free the robot when it stands wedged: its padded footprint touches lethal cost, so the
planner refuses to plan ("Starting point in lethal space") and the recoveries abort.

Every 0.5 s: the padded footprint (same outline and padding as nav2_params.yaml) is placed at
the robot pose (TF map -> base_link) on /global_costmap/costmap. If a footprint cell is lethal
(>= 99) and Nav2 has sent no /cmd_vel for `idle_s`, the robot drives very slowly a short way
(`step_m`) straight forward or straight back - the step whose footprint touches fewer lethal
cells on the costmap, and only if the LiDAR shows at least `min_clear_m` that way (readings it
cannot see count as room) - then stops and waits `cooldown_s`.
At most `max_per_min` escapes per minute; it never turns, never moves without room.
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

FOOTPRINT = [(0.07, 0.155), (0.07, -0.155), (-0.20, -0.155), (-0.20, 0.155)]


class WedgeEscape(Node):
    def __init__(self):
        super().__init__('wedge_escape')
        self.pad = self.declare_parameter('padding', 0.05).value
        self.step = self.declare_parameter('step_m', 0.10).value
        self.speed = self.declare_parameter('speed', 0.05).value
        self.min_clear = self.declare_parameter('min_clear_m', 0.30).value
        self.idle_s = self.declare_parameter('idle_s', 3.0).value
        self.cooldown = self.declare_parameter('cooldown_s', 5.0).value
        self.max_per_min = self.declare_parameter('max_per_min', 3).value
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.grid = None
        self.scan = None
        self.last_cmd = time.monotonic()
        self.escapes = []
        self.moving_until = 0.0
        self.dir = 0.0
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap',
                                 lambda m: setattr(self, 'grid', m), 1)
        self.create_subscription(LaserScan, 'scan', lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(0.1, self.on_timer)

    def on_cmd(self, msg):
        if time.monotonic() > self.moving_until and (abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3):
            self.last_cmd = time.monotonic()

    def pose(self):
        try:
            t = self.tf.lookup_transform(self.grid.header.frame_id, 'base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def lethal_cells(self, x0, y0, yaw):
        g = self.grid
        n_lethal = 0
        pts = [(x + math.copysign(self.pad, x), y + math.copysign(self.pad, y)) for x, y in FOOTPRINT]
        res = g.info.resolution
        for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
            n = max(1, int(math.hypot(bx - ax, by - ay) / res))
            for k in range(n + 1):
                px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
                wx = x0 + math.cos(yaw) * px - math.sin(yaw) * py
                wy = y0 + math.sin(yaw) * px + math.cos(yaw) * py
                c = int((wx - g.info.origin.position.x) / res)
                r = int((wy - g.info.origin.position.y) / res)
                if 0 <= c < g.info.width and 0 <= r < g.info.height and \
                        g.data[r * g.info.width + c] >= 99:
                    n_lethal += 1
        return n_lethal

    def clearance(self, centre):
        s = self.scan
        best = math.inf
        for i, r in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment
            d = math.atan2(math.sin(a - centre), math.cos(a - centre))
            if abs(d) < math.radians(30) and math.isfinite(r):
                best = min(best, r)
        return best

    def on_timer(self):
        now = time.monotonic()
        if now < self.moving_until:
            cmd = Twist()
            cmd.linear.x = self.dir * self.speed
            self.pub.publish(cmd)
            return
        if self.moving_until and now - self.moving_until < 0.3:
            self.pub.publish(Twist())
            return
        self.escapes = [t for t in self.escapes if now - t < 60.0]
        if (self.grid is None or self.scan is None or now - self.last_cmd < self.idle_s
                or len(self.escapes) >= self.max_per_min
                or (self.escapes and now - self.escapes[-1] < self.cooldown)):
            return
        p = self.pose()
        if p is None:
            return
        here = self.lethal_cells(*p)
        if here == 0:
            return
        # try a short step forward and back on the costmap; take the one that clears most,
        # and only if the LiDAR (where it sees) also has room on that side
        options = []
        for side in (1.0, -1.0):
            nx = p[0] + side * self.step * math.cos(p[2])
            ny = p[1] + side * self.step * math.sin(p[2])
            room = self.clearance(0.0 if side > 0 else math.pi)
            options.append((self.lethal_cells(nx, ny, p[2]), -room, side, room))
        options.sort()
        after, _, side, room = options[0]
        if after >= here or room < self.min_clear:
            self.get_logger().warn(f'wedged ({here} lethal footprint cells), no step clears it')
            self.escapes.append(now)
            return
        self.dir = side
        self.moving_until = now + self.step / self.speed
        self.escapes.append(now)
        self.get_logger().warn(f'wedged ({here} lethal footprint cells): escaping '
                               f'{"forward" if side > 0 else "back"} {self.step:.2f} m '
                               f'({after} cells after)')


def main():
    rclpy.init()
    node = WedgeEscape()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
