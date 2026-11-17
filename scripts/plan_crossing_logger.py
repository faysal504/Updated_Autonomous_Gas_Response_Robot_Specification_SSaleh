#!/usr/bin/env python3
"""Record whether Nav2's global plans cross a given wall (evidence that the robot replanned).

Subscribes to /plan (nav_msgs/Path, map frame). For every new plan it records whether any
pose of the plan lies inside the wall's rectangle, the plan length and the time. The wall is
given in world coordinates; with Hector SLAM pass the world start pose so it is shifted into
the map (Hector's map starts at the robot's start pose, heading 0).

Usage (development PC, while a goal test runs):
  python3 scripts/plan_crossing_logger.py <out.csv> <x1> <y1> <x2> <y2> <half_width_m> \
      [--map-starts-at <world_x> <world_y>]
  e.g. wall 4 of square_room_static, start (-1.8, 0.1):
  python3 scripts/plan_crossing_logger.py plans.csv 1.2 1.4 1.2 2.4 0.1 --map-starts-at -1.8 0.1
Ctrl+C prints: number of plans, how many crossed the wall, time of the first plan that no
longer crosses it.
"""

import csv
import math
import signal
import sys

import rclpy
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.parameter import Parameter


class PlanCrossingLogger(Node):
    def __init__(self, out_path, seg, half_width):
        super().__init__('plan_crossing_logger',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.seg, self.hw = seg, half_width
        self.n = self.n_cross = 0
        self.first_t = self.first_clear_t = None
        self.last_crossing = None
        self.file = open(out_path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['sim_t', 'plan_poses', 'plan_length_m', 'crosses_wall'])
        self.create_subscription(Path, 'plan', self.on_plan, 10)

    def inside(self, x, y):
        (x1, y1), (x2, y2) = self.seg
        dx, dy = x2 - x1, y2 - y1
        L2 = dx * dx + dy * dy
        u = max(0.0, min(1.0, ((x - x1) * dx + (y - y1) * dy) / L2))
        return math.hypot(x - (x1 + u * dx), y - (y1 + u * dy)) <= self.hw

    def on_plan(self, msg):
        if not msg.poses:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        crosses = any(self.inside(x, y) for x, y in pts)
        self.n += 1
        self.n_cross += crosses
        if self.first_t is None:
            self.first_t = t
        if not crosses and self.first_clear_t is None and self.n_cross > 0:
            self.first_clear_t = t
        if crosses != self.last_crossing:
            print(f't={t:.1f} s: plan {"CROSSES" if crosses else "avoids"} the wall '
                  f'({length:.2f} m)', flush=True)
            self.last_crossing = crosses
        self.writer.writerow([f'{t:.2f}', len(pts), f'{length:.2f}', int(crosses)])
        self.file.flush()

    def summary(self):
        clear = (f'{self.first_clear_t - self.first_t:.1f} s after the first plan'
                 if self.first_clear_t is not None else 'never')
        return (f'plans={self.n} crossing_wall={self.n_cross} '
                f'first_plan_avoiding_wall_after_crossing={clear}')


def main():
    a = sys.argv
    if len(a) not in (7, 10) or (len(a) == 10 and a[7] != '--map-starts-at'):
        sys.exit(__doc__)
    x1, y1, x2, y2, hw = (float(v) for v in a[2:7])
    ox, oy = (float(a[8]), float(a[9])) if len(a) == 10 else (0.0, 0.0)
    rclpy.init()
    node = PlanCrossingLogger(a[1], ((x1 - ox, y1 - oy), (x2 - ox, y2 - oy)), hw)

    def stop(*_):
        print(node.summary(), flush=True)
        node.file.close()
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
