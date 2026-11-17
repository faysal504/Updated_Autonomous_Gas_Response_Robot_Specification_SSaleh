#!/usr/bin/env python3
"""Compare a saved map with the true walls of a box-only Gazebo world (e.g. big_building).

Reads the map (.yaml + .pgm from map_saver_cli) and the world file. The map frame must start
at the robot's start pose with heading 0 (Hector, combined SLAM): world = map + (start_x, start_y).

Reports:
  coverage   - of the true free floor (inside the building, outside walls and pillars, keeping
               a margin from them), the share the map shows as free / unknown (grey) / occupied
  walls      - for every occupied map cell, the distance to the nearest true wall:
               share within 0.10 m, mean and 95th percentile

Usage (no ROS needed):
  python3 scripts/map_quality.py <map.yaml> <world_file> <start_x> <start_y> [margin_m=0.20]
"""

import math
import os
import sys
import xml.etree.ElementTree as ET

import yaml
from PIL import Image


def boxes_from_world(path):
    """Axis-aligned boxes (cx, cy, half_x, half_y) from all box collisions (yaw 0)."""
    out = []
    for col in ET.parse(path).getroot().iter('collision'):
        size = col.find('.//box/size')
        pose = col.find('pose')
        if size is None or pose is None:
            continue
        sx, sy, _ = (float(v) for v in size.text.split())
        x, y = (float(v) for v in pose.text.split()[:2])
        out.append((x, y, sx / 2, sy / 2))
    return out


def dist_to_box(px, py, b):
    dx = max(abs(px - b[0]) - b[2], 0.0)
    dy = max(abs(py - b[1]) - b[3], 0.0)
    return math.hypot(dx, dy)


def main():
    if len(sys.argv) not in (5, 6):
        sys.exit(__doc__)
    map_yaml, world, sx, sy = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])
    margin = float(sys.argv[5]) if len(sys.argv) == 6 else 0.20
    meta = yaml.safe_load(open(map_yaml))
    img = Image.open(os.path.join(os.path.dirname(map_yaml), meta['image']))
    w, h = img.size
    px = img.load()
    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    boxes = boxes_from_world(world)
    xs = [b[0] - b[2] for b in boxes] + [b[0] + b[2] for b in boxes]
    ys = [b[1] - b[3] for b in boxes] + [b[1] + b[3] for b in boxes]
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)

    def cell(x, y):
        """Map pixel value at world point (x, y), or None outside the image."""
        c = int((x - sx - ox) / res)
        r = h - 1 - int((y - sy - oy) / res)
        return px[c, r] if 0 <= c < w and 0 <= r < h else None

    # The closed central block of big_building is not floor: its four long walls lie within
    # x = +-8.1, y = +-4.1 (pillars are short, outer walls lie outside); take their bounds.
    block = [b for b in boxes if abs(b[0]) <= 8.1 and abs(b[1]) <= 4.1 and (b[2] > 1 or b[3] > 1)]
    bx0 = min(b[0] - b[2] for b in block) if block else 0
    bx1 = max(b[0] + b[2] for b in block) if block else 0
    by0 = min(b[1] - b[3] for b in block) if block else 0
    by1 = max(b[1] + b[3] for b in block) if block else 0

    counts = {'free': 0, 'unknown': 0, 'occupied': 0, 'outside_map': 0}
    step = res
    y = ymin + step / 2
    while y < ymax:
        x = xmin + step / 2
        while x < xmax:
            in_block = bx0 <= x <= bx1 and by0 <= y <= by1
            if not in_block and \
                    min(dist_to_box(x, y, b) for b in boxes) >= margin:
                v = cell(x, y)
                if v is None:
                    counts['outside_map'] += 1
                elif v >= 250:
                    counts['free'] += 1
                elif v <= 50:
                    counts['occupied'] += 1
                else:
                    counts['unknown'] += 1
            x += step
        y += step
    total = sum(counts.values())

    dists = []
    for r in range(h):
        for c in range(w):
            if px[c, r] <= 50:
                x = ox + (c + 0.5) * res + sx
                yy = oy + (h - r - 0.5) * res + sy
                dists.append(min(dist_to_box(x, yy, b) for b in boxes))
    dists.sort()

    print(f'map {map_yaml}')
    print(f'coverage of the true floor ({total} cells of {res} m, margin {margin} m from walls): '
          + ', '.join(f'{k} {100 * v / total:.1f} %' for k, v in counts.items()))
    if dists:
        within = sum(d <= 0.10 for d in dists) / len(dists)
        print(f'walls: {len(dists)} occupied cells, {100 * within:.1f} % within 0.10 m of a true '
              f'wall, mean {sum(dists) / len(dists):.3f} m, 95th percentile '
              f'{dists[int(0.95 * (len(dists) - 1))]:.3f} m, max {dists[-1]:.2f} m')


if __name__ == '__main__':
    main()
