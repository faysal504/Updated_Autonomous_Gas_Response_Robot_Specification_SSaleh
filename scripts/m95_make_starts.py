#!/usr/bin/env python3
"""M9.5 phase 2: make test scenarios with RANDOM start poses on a saved map.

Picks free places on the saved map (maps/generated/<name>/map.yaml) with at least
`--clearance` metres to every occupied or unknown cell (room for the robot to turn), a random
heading, and a random "2D Pose Estimate" click error (as a person clicking in RViz: up to
±0.20 m and ±10 deg). Writes one scenario per start for scripts/qr_button_test.py:
scripts/scenarios/m95_loc_<i>.yaml.

Usage (development PC, after the mapping run):
  python3 scripts/m95_make_starts.py turtle1 4 --seed 7 --origin -2.0 -0.5 \
      --world turtlebot3_world_qr --min-from-target 2.0 --chair-ahead 1.0 [--user-clicks]
  --origin = the mapping run's start in the world (the saved map starts there, heading 0)
"""

import argparse
import math
import os
import random

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
MAPS = os.path.expanduser('~/gas_response_robot/maps/generated')

# the QR plates of each world (for the true result only; they are part of the world file)
WORLD_PLATES = {
    'house_qr': [{'name': 'qr_gas_button', 'at': [-0.125, 3.0], 'yaw_deg': 180},
                 {'name': 'qr_fire_extinguisher', 'at': [-0.125, 3.55], 'yaw_deg': 180},
                 {'name': 'qr_electrical_panel', 'at': [-0.125, 1.9], 'yaw_deg': 180},
                 {'name': 'qr_gas_meter', 'at': [-1.5, 5.2], 'yaw_deg': -90}],
    'turtlebot3_world_qr': [{'name': 'qr_gas_button', 'at': [0.55, 2.54], 'yaw_deg': -90},
                            {'name': 'qr_fire_extinguisher', 'at': [-0.55, -2.54],
                             'yaw_deg': 90}],
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map')
    ap.add_argument('count', type=int)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--origin', type=float, nargs=2, required=True)
    ap.add_argument('--world', default='house_qr')
    ap.add_argument('--clearance', type=float, default=0.55)
    ap.add_argument('--min-from-target', type=float, default=2.5,
                    help='starts at least this far from the code (a real trip)')
    ap.add_argument('--chair-ahead', type=float, default=1.2,
                    help='the chair appears this far in front of the robot while it drives')
    ap.add_argument('--user-clicks', action='store_true',
                    help='the person clicks "2D Pose Estimate" in RViz (the test does not)')
    a = ap.parse_args()
    folder = os.path.join(MAPS, a.map)
    with open(os.path.join(folder, 'map.yaml')) as f:
        meta = yaml.safe_load(f)
    with open(os.path.join(folder, 'qr_target.yaml')) as f:
        qr = yaml.safe_load(f)
    img = cv2.imread(os.path.join(folder, meta['image']), cv2.IMREAD_GRAYSCALE)
    res = float(meta['resolution'])
    ox, oy = meta['origin'][:2]
    free = (img >= 250).astype(np.uint8)            # map_saver: free 254, occupied 0, unknown 205
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5) * res
    rows, cols = np.nonzero(dist >= a.clearance)
    h = img.shape[0]
    rng = random.Random(a.seed)
    picks = []
    tries = 0
    while len(picks) < a.count and tries < 10000:
        tries += 1
        i = rng.randrange(len(rows))
        mx = ox + (cols[i] + 0.5) * res
        my = oy + (h - rows[i] - 0.5) * res           # image row 0 is the top of the map
        if math.hypot(mx - qr['x'], my - qr['y']) < a.min_from_target:
            continue
        if any(math.hypot(mx - p[0], my - p[1]) < 1.5 for p in picks):
            continue                                  # spread the starts out
        picks.append((mx, my, float(dist[rows[i], cols[i]])))
    for k, (mx, my, room) in enumerate(picks, 1):
        wx, wy = round(float(mx) + a.origin[0], 2), round(float(my) + a.origin[1], 2)
        yaw_deg = rng.randrange(-180, 180, 5)
        err = [round(rng.uniform(-0.2, 0.2), 2), round(rng.uniform(-0.2, 0.2), 2),
               rng.randrange(-10, 11)]
        scen = {
            'world': a.world, 'start': [wx, wy], 'start_yaw_deg': yaw_deg,
            'expect': 'succeed', 'true_target': 'qr_gas_button', 'qr_file': a.map,
            'localize': ({'map_origin': list(a.origin), 'click': False} if a.user_clicks
                         else {'map_origin': list(a.origin), 'click_error': err}),
            'plates_in_world': True, 'plates': WORLD_PLATES[a.world],
            # a chair appears on the way (dynamic obstacle) once the robot drives to the code
            'during': [{'when_state': 'APPROACH', 'spawn': 'chair_on_the_way',
                        'ahead_m': a.chair_ahead, 'after_s': 8}],
            'timeout_s': 900}
        path = os.path.join(HERE, 'scenarios', f'm95_{a.map}_{k}.yaml')
        with open(path, 'w') as f:
            f.write(f'# M9.5 phase 2, random start {k} of {a.count} (m95_make_starts.py, seed '
                    f'{a.seed}): the robot starts here on the saved map {a.map}, the operator '
                    f'clicks "2D Pose Estimate" with the given error, the robot goes to the code '
                    f'from the mapping run; a chair appears on its way.\n')
            yaml.safe_dump(scen, f, sort_keys=False)
        print(f'{path}: start ({wx}, {wy}) {yaw_deg} deg, click error {err}, '
              f'room around it {room:.2f} m')


if __name__ == '__main__':
    main()
