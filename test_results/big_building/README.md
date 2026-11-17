# Big Building Test Results — M5.7

The user asked what happens in a big building. World `worlds/big_building.world`: 24 m × 16 m
building with a ring corridor (4 m wide, about 64 m round) around a closed 16 m × 8 m block;
0.3 m pillars on the corridor walls at irregular spacing. Plain boxes (light; D-007 keeps the
heavy `turtlebot3_house` out of the tests).

Setup for every tour: Part 1 `odom:=none world:=big_building x_pose:=-10.0 y_pose:=0.0`
(no odometry; true pose only on `/odom_ground_truth`), Part 4 Nav2, RViz, and
`scripts/waypoint_tour.py` once round the ring and back to the start:
(-10,-6) (-3,-6) (4,-6) (10,-6) (10,0) (10,6) (3,6) (-4,6) (-10,6) (-10,0).
Pose errors: `scripts/slam_compare_monitor.py` (Hector's own pose and the `map` pose used by
Nav2, each against the true pose). Map quality: `scripts/map_quality.py <map.yaml>
worlds/big_building.world -10 0` — share of the true floor shown free / unknown, and distance of
every wall cell of the map to the true walls.

## Results (2026-11-17)

| Tour | SLAM | LiDAR range | Legs | Distance | Max pose error | Error back at the start | Floor shown unknown | Wall cells within 0.10 m |
|---|---|---|---|---|---|---|---|---|
| 1 | combined: Hector odometry + SLAM Toolbox (`3_slam_combined.launch.py`) | 3.5 m | ❌ 7/10 | 69.7 m | map 3.07 m / 10.7°; Hector 1.68 m | did not get back (legs 8–10 failed) | SLAM Toolbox map 35.5 %; Hector map 19.2 % | 58.4 % / 61.4 % |
| 2 | Hector alone (`odom:=hector`) | 12 m | ✅ 10/10 | 63.2 m | 6.7 cm / 1.25° | 0.2 cm / 0.43° | (map not saved) | — |
| 3 | Hector alone | 12 m | ✅ 10/10 | 63.1 m | 6.6 cm / 1.38° | 1.2 cm / 0.36° | **0.0 %** | **100 %** (mean 1.2 cm, max 9 cm) |

Files: `tour1_*` (pose errors, legs, both maps as .pgm/.yaml/.png), `tour2_hector_12m_*`,
`tour3_*` (map `tour3_map_hector_12m.png`).

## Findings

- **Tour 1 — why the combined SLAM failed here.** With 3.5 m the corridors (24 m long) give
  few features along their axis; both estimates drifted (Hector 1.7 m, SLAM Toolbox 3.1 m and
  9°). The robot never got back to the start, so SLAM Toolbox's loop closure never ran.
  SLAM Toolbox also left large grey (unknown) wedges in floor the robot had scanned, which the
  user saw in RViz: it ignores rays without a return (`lib/karto_sdk/include/karto_sdk/Karto.h`,
  "ignore these readings": `rangeReading >= maxRange`), and it adds a scan only every 0.5 m or
  0.5 rad (Hector: 0.4 m or 0.06 rad).
- **Tours 2–3 — Hector alone with the C1's 12 m range:** all legs, back to the start within
  1.2 cm, a complete map with every wall within 0.10 m of its true place.
- A first run of tour 1 is not counted: the comparison monitor dropped most samples (TF looked
  up before SLAM Toolbox had published it); the monitor now evaluates each sample 1 s later.

Decision D-013 (user): Hector alone with `map_size` 1024; the simulated LiDAR adopts the full C1
specification, with a robot-body scan filter (`scan_body_filter`, 0.25 m).

Limits: one world, two runs with 12 m; tours 2–3 were recorded before the body filter existed
(the raw scan then had 7–10 of about 2 800 scans with a reading under 0.12 m).
