# Hector SLAM Test Results — LiDAR-only Pose Accuracy and Turn Speed

Decision D-011 (Hector SLAM), D-012 (simulated RPLIDAR C1). Setup: Part 1 (`gui:=false`,
`turtlebot3_world`) and Part 3 Hector (`3_slam_hector.launch.py`, `config/hector_mapping.yaml`);
no Nav2. The robot drives on its own with `scripts/wander_drive.py` (forward; before an
obstacle it turns in place at the set turn speed). Hector does not use odometry
(`use_tf_pose_start_estimate: false`).

Method: as M3. `/odom` is ground truth in the simulation, so the change of `map → odom` from
its first value is Hector's error; `scripts/slam_error_monitor.py` records it every 0.5 s.
Criterion: position error < 10 cm and heading error < 5° for the whole run.

## Series 1 — TurtleBot3 LDS (5 Hz, 360 samples, 0.12–3.5 m), 2026-11-17

Forward speed 0.20 m/s, 300 s of simulation time each.

| Run (file) | Turn speed | Turn between two scans | Distance | Max position error | Max heading error | Result |
|---|---|---|---|---|---|---|
| A (`slam_error_world_runA_turn1.0.csv`) | 1.0 rad/s | 11.5° | 43.6 m | 6.32 m | 179° | ❌ lost the pose after 1.4 m, while turning in place next to a pillar (0.47 m / 15° within 0.6 s) |
| B (`slam_error_world_runB_turn0.5.csv`) | 0.5 rad/s | 5.7° | 41.3 m | 3.5 cm | 0.65° | ✅ |

Map of run B: `map_world_runB.png` — hexagon and nine pillars, no doubled walls (the map is
rotated because Hector's map starts at the robot's heading).
