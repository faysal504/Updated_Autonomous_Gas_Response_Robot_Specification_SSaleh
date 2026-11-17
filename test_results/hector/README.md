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

## Series 2 — simulated RPLIDAR C1 (`lidar:=c1`: 10 Hz, 500 samples, 0.07–3.5 m), 2026-11-17

Turn-speed sweep requested by the user: start at 0.5 rad/s and increase to find the highest
turn speed that keeps the error within the criterion. Forward speed 0.26 m/s (Nav2's
`desired_linear_vel`), 180 s of simulation time each, fresh Hector start for each run,
same simulation session (the robot starts each run where the previous one ended).
Driver: `scripts/wander_drive.py 180 0.26 <turn speed> <seed>`.

| Turn speed | Turn between two scans | Seed | File | Distance | Max position error | Mean position error | Max heading error | Result |
|---|---|---|---|---|---|---|---|---|
| 0.5 rad/s | 2.9° | 1 | `slam_error_world_c1_turn0.5_seed1.csv` | 31.4 m | 3.0 cm | 1.5 cm | 0.70° | ✅ |
| 1.0 rad/s | 5.7° | 1 | `slam_error_world_c1_turn1.0_seed1.csv` | 35.0 m | 4.3 cm | 2.7 cm | 1.08° | ✅ |
| 1.0 rad/s | 5.7° | 2 | `slam_error_world_c1_turn1.0_seed2.csv` | 34.9 m | 2.0 cm | 1.2 cm | 1.70° | ✅ |
| 1.25 rad/s | 7.2° | 1 | `slam_error_world_c1_turn1.25_seed1.csv` | 32.9 m | 5.37 m | — | 180° | ❌ pose lost after 4.2 m |
| 1.5 rad/s | 8.6° | 1 | `slam_error_world_c1_turn1.5_seed1.csv` | 31.3 m | 6.68 m | — | 151° | ❌ pose lost after 7.8 m |

1.82 rad/s (Waffle maximum) was not run: 1.25 and 1.5 had already failed. The 1.5 run was
stopped after 185 s by the operator (no map saved).

Maps: `map_world_c1_turn0.5.png`, `map_world_c1_turn1.0.png` (seed 1) — hexagon and nine
pillars, single sharp walls.

**Result:** the highest turn speed that passed is **1.0 rad/s** (two runs, different paths);
1.25 rad/s failed. The limit lies between 5.7° and 7.2° of turn between two scans. With the
5 Hz LDS, 1.0 rad/s (11.5° per scan) failed and 0.5 rad/s (5.7° per scan) passed — the same
limit per scan. Nav2 already limits turning to 1.0 rad/s (`rotate_to_heading_angular_vel`,
velocity smoother `max_velocity`), which is at the limit found here, without margin between
1.0 and 1.25 rad/s.

Limits of the evidence: one world (`turtlebot3_world`, features within 3.5 m everywhere);
three minutes per run; a 3.5 m simulated range instead of 12 m; Gazebo ground-truth `/odom`
still present (Hector does not use it). The real C1 scans at 8–12 Hz; at 8 Hz, 1.0 rad/s is
7.2° per scan, which failed here.

## Series 3 — Nav2 + exploration on Hector, no odometry at all (stage B), 2026-11-17

Setup: Part 1 `gui:=false odom:=none` (Gazebo publishes no `odom → base_footprint`; the true
pose only on `/odom_ground_truth`), Part 3 `3_slam_hector.launch.py odom:=hector` (fixed
`map → odom`; `hector_odometry` publishes `odom → base_footprint` and `/odom` from Hector's
pose), Part 4 Nav2 (unchanged settings, turning limited to 1.0 rad/s), Part 5 exploration,
RViz. Error: `scripts/hector_error_monitor.py` (Hector pose vs true pose, both relative to
their start). Start (-2.0, -0.5) in `turtlebot3_world`.

| File | Exploration | Return to start | Distance | Max position error | Max heading error | Recoveries | Result |
|---|---|---|---|---|---|---|---|
| `pose_error_world_c1_explore_no_odom.csv` — start (-2.0, -0.5) | `No more frontiers found` after 39 s, 11 frontier goals | `Returned to start pose` 13 s later; true end pose 0.25 m from the true start | 9.85 m | 2.8 cm | 0.92° | 0 | ✅ |
| `pose_error_world_c1_explore_no_odom_start2.csv` — start (0.5, 1.6) | `No more frontiers found` after about 37 s, 8 frontier goals | `Returned to start pose` about 22 s later; 0.22 m from the true start | 11.4 m | 3.1 cm | 0.97° | 0 | ✅ |
| `pose_error_square_room_c1_explore_no_odom.csv` — `square_room_static`, start (0, 0) | `No more frontiers found` after about 54 s, 14 frontier goals | `Returned to start pose` about 14 s later; 0.23 m from the true start | 12.1 m | 3.8 cm | 1.62° | 0 | ✅ |

Maps: `map_world_c1_explore_no_odom.png`, `map_world_c1_explore_no_odom_start2.png` — complete
hexagon, nine pillars, single walls; `map_square_room_c1_explore_no_odom.png` — the room and its
seven inner walls, single walls, a few small gaps along the outer wall. Times of runs 2 and 3
are wall-clock times from the log (real-time factor close to 1). At shutdown (Ctrl+C after the run) the explorer process ended
with exit code -11 once; it had already finished its work.
Nav2 logged `Failed to get result for follow_path in node halt!` when the explorer replaced
a goal (seen in M5 as well).

**Result of series 3:** 3 of 3 explorations complete and returned to start (0.22–0.25 m,
goal tolerance 0.25 m), two layouts, two start poses in `turtlebot3_world`; Hector's error at
most 3.8 cm / 1.62°, no recoveries — with no odometry of any kind.

## Series 4 — M4 scripted navigation test on Hector, no odometry, 2026-11-17

Same setup as series 3 (Part 1 `odom:=none`, Part 3 `odom:=hector`, Part 4, RViz), no
exploration. `scripts/nav_goal_test.py <csv> --map-starts-at -2.0 -0.5` (new option: the M4
goals are world coordinates; Hector's map starts at the robot's start pose, so they are
shifted by (+2.0, +0.5)). Files: `nav_goal_test_world_hector_no_odom.csv` (+ `_trail.csv`),
pose error `pose_error_world_c1_nav_goal_test_no_odom.csv`.

| Goal | Expect | Result | Time | Distance to goal |
|---|---|---|---|---|
| between_pillars_SE | succeed | ✅ SUCCEEDED | 10.9 s | 0.24 m |
| east_side | succeed | ✅ SUCCEEDED | 8.0 s | 0.22 m |
| north_side | succeed | ✅ SUCCEEDED | 15.3 s | 0.24 m |
| west_side | succeed | ✅ SUCCEEDED | 14.8 s | 0.24 m |
| south_side | succeed | ✅ SUCCEEDED | 17.1 s | 0.24 m |
| inside_centre_pillar | fail | ✅ FAILED (15 recoveries) | 16.7 s | 1.97 m |
| return_to_start | succeed | ✅ SUCCEEDED | 14.5 s | 0.24 m |

**7/7.** Reachable goals 66.1 s in total (M4 run 12 with SLAM Toolbox and Gazebo odometry:
81.1 s); the goal inside the pillar was reported as failed after 16.7 s (run 12: 16.0 s).
Hector's error over the 14.6 m: at most 2.7 cm / 1.24°. Distances to the goal are measured
in Hector's map. One run.

