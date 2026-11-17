# Test Results with the Full RPLIDAR C1 Specification — M5.7

Decision D-013: Hector alone (`map_size` 1024), simulated LiDAR = full C1 specification
(0.05–12 m, 10 Hz, 500 samples, 0.72°, σ 0.015 m), raw scan on `/scan_raw`, `scan_body_filter`
drops readings within 0.25 m and publishes `/scan`.

Setup for every run (2026-11-17): Part 1 `gui:=false odom:=none` (default `lidar:=c1`, 12 m),
Part 3 `3_slam_hector.launch.py odom:=hector`, Part 4 Nav2 (unchanged settings), RViz
(navigation layout), fresh start. Pose error: `scripts/slam_compare_monitor.py` (Hector's pose
and Nav2's `map` pose against the true pose `/odom_ground_truth`).

Filter check before the runs (robot standing at the start, 8 s): `/scan_raw` had false short
readings (up to 0.235 m) in 41–54 of 55–73 scans in `square_room_static` and `turtlebot3_world`;
`/scan` had none. `big_building`: none in either.

| Test (files) | World, start | Result | Max pose error (Hector) | Notes |
|---|---|---|---|---|
| M4 scripted test (`m4_world*`) | `turtlebot3_world`, (-2.0, -0.5) | ✅ 7/7 | 4.5 cm / 0.96° over 14.6 m | five goals 69.3 s in total (one recovery on `south_side`); goal inside the pillar `FAILED` after 15.9 s; return to start 0.22 m |
| Exploration (`explore_room*`, `map_explore_room.png`) | `square_room_static`, (0, 0) | ✅ `No more frontiers found` after 64 s, 18 frontier goals; returned to start 15 s later, 0.22 m from the true start | 3.1 cm / 1.11° over 11.2 m | |
| Exploration (`explore_world*`, `map_explore_world.png`) | `turtlebot3_world`, (-2.0, -0.5) | ✅ `No more frontiers found` after 25 s, 6 frontier goals; returned to start 27 s later, 0.23 m from the true start | 3.4 cm / 1.10° over 7.7 m | with 12 m most of the arena is seen from the start |
| Big-building tour (`tour_building*`, `map_tour_building.png`) | `big_building`, (-10, 0) | ✅ 10/10 legs | 7.3 cm / 1.08° over 63.3 m; back at the start 2.1 cm | map: floor 100 % free, 0 % unknown; all 5 006 wall cells within 0.10 m of the true walls (mean 1.3 cm) |
| M5.5 blocked way (`blocked_way*`, `map_blocked_way.png`) | `square_room_static`, (-1.8, 0.1) → goal (1.9, 2.0) | ✅ SUCCEEDED, 26.4 s, 0.23 m from the goal | 4.5 cm / 0.75° | goal cell unknown before the run; Nav2's first 8 plans (6.2 s) crossed the hidden wall 4, then all went round it (`blocked_way_plans.csv`); 3 recoveries counted near the pocket entrance |

Times are wall-clock times from the logs (real-time factor close to 1), except the M4 and goal
tests (simulation time).

**Result:** with the full C1 range and the body filter, every test passed: navigation (M4),
exploration in two layouts with return to start, the 63 m big-building tour, and the M5.5
blocked-way case — all with no odometry, Hector's error at most 7.3 cm.

Limits: one run per test; scan rate fixed at 10 Hz (the C1 may run at 8 Hz); 6 m range on
black surfaces not simulated.
