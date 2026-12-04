# Test Results — M5.9: the project's own robot (`robot:=gas_robot`)

Decision D-015. Every run: Part 1 `robot:=gas_robot odom:=none` (C1 LiDAR 12 m,
`scan_body_filter` with the robot outline + 0.03 m and the arm-base sector 150–210°,
`config/gas_robot.yaml`), Part 3 Hector `odom:=hector`, fresh start; Part 4
`4_navigation.launch.py robot:=gas_robot` (footprint from `config/gas_robot.yaml`,
inflation 0.50 m) where Nav2 is used. Gazebo window and RViz open. Pose error:
`scripts/hector_error_monitor.py` (`*_hector_error.csv`). Tilt: max roll/pitch of the true pose
(`/odom_ground_truth`); tilt > 3° counts as a contact. Criterion for Hector: < 10 cm, < 5°.
Date: 2026-11-26.

## 1. Hector alone (stage C) — `turtlebot3_world`, start (-2.0, -0.5)

`scripts/wander_drive.py 180 0.26 0.5 <seed> gas_robot` (new mode: checks the room around the
whole outline; turns in place only with 0.47 m free around the centre, otherwise backs up).

| File | Distance | Max position error | Max heading error | Max tilt | Result |
|---|---|---|---|---|---|
| `hector_world_shape_seed1.csv` | 22.1 m | 6.0 cm | 1.10° | 0.34° | ✅ |
| `hector_world_shape_seed2.csv` | 21.6 m | 5.9 cm | 1.11° | 0.34° | ✅ |

Before the new mode (Waffle logic, LiDAR distances only) two runs failed by **contact**: seed 1
touched an obstacle at 209 s (tilt 20.7°, error 12–20 cm for 1 s, then 3 cm again); seed 2 got
stuck near a pillar and the pose was lost (60 cm, 20°). Without contact the error was ≤ 4.9 cm.
The CSV files of these two runs were deleted by mistake; the numbers are from the session log.

## 2. Body filter by outline

With the 0.25 m circle the front-mounted LiDAR hid obstacles up to 0.22 m in front of the robot.
Measured in `turtlebot3_world` while wandering (120 s, about 1200 scans of `/scan_raw`): readings
outside the outline closer than 0.15 m to the LiDAR — **1** (1 cm outside the outline, removed
by the 0.03 m margin); all other false short readings lay inside the outline. Readings at
0.15–0.30 m outside the outline were real walls next to the robot.

## 3. M4 scripted test (stage D) — `m4_run1*.csv`

`scripts/nav_goal_test.py ... --map-starts-at -2.0 -0.5`: **7/7** (four goals around the
pillars, goal inside a pillar reported as failed, return to start 0.20 m). Hector 2.4 cm /
1.03° over 15.3 m; tilt 0.34°.

## 4. Exploration (Part 5)

| File / map | World, start | Exploration | Back at start (true) | Distance | Hector max | Tilt |
|---|---|---|---|---|---|---|
| `explore_world_start1.csv`, `map_explore_world_start1.png` | `turtlebot3_world`, (-2.0, -0.5) | `No more frontiers found`, `Returned to start pose` after 72 s | 0.23 m | 6.4 m | 2.7 cm / 1.09° | 0.35° |
| `explore_world_start2.csv`, `map_explore_world_start2.png` | `turtlebot3_world`, (0.5, 1.6) | same, 52 s | 0.27 m | 7.3 m | 3.1 cm / 0.71° | 0.34° |
| `explore_square_room.csv`, `map_explore_square_room.png` | `square_room_static`, (0, 0) | same, 102 s | 0.04 m | 10.4 m | 3.7 cm / 1.23° | 0.34° |

Maps complete: hexagon and nine pillars; the room and its seven inner walls. One backup
recovery in run 1. Times are wall-clock times.

## 5. M5.5 — goal in unknown space (`m55_*`)

| Run | World, start | Goal (world) | Result | Time | Straight / driven | Hector max |
|---|---|---|---|---|---|---|
| `room_unknown` | `square_room_static`, (0, 0) | (-2.0, 0.1) behind a wall | ✅ SUCCEEDED, 0.22 m | 31.6 s | 2.00 / 3.29 m | 4.4 cm |
| `world_far` | `turtlebot3_world`, (-2.0, -0.5) | (1.8, 0.0) | ✅ SUCCEEDED, 0.18 m | 41.0 s | 3.83 / 5.84 m | 2.8 cm |
| `bay_unreachable` | `turtlebot3_world_closed_bay`, (-2.0, -0.5) | (0.0, 2.3) in the closed bay | ✅ FAILED as expected | 20.7 s | 3.44 / 1.93 m | 1.9 cm |
| `blocked_way` | `square_room_static`, (-1.8, 0.1) | (1.9, 2.0) in the pocket | ❌ FAILED, stuck at the pocket entrance (`Starting point in lethal space`) | 47.1 s | 4.17 / 4.70 m | 3.5 cm |
| `blocked_way_run2` | same | same | ❌ FAILED 0.22 m from the goal: could not turn in place to the goal heading in the pocket | 55.6 s | 4.16 / 5.63 m | 3.9 cm |

No contact in any run (tilt ≤ 0.35°). The far goal took a longer way than the Waffle (5.84 m vs
3.85 m, 41 s vs 18 s): the robot goes round the pillars instead of between them. The robot
needs 0.92 m to turn in place (0.41 m radius + padding), more than the pocket offers near the
goal. Open question to the user: count "position reached, heading not reachable" as success?

## 6. M5.8 scenarios with moving chairs — `turtlebot3_house_closed`, start (-4.0, 4.0)

| Scenario (files) | Legs | Map check | Hector max | Tilt | Notes |
|---|---|---|---|---|---|
| `house_room_chairs.yaml` (`house_room_chairs*.csv`) | **8/8** | **5/5** | 4.7 cm / 0.60° over 26.2 m | 0.34° | closest chair 0.56 m (centres); Waffle: 8/8, 5/5, 5.6 cm |
| `house_chairs.yaml` (`house_chairs*.csv`) | 3/6 | 4/4 | **15.8 cm** / 1.75° over 49 m | 0.70° | leg 4 (chair at the corridor exit, 0.48 m gap) failed after 83 s; legs 5–6 failed at once, robot wedged (`Starting point in lethal space` 15 times) |

In `house_chairs` Hector's error stayed below 10 cm (max 9.85 cm) for the first 19 m and went
over it during leg 2 at the corridor exit near (-1.0, 0.7), then reached 15.8 cm near the start.
Not explained yet; candidate: fewer real readings on the right side (Gazebo false readings
removed by the filter, D-015 option 3). With the Waffle this scenario had 5.5 cm.

Open (as M5.8 criteria 2, 4, 5): slow blocked-way detection, wedging after the tight chair,
no localization guard.

## How to repeat

Chair scenarios (both start at (-4.0, 4.0)), one terminal each, fresh start for each scenario:

```bash
ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=turtlebot3_house_closed x_pose:=-4.0 y_pose:=4.0
ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector
ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot
ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation
python3 scripts/hector_error_monitor.py test_results/gas_robot/<name>_hector_error.csv   # optional
python3 scripts/dynamic_obstacles_test.py scripts/scenarios/house_room_chairs.yaml test_results/gas_robot/<name>.csv
#   or scripts/scenarios/house_chairs.yaml
```
