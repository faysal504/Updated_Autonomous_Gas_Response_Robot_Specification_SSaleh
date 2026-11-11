# M4 Test Results — Nav2 Goal Navigation

Setup: Parts 1, 3, 4 and RViz (`layout:=navigation`); navigating while mapping (SLAM Toolbox +
Nav2 official Humble params). Results read from `bt_navigator`, `controller_server`,
`planner_server` and `behavior_server` logs in `~/.ros/log/`.

## Run 1 — first click goal, `turtlebot3_world` (2026-10-29)

| From | To | Result | Time |
|---|---|---|---|
| (-2.00, -0.50) | (0.42, 0.04) between the pillars | ✅ succeeded | 13.7 s |

## Run 2 — manual click goals, `turtlebot3_house`, `gui:=false` (2026-10-29)

Start pose saved before any motion: `house_manual_start_pose.txt` (x -1.995, y -0.500, yaw 0.2°).

| # | From | To | Result | Time | Note |
|---|---|---|---|---|---|
| 1 | (-1.99, -0.50) | (-0.55, 1.04) | ❌ failed (reported) | 24 s | Goal outside the map known at that moment (`worldToMap failed`) — correct failure report |
| 2 | (-1.99, -0.50) | (-0.27, 2.12) | preempted | — | Replaced by the next click |
| 3 | (-2.15, -0.76) | (-0.48, -1.69) | ✅ succeeded | 11.9 s | |
| 4 | (-0.67, -1.56) | (1.08, 0.71) | ✅ succeeded | 19.8 s | |
| 5 | (1.04, 0.34) | (-0.07, 0.41) | ✅ succeeded | 4.3 s | |
| 6 | (0.16, 0.34) | (-2.65, 1.91) | ✅ succeeded | 16.0 s | |
| 7 | (-2.55, 1.70) | (-4.42, 3.44) | ✅ succeeded | 18.1 s | |
| 8 | (-4.34, 3.23) | (-6.35, 0.13) | ✅ succeeded | 21.4 s | |
| 9 | (-6.34, 0.35) | (-6.59, 5.02) | ✅ succeeded | 20.8 s | Ended in the top-left corner |
| 10–16 | (-6.65, 4.60) | seven further goals | ❌ no progress; cancelled | — | Robot physically stuck (see below) |

**7 consecutive goals succeeded across several rooms** (x from 1.08 to -6.6 m).
**Failure detection worked:** Nav2 never reported success for an unreachable goal or while
stuck (`Failed to make progress`, `No valid trajectories`, spin/backup recoveries failed,
`Goal failed`). The last goal was cancelled with
`ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"`.

**Robot stuck after goal 9:** pose (-6.55, 4.67) with **pitch 16.7°** — the robot had driven
up onto a low object the 2D LiDAR cannot see (scan plane ≈ 0.17 m high). Teleop could not free
it. Recorded as open item O-006.

Not yet tested in this run: goal inside a wall; return to the saved start pose.

## Run 3 — manual click goals, whole house (2026-10-29)

7 goals succeeded across the house (x -4.6 … 7.1, y -5.1 … 5.1); 2 goals failed with a correct
report (`failed to create plan` / `goal is off the global costmap`), one of them clicked on
the outer wall at (7.78, -2.81) — failed within 5 s. Many goals were preempted by new clicks.

Return to start then failed: the global costmap had closed the 0.7 m doorway between the
upper and lower parts of the house. Cause: the circular `robot_radius` 0.22 m inflated a single
noise cell inside the doorway so the whole gap became "inscribed" (O-007). Fixes applied in
`config/nav2_params.yaml`: real Waffle footprint polygon instead of the circle, and
`inflation_radius` 0.55 → 0.35 m.

A later session after these changes showed a SLAM failure (map → odom offset ≈ 1.2 m, robot
slightly tilted 1.5°/2.6°); that map was discarded (O-005, possibly linked to O-006).

## Run 4 — scripted goals through the doorway and return home, house (2026-10-29)

Fresh start; new footprint and inflation; goals sent with `ros2 action send_goal`; SLAM error
logged with `scripts/slam_error_monitor.py` (`slam_error_house_nav_run3.csv`).

| # | Goal | Result | Time | Note |
|---|---|---|---|---|
| 1 | (2.80, 0.30) | ❌ aborted (reported) | 23 s | Outside the map known at start (`worldToMap failed`) — correct |
| 2 | (0.15, -1.62) | ✅ succeeded | 25 s | |
| 3 | (1.10, -0.60) | ✅ succeeded | 14 s | In front of the doorway |
| 4 | (2.60, 0.40) | ✅ succeeded | 19 s | **Through the doorway** into the upper area |
| 5 | (1.20, 2.50) | ❌ aborted (reported) | 33 s | Off the known map — correct |
| 6 | **return to saved start (-1.998, -0.500)** | ✅ **succeeded** | 29 s | **Back through the doorway** |

Return-home accuracy: final pose on the map (-1.788, -0.588) — 0.23 m from the saved start
(goal tolerance 0.25 m); true pose (odom) (-1.732, -0.589) — 0.28 m from the true start;
heading 13° (tolerance 14°). SLAM error over 12.1 m: max 17.3 cm (early, in the large start
room), 5.6 cm at the end, heading max 0.6°.

## Runs 5–8 — scripted acceptance test, `turtlebot3_world` (2026-11-11)

Setup: Parts 1 (`gui:=false`), 3, 4 and RViz; VM with 8 GB RAM; fresh start for every run.
Script: `scripts/nav_goal_test.py` — five reachable goals around the pillars, one goal inside
the centre pillar (must fail), return to the saved start pose (-2.00, -0.50).
Files: `nav_goal_test_world_run<N>.csv` (results) and `..._trail.csv` (pose every 3 s, from
run 2 on). File numbers 1–4 correspond to runs 5–8 here.

| Run (file) | Nav2 settings changed before the run | Goals 1–5 | Goal in pillar | Return to start | Checks |
|---|---|---|---|---|---|
| 5 (run1, terminal output only) | — (footprint polygon, inflation 0.35) | 5/5 ✅, goal 5 took 109 s (3× `Failed to make progress`) | ❌ Nav2 logged **`Goal succeeded`** with the robot 0.36 m from the pillar centre | not run (script interrupted) | — |
| 6 (run2) | none; script now prints status, detects stuck, verifies distance | 5/5 ✅ in 9–14 s | timeout 120 s; robot stood 90 s before the first backup, then drove to the pillar: nearest LiDAR return **0.12 m** (body contact) | ❌ failed: robot spun against the pillar, map corrupted, `failed to create plan` | 6/7 |
| 7 (run3) | DWB critic `BaseObstacle` → `ObstacleFootprint` | 5/5 ✅, 0 recoveries | no contact (nearest 0.21 m) but robot trapped beside the pillar: `Trajectory Hits Obstacle`, spin/backup `Collision Ahead` | not run (Nav2 closed during goal 6) | 5/5 finished |
| 8 (run4) | planner `tolerance` 0.5 → 0.10 | 5/5 ✅ in 8–14 s, 0 recoveries, 0 stuck | ✅ **`Goal failed`** after 21 s (`failed to create plan`); robot stayed 1.94 m away | ✅ 12.6 s, 0.23 m from the start | **7/7** |

Findings:

- With `BaseObstacle` the controller checked only the robot centre; with the non-circular
  footprint the body could touch obstacles. `ObstacleFootprint` checks the whole outline.
- Planner `tolerance: 0.5` let Nav2 plan to a free spot near an unreachable goal and report
  success. With 0.10 the goal is rejected.
- Default recovery order (clear costmaps, spin, wait, back up) with a 10 s progress timeout
  meant the first backup came after ~90 s (run 6). Not changed yet.

Goals 1–5 succeeded in all four runs (20/20). The complete sequence passed once (run 8).

## Runs 9–10 — backup-first recovery, `turtlebot3_world` (2026-11-11)

Change before these runs: behaviour tree `behavior_trees/navigate_backup_first.xml` (recovery
order clear costmaps → back up 0.20 m at 0.10 m/s → spin → wait 3 s) and
`movement_time_allowance` 10 → 6 s. Same simulation session for both runs (map already built).

| Run (file) | Goals 1–5 | Goal in pillar | Return to start | Checks |
|---|---|---|---|---|
| 9 (`run5_invalid`) | **invalid run — script fault**: the script read the simulation clock before it had arrived, so goal 1 was cancelled at once (`TIMEOUT 321.8 s`); goal 2 (1.80, 0.00) was then outside the known map and Nav2 correctly reported `Goal failed`; goals 3–5 ✅ | ✅ `Goal failed`, 20.5 s | ✅ 18.1 s | not counted |
| 10 (run6) | 5/5 ✅ in 8–20 s; goal 5 had one `Failed to make progress` (19.9 s instead of ~14 s) | ✅ `Goal failed`, 16.5 s; robot stayed 1.97 m away | ✅ 11.2 s, 0.22 m from the start | **7/7** |

Recovery order confirmed in the `behavior_server` log: `Running backup` first (about 3 s
after the planner failed), then spin, then wait; each backup took 2–3 s. In run 6, with the
upstream order, the first backup came after about 90 s.

Not shown by these runs: a robot that is really stuck during a reachable goal and is freed by
the earlier backup (it did not get stuck). To watch: the single `Failed to make progress` in
run 10 goal 5 may be the shorter 6 s progress timeout triggering during a slow turn.

Script faults found and fixed on the way (`scripts/nav_goal_test.py`): pose wait and goal
timing used the simulation clock before it was received; the Nav2 readiness check could wait
forever for a lost service answer.

## Runs 11–13 — safety margin (`inflation_radius`) comparison, `turtlebot3_world` (2026-11-11)

User request: a smaller safety margin so narrow passes are used. Same simulation session as
runs 9–10; Nav2 restarted for each value. Each run's "start" is where the robot stood when
the script started (the end of the previous run), so the return goal differs slightly.

| Run (file) | `inflation_radius` | Goals 1–5 | Goal in pillar | Return to start | Checks |
|---|---|---|---|---|---|
| 10 (run6) | 0.35 | 5/5 ✅ | ✅ failed, 16.5 s | ✅ 11.2 s, 0 recoveries | 7/7 |
| 11 (run7) | 0.28 | 5/5 ✅, 0 recoveries | ✅ failed, 16.0 s | ✅ 23.7 s, 2 recoveries; stood ~12 s at (-0.73, -1.40) | 7/7 |
| 12 (run8) | 0.28 | 5/5 ✅, 0 recoveries | ✅ failed, 17.2 s | ✅ 42.0 s, 5 recoveries; stood twice near the same pillar | 7/7 |
| 13 (run9) | 0.35 | 5/5 ✅, 0 recoveries | ✅ failed, 16.7 s | ✅ 8.7 s, 0 recoveries | 7/7 |

With 0.28 the controller log showed `No valid trajectories` /
`ObstacleFootprint/Trajectory Hits Obstacle` near the south-west pillar: the planned path ran
so close to the pillar that the rectangular footprint could not turn along it. No contact
(nearest LiDAR return 0.21 m); the backup-first recovery freed the robot each time.
With 0.35 the return was clean in runs 8, 10 and 13.

**Decision: keep `inflation_radius` 0.35 m.** Small sample (two runs with 0.28) and the
return start point varied, but the direction is consistent and the log explains it.

## M4 summary (2026-11-11)

Final Nav2 settings (`config/nav2_params.yaml`, `behavior_trees/navigate_backup_first.xml`):
Waffle footprint polygon, `inflation_radius` 0.35 m, DWB critic `ObstacleFootprint`, planner
`tolerance` 0.10 m, recovery order clear → back up → spin → wait, progress timeout 6 s.

With these settings the scripted test passed 7/7 in runs 10 and 13 (and in run 8 before the
recovery change). The house results (runs 2–4) were recorded with earlier settings and were
not repeated (D-007).
