# M5.5 Test Results — Navigation to a Selected Goal in an Unknown Map

Milestone added by the user (decision D-010). Setup: Parts 1 (`gui:=false`), 3, 4 and RViz; no
exploration running; Nav2 with the rolling global costmap (20 m × 20 m) and the pure pursuit
controller; fresh start unless noted. Script: `scripts/goal_in_unknown_test.py`, which reads
the SLAM map before sending the goal and records what the robot knew about the goal cell.

| Run (file) | World, start | Goal | Goal cell before the run | Result | Time | Straight line / driven | Recoveries |
|---|---|---|---|---|---|---|---|
| 0 (no file, `ros2 action send_goal`) | `square_room_static`, (0, 0) | (1.8, 1.9) | not checked — probably already visible, **not counted** | `Goal succeeded` | 14 s | — | 0 |
| 1 (`square_room_goal1`) | `square_room_static`, continued from run 0 at (1.73, 1.68) | (-2.0, 0.1), behind the left inner wall | **unknown** | ✅ SUCCEEDED, 0.22 m from goal | 26.0 s | 4.06 m / 4.58 m | 0 |
| 2 (`world_goal1`) | `turtlebot3_world`, (-2.0, -0.5) | (1.8, 0.0), far side of the arena | **outside the map** | ✅ SUCCEEDED, 0.22 m from goal | 18.9 s | 3.83 m / 3.83 m | 0 |
| 3 (`closed_bay_unreachable1`) | `turtlebot3_world_closed_bay`, (-2.0, -0.5) | (0.0, 2.3), inside the closed bay (gap 0.25 m) | **outside the map** | ✅ FAILED as expected (`Goal failed`), robot stopped 0.72 m from the goal | 37.7 s | 3.44 m / 3.70 m | 15 |

Before the rolling costmap, the goal of run 2 was rejected at once (M5 run `run5_invalid`:
`failed to create plan`, goal outside the known map).

Run 1: the straight line is cut by the left inner wall; the robot passed above the end of
that wall and came down behind it. That wall was already on the map; only the space behind
it was unknown.

Run 3: the robot drove straight towards the bay (the wall was not known at the start),
reached the wall after 15 s and stopped 0.31 m from it. From then on the controller refused
to move (`RegulatedPurePursuitController detected collision ahead!` 105 times,
`Controller patience exceeded` 14 times); recoveries ran (back up, spin, wait, back up) and
Nav2 reported `Goal failed` 23 s after the robot had stopped. No contact (nearest LiDAR
return 0.31 m). Note: the **planner** never reported failure — it kept offering a path
towards the gap; the stop came from the controller's collision check.

## Regression checks with the rolling global costmap (2026-11-12)

| Check | Result | Before the change |
|---|---|---|
| M4 scripted test, `turtlebot3_world` (`test_results/m4/nav_goal_test_world_run12.csv`) | ✅ 7/7; reachable goals 81.1 s in total; goal inside the pillar `FAILED` after 16.0 s; return to start 0.22 m | run 11: 7/7, 80.1 s |
| Part 5 exploration, `square_room_static`, start (0, 0) | ✅ `No more frontiers found` after 100 s, 19 goals, no recoveries; returned to start 0.21 m; 257 of 8100 room cells unknown | M5 run 9: 75 s, 8 goals, 357 cells unknown |

## Manual goals by the user in RViz, `turtlebot3_world` (2026-11-12)

Fresh start at (-2.0, -0.5); goals clicked with "Nav2 Goal"; read from the `bt_navigator` log.
What the robot knew about each goal cell was not recorded (RViz clicks).

| # | From | Goal | Result | Time |
|---|---|---|---|---|
| 1 | (-2.00, -0.50) | (0.81, 0.55) | ✅ `Goal succeeded` | 15 s |
| 2 | (0.59, 0.54) | (1.63, 1.35) | ✅ `Goal succeeded` | 10 s |
| 3 | (1.63, 1.12) | (-1.56, -1.25) | not finished: Nav2 was shut down 28 s after the goal started (`Goal canceled`) | — |

No controller or planner errors and no recoveries in this session. The user judged the
behaviour correct.

## Not tested yet

- A way that looks open at the start and turns out to be blocked, **with another way
  around** (run 3 had no other way; run 1's wall was already known). This is M5.5
  criterion 2 and is still open.
- Repeats; goals farther than a few metres.

## Repeated with Hector SLAM and no odometry (2026-11-17)

All four M5.5 cases, including criterion 2 (blocked way found en route, another way around:
replanning recorded), passed with Hector SLAM and no odometry: `test_results/hector/README.md`
→ series 5.

