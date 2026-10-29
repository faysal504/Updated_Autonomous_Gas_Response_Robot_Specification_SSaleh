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
