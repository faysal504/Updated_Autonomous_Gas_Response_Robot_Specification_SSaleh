# M5 Test Results — Frontier Exploration

Setup: Parts 1 (`gui:=false`), 3, 4, RViz (`layout:=navigation`) and Part 5; `turtlebot3_world`;
`frontier_exploration_ros2` v1.6.1 (D-008); VM with 8 GB RAM; fresh start for every run.
Results read from the `frontier_explorer`, `bt_navigator`, `controller_server`,
`planner_server` and `behavior_server` logs in `~/.ros/log/`; map completeness measured from
`/map` (unknown cells within 2.0 m of the arena centre).

| Run | Nav2 controller | Exploration | Goals | Recoveries | Return to start | Map |
|---|---|---|---|---|---|---|
| 1 (trial workspace, before integration) | DWB | ✅ `No more frontiers found` after 70 s | 18 sent: 4 reached, 14 replaced | 0 | ✅ 20 s, 0.24 m from start | complete: 144 unknown cells of 5026, all inside the nine pillars |
| 2 (Part 5 launch) | DWB | ❌ **stuck** after 30 s at (1.26, -0.64); stopped by hand after > 2 min | 8, then the same goal (0.83, -1.75) sent 28 times | none triggered | not reached | incomplete |
| 3 (Part 5 launch) | RotationShim + DWB | ✅ `No more frontiers found` after 50 s | 8 sent: 5 reached, 3 replaced | 0 | ✅ 22 s, 0.22 m from start | complete: 149 unknown cells of 5021, inside the pillars |

## Run 2 — why the robot was stuck

Measured live: linear speed 0, angular speed alternating between about -0.6 and +0.6 rad/s,
heading swinging between -140° and -160°, a pillar 0.38 m ahead between robot and goal.
Two causes together:

1. DWB stood in front of the pillar turning left and right without advancing (the same
   behaviour as in M4 world runs 6, 11 and 12).
2. The explorer re-sent the same goal about every 5 s. Each new goal restarts Nav2's progress
   timer (6 s), so the backup recovery never started.

Change made: `FollowPath` is now `nav2_rotation_shim_controller` wrapping DWB (rotate in
place to the path direction first). M4 scripted test repeated with it: 7/7
(`test_results/m4/nav_goal_test_world_run10.csv`, no hesitation, total time of the reachable
goals 65.8 s against 61.8 s in run 9).

Run 3 did not get stuck, but one clean run does not prove that cause 1 is gone, and cause 2
(re-sending defeats the recovery) is unchanged.

After run 3 the user sent manual goals in RViz; four of them were on pillars and Nav2
reported `Goal failed` for each (correct).

## Not tested yet

- A frontier that cannot be reached: navigation failure must not be reported as
  "exploration complete" (M5 criterion 2).
- A second layout (D-007).
- Repeated runs from other start poses.
