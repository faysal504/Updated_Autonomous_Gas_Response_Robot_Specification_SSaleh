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
| 4 (start (1.8, 0.5), east side) | RotationShim + DWB | ✅ `No more frontiers found` after 54 s | 12 sent: 1 reached, 11 replaced | 0 | ✅ 14 s, 0.22 m from start | complete: 147 unknown cells of 5023, inside the pillars |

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

Runs 3 and 4 did not get stuck. In run 4 the controller briefly reported
`No valid trajectories` (at 19 s and 47 s) and once `Failed to make progress` (46 s); each time
the explorer replaced the goal within a few seconds and the robot moved on. Two clean runs
after the change are encouraging, not proof; cause 2 (re-sending defeats the recovery) is
unchanged.

After run 3 the user sent manual goals in RViz; four of them were on pillars and Nav2
reported `Goal failed` for each (correct).

## Runs 5–6 — unreachable area, `turtlebot3_world_closed_bay` (2026-11-12)

World: `worlds/turtlebot3_world_closed_bay.world` = `turtlebot3_world` plus a wall at y = 2.05
that closes the top bay, with a gap at x = 0 too narrow for the robot (0.31 m wide).
RotationShim + DWB. Start (-2.0, -0.5).

| Run | Gap | Exploration | Bay | Nav2 failures during exploration | Return to start |
|---|---|---|---|---|---|
| 5 | 0.10 m | ✅ `No more frontiers found` after 44 s, 10 goals | never targeted: the frontier behind the slit was one cell wide (15 free cells) and was filtered out (`min_frontier_size_cells` 5); 414 cells left unknown | none | ✅ 12 s |
| 6 | 0.25 m | ✅ `No more frontiers found` after 58 s, 13 goals | targeted 4 times from 44 s (goal (0.17, 2.30) inside the bay, frontier size 5); the robot drove to the gap, then the explorer dropped the frontier by itself; 357 cells left unknown | none (no planner failure, no `Goal failed`) | ✅ but 45 s: the robot stood about 25 s in front of the gap (4× `Failed to make progress`), freed by the backup recovery; 0.24 m from start |

A first attempt at run 5 showed no map at all: the world path had a typing error, and Gazebo
silently opened an empty world. `1_simulation.launch.py` now accepts a world name
(`world:=turtlebot3_world_closed_bay`) and stops with an error if the file does not exist.

Reading of the result:

- The outcome is correct in both runs: everything reachable was explored, the unreachable bay
  was left, the robot returned to the start.
- **M5 criterion 2 is still not exercised**: no navigation failure happened while frontiers
  remained, so these runs do not show what the explorer reports when Nav2 fails.
- Recovery timing: with the current tree the backup came after four progress failures
  (about 25 s), because each failure first retries after clearing costmaps.

## Run 7 — Nav2 stopped during exploration, `turtlebot3_world` (2026-11-12)

Fault injected on purpose: Part 4 (Nav2) stopped with `Ctrl+C` 25 s after exploration began,
with the map still incomplete. Explorer log from that moment:

| Time | Explorer message |
|---|---|
| 0–20 s | 5 frontier goals sent, 4 reached |
| 25 s | `frontier finished with status STATUS_ABORTED (6)` and `Frontier goal was rejected` |
| 36–76 s | `Action 'navigate_to_pose' not ready yet, waiting...` every 5 s |

In the 50 s observed after the failure the explorer did **not** print
`No more frontiers found`, did not publish the completion event and did not start a return to
start. ✅ Navigation failure was reported as a navigation failure, not as exploration complete.

Limits: one run; the failure was a complete Nav2 stop. A single frontier that Nav2 aborts
while Nav2 keeps running was not produced (in runs 5–6 the explorer dropped the unreachable
frontier before Nav2 failed). Restarting Nav2 afterwards was not tested.

## Runs 8–9 — second layout `square_room_static`; controller changed to pure pursuit (2026-11-12)

World: `worlds/square_room_static.world` = `turtlebot3_dqn_stage4` without its two moving
obstacles: a 4.85 m square room with seven inner walls (corners, alcoves, dead ends).
Start (0.0, 0.0).

| Run | Nav2 controller | Exploration | Goals | Return to start | Map |
|---|---|---|---|---|---|
| 8 | RotationShim + DWB | ❌ **stood still** from 10 s at (1.63, 1.43); stopped by hand after > 2 min | same goal re-sent about every 5 s (30 sends) | not reached | incomplete |
| 9 | Regulated Pure Pursuit | ✅ `No more frontiers found` after 75 s | 8 sent: 2 reached, 6 replaced | ✅ 13 s, 0.21 m from start | 357 of 8100 cells inside the room unknown (4.4 %): wall interiors plus a few small pockets (largest about 0.6 × 0.4 m north of the top inner wall, and the far corner behind the bottom-left wall) |

Run 8, measured live: the robot was level and free (nearest wall 0.39 m; the user saw free
space around it in Gazebo); the plan was steady (first direction -83°); heading stayed
between -159° and -171°; linear speed 0; the angular command changed sign about once per
second. Reading: the shim turned the robot towards the path and DWB turned it back. The
explorer's 5 s re-sending kept restarting Nav2's progress timer, so no recovery ran.

Change made: DWB replaced by `nav2_regulated_pure_pursuit_controller` (rotate in place to the
path, then follow it). M4 scripted test repeated with it: 7/7
(`test_results/m4/nav_goal_test_world_run11.csv`), total time of the reachable goals 80.1 s
(DWB: 61.8 s) — about 25 % slower.

Run 9 passed the place where run 8 stood still. One `Failed to make progress` in the
controller log, no recovery needed.

An earlier attempt at run 8 showed a tilted, spinning robot: a Gazebo server left over from
run 7 was still running (the new one could not start), and its robot had kept the last
velocity command after Nav2 was stopped and driven onto the arena wall. In simulation nothing
stops the wheels when the commander disappears; on the real robot this is the job of the
Arduino watchdog (specification 9.2).

## Run 10 — `turtlebot3_world` with the pure pursuit controller (2026-11-12)

| Run | Exploration | Goals | Recoveries | Return to start | Map |
|---|---|---|---|---|---|
| 10 | ✅ `No more frontiers found` after 70 s | 16 sent: 2 reached, 14 replaced | 0 | ✅ 24 s, 0.24 m from start | complete: 161 unknown cells of 5018, inside the pillars |

The controller logged `RegulatedPurePursuitController detected collision ahead!` 46 times:
near the pillars it stopped for a moment instead of driving on, and continued with the next
plan or goal. No stand-still, no recovery behaviour.

A first attempt showed map and robot but no motion: Parts 1, 3, 4 and 5 had been started
within 16 s of each other, Nav2's lifecycle manager lost an answer while the PC was busy
(`failed to send response to /controller_server/change_state`) and never reached
`Managed nodes are active`. Restarting Part 4 and waiting for that line fixed it.

## M5 summary (2026-11-12)

Final configuration: `frontier_exploration_ros2` v1.6.1 (D-008) with
`config/exploration_params.yaml`; Nav2 with the Regulated Pure Pursuit controller (D-009).

| Criterion | Evidence with the final configuration | Earlier evidence |
|---|---|---|
| Explores multiple static maps | `turtlebot3_world` run 10; `square_room_static` run 9 | `turtlebot3_world` runs 1, 3, 4; `turtlebot3_world_closed_bay` runs 5–6 |
| Does not confuse navigation failure with frontier exhaustion | — (not repeated with the final controller; the behaviour is the explorer's, not the controller's) | Nav2 stopped: run 7; unreachable bay: runs 5–6 |
| Returns home when frontiers are exhausted | runs 9 and 10 (0.21 m and 0.24 m) | runs 1, 3, 4, 5, 6 |

Runs that did not complete: 2 and 8 (robot stood turning in place with DWB), both before the
controller change.

## Not tested yet


- A single frontier goal aborted by Nav2 while Nav2 keeps running; restart of Nav2 after a stop.
- A second layout (D-007).
- Repeated runs from other start poses.
