# Changelog

## 2026-10-28 — M0 repository setup

- Added specification v1.0 (PDF) under `docs/specification/`.
- Added `README.md`, `.gitignore`, `PROJECT_STATUS.md`, `DECISIONS.md`, `CHANGELOG.md`,
  and `docs/MASTER_PROMPT.md`.
- Recorded decisions D-001 to D-003 and open items O-001 to O-003.

## 2026-10-28 — M0 complete

- M0 merged into `main` (faysal504/Updated_Autonomous_Gas_Response_Robot_Specification_SSaleh#1). `PROJECT_STATUS.md` moved to M1.

## 2026-10-28 — M1 development environment complete

- Installed Gazebo Classic 11.10.2 (`ros-humble-gazebo-ros-pkgs`) and TurtleBot3
  (`ros-humble-turtlebot3`, `ros-humble-turtlebot3-simulations`) from apt on the VMware PC.
- Added `docs/development_environment.md`: versions, install commands, verification results,
  known first-launch spawn timeout.
- Recorded decision D-004 (Gazebo Classic 11, apt binaries); narrowed open item O-003.
- `PROJECT_STATUS.md` marks M1 complete and moves to M2.

## 2026-10-28 — M2 simulation platform complete

- Added `docs/simulation_guide.md`: launch/RViz/teleop commands, topic rates and frames,
  TF tree, simulation-vs-hardware differences.
- Spawn repeatability confirmed (3/3); updated the known-issue note in
  `docs/development_environment.md`.
- `PROJECT_STATUS.md` marks M2 complete and moves to M3.

## 2026-10-28 — Workspace and `gas_robot_bringup` package

- The repository is now the ROS 2 workspace (`src/`); build with `colcon build --symlink-install`.
- Added `gas_robot_bringup` with one launch file per part, for testing and presentation:
  `1_simulation.launch.py` (world/start-pose arguments, waffle model set automatically,
  120 s spawn timeout) and `2_rviz.launch.py` (project-owned `rviz/simulation.rviz`, sim time).
- Added part guides in `src/gas_robot_bringup/docs/` (simulation, RViz, teleop).
- Tested by the user: both parts start in sequence; custom start pose works.

## 2026-10-28 — Recovery guide

- Added `docs/recovery.md`: resume prompt for a new session, full rebuild of the PC (locale,
  ROS 2 apt source, Humble, project packages, clone, build, shell and Git setup).
- Recorded D-005 (SLAM Toolbox, no IMU) and O-004 (odometry without encoders or IMU).
- README links all guides.

## 2026-10-29 — M3 complete; M4 started (first Nav2 goal)

- Part 3 (SLAM Toolbox): `3_slam.launch.py`, `config/slam_toolbox_mapping.yaml`, `rviz/slam.rviz`.
- `scripts/slam_error_monitor.py` measures SLAM error against ground-truth simulated odometry;
  results in `test_results/m3/` (world 2.8 cm, house indoor 5.4 cm max).
- Reference maps saved in `maps/reference/` (world, house).
- Part 4 (Nav2): `4_navigation.launch.py`, `config/nav2_params.yaml` (official Humble, D-006),
  `rviz/navigation.rviz`. First click-goal navigation with obstacle avoidance succeeded.
- `1_simulation.launch.py`: `gui:=false` option (no Gazebo window, lighter on the PC).
- `2_rviz.launch.py`: `layout:=simulation|slam|navigation`.
- Guides `3_slam.md`, `4_navigation.md`; decisions D-006, open item O-005; M3 marked complete.

## 2026-10-29 — M4 house tests, Nav2 footprint/inflation tuning

- Added `scripts/nav_goal_test.py` (repeated goals, failure check, return home).
- House click-goal runs recorded in `test_results/m4/README.md`: 7 consecutive goals succeeded;
  failures (off-map goals, goal on a wall, stuck robot) reported correctly by Nav2.
- Robot got stuck on a low object the 2D LiDAR cannot see (open item O-006).
- `config/nav2_params.yaml`: `robot_radius` 0.22 → real Waffle footprint polygon;
  `inflation_radius` 0.55 → 0.35 m, after the global costmap closed a 0.7 m doorway (O-007).
- Return to the saved start pose through the doorway succeeded (0.23 m from start; Run 4).

## 2026-11-11 — Status records brought up to date

- `PROJECT_STATUS.md`: M4 criteria updated from the recorded runs; remaining item is repeated
  goals in `turtlebot3_world`.
- `DECISIONS.md`: added open items O-006 and O-007.
- Recorded D-007: `turtlebot3_house` is no longer used; remaining tests use `turtlebot3_world`.
- `docs/development_environment.md`: VM RAM is now 8 GB (changed by the user); SLAM Toolbox
  2.6.10 listed as installed.

## 2026-11-11 — M4 scripted test in `turtlebot3_world`; controller and planner fixes

- `scripts/nav_goal_test.py`: status line every 3 s, STUCK detection, pose trail CSV, results
  saved after every goal, Ctrl+C cancels the goal, Nav2 "success" verified by distance.
- `config/nav2_params.yaml`: DWB critic `BaseObstacle` → `ObstacleFootprint`; planner
  `tolerance` 0.5 → 0.10.
- Four runs recorded in `test_results/m4/` (README runs 5–8); the last passed 7/7.

## 2026-11-11 — Backup-first recovery

- Added `behavior_trees/navigate_backup_first.xml` (recovery order: clear costmaps, back up,
  spin, wait); `4_navigation.launch.py` loads it (option `bt_xml:=...`); installed by CMake.
- `config/nav2_params.yaml`: `movement_time_allowance` 10 → 6 s.
- `scripts/nav_goal_test.py`: fixed start-up faults (simulation clock not yet received;
  readiness check without timeout).
- Runs 9–10 recorded in `test_results/m4/README.md`; run 10 passed 7/7.

## 2026-11-11 — M4 criteria passed

- `inflation_radius` 0.28 m tried and rejected (runs 11–12); 0.35 m kept, confirmed by run 13.
- `test_results/m4/README.md`: runs 11–13 and the M4 summary of final Nav2 settings.
- `PROJECT_STATUS.md`: all M4 criteria checked; next step is M5 (frontier exploration).

## 2026-11-11 — M4 complete; M5 started

- M4 merged into `main` (faysal504/Updated_Autonomous_Gas_Response_Robot_Specification_SSaleh#5).
- `PROJECT_STATUS.md` moved to M5 (frontier exploration); branch `m5-frontier-exploration`.

## 2026-11-11 — Part 5 (frontier exploration) added

- Decision D-008: `frontier_exploration_ros2` v1.6.1, pinned in `dependencies.repos`, fetched
  into `src/third_party/` (git-ignored) by `scripts/get_dependencies.sh`.
- `gas_robot_bringup`: `5_exploration.launch.py`, `config/exploration_params.yaml`, guide
  `docs/5_exploration.md`; `package.xml` depends on the exploration package.
- `docs/recovery.md`: fetch step before the build. O-003 narrowed.

## 2026-11-12 — Rotation shim controller; first exploration results

- `config/nav2_params.yaml`: `FollowPath` = `nav2_rotation_shim_controller` wrapping DWB.
- M4 scripted test repeated with it (run 10): 7/7.
- `test_results/m5/README.md`: exploration runs 1–3 (two complete, one stuck before the
  controller change).

## 2026-11-12 — M5 tests: unreachable area and Nav2 failure

- Added `worlds/turtlebot3_world_closed_bay.world` (arena with a closed-off bay).
- `1_simulation.launch.py`: `world:=` accepts a name; the launch stops with an error if the
  world file does not exist (Gazebo otherwise opens an empty world silently).
- Runs 4–7 recorded in `test_results/m5/README.md`; M5 criteria 2 and 3 checked.

## 2026-11-12 — Pure pursuit controller (D-009); second layout

- `config/nav2_params.yaml`: `FollowPath` = Regulated Pure Pursuit (DWB and the rotation shim
  removed). Decision D-009. M4 scripted test run 11: 7/7.
- Added `worlds/square_room_static.world` (second layout, static copy of
  `turtlebot3_dqn_stage4`).
- M5 runs 8–9 recorded: stood still with RotationShim + DWB, completed with pure pursuit.

## 2026-11-12 — M5 criteria passed

- Exploration run 10 (`turtlebot3_world`, pure pursuit controller) recorded; M5 summary added
  to `test_results/m5/README.md`.
- `PROJECT_STATUS.md`: all M5 criteria checked; next step is M6 (mission mock integration).

## 2026-11-12 — M5 complete; M5.5 started

- M5 merged into `main` (faysal504/Updated_Autonomous_Gas_Response_Robot_Specification_SSaleh#6).
- New milestone M5.5 (decision D-010): navigation to a selected goal in an unknown map.
- `config/nav2_params.yaml`: global costmap is a rolling window (20 m × 20 m).

## 2026-11-12 — M5.5 tests

- Added `scripts/goal_in_unknown_test.py` (records what the robot knew about the goal cell,
  result, time, distance driven).
- `test_results/m5.5/README.md`: goals in unknown space reached in two layouts; unreachable
  goal reported as failed; M4 scripted test (run 12) and exploration still pass.
- Open: a blocked way discovered en route with another way around (criterion 2).

## 2026-11-17 — M5.6: Hector SLAM and simulated RPLIDAR C1

- Decision D-011 (user): Hector SLAM, unofficial Humble port pinned in `dependencies.repos`
  (TurtleBot-programming/hector_slam_humble `2ede869`); `scripts/get_dependencies.sh` builds
  only `hector_mapping` and its three dependencies. New Part 3 alternative
  `3_slam_hector.launch.py`, `config/hector_mapping.yaml`, guide `docs/3_slam_hector.md`.
- Decision D-012: `models/turtlebot3_waffle_c1` (Waffle with an RPLIDAR C1-like LiDAR), option
  `lidar:=c1|lds` in `1_simulation.launch.py` (default `c1`).
- Added `scripts/wander_drive.py` (self-driving robot for SLAM tests, set turn speed, seed).
- `test_results/hector/README.md`: LDS runs A/B; C1 turn-speed sweep — passes up to 1.0 rad/s,
  fails at 1.25 and 1.5 rad/s.
- Stage B: `1_simulation.launch.py odom:=none` (no odometry TF from Gazebo, true pose on
  `/odom_ground_truth`); `3_slam_hector.launch.py odom:=hector` with the new node
  `nodes/hector_odometry.py` (TF `odom → base_footprint` and `/odom` from Hector);
  `scripts/hector_error_monitor.py`. Exploration with Nav2 and no odometry: complete, returned
  to start, max error 2.8 cm / 0.92°.- Two more explorations without odometry (`turtlebot3_world` from (0.5, 1.6),
  `square_room_static`): both complete and returned to start; max error 3.8 cm / 1.62°.
  `hector_error_monitor.py` now stops cleanly on Ctrl+C.- `scripts/nav_goal_test.py --map-starts-at <x> <y>` shifts the world-coordinate goals into
  Hector's map. M4 scripted test with Hector and no odometry: 7/7.- M5.5 tests repeated with Hector and no odometry: all passed, including criterion 2 (blocked
  way discovered en route, another way around), with Nav2's replanning recorded by the new
  `scripts/plan_crossing_logger.py`. `goal_in_unknown_test.py --map-starts-at`. The
  `hector_odometry` node exits quietly on shutdown.

## 2026-11-17 — M5.5 and M5.6 complete

- Accepted by the user. `PROJECT_STATUS.md`: M5.5 and M5.6 moved to completed milestones; the
  current milestone is M6 (mission mock integration).

## 2026-11-17 — M5.7: big building and the full RPLIDAR C1 specification

- New world `worlds/big_building.world` (24 m × 16 m, ring corridor). New tools:
  `scripts/waypoint_tour.py`, `scripts/slam_compare_monitor.py`, `scripts/map_quality.py`.
- Experiment `3_slam_combined.launch.py` (Hector odometry + SLAM Toolbox): worse than Hector
  alone in the big building; not used. Decision D-013: Hector alone, `map_size` 1024.
- Simulated C1 now 0.05–12 m (model housing radius = C1 size); `1_simulation.launch.py`
  option `lidar_max_range`; the C1 model publishes `/scan_raw` and the new node
  `nodes/scan_body_filter.py` (0.25 m) publishes `/scan`. Exploration
  `goal_preemption_lidar_range_m` back to 12.0.
- Tests with the full C1 specification and no odometry: M4 7/7, two explorations, big-building
  tour 10/10 (max 7.3 cm), M5.5 blocked way — `test_results/c1_spec/README.md`.

## 2026-11-17 — M5.8: house with moving chairs (in progress)

- `worlds/turtlebot3_house_closed.world` (courtyard opening closed), `models/test_chair`.
- Tests: `scripts/new_obstacle_return_test.py`, `scripts/dynamic_obstacles_test.py` with
  `scripts/scenarios/house_chairs.yaml` and `house_room_chairs.yaml`, `scripts/plan_timing.py`.
- Nav2 (`config/nav2_params.yaml`): Smac Lattice planner; global costmap = whole SLAM map;
  footprint_padding 0.05; turning 0.5 rad/s; `navigate_backup_first.xml` 3 recovery rounds.
- Hector: `patches/hector_slam_logodds_clamp.patch` (log-odds ±3.5, applied by
  `scripts/get_dependencies.sh`); `map_update_distance_thresh` 0.2 m.
- Decision D-014 (blocked-way criteria). Chairs in one room: 8/8 legs, map 5/5 correct.
  Open: gap narrower than the robot, blocked-way time, localization guard.

## 2026-11-26 — M5.9: the project's own robot from SolidWorks (in progress)

- `models/gas_robot/` (SDF, mesh) and `urdf/gas_robot.urdf`: one rigid body, RPLIDAR C1 at the
  front, SO-101 arm fixed; frames `base_footprint`, `base_link`, `base_scan`,
  `left_track_link`, `right_track_link`; drive on the two track frames (0.241 m apart).
- Part 1: option `robot:=gas_robot` (own `robot_state_publisher`, `GAZEBO_MODEL_PATH`); the
  `odom:=none` patch now finds any diff-drive plugin.
- `scan_body_filter`: new parameter `blocked_sector_deg` (`[150, 210]` for `gas_robot`).
- `scripts/cad/step_to_stl.py`: STEP assembly → light STL in the robot frame.
- RViz `simulation.rviz`, `slam.rviz`: `/scan` subscribed as Best Effort (was Reliable, so RViz
  showed no filtered scan).
- Decision D-015. M5.8 work in progress stays on its branch (`wedge_escape.py`, stuck-chair
  scenario).

## 2026-11-26 — M5.9: Nav2 and tests with the project robot

- `config/gas_robot.yaml`: the robot outline and LiDAR position (one place for the shape).
- `scan_body_filter`: `footprint`, `lidar_xy`, `footprint_margin` (remove readings inside the
  outline); used for `gas_robot` instead of the 0.25 m circle.
- Part 4: `robot:=gas_robot` (footprint and inflation 0.50 m in both costmaps).
- `scripts/wander_drive.py`: optional 5th argument `gas_robot` (room checked around the outline).
- Tests (`test_results/gas_robot/`): Hector alone 2/2; M4 7/7; exploration 3/3; M5.5 3/4;
  house chairs in one room 8/8 (map 5/5); chairs between rooms 3/6 (as with the Waffle).


## 2026-12-04 — M5.9 N: arm camera; drive to the button shown by a QR code (waiting for review)

- Camera in `models/gas_robot/model.sdf` and `urdf/gas_robot.urdf` (`camera_link`,
  `camera_optical_frame`): where the SO-101 zero pose would hold the gripper camera
  (x 0.28, z 0.39 m, from the CAD file), looking straight ahead; 640 × 480, 65°;
  `/camera/image_raw`, `/camera/camera_info`.
- Gazebo look `meshes/gas_robot_no_arm_links.stl` without the moving arm links (they stood in
  the camera's view); `scripts/cad/step_to_stl.py` option `--skip`.
- QR plates: `scripts/qr/make_qr_models.py` → `models/qr_gas_button` (target
  "gas emergency button") and four decoys; world `worlds/house_qr.world`.
- `nodes/qr_detector.py`: reads every code (OpenCV 4.7 WeChat reader from pip, codes taken one
  at a time so each text keeps its own corners), measures position and facing direction.
- `nodes/button_approach.py` + Part 6 `launch/6_qr_button.launch.py`, `config/qr_button.yaml`:
  Nav2 approach, camera search, alignment without Nav2 (LiDAR wall line + camera; swept-outline
  turn check); result on `/button_approach/status`. RViz layout `button`.
- Tests: `scripts/qr_detection_test.py`, `scripts/qr_button_test.py`, scenarios
  `scripts/scenarios/qr_*.yaml`; results `test_results/qr_button/`.
- `scripts/get_dependencies.sh` installs the pip OpenCV into `~/.venvs/qr/lib`;
  `docs/development_environment.md` lists the packages kept outside the system.
- Decision D-016; guide `src/gas_robot_bringup/docs/6_qr_button.md`.

## 2026-12-04 — M5.9 N: hard tests and the final approach design

- Hard scenarios `scripts/scenarios/qr_hard_*` (crowded/near-miss texts, corner, corridor,
  chair in front, position 1.3 m wrong, sudden chair, big building); two near-miss plates
  `qr_gas_emergency`, `qr_gas_button_old`; test script: `fail_safe`, chair clearance, `during`.
- `button_approach`: camera readings on the map steer Nav2's goal; hysteresis for the approach
  goal; A* waypoints for far goals; approach distance down to 0.45 m; search along the wall;
  RANSAC wall line; direct alignment with Nav2 fallback (blocked / no room / big corrections);
  re-approach in front of a code seen from the side; Nav2 answer timeout and no-progress
  watchdog; slow down near obstacles; Nav2 goal tolerance set during ALIGN and restored.
- `qr_detector`: at most 4 images per second, newest only (CPU).
- Results `test_results/qr_button/README.md` section 4, `hard.csv`, `missions_v2.csv`.

## 2026-12-04 — M9.5: map by keyboard, then localize and go to the button (waiting for review)

- Part 7 `7_mapping_qr.launch.py` + `nodes/qr_mapper.py`: LiDAR map by keyboard; the camera
  records the target code's centre in passing; `/qr_mapper/save` saves map + `qr_target.yaml`.
- Part 8 `8_localization.launch.py`: map_server + AMCL on the saved map, Hector as LiDAR
  odometry (own frame, no TF, ignores RViz clicks); `button_approach` asks AMCL for no-motion
  updates before moving; Part 6 `qr_file:=`; Part 1 `yaw:=`.
- Worlds `turtlebot3_world_qr.world` (user's choice), `square_room_qr.world`; map
  `maps/generated/turtle1/` (force-added).
- Test tools: `scripts/keyboard_operator.py`, `scripts/m95_make_starts.py`; `qr_button_test.py`
  plays the RViz click and measures AMCL; results `test_results/m95/README.md`.
- Phase 2 run: SUCCEEDED from a random start with a click error and a chair on the way.
