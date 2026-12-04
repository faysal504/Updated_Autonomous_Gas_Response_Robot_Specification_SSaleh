# Project Status

_Last updated: 2026-12-04_

## Current milestone

**M9.5 — Map by keyboard and record the button; then localize on the saved map and go to it**
(added by the user on 2026-12-04, decision D-017; branch `m9.5-map-then-localize`, from
`m5.9n-qr-button`; working, **waiting for the user's review**)

- [x] Phase 1 (Part 7 `7_mapping_qr.launch.py`, `qr_mapper`): keyboard driving, LiDAR map
      (Hector), the camera records the target code's centre in passing; saved with the map
- [x] Phase 2 (Part 8 `8_localization.launch.py`): saved map + AMCL ("2D Pose Estimate", refined
      without moving) with Hector as LiDAR odometry; Part 6 `qr_file:=`; Nav2 avoids new obstacles
- [x] World chosen by the user: `turtlebot3_world_qr` (map `maps/generated/turtle1/`)
- [x] Phase 2 test: random start, click error 18 cm / 8°, chair on the way → SUCCEEDED,
      camera–code 0.3008 m, sideways 0.3 mm, 0.06° (`test_results/m95/README.md`)
- [ ] More phase 2 runs (starts 1, 3, 4 generated, not run); the code to be read ≥ 5 times in
      one mapping run (turtle 2 read it twice)
- [ ] Known: Hector loses its pose with fast turns (> about 1 rad/s) and under CPU load; the
      robot can tip over on a pillar in the 0.8 m gaps of the arena; the Gazebo window and RViz
      sometimes close by themselves in VMware

**M5.9 N — Arm camera and the button as a QR code** (branch `m5.9n-qr-button`; waiting for the
user's review — see below)

**M5.9 N (details) — Arm camera and the button as a QR code: drive to it and stand square in
front of it** (added by the user on 2026-12-03, decision D-016; branch `m5.9n-qr-button`, from
`m5.9-custom-robot-model`; built and tested autonomously at the user's request, **waiting for
the user's review**)

The user gives the button's position; the robot drives there with Nav2, finds the QR code
"gas emergency button" with the camera (other codes are decoys) and aligns: square to the wall,
code on its centre line, camera 0.30 m from the code. Part 6 `6_qr_button.launch.py`, guide
`src/gas_robot_bringup/docs/6_qr_button.md`, results `test_results/qr_button/README.md`.

- [x] Camera in the simulation where the SO-101 zero pose would hold it (x 0.28, z 0.39 m,
      estimated from the CAD file), looking straight ahead; 640 × 480, about 8 Hz in the VM
- [x] QR plates (target + four decoy texts), house world `house_qr` with four plates
- [x] Reading and measuring the code (`qr_detector`): read up to 2.0 m (and at 3.0 m), position
      error ≤ 1.4 cm up to 1.25 m; wall direction from the LiDAR (the code alone: 5–10° head-on)
- [x] Mission node (`button_approach`): approach with Nav2, search, alignment without Nav2
- [x] Mission tests, every scenario passed at least once with the final code (see results):
      decoys in the same room, chairs on the way, given position 0.45 m wrong, no target
      (TARGET_NOT_FOUND), another wall direction, another room (12.8 m of driving)
- [x] Hard tests (user, 2026-12-04): crowded wall with near-miss texts, corner, chair in front,
      position 1.3 m wrong, sudden chair, big building (28 m) passed with the final node;
      the 0.95 m corridor is beyond the robot (fails safely; once Nav2 climbed there, 27.8°).
      Design after the user's input: Nav2 (LiDAR) drives, the camera corrects its goal; last
      cm direct, Nav2 as fallback. Regression of all standard scenarios passed
- [ ] Review with the user: the ASSUMED values (camera pose, webcam, plate size and height,
      final distance 0.30 m, tolerances) and the acceptance criteria below
- [ ] Next (user, 2026-12-04, "M9.5"): phase 1 keyboard mapping that also records the code's
      position; phase 2 the robot put somewhere on the saved map, localizes and goes to the code

Proposed acceptance criteria (to agree in the review; rule 11):

1. Camera images at ≥ 5 Hz; the target code read at 0.3–2.0 m facing the camera and at ±30°;
   position error ≤ 3 cm up to 1.25 m — **met** (`detection.csv`)
2. With decoys in view the robot never aligns on a decoy — **met**
3. Every SUCCEEDED run: true camera-to-code distance 0.30 ± 0.03 m, sideways ≤ 3 cm, heading
   ≤ 3°, no contact (tilt ≤ 2°) — **met** in all SUCCEEDED runs
4. No target code near the given position → TARGET_NOT_FOUND, robot stopped — **met**
5. Given position wrong by ~0.5 m → still SUCCEEDED — **met**

**M5.9 — The project's own robot from SolidWorks in the simulation** (added by the user on
2026-11-26, decision D-015; branch `m5.9-custom-robot-model`; open items below stay open;
M5.9 N continues on top of it)

The robot is one rigid body (SO-101 arm fixed in the CAD pose) and moves about its two track
frames. Part 1 `robot:=gas_robot`.

- [x] Stage A — CAD: `final assembly.STEP` (kept outside the repo, `~/robot cad/`) converted by
      `scripts/cad/step_to_stl.py` to `models/gas_robot/meshes/gas_robot.stl` (44 k triangles)
- [x] Stage B — model: `models/gas_robot/model.sdf`, `urdf/gas_robot.urdf`; TF tree connected,
      `base_scan` at the C1 centre, frames `left_track_link` / `right_track_link`
- [x] Stage C (part) — Gazebo: spawns, scan 10 Hz, drives straight and turns in place on the
      track frames (empty world, tilt ≤ 0.39°); arm-base sector 150–210° removed from `/scan`
- [x] Stage C — Hector with the new robot, `odom:=none`: 6.0 cm / 1.1° and 5.9 cm / 1.1° over
      22 m (`wander_drive.py ... gas_robot`, shape-aware; the Waffle logic touched obstacles)
- [x] Stage D — Nav2: `config/gas_robot.yaml` (7-point outline, LiDAR position);
      `4_navigation.launch.py robot:=gas_robot` (footprint, inflation 0.50 m);
      `scan_body_filter` removes readings inside the outline + 0.03 m instead of a 0.25 m circle
- [x] Stage E — M4 7/7; exploration 3/3 (two layouts, two starts; back at start 0.04–0.27 m);
      M5.5 3/4 (pocket goal failed twice); house chairs in one room 8/8, map 5/5
- [ ] Stage E — big building (M5.7 tour)
- [ ] M5.5 pocket goal: position reached but no room to turn to the goal heading — question to
      the user: accept "position reached" as success (wider yaw tolerance for gas_robot)?
- [ ] Hector 15.8 cm in `house_chairs` (corridor exit): find the cause (D-015 option 3?)
- [ ] `robot:=gas_robot` as default; Part 4/5 guides
- [ ] Real robot: weigh it (3.0 kg estimated); check the C1 scan-plane height (0.116 m estimated)

Results: `test_results/gas_robot/README.md`.

Known: Gazebo's false short readings (D-013) appear on the right side in small worlds; kept
with the 12 m range by the user's choice (D-015, option 3). The chairs-between-rooms scenario
fails like with the Waffle (3/6: tight chair after 83 s, then wedged) — M5.8 criteria 2, 4, 5.

**M5.8 — House with moving chairs; blocked-way behaviour** (added by the user on 2026-11-17,
decision D-014; branch `m5.8-house-dynamic-obstacles`; paused for M5.9 on 2026-11-26 with
`nodes/wedge_escape.py` and `scripts/scenarios/house_stuck_chair.yaml` committed, not tested)

Blocked-way acceptance criteria (agreed with the user): never touch; detect a blocked way
quickly; take another way if there is one; otherwise stop, report and wait; stop when the
localization is lost.

- [x] House world with the courtyard opening closed; test chair; scenarios and test scripts
- [x] Exploration of the house: map complete, error 2–4 cm — but once a 138 m pose jump of
      Hector on the way back (unexplained)
- [x] Chairs in one room, two laps (user's scenario): 8/8 legs, map 5/5 correct (removed
      chairs forgotten, present ones mapped), no contact, error ≤ 5.6 cm
- [x] Never touch: no climbing in the last four runs (max tilt ≤ 1.2°) after Smac Lattice,
      footprint_padding 0.05 and turning 0.5 rad/s
- [ ] Gap narrower than the robot plus margin: still wedged next to it; try footprint_padding 0.10
- [ ] Detect a blocked way quickly (now 55–89 s)
- [ ] Localization guard: stop on impossible pose jumps
- [ ] Big building with the M5.8 settings: 10/10 legs but max error 10.8 cm (criterion 10 cm)

Results: `test_results/house/README.md`.

**M5.7 — Big building and the full RPLIDAR C1 specification** (added by the user on 2026-11-17,
decision D-013; branch `m5.7-big-building-hybrid-slam`; all tests passed, waiting for the
user's review)

- [x] Big-building test world `big_building` (24 m × 16 m, ring corridor about 64 m)
- [x] Hector alone vs Hector + SLAM Toolbox on the same tour: the combined way was worse (3.06 m
      error, 35.5 % of scanned floor left unknown, 3/10 legs failed with 3.5 m range) → Hector
      alone kept (`map_size` 1024, 51.2 m) — `test_results/big_building/README.md`
- [x] Simulated LiDAR = full C1 specification (0.05–12 m) with `scan_body_filter` (0.25 m)
      against Gazebo's false short readings in small worlds
- [x] All tests repeated with it, no odometry: M4 7/7; exploration of two layouts complete and
      back to start; big-building tour 10/10 (max 7.3 cm, map 100 % complete, walls within
      0.10 m); M5.5 blocked way passed — `test_results/c1_spec/README.md`

**M6 — Mission mock integration** (after M5.8, not started)

Next per specification v1.0. Simulation uses Hector SLAM with no odometry (Part 1
`odom:=none`, Part 3 `3_slam_hector.launch.py odom:=hector`) and the simulated RPLIDAR C1.
Acceptance criteria to be defined at the start of M6 (master prompt rule 11).

## Completed milestones

### M5.6 — LiDAR-only SLAM with Hector and the RPLIDAR C1 in simulation ✅ (2026-11-17, accepted by the user)

Added by the user on 2026-11-17 (decisions D-011 and D-012; branch `m5.6-hector-slam-c1-lidar`).

The real TS100 has no wheel encoders and no IMU, so the user switched SLAM to Hector SLAM
(unofficial Humble port, scan matching only) and asked for the simulated LiDAR to follow the
RPLIDAR C1 specification.

- [x] Hector builds and runs (`3_slam_hector.launch.py`); no system package installed
- [x] Simulated LiDAR = C1 (`1_simulation.launch.py lidar:=c1`, default): 10 Hz, 500 samples,
      noise σ 0.015 m; range 0.07–3.5 m instead of 0.05–12 m (Gazebo limits, D-012)
- [x] Pose accuracy from the LiDAR alone, criterion < 10 cm / < 5° (as M3), `turtlebot3_world`:
      passes up to **1.0 rad/s** turn speed (two runs: 4.3 cm / 1.08° and 2.0 cm / 1.70° over
      35 m); pose lost at 1.25 and 1.5 rad/s. Results: `test_results/hector/README.md`
- [x] Nav2 on top of Hector with no odometry at all (stage B, 2026-11-17): Part 1
      `odom:=none`, Part 3 `odom:=hector` (new node `hector_odometry`); exploration 3 of 3
      complete and returned to start (0.22–0.25 m): `turtlebot3_world` from two start poses
      and `square_room_static`; Hector's error at most 3.8 cm / 1.62°; no recoveries
- [x] M4 scripted test with Hector and no odometry: 7/7 (2026-11-17, one run;
      `nav_goal_test.py --map-starts-at -2.0 -0.5` converts the world-coordinate goals)
- [x] M5.5 tests with Hector and no odometry (2026-11-17): goals in unknown space reached in
      both layouts; closed-bay goal reported as failed; **blocked way discovered en route with
      another way around: passed twice** — Nav2's plans crossed the hidden wall for 10 s, then
      went round it (`scripts/plan_crossing_logger.py`)

### M5.5 — Navigation to a selected goal in an unknown map ✅ (2026-11-17, accepted by the user)

4 of 4 criteria passed: 1, 3, 4 with SLAM Toolbox; all four repeated with Hector and no odometry.

Added by the user on 2026-11-12 (not in specification v1.0; decision D-010). The robot knows
nothing about the place. The user selects one goal, possibly in space the robot has not seen.
The robot must drive there while mapping, avoid the obstacles it discovers and change its
path when needed.

M5.5 acceptance criteria (proposed, D-010):

- [x] A goal in unknown space is reached (two layouts): `square_room_static`, goal cell
      unknown, 26 s; `turtlebot3_world`, goal outside the map, 19 s (2026-11-12, one run each)
- [x] When the direct way is blocked by a wall discovered on the way, the robot replans
      around it and reaches the goal — passed 2026-11-17 with Hector SLAM and no odometry
      (two runs, `square_room_static`, start (-1.8, 0.1), goal (1.9, 2.0); plans recorded);
      see `test_results/hector/README.md` series 5
- [x] A goal that cannot be reached is reported as failed: goal inside the closed bay,
      `Goal failed` after 38 s, robot stopped 0.31 m from the wall, no contact (one run)
- [x] M4 scripted test and Part 5 exploration still pass with the changed settings: M4 run
      12 7/7; exploration of `square_room_static` complete (100 s)

Approach: Nav2 configuration only — global costmap as a rolling window (20 m × 20 m) in
`config/nav2_params.yaml`. Test script: `scripts/goal_in_unknown_test.py`. Results:
`test_results/m5.5/README.md`. The user also sent manual goals in RViz and judged the
behaviour correct.

Observation: for the unreachable goal the planner never reported failure (it kept offering a
path towards the 0.25 m gap); the robot was stopped by the controller's collision check.

### M5 — Frontier exploration ✅ (2026-11-12, merged in pull request #6)

- [x] Explores multiple static maps (final controller: `turtlebot3_world` run 10, `square_room_static` run 9)
  - `turtlebot3_world`: 3 of 4 runs complete (2026-11-11/12), from two start poses: map
    complete in 50–70 s and return to start within 0.24 m; one run stuck in front of a pillar
    (before the controller change below). Results: `test_results/m5/README.md`
  - second layout `square_room_static` (4.85 m square room with seven inner walls, static
    copy of `turtlebot3_dqn_stage4`): explored in 75 s and returned to start 0.21 m (run 9,
    pure pursuit controller); stood still in run 8 with the previous controller
  - `turtlebot3_world_closed_bay`: 2 of 2 runs complete (runs 5–6)
- [x] Does not confuse navigation failure with frontier exhaustion (2026-11-12): with Nav2
      stopped mid-exploration the explorer reported the aborted goal and waited; no
      "exploration complete" (run 7). With an unreachable bay it explored everything
      reachable, left the bay and finished correctly (runs 5–6)
- [x] Returns home when the frontiers are exhausted: 5 of 5 completed runs returned to within
      0.24 m of the start (runs 1, 3, 4, 5, 6)

Package chosen: `frontier_exploration_ros2` v1.6.1 (D-008). Part 5 added
(`5_exploration.launch.py`, `config/exploration_params.yaml`).
How to run: `src/gas_robot_bringup/docs/5_exploration.md`.

Nav2 change during M5: the controller `FollowPath` is now Regulated Pure Pursuit. DWB (also
wrapped in the rotation shim) repeatedly stood turning left and right with free space around
it. M4 scripted test repeated with pure pursuit: 7/7, about 25 % slower.
Known weakness: the explorer re-sends the same goal about every 5 s, which restarts Nav2's
6 s progress timer, so a robot that stops advancing may never start the backup recovery.
Simulation note: after Nav2 is stopped the simulated robot keeps its last velocity command.

### M4 — Nav2 and recovery ✅ (2026-11-11, merged in pull request #5)

- [x] Goal navigation with obstacle avoidance works — first goal succeeded (2026-10-29):
      (-2.00, -0.50) → (0.42, 0.04) between the pillars in 13.7 s, with SLAM, no errors
- [x] Repeated navigation tests pass (several goals, both layouts)
  - [x] `turtlebot3_house`: 7 consecutive goals succeeded across several rooms (Run 2) and
        7 goals across the whole house (Run 3), 2026-10-29
  - [x] `turtlebot3_world`: scripted test passed 7/7 with the final settings (2026-11-11,
        runs 10 and 13): five goals around the pillars, goal inside a pillar rejected with
        `Goal failed`, return to start within 0.23 m
- [x] Failures are detected rather than silently treated as success (2026-10-29): goals off the
      known map and a goal on the outer wall were aborted with a report; while the robot was
      physically stuck Nav2 reported `Goal failed`, never success (Runs 2–4)
- [x] Return to a saved start pose (2026-10-29, Run 4): returned through the 0.7 m doorway in
      29 s, 0.23 m from the saved start (goal tolerance 0.25 m)

Results: `test_results/m4/README.md`. Nav2 tuning during M4 in `config/nav2_params.yaml`:
real Waffle footprint polygon and `inflation_radius` 0.35 m (O-007); controller critic
`ObstacleFootprint` (body touched a pillar with `BaseObstacle`); planner `tolerance` 0.10
(Nav2 reported success for a goal inside a pillar with 0.5); recovery tree
`behavior_trees/navigate_backup_first.xml` (back up before spin) with a 6 s progress timeout.

`inflation_radius` 0.28 m was tried at the user's request and rejected (robot hesitated near
pillars; runs 11–12); 0.35 m is kept.

Limits of the evidence: the house runs used earlier Nav2 settings and were not repeated
(D-007); in `turtlebot3_world` the robot never got physically stuck during a reachable goal
with the final settings.

How to run: `src/gas_robot_bringup/docs/4_navigation.md`. Test: `scripts/nav_goal_test.py`.

### M3 — SLAM and localization ✅ (2026-10-29)

- [x] Map builds in simulation: `turtlebot3_world` (5.6 × 5.2 m) and `turtlebot3_house`
      (14.8 × 10.4 m, several rooms); reference maps in `maps/reference/`
- [x] Localization usable across layouts (criterion < 10 cm, < 5°, measured against
      ground-truth odometry): world 18.3 m → max 2.8 cm / 1.4°; house (inside) 20.2 m →
      max 5.4 cm / 0.8°
- Decision D-005: SLAM Toolbox, no IMU. Results: `test_results/m3/README.md`.

Notes: the indoor house run ended after 20.2 m because the PC powered off; a run that left
the house was invalid (open ground beyond the 3.5 m LiDAR range → wrong scan matches, O-005).
Simulated odometry is ground truth, so results are optimistic for the real robot (O-004).

### M2 — Simulation platform ✅ (2026-10-28)

- [x] TurtleBot3 Waffle spawns repeatably: 3/3 launches, `spawn_entity.py` done in 1.2–2.0 s
- [x] Expected sensor topics and TF frames available: `/scan` 4.9 Hz (`base_scan`), `/odom`
      28.5 Hz (`odom` → `base_footprint`), `/imu` 193 Hz (`imu_link`); TF tree connected from
      `odom`; robot and scan shown in RViz with no errors
- [x] Extra check: keyboard teleop moves the robot; scan stays aligned with obstacles in `odom`

Notes: real-time factor 0.89 in VMware; simulated LiDAR range 3.5 m (real RPLIDAR C1 differs).
Details: `docs/simulation_guide.md`.

### M1 — Reproducible development environment ✅ (2026-10-28)

- [x] Documented installation commands succeed (`docs/development_environment.md`)
- [x] Version checks and a sample launch work: `gazebo --version` → 11.10.2; empty Gazebo world
      via ROS 2 (`/gazebo`, `/clock`); TurtleBot3 Waffle in `turtlebot3_world` with `/scan`,
      `/odom`, `/cmd_vel`, `/imu`
- [x] Compatibility recorded (D-004): Ubuntu 22.04.5, ROS 2 Humble, Gazebo Classic 11.10.2,
      TurtleBot3 2.3.6 / simulations 2.3.8, Nav2 1.1.20

First-launch spawn timeout (`spawn_entity.py` 30 s while Gazebo loaded) did not recur in M2.

### M0 — Requirements and repository ✅ (2026-10-28)

- [x] Private GitHub repository exists (verified: repository is private)
- [x] Specification committed (`docs/specification/`)
- [x] Decision log committed (`DECISIONS.md`)
- [x] Next-step status present (this file)
- [x] No secrets committed (reviewed by user in faysal504/Updated_Autonomous_Gas_Response_Robot_Specification_SSaleh#1)
- [x] M0 changes merged into `main` (merge commit `5739d5f`)

## Environment status

| Item | Status |
|---|---|
| Development PC (VMware, Ubuntu 22.04.5) | Verified (see `docs/development_environment.md`); VM RAM reduced to 8 GB by the user (2026-11-11) |
| ROS 2 Humble on PC | Installed (`ros-humble-desktop`) |
| Gazebo Classic 11 + TurtleBot3 + Nav2 + SLAM Toolbox on PC | Installed; used in M2–M4 |
| Workspace | `~/gas_response_robot` (package `gas_robot_bringup`, Parts 1–4) |
| Frontier exploration package | `frontier_exploration_ros2` v1.6.1 from source in `src/third_party/` (D-008); fetch with `scripts/get_dependencies.sh` |
| Raspberry Pi 5 host OS + Humble Docker | Not started |
| Hardware | Not yet inventoried |

## Blockers

- The laptop powered off twice during heavy simulation (house world with Gazebo, SLAM, RViz).
  Mitigation: keep the charger connected; use `gui:=false` in Part 1.
- The VM now has 8 GB RAM (was ~13 GB before 2026-11-11). `turtlebot3_world` with Parts 1,
  3, 4 and RViz ran four times with 8 GB without a shutdown (about 3.4 GB used).

## Open items (not blocking now)

See `DECISIONS.md` → Open items (O-001 to O-007).

## Next step

M5.9 N review with the user (`test_results/qr_button/README.md`, section "For the review"):
agree on the assumed values and the acceptance criteria, then a pull request for
`m5.9n-qr-button`. Note: this branch also holds the M5.9 commits (not merged yet).

Then the M5.9 open items: ask the user the open M5.9 question (pocket goal: accept "position
reached"?). Then the big
building test with `robot:=gas_robot`, make it the default, update the Part 4/5 guides, pull
request for `m5.9-custom-robot-model`. After M5.9: finish M5.8 on the new robot (blocked-way
criteria 2, 4, 5; `wedge_escape.py` on branch `m5.8-house-dynamic-obstacles`, not tested), then
M6 — mission mock integration: define its acceptance criteria first (master prompt rule 11).
Manual commands for the chair tests: `test_results/gas_robot/README.md`, "How to repeat".

Watch: the Hector turn-speed limit (1.0 rad/s passed, 1.25 failed) has no margin, and the real
C1 may scan at 8 Hz; Nav2 start-up hung once (`Configuring controller_server`) and twice in
about 20 M5.9 N starts (2026-12-04: lifecycle manager silent; the test start script now checks
for `Managed nodes are active` and restarts).

Carried forward from M5: small pockets can stay unexplored (frontiers under 5 cells are
ignored) — relevant when the camera must find the button; the explorer re-sends goals about
every 5 s, which can keep Nav2's recovery from starting; the simulated robot keeps its last
velocity command when Nav2 stops. Candidate tuning: backup before "clear costmaps" in the
recovery tree. After M5.5: M6 — mission mock integration.
