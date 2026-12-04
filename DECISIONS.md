# Decisions Log

Confirmed decisions and their rationale. Where an entry here differs from the
specification v1.0 PDF, **this log takes precedence**.

---

## D-001 — Keep ROS 2 Humble; run it in Docker on the Raspberry Pi 5

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** The specification selects Ubuntu 22.04 + ROS 2 Humble on both the PC and
  the Pi 5. Ubuntu 22.04 does not officially support the Raspberry Pi 5 (Pi 5 support
  began with Ubuntu 23.10; 24.04 is the first supporting LTS), and Humble targets 22.04.
- **Decision:** Keep ROS 2 Humble.
  - Development PC: Ubuntu 22.04 + Humble in VMware (unchanged).
  - Raspberry Pi 5: a supported host OS (to be chosen at Pi setup) with Humble in a Docker container.
- **Alternative rejected:** Ubuntu 24.04 + ROS 2 Jazzy on both machines (recommended by the
  assistant for simplicity and longer support; user chose to keep Humble).
- **Consequences:**
  - Humble support ends May 2027.
  - TurtleBot3 simulation on Humble uses Gazebo Classic, which is end-of-life (works, no further fixes).
  - Pi setup must handle Docker USB device passthrough (LiDAR, webcam, Arduino, servo adapter),
    networking with the PC, and container rebuilds.

## D-002 — Pi 5 power bank accepted (5 V / 5 A, 5000 mAh), subject to checks

- **Date:** 2026-10-28
- **Status:** Confirmed; verification pending
- **Decision:** Use the user's 5 V / 5 A, 5000 mAh power bank for the Pi 5.
- **To verify at Pi setup:** the Pi 5 detects a 5 A supply (USB-PD negotiation) and enables
  full USB current; no undervoltage warnings under load.
- **To verify at M7:** measured runtime under a full mission load. Estimated ≈1 hour or less
  (≈12–13 Wh usable vs. ≈8–12 W estimated load).

## D-003 — Arm zero position is the camera scan pose during exploration

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** The only camera is mounted on the SO-101 arm, but YOLO must detect the
  button while the robot explores.
- **Decision:** The arm's zero position is the scan pose. The arm stays powered and holds
  this pose while the base drives and explores.
- **To verify at M8:** the zero pose gives a clear forward camera view; it does not block the
  LiDAR's 360° scan plane; it stays within the robot footprint used by Nav2; arm behaviour
  from this pose when the E-stop removes servo power (drop risk).

## D-004 — Gazebo Classic 11 with TurtleBot3 apt binary packages

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** The PC already had Gazebo Fortress (Ignition 6) and `ros_gz` from an earlier
  install. The specification leaves the Gazebo release to be verified.
- **Evidence:** `turtlebot3_gazebo` 2.3.8 (`humble` branch `package.xml`) and the apt package
  `ros-humble-turtlebot3-gazebo` both depend on `gazebo_ros_pkgs` (Gazebo Classic), not `ros_gz`.
  A dry-run install of Gazebo Classic removed no packages (no conflict with Fortress).
- **Decision:** Use Gazebo Classic 11 (11.10.2) with `ros-humble-turtlebot3` and
  `ros-humble-turtlebot3-simulations` from apt, not built from source.
  Leave Fortress installed but unused.
- **Alternative rejected:** Building `turtlebot3_simulations` from source as in the ROBOTIS
  e-Manual. Same version (2.3.8); apt binaries need no build and are easier to reproduce.
- **Details:** `docs/development_environment.md`.

## D-005 — SLAM Toolbox for SLAM and localization

- **Date:** 2026-10-28
- **Status:** Confirmed by user
- **Context:** M3 needs a LiDAR SLAM package for Humble. Both candidates were already
  installed as dependencies: SLAM Toolbox 2.6.10 (via `nav2_bringup`) and Cartographer
  (via `turtlebot3`).
- **Evidence:** SLAM Toolbox is actively maintained, used by the official Nav2 SLAM tutorial,
  and launched by `nav2_bringup/slam_launch.py`; it supports saving a map and later
  localizing on it. The Cartographer README states it is "no longer actively maintained".
- **Decision:** Use SLAM Toolbox. No installation needed.
- **Alternative kept as fallback:** Cartographer (installed; can run on scan matching alone).
- **Constraint (user):** no IMU. The hardware list in the specification has no IMU, so the
  design must not rely on one. The simulated Waffle has an IMU, but it is not used.
- **Consequence:** SLAM Toolbox needs an `odom → base_footprint` transform. In simulation the
  diff-drive plugin provides it; the real TS100 has no encoders. See O-004.

## D-006 — Nav2 with the official Humble parameters, navigating while mapping

- **Date:** 2026-10-29
- **Status:** Confirmed by user (goal: click a goal on the map, robot drives there avoiding obstacles)
- **Evidence:** TurtleBot3's `param/waffle.yaml` targets newer Nav2 (has `docking_server` and
  `::` plugin names, which Humble does not use); its `param/humble/waffle.yaml` uses the older
  `recoveries_server`. The `nav2_bringup` 1.1.20 `params/nav2_params.yaml` matches the
  installed Humble Nav2 and is tuned for TurtleBot3 Waffle in Gazebo.
- **Decision:** `config/nav2_params.yaml` = that file, unchanged. Nav2 runs with SLAM
  (no `map_server`/`amcl`), matching the mission (unknown environment, no saved map).
- **Result:** first goal succeeded (see `src/gas_robot_bringup/docs/4_navigation.md`).

## D-007 — Stop using the `turtlebot3_house` world; continue with `turtlebot3_world` only

> 2026-11-17: the user asked to test in the house again (M5.8, D-014), as
> `worlds/turtlebot3_house_closed.world`.

- **Date:** 2026-11-11
- **Status:** Confirmed by user
- **Decision:** No further tests in `turtlebot3_house`. Remaining simulation work uses
  `turtlebot3_world`.
- **Kept:** the house results already recorded for M3 and M4 remain valid evidence
  (`test_results/m3/`, `test_results/m4/`); the house reference map stays in `maps/reference/`.
- **Consequence to resolve:** the specification asks for tests across multiple static layouts
  (sections 5 and 10.1; M5 "explores multiple static maps"). For M4 the house runs already
  cover the second layout. For M5 a second layout other than the house must be agreed with the
  user before M5 can be marked complete.

## D-008 — Frontier exploration with `frontier_exploration_ros2`

- **Date:** 2026-11-11
- **Status:** Confirmed by user
- **Context:** M5 needs frontier exploration that is separate from Nav2. No exploration
  package is available from apt for Humble, so any package is built from source.
- **Options compared:**
  - `explore_lite` (robo-friends/m-explore-ros2, 427 stars, targets Humble, last commit
    2026-06): small, but on Humble it blacklists a frontier on any Nav2 abort and reports
    exploration finished when only blacklisted frontiers remain — against the requirement not
    to confuse navigation failure with frontier exhaustion.
  - `frontier_exploration_ros2` (mertgulerx, Apache-2.0, 119 stars, Humble support since
    v1.6.1, last push 2026-11): large C++ code base by one author; records the start pose,
    optional return to start, completion event, optional temporary suppression of failing
    frontiers.
  - A minimal own Python node: full control, but duplicates existing functionality.
- **Evidence:** trial on 2026-11-11 in `turtlebot3_world` with our Nav2 and SLAM settings
  unchanged: explored in 70 s, no recoveries, `No more frontiers found`, returned to start
  (0.24 m). Dependencies are all already installed (Nav2 messages, tf2, rclcpp).
- **Decision:** use `frontier_exploration_ros2`, pinned to commit `11864e4` (v1.6.1) in
  `dependencies.repos`, fetched into `src/third_party/` (not committed) by
  `scripts/get_dependencies.sh`. Our settings: `config/exploration_params.yaml`. The optional
  RViz panel package is skipped.
- **Fallback:** a minimal own node, if the package fails the M5 criteria.
- **To verify in M5:** an unreachable frontier is not reported as exploration complete; a
  second layout (D-007); behaviour with the real LiDAR range later.

## D-009 — Nav2 controller: Regulated Pure Pursuit instead of DWB

- **Date:** 2026-11-12
- **Status:** Confirmed by user
- **Context:** D-006 took the official Humble parameters, which use the DWB controller. DWB
  stood in place turning left and right with free space around it in M4 (world runs 6, 11,
  12) and M5 (runs 2 and 8). Changing its obstacle critic and wrapping it in
  `nav2_rotation_shim_controller` did not cure this.
- **Decision:** `FollowPath` uses `nav2_regulated_pure_pursuit_controller` (part of the
  installed Nav2 1.1.20): rotate in place to the path direction, follow the path, stop when a
  collision is imminent. Obstacle avoidance comes from replanning at 1 Hz.
- **Evidence:** M4 scripted test 7/7 (run 11); exploration of `square_room_static` completed
  where the previous controller stood still (M5 runs 8–9).
- **Cost:** about 25 % slower on the M4 goals (80.1 s against 61.8 s); the robot does not
  leave the planned path by itself.
- **To verify later:** values for the real TS100 (tracked chassis, no encoders).

## D-010 — Extra milestone M5.5: navigation to a selected goal in an unknown map

- **Date:** 2026-11-12
- **Status:** Requested and confirmed by user
- **Context:** Specification v1.0 goes from M5 (frontier exploration) to M6 (mission mock
  integration). The user wants a milestone in between: the robot knows nothing about the
  place, the user selects a goal, the robot navigates to it, avoids obstacles and changes
  its path where needed. Up to M5 a goal outside the mapped area was rejected by Nav2 (M4:
  `worldToMap failed`, `goal is off the global costmap`), because the global costmap is
  sized to the SLAM map.
- **Options looked at (before writing any code, at the user's request):**
  - Nav2 configuration only: global costmap as a rolling window. The Humble static layer
    handles a rolling costmap explicitly (`static_layer.cpp`); the planner already has
    `allow_unknown: true` and the costmap `track_unknown_space: true`.
  - A relay node that pads the SLAM map with unknown borders (forum suggestion, unverified).
  - An own node that drives towards the goal in stages. Kept as fallback.
- **Decision:** add M5.5 with the acceptance criteria in `PROJECT_STATUS.md`; first approach
  is the rolling global costmap (20 m × 20 m, goal within 10 m of the robot).
- **Relation to the specification:** not a change of mission; the capability is also needed
  for approaching the target once it has been detected (specification 6.2).
- **To verify:** behaviour at dead ends; time to report an unreachable goal; that M4 and M5
  tests still pass.

---

## D-011 — Hector SLAM (unofficial ROS 2 Humble port) for LiDAR-only SLAM

- **Date:** 2026-11-17
- **Status:** Decided by user (replaces D-005 as the SLAM to develop; SLAM Toolbox stays as
  `3_slam.launch.py` for comparison and fallback)
- **Context:** the real robot has no wheel encoders and no IMU (O-004). SLAM Toolbox needs a
  motion estimate in `odom → base_footprint`; Hector SLAM matches every scan against its map
  and needs no odometry.
- **Evidence checked before installing:** the official repository
  (tu-darmstadt-ros-pkg/hector_slam) is ROS 1 only (default branch `noetic-devel`, no ROS 2
  branch) and there is no `ros-humble-hector*` apt package. The user chose an unofficial port.
  Candidates looked at: KiiiLin/hector_slam_humble (fork of the official repository, one
  migration commit, Dec 2025), qken09/hector_slam_ros2 (ROS 1 launch files left),
  tiiuae/hector_slam2 (Galactic, last change 2022), RobotX-Workshops/hector_slam_ros2 (Jazzy).
  Alternative offered and not chosen: SLAM Toolbox + RF2O laser odometry
  (MAPIRlab/rf2o_laser_odometry has a `ros2` branch).
- **Decision:** TurtleBot-programming/hector_slam_humble, commit `2ede869` (2026-10-14) — the
  KiiiLin port plus two fixes described in KiiiLin/hector_slam_humble issue #1: scan
  subscription with sensor-data QoS (a reliable subscription never received best-effort
  scans) and the `base → laser` transform actually applied to each scan. Pinned in
  `dependencies.repos`; only `hector_mapping` and the three packages it needs are built
  (`scripts/get_dependencies.sh` ignores the rest). All build dependencies were already
  installed; no apt install.
- **Consequences:** no loop closure; the pose fails if the robot turns too far between two
  scans (2026-11-17: lost after 1.4 m when turning at 1.0 rad/s with the 5 Hz LDS, 3.5 cm /
  0.65° over 41 m at 0.5 rad/s); the `map` frame starts at the robot's start pose. M3–M5.5
  results were obtained with SLAM Toolbox and must be repeated with Hector.
- **To verify:** Nav2 on top of Hector without Gazebo odometry; the real RPLIDAR C1.

---

## D-012 — Simulated LiDAR follows the RPLIDAR C1 specification

- **Date:** 2026-11-17
- **Status:** Requested by user
- **Context:** the TurtleBot3 LDS (5 Hz, 360 samples, 0.12–3.5 m) differs from the project's
  RPLIDAR C1, and the scan rate limits how fast Hector can turn.
- **C1 specification (Slamtec spec page / datasheet):** 10 Hz typical scan rate (8–12 Hz),
  5 kHz sample rate (500 samples per turn, 0.72°), range 0.05–12 m on white (70 %
  reflectivity) and 0.05–6 m on black (10 %), accuracy ±30 mm, ranging resolution 15 mm.
- **Decision:** a copy of the Waffle model in `models/turtlebot3_waffle_c1/` with only the LiDAR
  changed: 10 Hz, 500 samples, noise σ 0.015 m (±30 mm read as 2σ), range **0.07–3.5 m**.
  `1_simulation.launch.py lidar:=c1` (default) uses it; `lidar:=lds` keeps the original.
- **Deviations from the specification (measured 2026-11-17):** minimum 0.05 m made about half
  of the rays hit the LiDAR's own collision cylinder; maximum 12 m (and 6 m) made Gazebo's ray
  sensor return false readings of about 0.13 m on up to 40 % of the rays of a scan, none with
  3.5 m; the GPU ray sensor returns no data in the VM.

---

## D-013 — Hector alone; full RPLIDAR C1 range in simulation with a robot-body scan filter

- **Date:** 2026-11-17
- **Status:** Decided by user
- **Context:** the user asked what happens in a big building. Test world `big_building`
  (24 m × 16 m, ring corridor about 64 m round). Two ways were compared on the same tour with no
  odometry: Hector alone, and Hector as odometry under SLAM Toolbox (loop closure, growing
  map; `3_slam_combined.launch.py`). With the 3.5 m simulated range the combined way was worse:
  3.06 m / 9.3° error after 70 m against 1.66 m for Hector; 3 of 10 tour legs failed; SLAM
  Toolbox left 35.5 % of the scanned floor unknown (it ignores rays without a return, `Karto.h`)
  against 19.2 % for Hector. With the C1's 12 m range Hector alone did the tour 10/10 twice,
  max error 6.7 cm, map 100 % free floor, walls within 0.10 m everywhere (mean 1.2 cm).
- **Decision (user):** Hector alone, `map_size` 1024 (51.2 m × 51.2 m, up to 25.6 m from the
  start). The simulated LiDAR adopts the full C1 specification: range 0.05–12 m (the C1 model
  housing radius is 0.0278 m, the C1's 55.6 mm, so the rays do not hit it), 10 Hz, 500 samples,
  0.72°, noise σ 0.015 m, resolution 15 mm. The combined launch file stays as a documented
  experiment, not used.
- **Gazebo problem and fix (user chose option 1):** with 6 or 12 m range the ray sensor returns
  false readings of 0.07–0.24 m in front of the robot in the small worlds (`turtlebot3_world`,
  `square_room_static`; not in `big_building`; robot tilt ruled out as cause, cause not found).
  The C1 model publishes `/scan_raw`; the new node `scan_body_filter` removes readings within
  0.25 m and publishes `/scan` (0 false readings left in both small worlds). The real robot needs
  the same filter for its chassis and the SO-101 arm.
- **Not simulated:** 6 m range on black surfaces; scan rate 8 or 12 Hz (at 8 Hz, 1.0 rad/s is
  7.2° per scan, which failed with the 5 Hz/10 Hz tests — to check). Hardware facts for the
  real robot: TTL UART at 460 800 bps, IP54, 40 000 lux, 110 g, −10 to +40 °C.

---

## D-014 — House tests with moving chairs; blocked-way behaviour; Nav2 and Hector changes (M5.8)

- **Date:** 2026-11-17
- **Status:** Decided with the user step by step
- **Context:** the user asked to test in `turtlebot3_house` (this reverses D-007 for M5.8; the
  heavy house is run with the Gazebo window, as the user wants) with chairs that appear, move
  and disappear while the robot drives the same ways again. A robot that kept forcing a
  0.48 m gap climbed a chair leg (tilt 23–35°) and lost its pose. The user: the real robot will
  meet practically blocked ways, the system must handle them.
- **Acceptance criteria for a blocked way (agreed by the user):** (1) never touch anything;
  (2) detect quickly that the way is blocked, without forcing; (3) take another way if there is
  one; (4) otherwise stop safely, report "way blocked at X" and wait for the operator or retry
  later; (5) stop at once if the localization is lost.
- **Changes (each tested, `test_results/house/README.md`):**
  - Global planner Smac Lattice (differential-drive primitives) instead of NavFn: plans with
    the real footprint. NavFn kept the robot centre only 0.07 m (inscribed radius) from
    obstacles.
  - Global costmap covers the whole SLAM map instead of the 20 m rolling window of D-010:
    goals more than 10 m away (10.5 m in the house) were rejected.
  - `footprint_padding` 0.05 m: obstacles stay out of the 0.25 m zone `scan_body_filter`
    hides (the user kept the 12 m range and the filter and chose to tune the safety range).
  - Turning limited to 0.5 rad/s (controller, spin recovery, velocity smoother): Hector lost
    the pose while spinning at 1.0 rad/s in a tight place.
  - Recovery rounds 6 → 3 in `navigate_backup_first.xml`.
  - Hector patched (`patches/hector_slam_logodds_clamp.patch`, applied by
    `scripts/get_dependencies.sh`): cell log-odds clamped to ±3.5 instead of up to +50 and
    unbounded below, and `map_update_distance_thresh` 0.4 → 0.2 m, so removed chairs leave the
    map and new ones enter it.
- **Result so far:** chairs in one room, two laps: 8/8 legs, map 5/5 correct, no contact,
  Hector error ≤ 5.6 cm. Criteria 2, 4 and 5 not met yet (blocked way takes 55–89 s and the
  robot can stay wedged next to the 0.48 m gap; no localization guard).

---

## D-015 — The project's own robot from SolidWorks in the simulation (M5.9)

- **Date:** 2026-11-26
- **Status:** Decided by the user step by step; model done, Nav2/Hector tests still to do
- **Context:** the user designed the robot in SolidWorks (`final assembly.STEP`, 497 parts:
  TS100 tracks, deck with Raspberry Pi 5, ESP32, L298N, boost converter, 12 V battery,
  RPLIDAR C1 on a holder at the front, SO-101 arm) and asked to use it in the simulation instead
  of the TurtleBot3 Waffle. This changes specification v1.0 ("use TurtleBot3 Waffle; do not
  build a custom TS100 simulation initially").
- **Choices (user):** the robot is **one rigid body**; the SO-101 arm is only a shape in the pose
  of the CAD file (reaching forward and to the right), no movement. The robot moves about **two
  track frames** `left_track_link` / `right_track_link` (centre of each belt) like a
  differential-drive robot about its wheels.
- **Conversion:** the STEP file stays outside the repository (`~/robot cad/`, 80 MB).
  `scripts/cad/step_to_stl.py` (OpenCASCADE binding `cadquery-ocp`, installed with pip into
  `~/.venvs/cad/lib`, not a system package) meshes it, drops parts under 6 mm, moves it to the
  robot frame and simplifies it to 44 k triangles (2.2 MB): `models/gas_robot/meshes/gas_robot.stl`.
- **Measured from the CAD file (base_link on the floor between the tracks, midway along them):**
  tracks 288 mm long, 25 mm wide, 83 mm high, 241 mm apart; overall x −0.169..+0.365,
  y −0.193..+0.136, z 0..0.38 m; furthest point 0.40 m from the centre (Waffle: 0.25 m).
  LiDAR centre (0.226, 0.001), scan plane 0.116 m (26 mm above the C1 base, **estimated** from
  the housing shape; to check on the real C1). Mass 3.0 kg is an **estimate** (to weigh).
- **Model:** `models/gas_robot/model.sdf` (Gazebo) and `urdf/gas_robot.urdf` (TF, RViz); Part 1
  `robot:=gas_robot` (default stays `waffle` until Nav2 is tuned for the new shape). Collisions
  are boxes and cylinders around the real shape. Drive: one hidden wheel per track on the track
  frame (radius 0.0415 m), plus two frictionless balls 2 mm above the floor (with all four on the
  floor the left wheel lifted and the robot drove forward instead of turning).
- **LiDAR body mask (user chose option 1 after a comparison plot):** the arm base stands right
  behind the C1 at scan height and hides about 40°; `scan_body_filter` gets the parameter
  `blocked_sector_deg`, `[150, 210]` for `gas_robot`. The moving arm is always above the scan
  plane (user), so a wider sector (130–300°, option 2) would only remove real walls.
- **False short readings (D-013) with the new robot:** in `turtlebot3_world` the ODE ray sensor
  returns 0.05–0.12 m on the robot's right side (215–308°, 7–130 readings per scan). Not caused by
  the arm collision boxes (removed: unchanged) nor by the LiDAR link (sensor moved onto
  `base_link`: unchanged); almost gone with a 3.5 m range; almost none in an empty world. The GPU
  LiDAR (`gpu_ray`) returned −inf for all rays in VMware, also with a window cut in the housing
  mesh (option kept, off, in `step_to_stl.py`). **User chose option 3:** keep 12 m everywhere and
  let the 0.25 m filter remove them, accepting less real view on the right in small worlds.
  Option 2 (3.5 m in small worlds) stays the fallback if Hector's accuracy suffers there.
- **Tests so far (Gazebo, empty world):** forward 0.2 m/s 5 s → 0.975 m, heading −0.1°; turning
  in place 0.5 rad/s 4 s → ±110° (115° commanded) with ≤ 8 mm drift; max tilt 0.39°. In
  `turtlebot3_world` the robot backed into a pillar (tilt 26°): its rear and the arm stick out
  further than the Waffle's — Nav2 needs the new footprint.
- **Shape for the filter and Nav2 (2026-11-26, same day):** one outline in
  `config/gas_robot.yaml` (7 points, convex, covers the CAD shape with ≥ 3 mm, furthest point
  0.409 m). `scan_body_filter` for `gas_robot` removes readings inside the outline + 0.03 m
  (min_range 0.05) instead of a 0.25 m circle: with the LiDAR at the front the circle hid
  obstacles up to 0.22 m in front of the robot; measured, only 1 false reading in about 1200
  scans lay outside the outline (1 cm). `4_navigation.launch.py robot:=gas_robot` writes the
  outline into both costmaps and sets `inflation_radius` 0.50 m (≥ padded circumscribed radius
  0.46 m); other Nav2 values unchanged. Results: `test_results/gas_robot/README.md`.

## D-016 — Arm camera in the simulation; the button shown by a QR code (M5.9 N)

- **Date:** 2026-12-03/04
- **Status:** Asked by the user (2026-12-03); built and tested autonomously at the user's
  request ("finish the phase, then we check together") — values marked ASSUMED are proposals
  to agree on in the review
- **Context:** the real webcam sits on the SO-101 gripper; during navigation the arm is in its
  zero pose and the camera looks straight ahead, parallel to the floor. The arm is not
  simulated (spec 2.3) and the CAD mesh holds it in another pose.
- **Camera (user):** fixed "in the air" where the zero pose would hold it. Position **estimated
  from the CAD file**: shoulder-lift axis (0.098, z 0.243), upper arm 0.124 m up, forearm
  0.133 m forward → wrist (0.231, z 0.367); camera on the gripper: **x 0.28, y 0, z 0.39 m**,
  looking along x (±3 cm, because the zero pose is assumed: upper arm vertical, forearm and
  gripper horizontal). Frames `camera_link` / `camera_optical_frame` in `urdf/gas_robot.urdf`;
  Gazebo sensor on `base_link` (like the LiDAR), no collision shape.
- **Webcam values (ASSUMED, model not identified):** 640 × 480, 65° horizontal field of view,
  noise σ 0.007; 15 Hz asked, about 8 Hz delivered in the VM. 1280 × 720 gave only about 3 Hz.
- **Gazebo look without the moving arm links:** the arm in its CAD pose stood in the camera's
  view. Gazebo 11 cannot hide a visual from one camera only, so Gazebo shows
  `meshes/gas_robot_no_arm_links.stl` (`step_to_stl.py --skip`: upper arm, forearm, wrist,
  gripper left out; base, turntable and shoulder kept). Collision boxes unchanged; RViz keeps
  the full mesh.
- **QR code instead of the button (user):** no model training in this phase (no YOLO data);
  easy to find and to read; the text tells which code is the goal, so several codes in one
  room are no problem. Target text `gas emergency button`; decoys `fire extinguisher`,
  `electrical panel`, `water valve`, `gas meter`. Plates made by `scripts/qr/make_qr_models.py`
  (`qrcode` 7.4.2, pip into `~/.venvs/qr/lib`): QR version 2, error correction M, code 0.15 m
  + 4-module white border = 0.198 m plate (ASSUMED size), centre 0.40 m above the floor
  (ASSUMED: near the camera height and within the arm's reach).
- **Reading the code:** Ubuntu's OpenCV 4.5.4 finds QR codes but cannot decode them (built
  without the decoder). `opencv-contrib-python-headless` **4.7.0.72** (pip, `--no-deps`, into
  `~/.venvs/qr/lib`; 4.8 fails with NumPy 1.21) is loaded by `nodes/qr_detector.py` only; no
  cv_bridge, so only one OpenCV per process. Its **WeChat** reader read the code up to 2.0 m;
  `QRCodeDetector` only up to about 1.0 m at 640 × 480.
- **Measuring the code:** `solvePnP` (IPPE_SQUARE) on the four corners with the known size:
  position within 1.4 cm up to 1.25 m, within 4.2 cm up to 2 m; but the facing direction of a
  code seen head-on is only good to 5–11° (once 27°). So the **wall direction for the
  alignment comes from the LiDAR** (line fit to the wall around the code); the code gives the
  position and the identity.
- **Mission node `button_approach` (Part 6):** Nav2 to an approach pose 1.0 m in front of the
  given position (wall side from the SLAM map, updated while driving) → search by turning if
  the code is not in view → alignment without Nav2 (Nav2 keeps 0.50 m from walls): measure,
  turn-drive-turn, measure again; first a stop 0.25 m further out, then the final pose:
  camera **0.30 m** from the code (ASSUMED, to agree with the arm reach), code on the robot's
  centre line, square to the wall; tolerances 2 cm / 2 cm / 2°; every move checked against the
  LiDAR (5 cm margin to the outline; turns: the swept outline, 3 cm).
- **Found in the tests and fixed:** (1) with several codes in view the WeChat reader gives every
  text the same corners — the robot measured a decoy 0.6 m beside the target; the detector now
  takes the codes one at a time (paint out, read again). (2) The turn check with the full
  0.43 m circle refused safe turns next to a chair; now the swept outline is checked.
- **Results (2026-12-04):** 12 of 12 missions passed (decoys, chairs, position 0.45 m wrong,
  no target → TARGET_NOT_FOUND, another wall direction, another room 12.8 m away, the
  `house_qr` demo world); SUCCEEDED runs: camera-to-code 0.294–0.315 m, sideways ≤ 0.4 cm,
  heading ≤ 0.8°, no contact; never aligned on a decoy. Nav2 start-up hung twice in about 20
  starts (not a mission result). `test_results/qr_button/README.md`.
- **Hard tests (asked by the user, 2026-12-04)** — 7 scenarios in `scripts/scenarios/qr_hard_*`:
  crowded wall with near-miss texts ("gas emergency", "gas emergency button old") 0.30 m from
  the target + chairs + position 0.3 m wrong; code 0.35 m from a corner; 0.95 m corridor; chair
  in front of the code; position 1.3 m wrong; a chair appearing during the alignment; the big
  building (about 28 m). They found, and the node now has:
  RANSAC wall line (a corner mixed two walls); approach distance down to 0.45 m where 1 m is not
  free; search along the wall (±0.7, ±1.4 m); 10 s limit for Nav2 to accept a goal and a
  no-progress watchdog (once Nav2 never answered: 600 s standing); the first wall-side guess kept
  until the wall is mapped; A* waypoints on the SLAM map for far goals (big building: Nav2
  aborted a goal 22 m away 4 times; first explained as Nav2's rolling 20 m window — wrong, the
  global costmap covers the whole Hector map since D-014; the real cause was not checked); **hysteresis** for the approach goal
  (it jumped 1 m back and forth next to a chair, 52 new goals in 600 s — the oscillation the
  user saw); backing off instead of big turns next to a wall; slowing down near obstacles
  (stopped 2.2 cm from a chair leg at full speed).
- **LiDAR and camera together (user, 2026-12-04):** "the robot uses the LiDAR for navigation and
  obstacle avoidance until the camera detects the code; motion control stays with the LiDAR so
  it can re-plan another path". Implemented: Nav2 drives the whole approach; every camera
  reading of the target is put on the map, and once read its position replaces the given one
  (Nav2 gets the corrected goal); in ALIGN, big corrections, blocked direct moves and moves
  without room to turn go to Nav2; a code seen only from the side makes Nav2 go in front of it.
  **Tried and dropped:** Nav2 also for the final positioning with a 3 cm / 2.9° goal tolerance:
  the controller hunted round the goal and Nav2's progress check failed (45 s for 0.33 m,
  recoveries); the user saw it oscillate and said the previous way was better. The last
  centimetres stay direct (slow, LiDAR-checked), with Nav2 as the fallback.
- **CPU:** with Gazebo + window, RViz, Nav2, Hector and the QR reader (and Firefox in the VM) the
  load reached 9–15 on 4 cores; Nav2's loops fell to 5–10 Hz ("collision ahead", patience
  exceeded). `qr_detector` now reads at most 4 images per second, always the newest.
- **Known limits:** the 0.95 m corridor is beyond the robot (0.82 m turning circle + margins):
  it ends FAILED (blocked) — and once Nav2 climbed an object there (tilt 27.8°, the open M5.8
  problem of gaps narrower than the robot); Hector drifted 30–34 cm over the 28 m big-building
  way (the alignment is relative and was still within 0.4 cm).

## D-017 — M9.5: map by keyboard and record the button; then localize on the saved map and go

- **Date:** 2026-12-04
- **Status:** Asked by the user; phase 1 and phase 2 working in the TurtleBot3 arena; waiting for
  the user's review (branch `m9.5-map-then-localize`)
- **Goal (user):** phase 1 — the operator drives the robot by keyboard through the whole place;
  the map is saved and the target QR code's coordinates are located on it. Phase 2 — the robot
  is put anywhere in that place, the operator initialises its pose by hand, the robot knows
  where it is and goes to the code as in M5.9 N, with obstacle avoidance and a changing world
  (chairs, as in M5.8).
- **Phase 1 (Part 7):** `teleop_keyboard` + Hector (`odom:=hector`) + `qr_detector` + new
  `qr_mapper`: every target reading put on the map (TF at the image time); position = median of
  readings within 1.5 m; facing direction from the map's wall line; on request saves
  `maps/generated/<name>/map.yaml|pgm` and `qr_target.yaml`.
- **Phase 2 (Part 8), the user's choice:** the operator gives the pose with RViz "2D Pose
  Estimate" and AMCL refines it on the saved map (chosen over global localization without help).
  The robot has no wheel encoders and no IMU, so AMCL's motion input is Hector run as **LiDAR
  odometry** in its own frame (`hector_map`, `/hector/map`; no TF; `initialpose` remapped so an
  RViz click does not reset it) + `hector_odometry` (odom → base_footprint). Nav2 plans on the
  saved map (static layer) plus the live LiDAR (obstacle layer: new chairs). `button_approach`
  asks AMCL for a few no-motion updates before it moves (AMCL otherwise updates only after
  0.25 m / 0.2 rad). Part 6 reads the code from `qr_target.yaml` (`qr_file:=`).
- **Testing (user):** Claude plays the operator — the real `turtlebot3_teleop teleop_keyboard`
  driven through a pseudo-terminal (`scripts/keyboard_operator.py`), and the RViz click as the
  same `/initialpose` message with a human-like error (±0.2 m, ±10°) at random start poses
  (`scripts/m95_make_starts.py`).
- **Found so far:** the keyboard program ramps the speed (stopping from 0.18 m/s took 3.6 s):
  the operator drives at 0.10 m/s, stops before turning and turns with hysteresis (it drove
  circles, then turned left and right in turn). Hector lost its pose in two mapping tries (at a
  door; after 1.1 m of a slow turn: heading spun 180° in 3 s while the robot stood) with a load
  of 9–16 on 4 cores. The user cannot close Firefox in the VM (~50 % CPU). Lighter load for
  mapping: Gazebo window off (RViz shows the robot, map and camera), `qr_detector` 2 images/s,
  turning 0.25 rad/s; leftover `static_transform_publisher` processes of old runs killed (they
  would also fight AMCL's map → odom).
- **User's corrections and choices (2026-12-04, later):** the scanning is LiDAR-based and the
  camera only checks for QR codes in passing (the operator route had stopped 6 s in front of
  the code — removed; `qr_mapper` also takes readings from 1.5–2 m when no closer ones exist).
  The user then drove phase 1 himself (Claude opened a keyboard window); after Hector losses in
  the house (a fast turn; a jump in the east room) and the Gazebo/RViz windows closing by
  themselves in VMware, the user chose a **simpler world: the TurtleBot3 arena**
  (`worlds/turtlebot3_world_qr.world`, target on the north face). Second run: complete map,
  Hector ≤ 10 cm (saved as `maps/generated/turtle1/`, force-added to Git); the code's position
  from the first run (8 readings, < 1 cm; same start pose → same map frame).
- **Phase 2 result:** random start (1.88, -0.27, -105°), click error 18 cm / 8° played by Claude;
  AMCL refined it before moving; a chair appeared on the way and was avoided (10.8 cm); final
  pose camera–code 0.3008 m, sideways 0.3 mm, 0.06°. `test_results/m95/README.md`.

---

## Open items

| ID | Item | Check at | Notes |
|---|---|---|---|
| O-001 | Arduino Uno R3 pins: touchscreen shield vs. L298N | M7 | Shield model unknown. Common Uno TFT shields leave ~4–5 free pins; L298N normally needs 6. Possible fixes: different wiring scheme, different motor driver, or separate board for the display. Shield model needed by M7. |
| O-002 | Pi 5 power-bank 5 A negotiation and runtime | Pi setup / M7 | See D-002. |
| O-003 | Package compatibility with Humble (RPLIDAR C1 driver, SO-101 software) | M7–M8 | Gazebo/TurtleBot3 part resolved by D-004; SLAM resolved by D-005; frontier exploration resolved by D-008. Remaining items: verify each before installing, at the milestone that needs it. |
| O-004 | Odometry source on the real TS100 (no wheel encoders, no IMU) | Before M7 | Only the LiDAR is available, so odometry must come from scan matching (laser odometry, e.g. a scan-to-scan matcher feeding `odom → base_footprint`). Select and verify a Humble-compatible package; consider testing SLAM in simulation with laser odometry instead of wheel odometry before hardware. Adding an IMU or encoders would be a hardware change requiring user approval. Note (M3): simulated `/odom` is ground truth (diff-drive `odometry_source` default = world), so simulation SLAM results are optimistic; test with LiDAR-only odometry in simulation before hardware. |
| O-005 | Occasional SLAM scan-match jumps with the 3.5 m simulated LiDAR | M5 | Seen when the robot left the house (up to 2.5 m, corrected by loop closure) and once early in an aborted run (22 cm). The indoor house run passed (max 5.4 cm over 20 m). Watch during exploration in the house; tune SLAM if it recurs. |
| O-006 | Robot can drive onto low objects the 2D LiDAR cannot see | M5 | M4 Run 2 (house): robot ended at (-6.55, 4.67) with pitch 16.7° on a low object below the scan plane (≈ 0.17 m); Nav2 reported failure correctly but neither recoveries nor teleop freed it. Relevant for exploration in the house and for the real robot (RPLIDAR C1 is also 2D). Options to evaluate: keep-out areas, tilt/no-progress detection in the mission logic, test layouts without low objects. No new sensor without user approval. |
| O-007 | Global costmap closed the 0.7 m doorway in the house | Resolved in M4; watch in M5 | Cause: circular `robot_radius` 0.22 m inflated one noise cell so the whole gap became "inscribed". Fix in `config/nav2_params.yaml`: real Waffle footprint polygon and `inflation_radius` 0.55 → 0.35 m. Verified by M4 Run 4 (through the doorway and back). The real TS100 needs its own footprint and inflation values. |

All other open engineering questions from specification section 14 remain open.
