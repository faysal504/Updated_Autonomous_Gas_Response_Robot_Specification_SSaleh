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
