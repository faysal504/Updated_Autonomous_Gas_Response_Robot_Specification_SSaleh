# Project Status

_Last updated: 2026-10-29_

## Current milestone

**M4 — Nav2 and recovery** (in progress)

M4 acceptance criteria (from the specification):

- [x] Goal navigation with obstacle avoidance works — first goal succeeded (2026-10-29):
      (-2.00, -0.50) → (0.42, 0.04) between the pillars in 13.7 s, with SLAM, no errors
- [ ] Repeated navigation tests pass (several goals, both layouts)
- [ ] Failures are detected rather than silently treated as success (e.g. unreachable goal)
- [ ] Return to a saved start pose

How to run: `src/gas_robot_bringup/docs/4_navigation.md`.

## Completed milestones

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
| Development PC (VMware, Ubuntu 22.04.5) | Verified (see `docs/development_environment.md`) |
| ROS 2 Humble on PC | Installed (`ros-humble-desktop`) |
| Gazebo Classic 11 + TurtleBot3 + Nav2 + SLAM Toolbox on PC | Installed; used in M2–M4 |
| Workspace | `~/gas_response_robot` (package `gas_robot_bringup`, Parts 1–4) |
| Frontier exploration package | Not chosen (M5, O-003) |
| Raspberry Pi 5 host OS + Humble Docker | Not started |
| Hardware | Not yet inventoried |

## Blockers

- The laptop powered off twice during heavy simulation (house world with Gazebo, SLAM, RViz).
  Mitigation: keep the charger connected; use `gui:=false` in Part 1.

## Open items (not blocking now)

See `DECISIONS.md` → Open items (O-001 to O-005).

## Next step

M4: run repeated Nav2 goals in `turtlebot3_world` (e.g. five goals around the pillars) and record
success/time; then test an unreachable goal to confirm Nav2 reports failure.
