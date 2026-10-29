# Autonomous Gas-Response Robot

An autonomous mobile robot that demonstrates a gas-leak emergency-response workflow:
it records its starting pose, explores an unknown environment with LiDAR SLAM and
frontier exploration, detects a designated gas-shutoff button with a custom YOLO model,
positions its tracked chassis, presses the button with an SO-101 arm, checks a nearby LED
with the arm-mounted camera, and returns to its starting pose.

> **Safety boundary:** This is a robotics development demonstrator, not a certified
> gas-safety system. LED illumination confirms an indicator response only; it does not
> prove that gas flow has stopped. Do not use it as the sole response to a real gas leak.

## Quick status

See [PROJECT_STATUS.md](PROJECT_STATUS.md) for the current milestone, verified progress,
blockers, and the exact next step.

## Key documents

| Document | Purpose |
|---|---|
| [Specification v1.0 (PDF)](docs/specification/Autonomous_Gas_Response_Robot_Specification_v1.0.pdf) | Original consolidated specification |
| [DECISIONS.md](DECISIONS.md) | Confirmed decisions, rationale, and open items (overrides the spec where they differ) |
| [PROJECT_STATUS.md](PROJECT_STATUS.md) | Current milestone and next step |
| [CHANGELOG.md](CHANGELOG.md) | Meaningful changes to code and architecture |
| [docs/MASTER_PROMPT.md](docs/MASTER_PROMPT.md) | Master prompt for the AI development assistant |
| [docs/recovery.md](docs/recovery.md) | Rebuild the development PC from scratch; resume work in a new session |
| [docs/development_environment.md](docs/development_environment.md) | Installed versions and compatibility (M1) |
| [docs/simulation_guide.md](docs/simulation_guide.md) | Simulation results and reference (M2+) |
| [src/gas_robot_bringup/docs/](src/gas_robot_bringup/docs/README.md) | One guide per runnable part (simulation, RViz, teleop, …) |

## Hardware (summary)

Raspberry Pi 5 · Arduino Uno R3 · TS100 tracked chassis + L298N · RPLIDAR C1 ·
SO-101 arm (Bus Servo Adapter A) · arm-mounted USB webcam · Arduino touchscreen shield ·
independent physical E-stop.

## Software (summary)

ROS 2 Humble. Development PC: Ubuntu 22.04 in VMware. Raspberry Pi 5: Humble in Docker
(see [DECISIONS.md](DECISIONS.md), D-001). Simulation: TurtleBot3 Waffle in Gazebo.
