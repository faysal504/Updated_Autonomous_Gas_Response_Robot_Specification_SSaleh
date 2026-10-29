# Simulation Guide

TurtleBot3 Waffle in Gazebo Classic 11 on the development PC (VMware Ubuntu 22.04, ROS 2 Humble).
Setup: `docs/development_environment.md`. How to run each part (with what can be edited):
`src/gas_robot_bringup/docs/`. This file records milestone results and reference facts.

## M3 — SLAM and localization (summary)

SLAM Toolbox (D-005) builds maps of `turtlebot3_world` and `turtlebot3_house`
(`maps/reference/`). Localization error measured against ground-truth odometry: world max
2.8 cm / 1.4° over 18.3 m; house (inside) max 5.4 cm / 0.8° over 20.2 m. Full results:
`test_results/m3/README.md`. Guide: `src/gas_robot_bringup/docs/3_slam.md`.

**Important:** the Gazebo diff-drive plugin's `odometry_source` is not set in the Waffle model,
so it defaults to the world (true) pose — `/odom` has no drift in simulation. Real-robot
odometry will be much worse (O-004).

## M4 — Navigation (in progress)

Nav2 with the official Humble parameters (D-006), running with SLAM. First click goal succeeded
in 13.7 s. Guide: `src/gas_robot_bringup/docs/4_navigation.md`.

## M2 — Simulation platform

Verified 2026-10-28.

### Launch

Run each command in its own terminal on the development PC. Close Firefox first to free RAM.

```bash
# Terminal 1 — Gazebo with TurtleBot3 Waffle
export TURTLEBOT3_MODEL=waffle
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Terminal 2 — RViz with simulation time
ros2 run rviz2 rviz2 -d /opt/ros/humble/share/turtlebot3_gazebo/rviz/tb3_gazebo.rviz \
  --ros-args -p use_sim_time:=true

# Terminal 3 — keyboard teleoperation (w/x speed, a/d turn, s or space stop)
export TURTLEBOT3_MODEL=waffle
ros2 run turtlebot3_teleop teleop_keyboard
```

`turtlebot3_bringup/rviz2.launch.py` is not used: it does not set `use_sim_time`, so RViz would
use wall time while Gazebo data carries simulation time.

### Results

| Check | Result |
|---|---|
| Repeatable spawn | 3/3 launches spawned; `spawn_entity.py` finished in 1.2–2.0 s |
| Real-time factor | 0.89 (`/performance_metrics`) |
| RViz | Robot model and laser scan displayed; no errors in the Displays panel |
| Teleoperation | Robot moved in Gazebo and RViz; scan points stayed on the obstacles in the `odom` frame |

### Topics

| Topic | Type | Frame | Measured rate |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | `base_scan` | 4.9 Hz |
| `/odom` | `nav_msgs/Odometry` | `odom` → child `base_footprint` | 28.5 Hz |
| `/imu` | `sensor_msgs/Imu` | `imu_link` | 193 Hz |
| `/joint_states` | `sensor_msgs/JointState` | — | 27 Hz |
| `/cmd_vel` | `geometry_msgs/Twist` | — | input |
| `/camera/image_raw` | `sensor_msgs/Image` | `camera_rgb_frame` | not measured |
| `/clock` | `rosgraph_msgs/Clock` | — | 9 Hz |

Rates are measured in wall time and are slightly below nominal (5 / 30 / 200 / 30 Hz) because
of the real-time factor.

Simulated LiDAR: 360° (`angle_min` 0, `angle_max` 6.28 rad), range 0.12–3.5 m.

### TF tree

```
odom
└── base_footprint          (dynamic, ~30 Hz, from the diff-drive plugin)
    └── base_link
        ├── base_scan       (LiDAR)
        ├── imu_link
        ├── camera_link
        │   ├── camera_rgb_frame → camera_rgb_optical_frame
        │   └── camera_depth_frame → camera_depth_optical_frame
        ├── wheel_left_link, wheel_right_link   (~20 Hz)
        └── caster_back_left_link, caster_back_right_link
```

No `map` frame yet; SLAM provides it at M3.

### Differences from the real robot

| Item | Simulation | Real robot | Impact |
|---|---|---|---|
| Base | Differential drive with wheel encoders (good odometry) | TS100 tracks, no encoders | Real odometry will be much worse; SLAM must compensate (M3/M7) |
| LiDAR range | 3.5 m | RPLIDAR C1, longer range (verify from datasheet) | Map/costmap parameters must be retuned for hardware |
| Camera | Fixed on the body | On the SO-101 arm (moves with joints) | Simulated camera is not part of the design |
| Arm | None | SO-101 | Arm is physical-only (mock interface in simulation) |
