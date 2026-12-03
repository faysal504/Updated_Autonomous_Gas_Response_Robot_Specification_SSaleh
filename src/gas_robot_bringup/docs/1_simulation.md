# Part 1 — Simulation

**File:** `launch/1_simulation.launch.py`
**Purpose:** start a Gazebo Classic 11 world with a TurtleBot3 Waffle, the stand-in for the
real TS100 robot during navigation development.

## Run

Development PC (VMware Ubuntu). Close Firefox first to free RAM.

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 launch gas_robot_bringup 1_simulation.launch.py
```

Stop with `Ctrl+C`.

Expected: Gazebo window with the robot among hexagonal pillars; terminal shows
`Successfully spawned entity [waffle]`.

## What it starts

| Process | Role |
|---|---|
| `gzserver` | Physics engine and simulated sensors |
| `gzclient` | Gazebo 3D window (can be closed without stopping the simulation) |
| `robot_state_publisher` | Publishes the robot's fixed TF frames from its URDF |
| `spawn_entity.py` | Inserts the robot into the world, then exits |

Nodes running inside Gazebo (from the robot model):

| Node | Publishes / subscribes |
|---|---|
| `/turtlebot3_laserscan` | publishes `/scan_raw` with `lidar:=c1` (filtered into `/scan` by `scan_body_filter`), `/scan` with `lidar:=lds` |
| `/turtlebot3_imu` | publishes `/imu` |
| `/turtlebot3_diff_drive` | subscribes `/cmd_vel`, publishes `/odom` and TF `odom → base_footprint` |
| `/turtlebot3_joint_state` | publishes `/joint_states` (wheel angles) |
| `/camera_driver` | publishes `/camera/image_raw`, `/camera/camera_info` |

## Options (no code change needed)

| Argument | Default | Meaning |
|---|---|---|
| `world:=<name or path>` | `turtlebot3_world` | Map layout. A name is looked up in this package's `worlds/` folder, then in `turtlebot3_gazebo` (e.g. `turtlebot3_world_closed_bay`, `turtlebot3_house`); a full path also works. A wrong name stops the launch with `World '...' not found` |
| `robot:=gas_robot` | `waffle` | Which robot. `gas_robot` = the project's own robot from SolidWorks (`models/gas_robot/`, `urdf/gas_robot.urdf`; M5.9, D-015): one body, RPLIDAR C1 at the front (always `lidar:=c1`), SO-101 arm fixed, moves about its two track frames `left_track_link` / `right_track_link`. `scan_body_filter` also removes the 150–210° sector (arm base behind the LiDAR). Arm camera (M5.9 N, D-016): `/camera/image_raw` 640 × 480, where the arm's zero pose would hold it (x 0.28, z 0.39 m); Gazebo draws the robot without the moving arm links. Nav2 shape: Part 4 `robot:=gas_robot` |
| `x_pose:=<m>` | `-2.0` | Robot start X |
| `y_pose:=<m>` | `-0.5` | Robot start Y |
| `gui:=false` | `true` | Run without the Gazebo 3D window. The simulation still runs; watch it in RViz. Lighter on the PC (use it if the laptop overheats or shuts down) |
| `lidar:=lds` | `c1` | LiDAR of the simulated robot. `c1` = the project's RPLIDAR C1 (10 Hz, 500 samples, 0.05–12 m), model in `models/turtlebot3_waffle_c1/` of this package. `lds` = the original TurtleBot3 LDS (5 Hz, 360 samples, 0.12–3.5 m), used for the M2–M5.5 test results |
| `lidar_max_range:=<m>` | (12) | `lidar:=c1` only: another maximum range, e.g. `3.5` to repeat results recorded with 3.5 m |
| `odom:=none` | `gazebo` | `none` = like the real TS100 (no encoders, no IMU): Gazebo publishes no TF `odom → base_footprint`, and the true pose only on `/odom_ground_truth` (for error measurements). Use with `3_slam_hector.launch.py odom:=hector` |

Examples:

```bash
# Start somewhere else (the mission must work from any start pose)
ros2 launch gas_robot_bringup 1_simulation.launch.py x_pose:=0.5 y_pose:=0.5

# Another built-in layout (a house; tested at M3)
ros2 launch gas_robot_bringup 1_simulation.launch.py world:=turtlebot3_house

# The arena with a closed-off bay (M5 test of an unreachable area)
ros2 launch gas_robot_bringup 1_simulation.launch.py world:=turtlebot3_world_closed_bay

# A big building: 24 m x 16 m, ring corridor about 64 m round (M5.7)
ros2 launch gas_robot_bringup 1_simulation.launch.py world:=big_building x_pose:=-10.0 y_pose:=0.0

# No 3D window (lighter)
ros2 launch gas_robot_bringup 1_simulation.launch.py gui:=false

# The original TurtleBot3 LiDAR (to repeat the M2-M5.5 results)
ros2 launch gas_robot_bringup 1_simulation.launch.py lidar:=lds
```

Other built-in worlds are in `/opt/ros/humble/share/turtlebot3_gazebo/worlds/`. A start pose
inside an obstacle makes the robot spawn stuck; pick a free spot.

List every argument: `ros2 launch gas_robot_bringup 1_simulation.launch.py --show-args`

## Settings inside the file

| Constant | Value | Meaning |
|---|---|---|
| `ROBOT_MODEL` | `waffle` | TurtleBot3 model (`burger`, `waffle`, `waffle_pi`); set so no `export` is needed |
| `SPAWN_TIMEOUT` | `120` s | How long to wait for Gazebo before giving up on spawning (default 30 s was too short on the first VMware launch) |

## Simulated robot properties (read-only reference)

These come from the TurtleBot3 model. With `lidar:=c1` (default) the robot is this project's
copy `models/turtlebot3_waffle_c1/model.sdf`, which differs from the installed model
(`/opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf`) only in the
LiDAR (decision D-012). Never edit files under `/opt`.

| Item | Value |
|---|---|
| LiDAR, `lidar:=c1` (default) | RPLIDAR C1 specification: 500 samples over 360° (0.72°), 10 Hz, range 0.05–12 m, noise σ 0.015 m, resolution 15 mm, frame `base_scan`; raw `/scan_raw`, filtered `/scan` (see below) |
| LiDAR, `lidar:=lds` | TurtleBot3 LDS: 360 samples over 360°, 5 Hz, range 0.12–3.5 m, noise σ 0.01 m |
| IMU | 200 Hz, frame `imu_link` |
| Camera | 1920×1080, 30 Hz, horizontal FOV 59°, frame `camera_rgb_frame` |
| Drive | Differential drive, wheel separation 0.287 m, wheel diameter 0.066 m, max wheel acceleration 1.0, odometry at 30 Hz |
| Speed limit | Not enforced by the simulator; the teleop node limits it (see [teleop.md](teleop.md)) |

The simulated C1 follows the full specification (decision D-013): range 0.05–12 m (the model's
LiDAR housing has the C1's 55.6 mm diameter so the rays do not hit it), 10 Hz, 500 samples.
Gazebo cannot simulate the shorter range on black surfaces (6 m).

**Body filter.** With a 6 or 12 m range Gazebo's ray sensor returns false readings of
0.07–0.24 m in front of the robot in the small worlds (`turtlebot3_world`, `square_room_static`;
not in `big_building`; cause not found, robot tilt ruled out). So the C1 model publishes the raw
scan on `/scan_raw`, and the node `scan_body_filter` (started by this launch file) removes every
reading within 0.25 m — the robot's own body — and publishes `/scan`, which everything else
uses. Checked 2026-11-17: 5 000–6 000 false readings in `/scan_raw`, none in `/scan`. The real
robot needs the same filter (chassis, SO-101 arm).

## Checks

```bash
ros2 topic list                 # /scan /odom /imu /cmd_vel /tf ...
ros2 topic hz /scan             # ≈ 10 Hz with lidar:=c1, ≈ 5 Hz with lidar:=lds
                                #   (slightly less in wall time when the real-time factor < 1)
ros2 topic echo --once /scan --field header.frame_id    # base_scan
```

## Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| World but no robot | Spawn timed out, or a previous Gazebo still running | Stop everything with `Ctrl+C`; check `ps aux \| grep gz`; relaunch |
| `Package 'gas_robot_bringup' not found` | Workspace not sourced | `source ~/gas_response_robot/install/setup.bash` |
| Very slow simulation | RAM/CPU pressure in the VM | Close Firefox; close the Gazebo window (`gzclient`) — the simulation keeps running |

## Differences from the real robot

Waffle has wheel encoders and a body-mounted camera; the real TS100 has tracks, no encoders,
and the camera on the SO-101 arm. See `docs/simulation_guide.md`.
