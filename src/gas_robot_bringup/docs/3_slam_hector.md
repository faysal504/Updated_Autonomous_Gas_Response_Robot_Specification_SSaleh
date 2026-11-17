# Part 3 (Hector) — SLAM from the LiDAR alone

**Files:** `launch/3_slam_hector.launch.py`, `config/hector_mapping.yaml`, `rviz/slam.rviz`
**Purpose:** build a map and track the robot's pose **from the LiDAR only**, without wheel
odometry and without an IMU — the situation of the real TS100 (decision D-011). Package:
`hector_mapping` from an unofficial ROS 2 Humble port of Hector SLAM, built from source in
`src/third_party/hector_slam` (see `dependencies.repos`).

This is an alternative to [Part 3 with SLAM Toolbox](3_slam.md). Run one of the two, never both.

## Run

Development PC (VMware Ubuntu), each in its own terminal, in this order:

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 launch gas_robot_bringup 1_simulation.launch.py          # terminal 1 — wait for the robot
ros2 launch gas_robot_bringup 3_slam_hector.launch.py         # terminal 2
ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam   # terminal 3
export TURTLEBOT3_MODEL=waffle && ros2 run turtlebot3_teleop teleop_keyboard   # terminal 4
```

First time only (or after cloning the repository): fetch and build the third-party packages:

```bash
cd ~/gas_response_robot && scripts/get_dependencies.sh && colcon build --symlink-install
```

**Turn slowly.** Hector has no odometry to tell it how far the robot turned between two scans;
it finds the turn by matching the new scan to the map. If the robot turns too far between two
scans, the match fails and the map breaks up. See "Turn speed" below.

## Without any odometry (like the real TS100)

```bash
ros2 launch gas_robot_bringup 1_simulation.launch.py odom:=none        # no odom TF from Gazebo
ros2 launch gas_robot_bringup 3_slam_hector.launch.py odom:=hector     # Hector provides it
ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation
ros2 launch gas_robot_bringup 4_navigation.launch.py                   # Nav2 unchanged
ros2 launch gas_robot_bringup 5_exploration.launch.py                  # optional
```

With `odom:=hector` the launch file adds a fixed identity `map → odom` and the node
`hector_odometry` (`nodes/hector_odometry.py`), which turns Hector's pose (`/slam_out_pose`,
one per scan) into TF `odom → base_footprint` (re-sent at 30 Hz, moved forward by the last
velocity for at most 0.2 s) and `/odom` with the velocity estimated from the last two poses.
The true pose for error measurements is on `/odom_ground_truth`
(`scripts/hector_error_monitor.py`). Tested 2026-11-17: exploration of `turtlebot3_world`
complete in 39 s and back to start, max error 2.8 cm / 0.92° (`test_results/hector/README.md`).

## What it starts

| Node | Reads | Publishes |
|---|---|---|
| `hector_mapping` (`hector_mapping_node`) | `/scan`, TF `base_footprint → base_scan` | `/map`, `/slam_out_pose`, `/poseupdate`, TF `map → odom` |

Hector computes the robot pose in `map` by scan matching, then publishes `map → odom` so that
the TF tree stays `map → odom → base_footprint` (the same tree as with SLAM Toolbox; Nav2 needs
it). In the simulation `odom → base_footprint` still comes from Gazebo, but Hector does **not**
use it to estimate the pose (`use_tf_pose_start_estimate: false`).

**The map frame starts at the robot's start pose**: in `map` the robot starts at (0, 0) facing
+x, whatever its position in the Gazebo world. (With SLAM Toolbox, `map` equals the Gazebo
world frame.) Goals written in world coordinates (test scripts of M4–M5.5) must be converted.

## What can be edited (`config/hector_mapping.yaml`)

| Parameter | Value | Effect |
|---|---|---|
| `map_resolution` | 0.05 m | Map cell size (same as Nav2) |
| `map_size` | 1024 cells | Map is 51.2 m × 51.2 m, robot starts in the middle |
| `map_multi_res_levels` | 2 | Coarse-to-fine matching (0.05 m and 0.10 m maps) |
| `map_update_distance_thresh` / `map_update_angle_thresh` | 0.4 m / 0.06 rad | Movement before a scan is added to the map |
| `laser_min_dist` / `laser_max_dist` | 0.15 m / 12 m | LiDAR points used (12 m = RPLIDAR C1) |
| `use_tf_pose_start_estimate` | false | Do not use odometry: pose from the LiDAR only |
| `pub_map_odom_transform` | true | Publish `map → odom` |

Edit the file, then restart Part 3 (no rebuild needed with `--symlink-install`).

## Save a map

Same as with SLAM Toolbox:

```bash
ros2 run nav2_map_server map_saver_cli -f maps/generated/<name> --ros-args -p use_sim_time:=true
```

## Measuring accuracy and turn speed

`/odom` is ground truth in the simulation and Hector ignores it, so any change of `map → odom`
from its start value is Hector's error. Record it with `scripts/slam_error_monitor.py` while
`scripts/wander_drive.py` drives the robot on its own (forward, turning in place at a set
speed before obstacles):

```bash
python3 scripts/slam_error_monitor.py /tmp/run.csv &            # start before driving
python3 scripts/wander_drive.py 180 0.26 1.0 1                  # 180 s, 0.26 m/s, turn 1.0 rad/s, seed 1
kill -INT %1                                                    # prints the maximum errors
```

Criterion (as M3): position error < 10 cm and heading error < 5° for the whole run.

### Turn speed

Tested 2026-11-17 in `turtlebot3_world`, forward 0.26 m/s, 180 s per run:

| LiDAR | Turn speed | Turn between two scans | Result |
|---|---|---|---|
| LDS 5 Hz | 0.5 rad/s | 5.7° | ✅ 3.5 cm / 0.65° over 41 m |
| LDS 5 Hz | 1.0 rad/s | 11.5° | ❌ pose lost after 1.4 m |
| C1 10 Hz | 0.5 rad/s | 2.9° | ✅ 3.0 cm / 0.70° over 31 m |
| C1 10 Hz | 1.0 rad/s | 5.7° | ✅ two runs: 4.3 cm / 1.08° and 2.0 cm / 1.70° over 35 m |
| C1 10 Hz | 1.25 rad/s | 7.2° | ❌ pose lost after 4.2 m |
| C1 10 Hz | 1.5 rad/s | 8.6° | ❌ pose lost after 7.8 m |

**Highest turn speed that passed with the C1: 1.0 rad/s** (Nav2's current limit). The limit is
about 6–7° of turn between two scans. Details: `test_results/hector/README.md`.

## Limitations to explain

- No loop closure: drift that builds up is not corrected later (SLAM Toolbox can do this).
- The scan rate limits the turn speed (see above). The real RPLIDAR C1 scans at about 10 Hz,
  like the simulated one with `lidar:=c1`.
- Since D-013 the simulated C1 sees 12 m like the real one (6 m on black surfaces is not
  simulated), and readings within 0.25 m are removed (`scan_body_filter`, see
  [1_simulation.md](1_simulation.md)). The turn-speed results above were recorded with 3.5 m.
- Big buildings: the map is 51.2 m × 51.2 m (`map_size` 1024), up to 25.6 m from the start.
  Tested in `big_building` (24 m × 16 m, 63 m tour): max error 7.3 cm, complete map
  (`test_results/big_building/`, `test_results/c1_spec/`). Hector has no loop closure; an
  experiment with SLAM Toolbox on top of Hector (`3_slam_combined.launch.py`) was worse and is
  not used (D-013).

## Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| Map breaks up, walls doubled or rotated | Turned too fast for the scan rate | Restart Part 3; turn slower |
| `lookupTransform base_footprint to base_scan timed out` once at start | First scan arrived before the robot's TF | Harmless if it does not repeat |
| No `/map` | Part 1 not running, or no `/scan` | `ros2 topic hz /scan` |
