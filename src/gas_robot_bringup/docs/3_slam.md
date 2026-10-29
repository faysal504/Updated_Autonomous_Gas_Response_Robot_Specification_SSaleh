# Part 3 — SLAM (Mapping and Localization)

**Files:** `launch/3_slam.launch.py`, `config/slam_toolbox_mapping.yaml`, `rviz/slam.rviz`
**Purpose:** build a map of an unknown place from the LiDAR and, at the same time, keep track
of where the robot is on that map (Simultaneous Localization And Mapping). Package: SLAM Toolbox
2.6.10 (decision D-005). No IMU is used (specification hardware has none).

## Run

Development PC (VMware Ubuntu), each in its own terminal, in this order:

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 launch gas_robot_bringup 1_simulation.launch.py          # terminal 1 — wait for the robot
ros2 launch gas_robot_bringup 3_slam.launch.py                # terminal 2 — wait for "Registering sensor"
ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=slam   # terminal 3
export TURTLEBOT3_MODEL=waffle && ros2 run turtlebot3_teleop teleop_keyboard   # terminal 4
```

Drive slowly; the map grows every few seconds. SLAM starts before RViz so the `map` frame
exists when RViz opens.

## What it starts

| Node | Reads | Publishes |
|---|---|---|
| `slam_toolbox` (`async_slam_toolbox_node`) | `/scan`, TF `odom → base_footprint` | `/map` (occupancy grid), TF `map → odom` |

**The map** (`/map`): a grid of 5 cm cells — white = free, black = obstacle, grey = unknown.
Grey areas next to white areas are *frontiers*, which exploration (Part 5) will visit.

**`map → odom`**: odometry drifts over time; SLAM matches each scan against the map and
publishes this correction so the robot's pose on the map stays right. RViz therefore uses
`map` as its fixed frame.

**Async mode**: SLAM processes the newest scan when it is free and skips the rest, so it keeps
up in real time on a slow PC (the alternative, sync mode, processes every scan).

## Options

| Argument | Default | Meaning |
|---|---|---|
| `slam_params_file:=<path>` | `config/slam_toolbox_mapping.yaml` | Use another parameter file |

## What can be edited (`config/slam_toolbox_mapping.yaml`)

The file is the upstream default with one change, marked `PROJECT`.

| Parameter | Value | Effect |
|---|---|---|
| `resolution` | 0.05 m | Map cell size. Smaller = finer map, more memory/CPU |
| `max_laser_range` | **3.5 m** (upstream 20) | Readings used for the map. Matches the simulated LiDAR; re-tune for the RPLIDAR C1 |
| `map_update_interval` | 5.0 s | How often `/map` is republished |
| `minimum_travel_distance` / `minimum_travel_heading` | 0.5 m / 0.5 rad | Movement needed before a new scan is added |
| `do_loop_closing` | true | Recognise places seen before and correct the whole map |
| `mode` | mapping | `localization` would localize on a saved pose graph instead |
| `base_frame` / `odom_frame` / `map_frame` | base_footprint / odom / map | Frame names |

Edit the file, then restart Part 3 (no rebuild needed with `--symlink-install`).

## Save a map

While SLAM runs, in another terminal:

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 run nav2_map_server map_saver_cli -f maps/generated/<name> --ros-args -p use_sim_time:=true
```

Creates `<name>.pgm` (image) and `<name>.yaml` (resolution 0.05, origin, thresholds).
`maps/generated/` is ignored by Git; good maps are copied to `maps/reference/` on purpose.

Reference maps from M3: `maps/reference/turtlebot3_world` (5.6 × 5.2 m) and
`maps/reference/turtlebot3_house` (14.8 × 10.4 m, several rooms).

## Measuring localization accuracy

In this simulation `/odom` is **ground truth** (the Gazebo diff-drive plugin reports the
robot's true pose by default). So any change of `map → odom` from its start value is SLAM
error. `scripts/slam_error_monitor.py` records it:

```bash
cd ~/gas_response_robot && source install/setup.bash
python3 scripts/slam_error_monitor.py test_results/m3/<name>.csv   # start before driving; Ctrl+C to stop
```

M3 results (criterion: position error < 10 cm, heading error < 5°):

| Layout | Distance | Max position error | Max heading error | Result |
|---|---|---|---|---|
| `turtlebot3_world` | 18.3 m | 2.8 cm | 1.4° | ✅ |
| `turtlebot3_house`, inside the house | 20.2 m | 5.4 cm | 0.8° | ✅ (run then ended by a PC power-off) |

Details and the invalid/aborted house runs: `test_results/m3/README.md`.

## Limitations to explain

- Simulation odometry is perfect; the real TS100 has no encoders and no IMU, so SLAM will
  depend on the LiDAR alone (open item O-004).
- With a 3.5 m LiDAR, large open areas give few features; a run that left the house showed
  wrong scan matches (errors up to 2.5 m), later corrected by loop closure.

## Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| RViz: "Frame [map] does not exist" | RViz started before SLAM, or SLAM not running | Start Part 3, then RViz |
| Map does not grow | Robot not moving enough (0.5 m / 0.5 rad) or no `/scan` | Drive further; `ros2 topic hz /scan` |
| Doubled walls | Wrong scan match (fast turns, featureless area) | Drive slower; stay where walls are within 3.5 m |
