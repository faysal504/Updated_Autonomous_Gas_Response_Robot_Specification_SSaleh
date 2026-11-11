# Part 5 — Exploration (Frontier Exploration)

**Files:** `launch/5_exploration.launch.py`, `config/exploration_params.yaml`
**Purpose:** the robot explores an unknown place by itself. It looks for *frontiers* — borders
between free space it already knows and space it has not seen yet — drives to them one after
another with Nav2, and returns to its start pose when no frontiers remain.
Package: `frontier_exploration_ros2` v1.6.1 (decision D-008), built from source in
`src/third_party/` (fetched by `scripts/get_dependencies.sh`).

## Run

Development PC (VMware Ubuntu), five terminals, in this order. In each:
`cd ~/gas_response_robot && source install/setup.bash`

| Terminal | Command | Wait for |
|---|---|---|
| 1 | `ros2 launch gas_robot_bringup 1_simulation.launch.py gui:=false` | `Successfully spawned entity [waffle]` |
| 2 | `ros2 launch gas_robot_bringup 3_slam.launch.py` | `Registering sensor` |
| 3 | `ros2 launch gas_robot_bringup 4_navigation.launch.py` | `Managed nodes are active` |
| 4 | `ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation` | RViz shows the map |
| 5 | `ros2 launch gas_robot_bringup 5_exploration.launch.py` | robot starts moving by itself |

Do not click goals in RViz while exploring. The run is over when terminal 5 prints
`No more frontiers found` and then `Returned to start pose`.

## What it starts

| Node | Reads | Sends / publishes |
|---|---|---|
| `frontier_explorer` | `/map` (SLAM), `/global_costmap/costmap`, `/local_costmap/costmap`, TF `map → base_footprint` | goals to Nav2 (`navigate_to_pose` action), `/explore/frontiers` (markers), `exploration_complete` (event) |

How one cycle works:

1. Record the start pose (first valid pose on the map).
2. Find frontiers on the map; ignore very small ones (`min_frontier_size_cells`).
3. Choose the order to visit them (short travel, large unknown area behind them).
4. Send the first one to Nav2. If the area is revealed before the robot arrives, the goal is
   replaced by the next one (`Goal canceled` in the Nav2 log is normal here).
5. Repeat until no frontiers remain, then drive back to the start pose.

## Options

| Argument | Default | Meaning |
|---|---|---|
| `params_file:=<path>` | `config/exploration_params.yaml` | Use another exploration parameter file |

## What can be edited (`config/exploration_params.yaml`)

Lines changed from the upstream file are marked `PROJECT`.

| Key | Value | Meaning |
|---|---|---|
| `return_to_start_on_complete` | `true` | Drive back to the start pose when exploration ends |
| `max_linear_speed_vmax` | `0.26` | Robot top speed used to estimate travel time [m/s] |
| `goal_preemption_lidar_range_m` | `3.5` | LiDAR range used to decide that a frontier is already revealed [m] |
| `min_frontier_size_cells` | `5` | Smallest frontier that counts (map cells of 5 cm) |
| `frontier_suppression_enabled` | `false` | Temporarily skip frontier areas that keep failing |
| `autostart` | `true` | Start exploring immediately |

## Results

Details in `test_results/m5/README.md` (2026-11-11/12):

- `turtlebot3_world`: three runs explored the whole arena in 50–70 s and returned to the
  start (within 0.24 m); one run stood still in front of a pillar.
- `turtlebot3_world_closed_bay`: everything reachable explored, the closed bay left unknown,
  returned to the start (2 runs).
- `square_room_static`: explored in 75 s and returned to the start (0.21 m) with the pure
  pursuit controller; stood still with the previous controller.
- Nav2 stopped during exploration: the explorer reported the aborted goal and waited; it did
  not report "exploration complete".

Layouts: `world:=turtlebot3_world` (default), `world:=turtlebot3_world_closed_bay`,
`world:=square_room_static x_pose:=0.0 y_pose:=0.0` in the Part 1 command.

## Troubleshooting

| Symptom | Likely cause | What to do |
|---|---|---|
| `package 'frontier_exploration_ros2' not found` | Third-party package not fetched or not built | `scripts/get_dependencies.sh`, then `colcon build --symlink-install`, then `source install/setup.bash` |
| Robot does not move | Nav2 (Part 4) or SLAM (Part 3) not running | Start Parts 1, 3, 4 first and wait for `Managed nodes are active` |
| Robot turns left and right on the spot and terminal 5 repeats the same `Sending frontier goal` | Controller cannot advance past an obstacle, and the repeated goal keeps restarting Nav2's stuck timer | Stop Part 5 with `Ctrl+C`; note the pose; see `test_results/m5/README.md` run 2 |
