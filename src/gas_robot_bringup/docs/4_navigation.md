# Part 4 — Navigation (Nav2)

**Files:** `launch/4_navigation.launch.py`, `config/nav2_params.yaml`, `rviz/navigation.rviz`
**Purpose:** click a goal on the map; Nav2 plans a path and drives the robot there while
avoiding obstacles. Runs together with SLAM (navigating while mapping), which matches the
mission: the environment is unknown and there is no saved map.

## Run

Development PC (VMware Ubuntu), four terminals, in this order. In each:
`cd ~/gas_response_robot && source install/setup.bash`

| Terminal | Command | Wait for |
|---|---|---|
| 1 | `ros2 launch gas_robot_bringup 1_simulation.launch.py` (add `gui:=false` for no Gazebo window) | `Successfully spawned entity [waffle]` |
| 2 | `ros2 launch gas_robot_bringup 3_slam.launch.py` | `Registering sensor` |
| 3 | `ros2 launch gas_robot_bringup 4_navigation.launch.py` | `Managed nodes are active` |
| 4 | `ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=navigation` | RViz shows the map |

In RViz: click **Nav2 Goal**, click a free (white) spot on the map, drag to set the final
heading, release. A path appears and the robot drives to the goal.

Sending a goal without RViz (same as the button):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.5, y: 0.0}, orientation: {w: 1.0}}}}"
```

## What it starts

`nav2_bringup/launch/navigation_launch.py` (Humble) with our parameters:

| Node | Role |
|---|---|
| `planner_server` | Plans a path on the **global costmap** (Smac Lattice since M5.8: checks the robot's real outline, plans for a differential drive) |
| `controller_server` | Follows the path with the Regulated Pure Pursuit controller (D-009): turns on the spot to face the path, then follows it; stops if the **local costmap** shows an imminent collision |
| `smoother_server` | Smooths the planned path |
| `behavior_server` | Recovery behaviours: spin, back up, drive on heading, wait |
| `bt_navigator` | Behaviour tree for "navigate to pose": plan → follow → recover → retry |
| `waypoint_follower` | Visits a list of goals |
| `velocity_smoother` | Limits speed and acceleration; publishes the final `/cmd_vel` |
| `lifecycle_manager_navigation` | Starts the nodes above in order ("Managed nodes are active") |

Not started: `amcl` and `map_server` — SLAM (Part 3) provides the map and localization.

**Costmaps**: grids of "how dangerous is this cell". Obstacles from the map and the live LiDAR
are marked, then *inflated* by a safety margin so the planned path keeps away from them.
Global costmap (whole map, for planning) and local costmap (3 × 3 m around the robot, for
reacting).

## Goals in places the robot has not seen yet (M5.5)

The global costmap covers the whole SLAM map (since M5.8; with Hector 51.2 m × 51.2 m). It is
the area Nav2 may plan in, not what the robot knows: parts the LiDAR has not seen are
"unknown", and the planner may draw a provisional path through them. The path is replanned
every second as walls appear. A goal can therefore be clicked anywhere in the grey area. If no
way exists, Nav2 reports `Goal failed`. (In M5.5 it was a 20 m window moving with the robot,
which rejected goals more than 10 m away.)

Test with a recorded result (reports what the robot knew about the goal before driving):

```bash
python3 scripts/goal_in_unknown_test.py <x> <y> succeed test_results/m5.5/<name>.csv
```

## Options

| Argument | Default | Meaning |
|---|---|---|
| `params_file:=<path>` | `config/nav2_params.yaml` | Use another Nav2 parameter file |
| `robot:=gas_robot` | `waffle` | The project robot (M5.9, D-015): its outline from `config/gas_robot.yaml` in both costmaps and `inflation_radius` 0.50 m. Use together with Part 1 `robot:=gas_robot` |
| `bt_xml:=<path>` | `behavior_trees/navigate_backup_first.xml` | Behaviour tree for navigate-to-pose. Ours backs up first when the robot is stuck (clear costmaps → back up → spin → wait) |

## What can be edited (`config/nav2_params.yaml`)

The file is the official Humble `nav2_params.yaml` (nav2_bringup 1.1.20) with the project changes
listed at its top (search "PROJECT"). Values below are the current ones.

| Setting (key in the file) | Value | Effect |
|---|---|---|
| `controller_server` → `FollowPath.desired_linear_vel` | 0.26 m/s | Top forward speed of the controller |
| `controller_server` → `FollowPath.rotate_to_heading_angular_vel` | 0.5 rad/s | Turn rate when rotating on the spot (Hector loses the pose if turning too fast, M5.8) |
| `controller_server` → `FollowPath.lookahead_dist` | 0.4 m | How far ahead on the path the robot aims |
| `velocity_smoother` → `max_velocity` | [0.26, 0.0, 0.5] | Final limits [x, y, turn] sent on `/cmd_vel` |
| `velocity_smoother` → `max_accel` | [2.5, 0.0, 1.6] | Acceleration limits |
| `behavior_server` → `max_rotational_vel` | 0.5 rad/s | Turn rate of the spin recovery |
| `local_costmap` / `global_costmap` → `footprint` | Waffle outline (0.27 m × 0.31 m) | Robot shape for collision checks |
| `local_costmap` / `global_costmap` → `footprint_padding` | 0.05 m | Safety margin added round the outline (M5.8: keeps obstacles out of the 0.25 m zone the body filter hides) |
| `inflation_layer.inflation_radius` | 0.35 m | Area of rising cost round obstacles |
| `planner_server` → `GridBased` | Smac Lattice, diff-drive primitives | Path planner (M5.8, was NavFn) |
| `obstacle_max_range` / `raytrace_max_range` | 2.5 / 3.0 m | How far the LiDAR marks / clears obstacles |
| `general_goal_checker.xy_goal_tolerance` | 0.25 m | Distance at which the goal counts as reached |
| `general_goal_checker.yaw_goal_tolerance` | 0.25 rad | Heading tolerance at the goal |

Edit, then restart Part 4. Keep speed limits low for the real robot (M7).

## Results (2026-10-29)

| Test | Result |
|---|---|
| Goal from (-2.00, -0.50) to (0.42, 0.04) between the pillars, `turtlebot3_world`, with SLAM | ✅ `Goal succeeded` in 13.7 s; path replanned about once per second; no errors in `bt_navigator` / `controller_server` logs |

Still to test for M4: repeated goals, failure detection (unreachable goal), return to the saved
start pose.

## Troubleshooting

| Symptom | Likely cause | Action |
|---|---|---|
| Nav2 Goal does nothing | Part 4 not active yet | Wait for `Managed nodes are active` |
| "Frame [map] does not exist" | SLAM not running | Start Part 3 before Parts 4 and RViz |
| Robot stops, spins or backs up | Recovery behaviour (blocked path) | Normal; if it repeats, choose a goal in free space |
| Goal in grey/unknown area fails | No path through unknown space yet | Drive or explore first (Part 5) |
| PC very slow or shuts down | Too much load | `gui:=false` in Part 1; close Firefox |
