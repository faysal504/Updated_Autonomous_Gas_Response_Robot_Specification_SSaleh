# Part 8 — Localization on the Saved Map, then Go to the Button

**Files:** `launch/8_localization.launch.py` (and Parts 4, 6)
**Milestone:** M9.5, phase 2 (decision D-017)
**Purpose:** the robot is put anywhere in a place mapped before with [Part 7](7_mapping_qr.md).
The operator tells it roughly where it is with RViz "2D Pose Estimate"; AMCL refines the pose
on the saved map. Then the robot drives to the recorded button and stands square in front of
it ([Part 6](6_qr_button.md)), avoiding obstacles that were not there during mapping.

## Run

Development PC, five terminals. In each: `cd ~/gas_response_robot && source install/setup.bash`

| Terminal | Command | Wait for |
|---|---|---|
| 1 | `ros2 launch gas_robot_bringup 1_simulation.launch.py robot:=gas_robot odom:=none world:=house_qr x_pose:=5.0 y_pose:=1.5 yaw:=2.0` (any free place, any heading) | `Successfully spawned entity` |
| 2 | `ros2 launch gas_robot_bringup 8_localization.launch.py map:=house1` | `Managed nodes are active` (map_server, amcl) |
| 3 | `ros2 launch gas_robot_bringup 2_rviz.launch.py layout:=button` | the saved map in RViz |
| 4 | `ros2 launch gas_robot_bringup 4_navigation.launch.py robot:=gas_robot` | `Managed nodes are active` |
| 5 | `ros2 launch gas_robot_bringup 6_qr_button.launch.py qr_file:=house1` | robot starts moving |

Between terminals 4 and 5, in RViz: press **2D Pose Estimate**, click on the map where the
robot is and drag in the direction it faces. The laser scan (red) should then lie on the
walls of the map; if not, click again. Part 6 first lets AMCL refine the pose without moving
(`localization refined on the saved map: moved … cm` in its output), then drives.

## What runs

| Node | Role |
|---|---|
| `map_server` | the saved map on `/map` (frame `map`) |
| `amcl` | localization on it (particle filter, LiDAR); publishes `map → odom`; takes the operator's pose from `/initialpose` |
| `hector_mapping` | only as **LiDAR odometry** (the robot has no wheel encoders and no IMU): scan matching in its own fresh map (`/hector/map`, not used for navigation); publishes no TF and ignores RViz clicks |
| `hector_odometry` | `odom → base_footprint` and `/odom` from Hector's pose |

Nav2 plans on the saved map and adds what the LiDAR sees now (obstacle layer): a chair that
was not there during mapping is avoided and the path is replanned.

Known limit: something that was there during mapping and later removed stays in the saved
map (static layer); Nav2 keeps avoiding it.

## Test (the operator played by a script)

`scripts/m95_make_starts.py` picks random free start poses on the saved map with a random
click error (±0.2 m, ±10°); `scripts/qr_button_test.py` plays the RViz click (the same
`/initialpose` message), measures AMCL's error against the simulator's true pose, and puts a
chair on the robot's way while it drives:

```bash
python3 scripts/m95_make_starts.py house1 6 --seed 7 --origin -4.0 4.0
python3 scripts/qr_button_test.py scripts/scenarios/m95_loc_1.yaml test_results/m95/localize.csv
```

Results: `test_results/m95/README.md`.
