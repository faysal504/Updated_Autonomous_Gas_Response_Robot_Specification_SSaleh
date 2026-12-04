# gas_robot_bringup — Part Guides

`gas_robot_bringup` holds the launch and display files for the Autonomous Gas-Response Robot.
Each part of the system has its own launch file, so parts can be started one by one (for
testing or for a presentation) and each has its own guide in this folder.

| # | Part | Launch / command | Guide | Status |
|---|---|---|---|---|
| 1 | Simulation (Gazebo + TurtleBot3 Waffle) | `ros2 launch gas_robot_bringup 1_simulation.launch.py` | [1_simulation.md](1_simulation.md) | ✅ M2 |
| 2 | Visualisation (RViz) | `ros2 launch gas_robot_bringup 2_rviz.launch.py` | [2_rviz.md](2_rviz.md) | ✅ M2 |
| — | Manual driving (keyboard) | `ros2 run turtlebot3_teleop teleop_keyboard` | [teleop.md](teleop.md) | ✅ M2 |
| 3 | SLAM (mapping + localization) | `ros2 launch gas_robot_bringup 3_slam.launch.py` | [3_slam.md](3_slam.md) | ✅ M3 |
| 3 (alt.) | SLAM with Hector, LiDAR only (no odometry) | `ros2 launch gas_robot_bringup 3_slam_hector.launch.py` | [3_slam_hector.md](3_slam_hector.md) | ✅ M5.6 |
| — | Experiment, not used: Hector odometry + SLAM Toolbox | `ros2 launch gas_robot_bringup 3_slam_combined.launch.py` | launch file header; results `test_results/big_building/` | ❌ worse than Hector alone (D-013) |
| 4 | Navigation (Nav2, click a goal) | `ros2 launch gas_robot_bringup 4_navigation.launch.py` | [4_navigation.md](4_navigation.md) | ✅ M4 |
| 5 | Exploration (frontiers, return to start) | `ros2 launch gas_robot_bringup 5_exploration.launch.py` | [5_exploration.md](5_exploration.md) | 🔶 M5 in progress |
| 6 | Go to the gas-shutoff button (QR code), camera | `ros2 launch gas_robot_bringup 6_qr_button.launch.py target_x:=-0.125 target_y:=3.0` | [6_qr_button.md](6_qr_button.md) | 🔶 M5.9 N, waiting for review |
| 7 | Mapping run by keyboard; records the button's position | `ros2 launch gas_robot_bringup 7_mapping_qr.launch.py name:=turtle1` | [7_mapping_qr.md](7_mapping_qr.md) | 🔶 M9.5 |
| 8 | Localization on the saved map (RViz 2D Pose Estimate + AMCL), then Part 6 | `ros2 launch gas_robot_bringup 8_localization.launch.py map:=turtle1` | [8_localization.md](8_localization.md) | 🔶 M9.5 |

## Before running anything

Every new terminal needs ROS 2 and this workspace loaded (development PC, VMware Ubuntu):

```bash
cd ~/gas_response_robot
source install/setup.bash
```

After changing files in `src/`, rebuild from the workspace root:

```bash
cd ~/gas_response_robot
colcon build --symlink-install
```

With `--symlink-install`, edits to existing launch and `.rviz` files take effect without
rebuilding; new files still need a build.

## Package layout

```
src/gas_robot_bringup/
├── package.xml          package name, version, dependencies
├── CMakeLists.txt       installs launch/ and rviz/ into install/
├── launch/              one launch file per part
├── config/              parameter files (SLAM, Nav2, QR button) — the values to explain and edit
├── nodes/               small Python nodes of this project (LiDAR filter, Hector odometry,
│                        QR detector, button approach)
├── models/, urdf/, worlds/  the project robot, QR plates, test chair; test worlds
├── rviz/                RViz display layouts (simulation, slam, navigation, button)
└── docs/                these guides
```

## Presentation order

1. Part 1 — show the world, the robot, and explain the simulated sensors.
2. Part 2 — show what ROS sees: TF frames, laser scan, odometry.
3. Teleop — drive the robot; the scan stays aligned with obstacles.
4. Part 3 — drive with teleop and watch the map being built (RViz `layout:=slam`).
5. Part 4 — click Nav2 Goal; the robot plans and drives around obstacles (RViz `layout:=navigation`).
6. Part 5 — exploration of an unknown place and return to the start.
7. Part 6 — `world:=house_qr`: the robot drives to the given button position, reads the QR
   codes (RViz `layout:=button` shows the camera: green = target, red = decoys) and stands
   square in front of the target.
