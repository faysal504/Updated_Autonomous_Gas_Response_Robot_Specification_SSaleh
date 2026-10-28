# gas_robot_bringup — Part Guides

`gas_robot_bringup` holds the launch and display files for the Autonomous Gas-Response Robot.
Each part of the system has its own launch file, so parts can be started one by one (for
testing or for a presentation) and each has its own guide in this folder.

| # | Part | Launch / command | Guide | Status |
|---|---|---|---|---|
| 1 | Simulation (Gazebo + TurtleBot3 Waffle) | `ros2 launch gas_robot_bringup 1_simulation.launch.py` | [1_simulation.md](1_simulation.md) | ✅ M2 |
| 2 | Visualisation (RViz) | `ros2 launch gas_robot_bringup 2_rviz.launch.py` | [2_rviz.md](2_rviz.md) | ✅ M2 |
| — | Manual driving (keyboard) | `ros2 run turtlebot3_teleop teleop_keyboard` | [teleop.md](teleop.md) | ✅ M2 |
| 3 | SLAM (mapping) | `3_slam.launch.py` | — | M3 |
| 4 | Navigation (Nav2) | `4_navigation.launch.py` | — | M4 |
| 5 | Frontier exploration | `5_exploration.launch.py` | — | M5 |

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
├── rviz/                RViz display layouts
└── docs/                these guides
```

## Presentation order

1. Part 1 — show the world, the robot, and explain the simulated sensors.
2. Part 2 — show what ROS sees: TF frames, laser scan, odometry.
3. Teleop — drive the robot; the scan stays aligned with obstacles.
4. Later parts (SLAM, Nav2, exploration) are added at M3–M5.
