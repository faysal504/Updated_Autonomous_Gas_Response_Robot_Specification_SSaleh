# Part 2 — Visualisation (RViz)

**Files:** `launch/2_rviz.launch.py`, `rviz/simulation.rviz`, `rviz/slam.rviz`, `rviz/navigation.rviz`
**Purpose:** show what ROS sees. RViz simulates nothing; Gazebo is the world, RViz is the
robot's view of its data.

## Run

Start [Part 1](1_simulation.md) first, then in a second terminal (development PC):

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 launch gas_robot_bringup 2_rviz.launch.py
```

Expected: robot model with coloured LiDAR points outlining the pillars; no red items in the
Displays panel.

Harmless terminal messages: `Ignoring XDG_SESSION_TYPE=wayland` (RViz uses X11 via XWayland),
`Stereo is NOT SUPPORTED`, `OpenGl version: 4.3`.

## What it starts

| Process | Role |
|---|---|
| `rviz2` | 3D viewer, with `use_sim_time: true` so it uses Gazebo's clock |

`use_sim_time` matters: Gazebo stamps data with simulation time; a viewer on wall-clock time
can drop or misplace data.

## Displays (in `rviz/simulation.rviz`)

| Display | Topic / source | Shows |
|---|---|---|
| Grid | — | Reference grid on the ground |
| TF | `/tf`, `/tf_static` | Coordinate frames and their links |
| LaserScan | `/scan` | LiDAR hits as points |
| Odometry | `/odom` | Pose arrows from wheel odometry |
| RobotModel | `/robot_description` | 3D robot model |

**Fixed Frame:** `odom` — everything is drawn relative to where the robot started. At M3 this
changes to `map` once SLAM provides it.

## Options

| Argument | Default | Meaning |
|---|---|---|
| `layout:=<name>` | `simulation` | Layout file `rviz/<name>.rviz` (table below) |
| `rviz_config:=<path>` | from `layout` | Use any other layout file (overrides `layout`) |

| Layout | Use with | Adds | Fixed Frame |
|---|---|---|---|
| `simulation` | Parts 1–2 | Grid, TF, LaserScan, Odometry, RobotModel | `odom` |
| `slam` | Part 3 | Map (`/map`) | `map` |
| `navigation` | Part 4 | Nav2 view from `nav2_bringup`: map, global/local costmaps, planned path, Nav2 panel, **Nav2 Goal** button | `map` |

The `slam` and `navigation` layouts need SLAM running (they use the `map` frame); start Part 3
before RViz.

## What can be edited

| What | How |
|---|---|
| Add/remove displays, colours, point size | Change them in RViz, then **File → Save Config** while running from this launch file. With `--symlink-install` it saves into `src/gas_robot_bringup/rviz/simulation.rviz` — commit the change |
| LaserScan point size / colour | Displays → LaserScan → Size (m), Color Transformer |
| Fixed Frame | Displays → Global Options → Fixed Frame |
| Make a separate layout | Save As a new `.rviz` file in `rviz/`, rebuild, run with `rviz_config:=...` |

The layout was copied from TurtleBot3 (`turtlebot3_gazebo/rviz/tb3_gazebo.rviz`, Apache-2.0)
so the project can extend it (map at M3, paths and costmaps at M4).

## Presentation tips

- Turn the **TF** display on/off to show the frame tree (`odom → base_footprint → base_link → base_scan`).
- Drive with [teleop](teleop.md): the robot moves while the scan points stay on the pillars,
  which shows that odometry and TF are consistent.
