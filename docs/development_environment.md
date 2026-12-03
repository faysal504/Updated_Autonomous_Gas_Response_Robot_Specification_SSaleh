# Development Environment (M1)

Reproducible setup for the development PC. Recorded 2026-10-28.

## Host

| Item | Value |
|---|---|
| Hypervisor | VMware (full virtualization) |
| CPU | Intel i7-12700H, 4 cores allocated to the VM |
| RAM | 8 GB allocated to the VM since 2026-11-11 (7.7 GiB visible; changed by the user). M1–M4 tests up to 2026-10-29 ran with ~13.3 GiB visible. 2 GiB swap file |
| Disk | 39 GB root partition |
| Graphics | VMware SVGA3D, OpenGL 4.3 (Mesa 23.2.1), 3D acceleration enabled |
| Session | Wayland |

## Installed versions

| Component | Version | Source |
|---|---|---|
| Ubuntu | 22.04.5 LTS, kernel 6.8.0-138-generic, x86_64 | — |
| ROS 2 | Humble, `ros-humble-desktop` 0.10.0 | packages.ros.org (pre-installed) |
| Python | 3.10.12 | Ubuntu |
| Gazebo Classic | 11.10.2 (`gazebo` 11.10.2+dfsg-1) | Ubuntu archive, via `ros-humble-gazebo-ros-pkgs` |
| gazebo_ros_pkgs | 3.9.0 | packages.ros.org |
| TurtleBot3 | `ros-humble-turtlebot3` 2.3.6 | packages.ros.org |
| TurtleBot3 simulations | `ros-humble-turtlebot3-simulations` / `-gazebo` 2.3.8 | packages.ros.org |
| Nav2 | `ros-humble-navigation2` / `nav2-bringup` 1.1.20 (pulled in by `turtlebot3`) | packages.ros.org |
| Cartographer | `ros-humble-cartographer` 2.0.9004 (pulled in by `turtlebot3`) | packages.ros.org |

Also present but **not used** by this project: Gazebo Fortress (Ignition Gazebo 6.18) and
`ros_gz` 0.244.26 from an earlier install. It coexists with Gazebo Classic (the dry-run install
of Gazebo Classic removed no packages). See D-004.

SLAM Toolbox 2.6.10 (`ros-humble-slam-toolbox`) is installed (pulled in by `nav2_bringup`; D-005).
Not yet installed: frontier exploration package (O-003).

## Compatibility evidence

- `turtlebot3_gazebo` `package.xml` on the `humble` branch (2.3.8) depends on
  `gazebo_ros_pkgs` (Gazebo Classic), not `ros_gz`.
- `apt-cache depends ros-humble-turtlebot3-gazebo` → `ros-humble-gazebo-ros-pkgs`.
- Therefore TurtleBot3 simulation on Humble uses **Gazebo Classic 11**.

## Installation commands

Run on the development PC (VMware Ubuntu). ROS 2 Humble desktop was already installed with
`source /opt/ros/humble/setup.bash` in `~/.bashrc`.

```bash
# 1. Gazebo Classic 11 + ROS 2 integration
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs

# 2. TurtleBot3 (includes Nav2 and Cartographer) + simulation packages
sudo apt install ros-humble-turtlebot3 ros-humble-turtlebot3-simulations
```

### Python packages kept outside the system (pip `--target`, not installed system-wide)

| Folder | Package | Used by | Since |
|---|---|---|---|
| `~/.venvs/cad/lib` | `cadquery-ocp` (OpenCASCADE) | `scripts/cad/step_to_stl.py` (CAD → STL) | M5.9, D-015 |
| `~/.venvs/qr/lib` | `opencv-contrib-python-headless==4.7.0.72` | `nodes/qr_detector.py` (Part 6): the Ubuntu OpenCV 4.5.4 cannot decode QR codes; 4.8 fails with NumPy 1.21 | M5.9 N, D-016 |
| `~/.venvs/qr/lib` | `qrcode==7.4.2` | `scripts/qr/make_qr_models.py` (only to make new QR plates) | M5.9 N, D-016 |

```bash
python3 -m pip install --no-deps --target ~/.venvs/qr/lib opencv-contrib-python-headless==4.7.0.72
python3 -m pip install --target ~/.venvs/qr/lib qrcode==7.4.2
```

`--no-deps` keeps the system NumPy (1.21.5), which ROS 2 Humble uses. The detector adds
`~/.venvs/qr/lib` to its own Python path only (variable `QR_PYTHON_LIB` to change it).

## Verification

| Check | Command | Result (2026-10-28) |
|---|---|---|
| Gazebo version | `gazebo --version` | `version 11.10.2` ✅ |
| Gazebo + ROS 2 (empty world) | `ros2 launch gazebo_ros gazebo.launch.py`, then `ros2 node list`, `ros2 topic list` | GUI opened, smooth; `/gazebo` node and `/clock` topic present ✅ |
| TurtleBot3 packages | `ros2 pkg list \| grep turtlebot3` | 13 packages incl. `turtlebot3_gazebo`, `turtlebot3_navigation2` ✅ |
| Sample launch (Waffle) | `export TURTLEBOT3_MODEL=waffle` then `ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py` | Robot spawned (second launch, ~6 s); `/scan`, `/odom`, `/cmd_vel`, `/imu` present ✅ |

## Known issues

### Robot does not appear on the very first launch

- **Symptom:** world loads but no robot. Launch log: `spawn_entity.py ... process has died ... exit code 1`
  about 32 s after start.
- **Cause:** `spawn_entity.py` waits 30 s for Gazebo's `/spawn_entity` service. On the first
  launch Gazebo needed longer to load the world and models in the VM.
- **Workaround:** with Gazebo still running, spawn manually:
  ```bash
  ros2 run gazebo_ros spawn_entity.py -entity waffle \
    -file /opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_waffle/model.sdf \
    -x -2.0 -y -0.5 -z 0.01
  ```
  or stop and relaunch. Later launches spawned normally (~6 s), and three consecutive M2
  launches spawned in 1.2–2.0 s, so this is a first-launch (cold cache) effect. If it recurs,
  raise the spawn timeout in our own launch file rather than editing installed packages.

## Shell configuration

`~/.bashrc` line `source ~/ros2_ws/install/setup.bash` referred to a non-existent workspace
and was commented out (backup: `~/.bashrc.bak`). The project workspace will be sourced once it
is created. `TURTLEBOT3_MODEL` is exported per terminal for now.

## Notes

- Close Firefox before running Gazebo; it used ~2 GB RAM in the VM.
- Gazebo Classic is end-of-life (see D-001); it works but receives no further fixes.
