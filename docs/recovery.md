# Recovery Guide

How to rebuild the development PC from nothing, and how to resume work after a break or a
lost conversation. Everything needed is in this repository; nothing depends on a past chat.

## What is and is not in Git

| In Git (safe) | Not in Git (recreate) |
|---|---|
| Source code (`src/`), launch, RViz and config files | `build/`, `install/`, `log/` — run `colcon build` |
| Docs, decisions, status, changelog, specification | `~/.bashrc` lines — step 5 below |
| | Git identity and GitHub login — step 6 |
| | VMware snapshots (stored on the same disk — not a real backup) |
| | Generated maps (`*.pgm`, `*.posegraph` are ignored; force-add reference maps deliberately) |

## A. Resume work (machine still fine)

1. Start a Claude Code session in `~/gas_response_robot` and send:

   > Read docs/MASTER_PROMPT.md and follow it as your instructions. DECISIONS.md overrides the
   > spec where they differ. Then read PROJECT_STATUS.md and DECISIONS.md. Ask me only one
   > question at a time, and explain in Arabic. Continue from the "Next step" in PROJECT_STATUS.md.

2. If you stopped in the middle of a step, also give the last command you ran and its output.

3. Get the latest work first:

   ```bash
   cd ~/gas_response_robot
   git status            # should be clean
   git fetch origin
   git branch -a         # find the current milestone branch
   ```

## B. Rebuild the development PC from scratch

Target: x86_64 VMware VM, Ubuntu 22.04 LTS desktop, 12 GB RAM, 4 CPU cores, 3D acceleration
enabled, disk ≥ 60 GB recommended (the original 39 GB disk had ~19 GB free after M2).

### 1. Locale (UTF-8)

```bash
locale        # check for UTF-8
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 2. ROS 2 apt repository

Official method (ROS 2 Humble documentation, `ros2-apt-source` package):

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
```

### 3. ROS 2 Humble and project packages

```bash
sudo apt update && sudo apt upgrade
sudo apt install ros-humble-desktop ros-dev-tools
sudo apt install ros-humble-gazebo-ros-pkgs                                   # Gazebo Classic 11 (D-004)
sudo apt install ros-humble-turtlebot3 ros-humble-turtlebot3-simulations     # TurtleBot3 + Nav2 + SLAM Toolbox
```

Check:

```bash
source /opt/ros/humble/setup.bash
gazebo --version                                  # 11.x
ros2 pkg list | grep -E "turtlebot3_gazebo|slam_toolbox|nav2_bringup"
```

Versions verified on 2026-10-28 are in `docs/development_environment.md`. Newer patch releases
from apt are expected; record them if they differ.

Gazebo Fortress (`ignition`) is **not** needed; the old PC had it from an earlier install.

### 4. Get the project and build it

```bash
sudo apt install git gh
gh auth login                    # GitHub.com → HTTPS → log in with a browser
cd ~
gh repo clone faysal504/Updated_Autonomous_Gas_Response_Robot_Specification_SSaleh gas_response_robot
cd ~/gas_response_robot
source /opt/ros/humble/setup.bash
sudo apt install python3-vcstool   # provides the "vcs" command (skip if already installed)
scripts/get_dependencies.sh        # fetches third-party source packages (dependencies.repos)
colcon build --symlink-install
```

Expected: `Summary: 2 packages finished`, no errors (`gas_robot_bringup` and
`frontier_exploration_ros2`; the second takes about a minute).

### 5. Shell setup (`~/.bashrc`)

Add at the end of `~/.bashrc`:

```bash
source /opt/ros/humble/setup.bash
```

Load the workspace in each terminal with `source ~/gas_response_robot/install/setup.bash`
(or add that line to `~/.bashrc` once the workspace has been built).

### 6. Git identity

```bash
git config --global user.name "faysal504"
git config --global user.email "121640079+faysal504@users.noreply.github.com"
```

### 7. Verify

```bash
cd ~/gas_response_robot && source install/setup.bash
ros2 launch gas_robot_bringup 1_simulation.launch.py      # terminal 1
ros2 launch gas_robot_bringup 2_rviz.launch.py            # terminal 2
```

Expected: robot in Gazebo; robot and laser scan in RViz. Then continue with section A.

## C. Good habits

- Commit and push at the end of every step (the assistant does this after each approved change).
- Take a VMware snapshot before risky installs, and occasionally copy the whole VM folder to
  another disk — snapshots alone do not survive a disk failure.
- Keep `PROJECT_STATUS.md` → "Next step" accurate; it is how a new session knows where to start.
