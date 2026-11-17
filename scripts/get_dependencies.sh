#!/usr/bin/env bash
# Fetch the third-party source packages listed in dependencies.repos into src/third_party/.
# Run once after cloning this repository (development PC), then build:
#   cd ~/gas_response_robot && scripts/get_dependencies.sh && colcon build --symlink-install
set -euo pipefail
cd "$(dirname "$0")/.."

mkdir -p src
vcs import src < dependencies.repos

# The exploration package ships an optional RViz control panel as a second package. It is not
# needed (and needs Qt development files), so colcon is told to skip it.
touch src/third_party/frontier_exploration_ros2/plugin/COLCON_IGNORE

# From hector_slam only the mapping node and the three packages it needs are built. The others
# (GeoTIFF export, IMU tools, map server, trajectory server, launch examples) are not used and
# need extra system packages (Qt image plugins, topic_tools).
for pkg in src/third_party/hector_slam/*/; do
  case "$(basename "$pkg")" in
    hector_mapping|hector_nav_msgs|hector_marker_drawing|hector_map_tools) ;;
    *) touch "$pkg/COLCON_IGNORE" ;;
  esac
done

# Project patches on third-party sources (patches/). Applied once: skipped when already applied.
for patch in patches/hector_slam_*.patch; do
  if git -C src/third_party/hector_slam apply --reverse --check "../../../$patch" 2>/dev/null; then
    echo "already applied: $patch"
  else
    git -C src/third_party/hector_slam apply "../../../$patch" && echo "applied: $patch"
  fi
done

echo "Done. Now run: colcon build --symlink-install"
