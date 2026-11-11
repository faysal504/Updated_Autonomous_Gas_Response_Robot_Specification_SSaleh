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

echo "Done. Now run: colcon build --symlink-install"
