cmake_minimum_required(VERSION 3.8)
project(gas_robot_bringup)

find_package(ament_cmake REQUIRED)

# This package has no compiled code: it only installs launch, RViz and config files.
# Guides for each part are in docs/ (not installed).
install(DIRECTORY launch rviz config behavior_trees worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
