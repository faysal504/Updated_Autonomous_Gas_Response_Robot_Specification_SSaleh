cmake_minimum_required(VERSION 3.8)
project(gas_robot_bringup)

find_package(ament_cmake REQUIRED)

# This package has no compiled code: it only installs launch, RViz and config files.
# Guides for each part are in docs/ (not installed).
install(DIRECTORY launch rviz config behavior_trees worlds models urdf
  DESTINATION share/${PROJECT_NAME}
)

# Small Python nodes of this project (run with: ros2 run gas_robot_bringup <name>)
install(PROGRAMS nodes/hector_odometry.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME hector_odometry
)
install(PROGRAMS nodes/scan_body_filter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME scan_body_filter
)
install(PROGRAMS nodes/qr_detector.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME qr_detector
)
install(PROGRAMS nodes/button_approach.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME button_approach
)
install(PROGRAMS nodes/qr_mapper.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME qr_mapper
)

ament_package()
