cmake_minimum_required(VERSION 3.8)
project(wall_follower)

# =========================
# Dependencies
# =========================
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)

# =========================
# Generate Interfaces
# =========================
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/FindWall.srv"
  "action/OdomRecord.action"
  DEPENDENCIES geometry_msgs
)

# =========================
# Python package install
# =========================
ament_python_install_package(${PROJECT_NAME})

# =========================
# Install Python executables
# =========================
install(PROGRAMS
  wall_follower/wall_following.py
  wall_follower/wall_finder.py
  wall_follower/odom_recorder.py
  wall_follower/navigation_logic.py
  wall_follower/path_tracker.py
  DESTINATION lib/${PROJECT_NAME}
)
# =========================
# Install launch files
# =========================
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# =========================
# Export dependencies
# =========================
ament_export_dependencies(rosidl_default_runtime)

# =========================
# Final
# =========================
ament_package()