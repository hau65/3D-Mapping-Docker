cmake_minimum_required(VERSION 3.8)
project(mobile_robot)

# Default to C++14 or C++17 depending on Foxy standards
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Compiler warnings to ensure code quality and safety standards
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OCTOMAP REQUIRED octomap)

# C++ Nodes
add_executable(bayesian_octomap_fusion_node src/bayesian_octomap_fusion_node.cpp)
ament_target_dependencies(bayesian_octomap_fusion_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)
target_include_directories(bayesian_octomap_fusion_node PRIVATE ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(bayesian_octomap_fusion_node ${OCTOMAP_LIBRARIES})

install(
  TARGETS bayesian_octomap_fusion_node
  DESTINATION lib/${PROJECT_NAME}
)


# 1. Install directories: Launch files, URDF models, maps, configs, and worlds.
# These assets are installed to: install/share/mobile_robot/
install(
  DIRECTORY launch urdf maps config worlds meshes scripts
  DESTINATION share/${PROJECT_NAME}
)

# 2. Install Python executables/scripts.
# These are installed to: install/lib/mobile_robot/
# Users can invoke them via: ros2 run mobile_robot <script_name>
install(
  PROGRAMS
    scripts/robot_teleop.py
    scripts/imu_reader.py
    scripts/navigator.py
      #scripts/checkpoint_cmd.py             
      #scripts/checkpoint_cmd_v2.py 
      #scripts/frontier_explorer.py          
    scripts/map_saver_service.py
      #scripts/ultrasonic_fusion_node.py      
      #scripts/ultrasonic_fusion_node_v2.py  
    scripts/ultrasonic_fusion_node_v3.py
    scripts/sensor_to_pointcloud3d.py
    scripts/endurance_test.py
    
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Exclude copyright/license checks for rapid development; enable in production.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()