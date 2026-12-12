cmake_minimum_required(VERSION 3.8)
project(erc_path_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------------------------------------
# Find dependencies
# --------------------------------------------------

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_library(bounded_smac_planner SHARED src/bounded_smac_planner.cpp)
ament_target_dependencies(bounded_smac_planner
  nav2_core nav2_costmap_2d pluginlib tf2_geometry_msgs)
pluginlib_export_plugin_description_file(nav2_core planner_plugin.xml)
install(TARGETS bounded_smac_planner LIBRARY DESTINATION lib)

add_executable(navigation_guard src/navigation_guard.cpp)
ament_target_dependencies(navigation_guard
  rclcpp rcl_interfaces builtin_interfaces geometry_msgs nav_msgs sensor_msgs tf2_ros)


# --------------------------------------------------
# Costmap Bridge Node
# --------------------------------------------------

add_executable(costmap_bridge_node
  src/costmap_bridge_node.cpp
)

target_compile_features(costmap_bridge_node PRIVATE cxx_std_17)
ament_target_dependencies(costmap_bridge_node
  rclcpp
  rcl_interfaces
  sensor_msgs
  vision_msgs
)


# --------------------------------------------------
# Install executable
# --------------------------------------------------

install(
  TARGETS
    costmap_bridge_node
    navigation_guard
  DESTINATION
    lib/${PROJECT_NAME}
)


# --------------------------------------------------
# Install package directories
# --------------------------------------------------

install(
  DIRECTORY
    config
    launch
    rviz
    behavior_trees
  DESTINATION
    share/${PROJECT_NAME}
)


# --------------------------------------------------
# Testing / Linting
# --------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  # Skip copyright check
  set(ament_cmake_copyright_FOUND TRUE)

  # Skip cpplint
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()
endif()


ament_package()
