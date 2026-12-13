cmake_minimum_required(VERSION 3.8)
project(zemo_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_collision_monitor REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(ruckig REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(zemo_msgs REQUIRED)

set(CMAKE_BUILD_RPATH_USE_ORIGIN TRUE)

# ---------------- Move action server ----------------
add_library(move SHARED
  src/move.cpp
)
target_include_directories(move PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(move
  rclcpp
  rclcpp_action
  rclcpp_components
  nav2_costmap_2d
  tf2
  tf2_ros
  tf2_geometry_msgs
  nav2_util
  zemo_msgs
  std_msgs
  geometry_msgs
  pluginlib
)
target_link_libraries(move ruckig::ruckig)

rclcpp_components_register_node(move
  PLUGIN "zemo_navigation::MoveActionServer"
  EXECUTABLE move_server
)

# ---------------- Additional obstacle layer ----------------
add_library(additional_obstacle_layer SHARED
  src/AdditionalObstacleLayer.cpp
)
target_include_directories(additional_obstacle_layer PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(additional_obstacle_layer
  rclcpp
  nav2_costmap_2d
  nav2_util
  geometry_msgs
  std_msgs
  pluginlib
)

pluginlib_export_plugin_description_file(nav2_costmap_2d additional_obstacle_layer.xml)

# ---------------- Controller plugin: circular_arc ----------------
add_library(circular_arc SHARED
  src/controller_plugins/circular_arc.cpp
)
target_include_directories(circular_arc PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(circular_arc
  rclcpp
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  nav_msgs
  std_msgs
  angles
  nav2_util
  nav2_core
  tf2
  tf2_geometry_msgs
)
target_link_libraries(circular_arc ruckig::ruckig)

pluginlib_export_plugin_description_file(nav2_core circular_arc_plugin.xml)

# ---------------- Controller plugin: straight_line_move ----------------
add_library(straight_line_move SHARED
  src/controller_plugins/straight_line_move.cpp
)
target_include_directories(straight_line_move PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(straight_line_move
  rclcpp
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  nav_msgs
  std_msgs
  angles
  nav2_util
  nav2_core
  tf2
  tf2_geometry_msgs
)
target_link_libraries(straight_line_move ruckig::ruckig)

pluginlib_export_plugin_description_file(nav2_core straight_line_move_plugin.xml)

# ---------------- Controller plugin: rotation ----------------
add_library(rotation SHARED
  src/controller_plugins/rotation.cpp
)
target_include_directories(rotation PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(rotation
  rclcpp
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  nav_msgs
  std_msgs
  angles
  nav2_util
  nav2_core
  tf2
  tf2_geometry_msgs
)
target_link_libraries(rotation ruckig::ruckig)

pluginlib_export_plugin_description_file(nav2_core rotation_plugin.xml)

# ---------------- Dynamic polygon ----------------
add_library(dynamic_polygon SHARED
  src/collision_detector/dynamic_polygon.cpp
)
target_include_directories(dynamic_polygon PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(dynamic_polygon
  rclcpp
  rclcpp_lifecycle
  nav2_util
  nav2_collision_monitor
  tf2
  tf2_ros
  geometry_msgs
  std_msgs
)

# ---------------- Install ----------------
install(TARGETS
  move
  additional_obstacle_layer
  circular_arc
  straight_line_move
  rotation
  dynamic_polygon
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)
install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(dynamic_polygon)
ament_export_dependencies(nav2_collision_monitor)

ament_package()