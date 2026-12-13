cmake_minimum_required(VERSION 3.8)
project(zemo_nav2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(angles REQUIRED)
find_package(backward_ros REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_2d_msgs REQUIRED)
find_package(nav_2d_utils REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(zemo_navigation REQUIRED)
find_package(nav2_collision_monitor REQUIRED)

set(dependencies
  angles
  builtin_interfaces
  geometry_msgs
  lifecycle_msgs
  nav2_core
  nav2_costmap_2d
  nav2_msgs
  nav2_util
  nav_2d_msgs
  nav_2d_utils
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_action
  rclcpp_components
  rclcpp_lifecycle
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
  zemo_navigation
  nav2_collision_monitor
)

# ---------------- Planner server ----------------
set(planner_executable_name zemo_planner_server)
set(planner_library_name ${planner_executable_name}_core)

add_library(${planner_library_name} SHARED
  src/planner_server.cpp
)
target_include_directories(${planner_library_name} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${planner_library_name} ${dependencies})

add_executable(${planner_executable_name}
  src/planner_main.cpp
)
target_link_libraries(${planner_executable_name} ${planner_library_name})
ament_target_dependencies(${planner_executable_name} rclcpp)

rclcpp_components_register_nodes(${planner_library_name} "zemo_nav2::PlannerServer")

# ---------------- Controller server ----------------
set(controller_executable_name zemo_controller_server)
set(controller_library_name ${controller_executable_name}_core)

add_library(${controller_library_name} SHARED
  src/controller_server.cpp
)
target_include_directories(${controller_library_name} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${controller_library_name} ${dependencies})

add_executable(${controller_executable_name}
  src/controller_main.cpp
)
target_link_libraries(${controller_executable_name} ${controller_library_name})
ament_target_dependencies(${controller_executable_name} rclcpp)

rclcpp_components_register_nodes(${controller_library_name} "zemo_nav2::ControllerServer")

# ---------------- Collision detector ----------------
set(detector_executable_name zemo_collision_detector)
set(detector_library_name ${detector_executable_name}_core)

add_library(${detector_library_name} SHARED
  src/collision_detector.cpp
)
target_include_directories(${detector_library_name} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${detector_library_name} ${dynamic_polygon_LIBRARIES})
ament_target_dependencies(${detector_library_name} ${dependencies})

add_executable(${detector_executable_name}
  src/collision_detector_main.cpp
)
target_link_libraries(${detector_executable_name} ${detector_library_name})
ament_target_dependencies(${detector_executable_name} rclcpp)

rclcpp_components_register_nodes(${detector_library_name} "zemo_nav2::CollisionDetector")

# ---------------- Navigation bundle ----------------
add_library(zemo_costmap_manager_core SHARED
  src/costmap_manager.cpp
)
target_include_directories(zemo_costmap_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(zemo_costmap_manager_core
  ${planner_library_name}
  ${controller_library_name}
)
ament_target_dependencies(zemo_costmap_manager_core ${dependencies})

rclcpp_components_register_nodes(zemo_costmap_manager_core "zemo_nav2::CostmapManager")

# ---------------- Install ----------------
install(TARGETS ${planner_library_name} ${controller_library_name} ${detector_library_name} zemo_costmap_manager_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ${planner_executable_name} ${controller_executable_name} ${detector_executable_name}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${planner_library_name} ${controller_library_name} ${detector_library_name} zemo_costmap_manager_core)
ament_export_dependencies(${dependencies})

ament_package()