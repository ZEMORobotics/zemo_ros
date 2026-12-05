cmake_minimum_required(VERSION 3.8)
project(zemo_behavior)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(zemo_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_compile_definitions(MANUAL_STATIC_LINKING)

get_filename_component(
  ASSETS_DIRECTORY
  "${CMAKE_CURRENT_SOURCE_DIR}/strategies"
  ABSOLUTE
)

add_compile_definitions(ASSETS_DIRECTORY="${ASSETS_DIRECTORY}")

add_executable(${PROJECT_NAME} src/zemo_bt.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_action
  behaviortree_cpp
  zemo_msgs
  diagnostic_msgs
  geometry_msgs
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY strategies/
  DESTINATION share/${PROJECT_NAME}/strategies
)

ament_package()