cmake_minimum_required(VERSION 3.16)
project(cpp_control_sdk)

# Default for callers that don't set -std; the library pins cxx_std_20 itself.
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robot_safety_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Pure C++ core: no ROS headers leak through its public include dir.
add_library(cpp_control_sdk_core STATIC
  src/safety_state.cpp
  src/slew_limiter.cpp
  src/control.cpp)
target_include_directories(cpp_control_sdk_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(cpp_control_sdk_core PUBLIC cxx_std_20)

# Node: target-based linking (modern style) so message dependencies resolve
# through their exported namespaced targets.
add_executable(cpp_control_node src/cpp_control_node.cpp)
target_link_libraries(cpp_control_node PRIVATE
  cpp_control_sdk_core
  rclcpp::rclcpp
  robot_safety_msgs::robot_safety_msgs
  sensor_msgs::sensor_msgs
  nav_msgs::nav_msgs
  geometry_msgs::geometry_msgs
  std_msgs::std_msgs)

install(
  DIRECTORY include/
  DESTINATION include)
install(
  TARGETS cpp_control_sdk_core cpp_control_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_state test/test_safety_state.cpp)
  target_link_libraries(test_safety_state cpp_control_sdk_core)
  ament_add_gtest(test_slew_limiter test/test_slew_limiter.cpp)
  target_link_libraries(test_slew_limiter cpp_control_sdk_core)
  ament_add_gtest(test_control test/test_control.cpp)
  target_link_libraries(test_control cpp_control_sdk_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(cpp_control_sdk_core)
ament_export_dependencies(rclcpp robot_safety_msgs sensor_msgs nav_msgs geometry_msgs std_msgs)

ament_package()
