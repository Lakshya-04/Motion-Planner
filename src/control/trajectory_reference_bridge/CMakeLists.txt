cmake_minimum_required(VERSION 3.8)
project(trajectory_reference_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diff_ik_core REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kinematics_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# ROS-free core: sampling, forward-kinematics references, tolerances, timeout, cancel.
add_library(trajectory_reference_bridge_core STATIC src/bridge_core.cpp)
target_include_directories(trajectory_reference_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(trajectory_reference_bridge_core PUBLIC cxx_std_17)
target_link_libraries(trajectory_reference_bridge_core PUBLIC diff_ik_core::diff_ik_core Eigen3::Eigen)

add_executable(trajectory_reference_bridge_node src/main.cpp src/trajectory_reference_bridge_node.cpp)
target_link_libraries(trajectory_reference_bridge_node trajectory_reference_bridge_core)
ament_target_dependencies(trajectory_reference_bridge_node
  control_msgs geometry_msgs kinematics_interface pluginlib rclcpp rclcpp_action sensor_msgs std_msgs
  trajectory_msgs)

install(TARGETS trajectory_reference_bridge_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(bridge_core_test test/bridge_core_test.cpp)
  target_link_libraries(bridge_core_test trajectory_reference_bridge_core)
  # the DH chain helper lives with diff_ik_core's tests
  target_include_directories(bridge_core_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../diff_ik_core/test)
endif()

ament_package()
