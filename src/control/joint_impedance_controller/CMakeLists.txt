cmake_minimum_required(VERSION 3.8)
project(joint_impedance_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(joint_impedance_core REQUIRED)
find_package(kinematics_interface REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

add_library(joint_impedance_controller SHARED
  src/joint_impedance_controller.cpp
)
target_include_directories(joint_impedance_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(joint_impedance_controller PUBLIC joint_impedance_core::joint_impedance_core)
ament_target_dependencies(joint_impedance_controller PUBLIC
  controller_interface
  Eigen3
  hardware_interface
  kinematics_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)
pluginlib_export_plugin_description_file(controller_interface joint_impedance_controller.xml)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES joint_impedance_controller.xml DESTINATION share/${PROJECT_NAME})
install(TARGETS joint_impedance_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(joint_impedance_controller)
ament_export_dependencies(controller_interface joint_impedance_core hardware_interface kinematics_interface pluginlib rclcpp_lifecycle realtime_tools)

if(BUILD_TESTING)
  # No controller gtest yet: the law is tested in joint_impedance_core; this plugin has not been compiled.
  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
    # Same skips as the neighbouring controller packages (no copyright headers, own style).
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    set(ament_cmake_uncrustify_FOUND TRUE)
    set(ament_cmake_flake8_FOUND TRUE)
    set(ament_cmake_pep257_FOUND TRUE)
    set(ament_cmake_xmllint_FOUND TRUE)
    set(ament_cmake_lint_cmake_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
