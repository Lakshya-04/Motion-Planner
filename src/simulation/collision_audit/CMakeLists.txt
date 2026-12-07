cmake_minimum_required(VERSION 3.16)
project(collision_audit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)

# ROS-free core: joint-log parsing, scene boxes, interpolation, segment attribution, report (host gtests).
add_library(collision_audit_core
  src/core/joint_log.cpp src/core/scene_spec.cpp src/core/sampling.cpp src/core/segments.cpp src/core/report.cpp)
target_include_directories(collision_audit_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(collision_audit_core PUBLIC Eigen3::Eigen nlohmann_json::nlohmann_json)

# The checker: moveit_core PlanningScene + FCL. Not a ROS node (reads files).
# MoveIt's apt binaries use the system octomap; pick the same copy (see motion_planner_moveit).
if(NOT octomap_DIR AND EXISTS /usr/share/octomap/octomap-config.cmake)
  set(octomap_DIR /usr/share/octomap CACHE PATH "octomap package directory (same copy as MoveIt)")
endif()
find_package(moveit_core REQUIRED)
find_package(urdf REQUIRED)
find_package(srdfdom REQUIRED)
find_package(geometric_shapes REQUIRED)
add_executable(collision_audit src/moveit/collision_audit_node.cpp)
target_link_libraries(collision_audit collision_audit_core)
ament_target_dependencies(collision_audit moveit_core urdf srdfdom geometric_shapes)

install(TARGETS collision_audit collision_audit_core
  EXPORT export_collision_audit ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/collision_audit.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(collision_audit_core_test test/collision_audit_core_test.cpp)
  target_link_libraries(collision_audit_core_test collision_audit_core)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_collision_audit_launcher test/test_collision_audit_launcher.py)
endif()

ament_export_targets(export_collision_audit HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_package()
