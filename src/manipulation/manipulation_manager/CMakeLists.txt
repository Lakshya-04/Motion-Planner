cmake_minimum_required(VERSION 3.8)
project(manipulation_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(reachability_msgs REQUIRED)
find_package(stand_navigator_msgs REQUIRED)
find_package(coverage_task_msgs REQUIRED)
find_package(coverage_planner_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(core_types REQUIRED)
find_package(ros_adapters REQUIRED)
# PCL (and its own Findlibusb.cmake module) must be resolved BEFORE motion_planner --
# motion_planner_pcd's exported link interface references the libusb::libusb imported
# target that only PCL's own find_package() call defines; motion_plannerConfig.cmake
# doesn't re-run it itself.
find_package(PCL REQUIRED COMPONENTS common io)
find_package(motion_planner REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(motion_planner_moveit REQUIRED)  # only the tests still link the MoveIt adapter directly
find_package(mobile_manipulator_profile REQUIRED)
find_package(reachability REQUIRED)
find_package(nlohmann_json REQUIRED)

# core/ (zero ROS deps -- verified: only stdlib + core_types/motion_planner headers)
# and ros/ (JtacExecutionAdapter, CoverageOutputJsonSource) build into one library, mirroring
# motion_planner's own _core-library-plus-executable pattern. sii's original port of
# this package also had a MoveItExecutionAdapter/YAML-file CoverageSource and a benchmark/
# validator/action-server front-end -- none of that applies here (JTAC drives execution, not
# MoveGroupInterface::execute(); coverage comes from coverage_planner's own JSON output,
# not a hardcoded YAML file) or has landed upstream to begin with, so this package only carries
# the core orchestrator plus the two adapters this repo's own backend actually needs.
add_library(${PROJECT_NAME}_core
  src/core/manipulation_manager.cpp
  src/core/motion_exec_reporter.cpp
  src/core/coverage_feasibility_analyzer.cpp
  src/core/base_stance_check.cpp
  src/core/stand_check.cpp
  src/core/coverage_task.cpp
  src/core/coverage_plan_intents.cpp
  src/core/room_plan.cpp
  src/ros/execution/jtac_execution_adapter.cpp
  src/ros/coverage/coverage_output_json_source.cpp
  src/ros/coverage/ros_coverage_source.cpp
)

target_link_libraries(${PROJECT_NAME}_core
  core_types::core_types
  ros_adapters::ros_adapters
  motion_planner::motion_planner_core
  nlohmann_json::nlohmann_json
)

target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(${PROJECT_NAME}_core PUBLIC c_std_99 cxx_std_17)

ament_target_dependencies(${PROJECT_NAME}_core
  rclcpp
  coverage_planner_msgs
  rclcpp_action
  control_msgs
  moveit_msgs
)

# RM4D-backed ColumnReachabilityPort (adapters/): its own library so manipulation_manager_core stays free of
# the reachability package. Only the node and its test link it.
add_library(${PROJECT_NAME}_column_reach
  src/adapters/reachability_column_port.cpp
  src/adapters/reachability_path_quality_port.cpp
  src/adapters/reachability_column_ik_port.cpp)
target_link_libraries(${PROJECT_NAME}_column_reach PUBLIC
  ${PROJECT_NAME}_core
  reachability::reachability_core
)
target_include_directories(${PROJECT_NAME}_column_reach PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_column_reach PUBLIC cxx_std_17)

# Opt-in retiming (retime:=true): the one place the node touches the MoveIt adapter.
add_library(${PROJECT_NAME}_retiming src/ros/execution/retiming_wiring.cpp)
target_link_libraries(${PROJECT_NAME}_retiming PUBLIC ${PROJECT_NAME}_core
  motion_planner_moveit::motion_planner_moveit_lib)
ament_target_dependencies(${PROJECT_NAME}_retiming PUBLIC rclcpp moveit_ros_planning)

add_executable(manipulation_manager_node src/ros/manipulation_manager_node.cpp)
target_compile_features(manipulation_manager_node PUBLIC c_std_99 cxx_std_17)
target_include_directories(manipulation_manager_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(manipulation_manager_node
  rclcpp
  reachability_msgs
  stand_navigator_msgs
  coverage_task_msgs
  geometry_msgs
  std_msgs
  sensor_msgs
  ament_index_cpp
  tf2
  tf2_ros
)
# The node is the composition root, but it no longer links a backend: the planners are built
# from the planning_config YAML through pluginlib (motion_planner_ros), so switching backends
# is a config change. The plugin packages (motion_planner_moveit, curobo_planner, vamp_planner)
# only need to be installed.
target_link_libraries(manipulation_manager_node
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_retiming
  ${PROJECT_NAME}_column_reach
  ros_adapters::ros_adapters
  motion_planner::motion_planner_ros
  mobile_manipulator_profile::mobile_manipulator_profile
)

add_executable(tool_actuation_node src/ros/tool_actuation_node.cpp)
target_compile_features(tool_actuation_node PUBLIC cxx_std_17)
target_include_directories(tool_actuation_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(tool_actuation_node rclcpp std_msgs)

install(TARGETS tool_actuation_node DESTINATION lib/${PROJECT_NAME})

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_retiming
  ${PROJECT_NAME}_column_reach
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  manipulation_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(manipulation_manager_test
    test/manipulation_manager_test.cpp
  )
  if(TARGET manipulation_manager_test)
    target_link_libraries(manipulation_manager_test ${PROJECT_NAME}_core core_types::core_types
      motion_planner_moveit::motion_planner_moveit_lib)
  endif()

  ament_add_gtest(reachability_column_port_test test/reachability_column_port_test.cpp)
  if(TARGET reachability_column_port_test)
    target_link_libraries(reachability_column_port_test ${PROJECT_NAME}_column_reach core_types::core_types)
  endif()

  ament_add_gtest(motion_exec_reporter_test test/motion_exec_reporter_test.cpp)
  if(TARGET motion_exec_reporter_test)
    target_link_libraries(motion_exec_reporter_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(coverage_feasibility_analyzer_test
    test/coverage_feasibility_analyzer_test.cpp
  )
  if(TARGET coverage_feasibility_analyzer_test)
    target_link_libraries(coverage_feasibility_analyzer_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(base_stance_check_test test/base_stance_check_test.cpp)
  if(TARGET base_stance_check_test)
    target_link_libraries(base_stance_check_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(column_ik_gate_test test/column_ik_gate_test.cpp)
  if(TARGET column_ik_gate_test)
    target_link_libraries(column_ik_gate_test ${PROJECT_NAME}_core core_types::core_types)
  endif()
  ament_add_gtest(reachability_column_ik_port_test test/reachability_column_ik_port_test.cpp)
  if(TARGET reachability_column_ik_port_test)
    target_link_libraries(reachability_column_ik_port_test ${PROJECT_NAME}_column_reach core_types::core_types)
  endif()

  ament_add_gtest(reachability_path_quality_port_test test/reachability_path_quality_port_test.cpp)
  if(TARGET reachability_path_quality_port_test)
    target_link_libraries(reachability_path_quality_port_test ${PROJECT_NAME}_column_reach)
  endif()

  # Header-only cores of the verify result: geometric coverage, the tool/joint trace, the verify JSON with them.
  foreach(t geometric_coverage tool_trace)
    ament_add_gtest(${t}_test test/${t}_test.cpp)
    if(TARGET ${t}_test)
      target_include_directories(${t}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
      target_compile_features(${t}_test PRIVATE cxx_std_17)
    endif()
  endforeach()
  ament_add_gtest(mission_verify_geometry_test test/mission_verify_geometry_test.cpp)
  if(TARGET mission_verify_geometry_test)
    target_include_directories(mission_verify_geometry_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(mission_verify_geometry_test nlohmann_json::nlohmann_json)
  endif()

  ament_add_gtest(stand_check_test test/stand_check_test.cpp)
  if(TARGET stand_check_test)
    target_link_libraries(stand_check_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(column_chain_test test/column_chain_test.cpp)
  if(TARGET column_chain_test)
    target_include_directories(column_chain_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_features(column_chain_test PRIVATE cxx_std_17)
  endif()

  ament_add_gtest(serpentine_test test/serpentine_test.cpp)
  if(TARGET serpentine_test)
    target_include_directories(serpentine_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(serpentine_test core_types::core_types)
    target_compile_features(serpentine_test PRIVATE cxx_std_17)
  endif()
  ament_add_gtest(exit_contact_test test/exit_contact_test.cpp)
  if(TARGET exit_contact_test)
    target_include_directories(exit_contact_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(exit_contact_test core_types::core_types)
    target_compile_features(exit_contact_test PRIVATE cxx_std_17)
  endif()

  ament_add_gtest(contact_connector_test test/contact_connector_test.cpp)
  if(TARGET contact_connector_test)
    target_include_directories(contact_connector_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(contact_connector_test core_types::core_types)
    target_compile_features(contact_connector_test PRIVATE cxx_std_17)
  endif()

  ament_add_gtest(stand_gate_test test/stand_gate_test.cpp)
  if(TARGET stand_gate_test)
    target_link_libraries(stand_gate_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(wall_dock_gate_test test/wall_dock_gate_test.cpp)
  if(TARGET wall_dock_gate_test)
    target_link_libraries(wall_dock_gate_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(coverage_output_json_source_test test/coverage_output_json_source_test.cpp)
  if(TARGET coverage_output_json_source_test)
    target_link_libraries(coverage_output_json_source_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(coverage_plan_intents_test test/coverage_plan_intents_test.cpp)
  if(TARGET coverage_plan_intents_test)
    target_link_libraries(coverage_plan_intents_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(stand_abort_test test/stand_abort_test.cpp)
  if(TARGET stand_abort_test)
    target_include_directories(stand_abort_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(room_plan_test test/room_plan_test.cpp)
  if(TARGET room_plan_test)
    target_link_libraries(room_plan_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(wall_direction_test test/wall_direction_test.cpp)
  if(TARGET wall_direction_test)
    target_link_libraries(wall_direction_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(travel_pose_test test/travel_pose_test.cpp)
  if(TARGET travel_pose_test)
    target_link_libraries(travel_pose_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(joint_names_test test/joint_names_test.cpp)
  if(TARGET joint_names_test)
    target_link_libraries(joint_names_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(coverage_task_test test/coverage_task_test.cpp)
  if(TARGET coverage_task_test)
    target_link_libraries(coverage_task_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(safety_gate_test test/safety_gate_test.cpp)
  if(TARGET safety_gate_test)
    target_include_directories(safety_gate_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_features(safety_gate_test PRIVATE cxx_std_17)
  endif()

  ament_add_gtest(tool_mode_test test/tool_mode_test.cpp)
  if(TARGET tool_mode_test)
    target_include_directories(tool_mode_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(frame_transform_test test/frame_transform_test.cpp)
  if(TARGET frame_transform_test)
    target_link_libraries(frame_transform_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(planning_config_test test/planning_config_test.cpp)
  if(TARGET planning_config_test)
    target_link_libraries(planning_config_test motion_planner::motion_planner_ros)
    target_compile_definitions(planning_config_test PRIVATE
      PLANNING_YAML_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/planning.yaml")
  endif()

  ament_add_gtest(backend_routing_test test/backend_routing_test.cpp)
  if(TARGET backend_routing_test)
    target_link_libraries(backend_routing_test motion_planner::motion_planner_ros)
    ament_target_dependencies(backend_routing_test rclcpp)
  endif()

  ament_add_gtest(recovery_jog_test test/recovery_jog_test.cpp)
  if(TARGET recovery_jog_test)
    target_include_directories(recovery_jog_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(dock_ik_selector_test test/dock_ik_selector_test.cpp)
  if(TARGET dock_ik_selector_test)
    target_include_directories(dock_ik_selector_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  # Property / fuzz tests of the ROS-free decision cores (seeded, 20000 cases, NaN / inf / size-mismatch inputs).
  ament_add_gtest(core_fuzz_test test/core_fuzz_test.cpp)
  if(TARGET core_fuzz_test)
    target_link_libraries(core_fuzz_test ${PROJECT_NAME}_core core_types::core_types)
    target_include_directories(core_fuzz_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(column_retry_test test/column_retry_test.cpp)
  if(TARGET column_retry_test)
    target_include_directories(column_retry_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(column_retry_test nlohmann_json::nlohmann_json)
  endif()

  ament_add_gtest(recovery_branch_test test/recovery_branch_test.cpp)
  if(TARGET recovery_branch_test)
    target_include_directories(recovery_branch_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(column_ordering_test test/column_ordering_test.cpp)
  if(TARGET column_ordering_test)
    target_include_directories(column_ordering_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(retiming_execution_port_test test/retiming_execution_port_test.cpp)
  if(TARGET retiming_execution_port_test)
    target_link_libraries(retiming_execution_port_test ${PROJECT_NAME}_core core_types::core_types)
  endif()

  ament_add_gtest(tool_feed_execution_port_test test/tool_feed_execution_port_test.cpp)
  if(TARGET tool_feed_execution_port_test)
    target_link_libraries(tool_feed_execution_port_test ${PROJECT_NAME}_core core_types::core_types)
    find_package(Threads REQUIRED)
    target_link_libraries(tool_feed_execution_port_test Threads::Threads)
  endif()

  ament_add_gtest(tool_actuation_test test/tool_actuation_test.cpp)
  if(TARGET tool_actuation_test)
    target_include_directories(tool_actuation_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(mission_ledger_test test/mission_ledger_test.cpp)
  if(TARGET mission_ledger_test)
    target_include_directories(mission_ledger_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(mission_ledger_test nlohmann_json::nlohmann_json)
  endif()

  ament_add_gtest(mission_verify_test test/mission_verify_test.cpp)
  if(TARGET mission_verify_test)
    target_include_directories(mission_verify_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_link_libraries(mission_verify_test nlohmann_json::nlohmann_json)
    ament_target_dependencies(mission_verify_test coverage_task_msgs)
  endif()

  find_package(ament_lint_auto QUIET)
  if(ament_lint_auto_FOUND)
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

ament_export_dependencies(
  rclcpp
  rclcpp_action
  control_msgs
  moveit_msgs
  core_types
  ros_adapters
  motion_planner
  reachability
)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_column_reach)

ament_package()
