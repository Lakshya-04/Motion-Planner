cmake_minimum_required(VERSION 3.8)
project(sim_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY urdf config launch worlds DESTINATION share/${PROJECT_NAME}/)
install(PROGRAMS scripts/wall_world_gen.py scripts/smoke_test.py scripts/gravity_check.py scripts/contact_control_test.py scripts/contact_ground_truth.py scripts/record_run.py scripts/link_contact_log.py scripts/ready_pose.py scripts/wait_arm_settled.py scripts/run_manager_pass.sh scripts/base_motion_test.py scripts/depth_wall_test.py scripts/run_base_motion.sh scripts/run_depth_wall.sh scripts/run_lidar_stop.sh scripts/run_sensor_suite.sh scripts/lidar_stop_test.py scripts/run_nav2_goal.sh scripts/nav2_goal_test.py scripts/run_spray_pass.sh scripts/run_multi_stand_pass.sh scripts/gz_pass_common.sh scripts/capture_still.py scripts/film_record.py scripts/film_encode.py scripts/shift_wall_scene.py scripts/execute_coverage_client.py scripts/joint_track_log.py scripts/room_verify.py scripts/run_room_pass.sh
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/self_filter_check.py scripts/run_self_filter_check.sh DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY test/data DESTINATION share/${PROJECT_NAME}/test)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(test_wall_world test/test_wall_world.py)
    ament_add_pytest_test(test_description_gazebo test/test_description_gazebo.py)
    ament_add_pytest_test(test_contact_script test/test_contact_script.py)
    ament_add_pytest_test(test_contact_summary test/test_contact_summary.py)
    ament_add_pytest_test(test_link_contacts test/test_link_contacts.py)
    ament_add_pytest_test(test_base_drive test/test_base_drive.py)
    ament_add_pytest_test(test_film_encode test/test_film_encode.py)
    ament_add_pytest_test(test_room_verify test/test_room_verify.py)
    ament_add_pytest_test(test_joint_track_log test/test_joint_track_log.py)
  endif()
endif()

ament_package()
