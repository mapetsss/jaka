cmake_minimum_required(VERSION 3.8)
project(massage_bringup)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(massage_jaka REQUIRED)
find_package(massage_motion REQUIRED)
find_package(massage_task REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(real_driver_login src/real_driver_login.cpp)
target_compile_features(real_driver_login PUBLIC cxx_std_17)
ament_target_dependencies(real_driver_login massage_jaka rclcpp)

add_executable(return_home_real src/return_home_real.cpp)
target_compile_features(return_home_real PUBLIC cxx_std_17)
target_include_directories(return_home_real PRIVATE include)
ament_target_dependencies(return_home_real
  massage_msgs massage_jaka massage_motion massage_task rclcpp sensor_msgs)
install(TARGETS real_driver_login return_home_real DESTINATION lib/${PROJECT_NAME})

if(MASSAGE_REAL_ONLY)
  include(cmake/RealOnly.cmake)
  ament_package()
  return()
endif()
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

add_executable(knead_servo_demo src/knead_servo_demo.cpp)
target_compile_features(knead_servo_demo PUBLIC cxx_std_17)
target_include_directories(knead_servo_demo PRIVATE include)
ament_target_dependencies(knead_servo_demo massage_motion massage_jaka moveit_ros_planning moveit_msgs rclcpp rclcpp_action control_msgs std_srvs sensor_msgs massage_msgs)
install(TARGETS knead_servo_demo DESTINATION lib/${PROJECT_NAME})

add_executable(return_home_sim src/return_home_sim.cpp)
target_compile_features(return_home_sim PUBLIC cxx_std_17)
target_include_directories(return_home_sim PRIVATE include)
ament_target_dependencies(return_home_sim
  massage_motion
  massage_task
  rclcpp
  sensor_msgs
)

add_executable(ptp_joint_move src/ptp_joint_move.cpp)
target_compile_features(ptp_joint_move PUBLIC cxx_std_17)
target_include_directories(ptp_joint_move PRIVATE include)
ament_target_dependencies(ptp_joint_move
  massage_jaka
  massage_motion
  massage_task
  rclcpp
  sensor_msgs
)

add_executable(r10_precontact_real src/r10_precontact_real.cpp)
target_compile_features(r10_precontact_real PUBLIC cxx_std_17)
target_include_directories(r10_precontact_real PRIVATE include)
ament_target_dependencies(r10_precontact_real
  massage_msgs
  massage_jaka
  massage_motion
  moveit_ros_planning
  rclcpp
  sensor_msgs
)

add_executable(push_trajectory_sim src/push_trajectory_sim.cpp)
target_compile_features(push_trajectory_sim PUBLIC cxx_std_17)
target_include_directories(push_trajectory_sim PRIVATE include)
ament_target_dependencies(push_trajectory_sim
  massage_motion
  moveit_ros_planning
  rclcpp
  sensor_msgs
  yaml_cpp_vendor
)
target_link_libraries(push_trajectory_sim yaml-cpp)

add_executable(prone_planning_scene src/prone_planning_scene.cpp)
target_compile_features(prone_planning_scene PUBLIC cxx_std_17)
ament_target_dependencies(prone_planning_scene
  ament_index_cpp
  geometry_msgs
  moveit_msgs
  rclcpp
  shape_msgs
  yaml_cpp_vendor
)
target_link_libraries(prone_planning_scene yaml-cpp)

add_executable(technique_trajectory_demo src/technique_trajectory_demo.cpp)
target_compile_features(technique_trajectory_demo PUBLIC cxx_std_17)
target_include_directories(technique_trajectory_demo PRIVATE include)
ament_target_dependencies(technique_trajectory_demo
  massage_motion
  moveit_ros_planning
  rclcpp
  sensor_msgs
)

add_executable(
  push_trajectory_real_plan_only
  src/push_trajectory_sim.cpp
)
target_compile_features(push_trajectory_real_plan_only PUBLIC cxx_std_17)
target_include_directories(push_trajectory_real_plan_only PRIVATE include)
target_compile_definitions(
  push_trajectory_real_plan_only
  PRIVATE MASSAGE_PLAN_ONLY_BUILD=1
)
ament_target_dependencies(push_trajectory_real_plan_only
  massage_motion
  moveit_ros_planning
  rclcpp
  sensor_msgs
  yaml_cpp_vendor
)
target_link_libraries(push_trajectory_real_plan_only yaml-cpp)

add_executable(
  home_segment_planning_real
  src/home_segment_planning_real.cpp
)
target_compile_features(home_segment_planning_real PUBLIC cxx_std_17)
target_include_directories(home_segment_planning_real PRIVATE include)
ament_target_dependencies(home_segment_planning_real
  massage_motion
  rclcpp
  sensor_msgs
)

add_executable(
  home_segment_round_trip_real
  src/home_segment_round_trip_real.cpp
)
target_compile_features(home_segment_round_trip_real PUBLIC cxx_std_17)
target_include_directories(home_segment_round_trip_real PRIVATE include)
ament_target_dependencies(home_segment_round_trip_real
  massage_msgs
  massage_motion
  rclcpp
  sensor_msgs
)

install(
  TARGETS
    home_segment_planning_real
    home_segment_round_trip_real
    push_trajectory_sim
    technique_trajectory_demo
    push_trajectory_real_plan_only
    ptp_joint_move
    prone_planning_scene
    r10_precontact_real
    return_home_sim
  DESTINATION lib/${PROJECT_NAME}
)

# 安装启动文件，使 ros2 launch 能从包的 share 目录中找到它们。
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME processing_entry_defaults_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/check_processing_entry_defaults.py)
  set_tests_properties(processing_entry_defaults_test PROPERTIES TIMEOUT 30)
  add_test(NAME mujoco_backend_launch_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/mujoco_backend_launch_test.py)
  add_test(NAME contact_feedback_launch_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/contact_feedback_launch_test.py)
  add_test(NAME push_native_profile_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/push_native_profile_test.py)
  add_test(NAME r10_precontact_entry_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/r10_precontact_entry_test.py
    $<TARGET_FILE:r10_precontact_real>)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(r10_parameter_validation_test test/r10_parameter_validation_test.cpp)
  target_include_directories(r10_parameter_validation_test PRIVATE include)
  target_compile_features(r10_parameter_validation_test PUBLIC cxx_std_17)
  ament_add_gtest(home_parameter_validation_test test/home_parameter_validation_test.cpp)
  target_include_directories(home_parameter_validation_test PRIVATE include)
  target_compile_features(home_parameter_validation_test PUBLIC cxx_std_17)
  add_test(NAME home_startup_entry_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
    ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/home_startup_entry_test.py
    $<TARGET_FILE:return_home_real> $<TARGET_FILE:home_segment_planning_real>)
  set_tests_properties(home_startup_entry_test PROPERTIES TIMEOUT 40)
  ament_add_gtest(knead_ptp_request_test test/knead_ptp_request_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_include_directories(knead_ptp_request_test PRIVATE include)
  target_compile_features(knead_ptp_request_test PUBLIC cxx_std_17)
  ament_target_dependencies(knead_ptp_request_test massage_motion massage_jaka rclcpp sensor_msgs massage_msgs)

  ament_add_gtest(r10_execution_boundary_test test/r10_execution_boundary_test.cpp)
  target_include_directories(r10_execution_boundary_test PRIVATE include)
  target_compile_features(r10_execution_boundary_test PUBLIC cxx_std_17)
  ament_target_dependencies(r10_execution_boundary_test massage_motion)

  ament_add_gtest(default_targets_test test/default_targets_test.cpp)
  target_include_directories(default_targets_test PRIVATE include)
  ament_target_dependencies(default_targets_test massage_motion)
endif()

ament_package()
