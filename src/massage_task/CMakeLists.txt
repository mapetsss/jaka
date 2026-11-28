cmake_minimum_required(VERSION 3.8)
project(massage_task)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
option(MASSAGE_TASK_BUILD_REAL_DEMOS "Build JAKA task entry points" ON)
option(MASSAGE_TASK_BUILD_SIM_DEMOS "Build simulation task entry points" ON)
find_package(geometry_msgs REQUIRED)
find_package(massage_motion REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(OpenSSL REQUIRED)

option(MASSAGE_REAL_ONLY "Build only the reviewed real technique modules" OFF)
set(massage_task_common_sources
  src/descent_to_force_ros.cpp src/descent_driver_client.cpp src/real_technique_preparation.cpp
  src/real_technique_point_table.cpp
  src/real_technique_core.cpp
  src/real_technique_coordinator.cpp
  src/real_technique_position_backend.cpp
  src/real_technique_ros.cpp
  src/native_contact_motion_executor.cpp
  src/minimal_task_state_machine.cpp
  src/flow/motion_flow.cpp
)
if(MASSAGE_REAL_ONLY)
  include(cmake/RealOnly.cmake)
  ament_package()
  return()
endif()

add_library(${PROJECT_NAME}
  ${massage_task_common_sources}
  src/planning/live_plan_reuse_validator.cpp
  src/planning/plan_reuse.cpp
  src/massage_task_state_machine.cpp
  src/position_task_execution.cpp
  src/press/press_force_profile.cpp
  src/press/press_force_profile_ros.cpp
  src/press/press_force_execution.cpp
  src/press/press_force_planning.cpp
  src/press/press_force_recovery.cpp
  src/recording/press_trial_recorder.cpp
  src/technique_task_validator.cpp
  src/current/guarded_press_cycle.cpp
  src/current/current_technique.cpp
  src/current/current_native_backend.cpp
  src/current/current_native_recovery_ros.cpp
  src/current/force_approach.cpp
  src/current/force_approach_ros.cpp
  src/current/current_press.cpp
  src/current/current_push.cpp
  src/current/current_spiral.cpp
  src/current/current_technique_dispatcher.cpp
  src/current/current_technique_ros.cpp
  src/flow/technique_task_flow.cpp
  src/technique_task_dispatcher.cpp
  src/technique_task_orchestrator.cpp
  src/technique_task_ros_conversions.cpp
  src/technique_task_ros_interface.cpp
  src/moveit_technique_trajectory_planner.cpp
  src/simulation_technique_profile_planner.cpp
  src/planning/cycle_template_reuse.cpp
  src/moveit_tool_alignment_validator.cpp
)

target_compile_features(${PROJECT_NAME}
  PUBLIC cxx_std_17
)
target_link_libraries(${PROJECT_NAME} yaml-cpp OpenSSL::Crypto)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  sensor_msgs
  geometry_msgs
  massage_motion
  massage_msgs
  moveit_core
  moveit_msgs
  rclcpp
  rclcpp_action
  std_srvs
  tf2
  tf2_ros
)

# demo 源码只负责装配和验收，状态机实现保留在 src/ 库目标中。
function(add_massage_task_demo target)
  add_executable(${target} demo/${target}.cpp)
  target_compile_features(${target} PUBLIC cxx_std_17)
  target_link_libraries(${target} ${PROJECT_NAME})
  ament_target_dependencies(${target} rclcpp massage_motion ${ARGN})
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endfunction()

if(MASSAGE_TASK_BUILD_SIM_DEMOS)
find_package(control_msgs REQUIRED)
add_massage_task_demo(minimal_task_demo sensor_msgs)
add_massage_task_demo(
  massage_task_sim_demo
  control_msgs
  geometry_msgs
  moveit_msgs
  moveit_ros_planning_interface
  tf2
  tf2_ros
)
# 共用装配实现，正式入口与测试入口分别链接，不再包含另一个 .cpp 的 main。
add_library(technique_sim_runtime STATIC demo/technique_task_sim_runtime.cpp)
target_compile_features(technique_sim_runtime PUBLIC cxx_std_17)
target_include_directories(technique_sim_runtime PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/demo)
target_link_libraries(technique_sim_runtime ${PROJECT_NAME})
ament_target_dependencies(technique_sim_runtime rclcpp massage_motion
  moveit_msgs moveit_ros_planning_interface)
add_massage_task_demo(
  technique_task_sim_node
  moveit_msgs
  moveit_ros_planning_interface
)
target_link_libraries(technique_task_sim_node technique_sim_runtime)
endif()
if(MASSAGE_TASK_BUILD_REAL_DEMOS)
find_package(massage_jaka REQUIRED)
add_massage_task_demo(real_technique_modules_node massage_jaka moveit_ros_planning_interface
  rclcpp sensor_msgs std_srvs tf2 tf2_ros)
find_package(std_srvs REQUIRED)
add_massage_task_demo(
  massage_task_real_demo
  geometry_msgs
  massage_msgs
  massage_jaka
  moveit_msgs
  moveit_ros_planning_interface
  std_srvs
  tf2
  tf2_ros
)
add_massage_task_demo(
  technique_task_real_node
  geometry_msgs
  massage_msgs
  massage_jaka
  moveit_msgs
  moveit_ros_planning_interface
  std_srvs
  shape_msgs
)
target_sources(technique_task_real_node PRIVATE demo/real_task_node_config.cpp)
add_massage_task_demo(force_control_session_node massage_jaka std_srvs)
add_massage_task_demo(force_commissioning_node massage_jaka std_srvs shape_msgs moveit_ros_planning_interface)
endif()

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  yaml_cpp_vendor
  OpenSSL
  geometry_msgs
  massage_motion
  massage_msgs
  moveit_core
  moveit_msgs
  rclcpp
  rclcpp_action
  std_srvs
  tf2
  tf2_ros
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(commissioning_evidence_test test/commissioning_evidence_test.cpp)
  target_link_libraries(commissioning_evidence_test ${PROJECT_NAME})
  if(MASSAGE_TASK_BUILD_REAL_DEMOS)
    ament_add_gtest(commissioning_startup_test test/commissioning_startup_test.cpp)
    target_link_libraries(commissioning_startup_test ${PROJECT_NAME} yaml-cpp)
    ament_target_dependencies(commissioning_startup_test massage_jaka)
  endif()
  ament_add_gtest(press_trial_recorder_test test/press_trial_recorder_test.cpp)
  target_link_libraries(press_trial_recorder_test ${PROJECT_NAME} yaml-cpp)
  ament_add_gtest(contact_scene_session_test test/contact_scene_session_test.cpp)
  target_include_directories(contact_scene_session_test PRIVATE include)
  target_compile_features(contact_scene_session_test PRIVATE cxx_std_17)
  ament_add_gtest(ft_baseline_monitor_test test/ft_baseline_monitor_test.cpp)
  target_include_directories(ft_baseline_monitor_test PRIVATE include)
  target_compile_features(ft_baseline_monitor_test PRIVATE cxx_std_17)
  ament_add_gtest(press_sample_checks_test test/press_sample_checks_test.cpp)
  ament_target_dependencies(press_sample_checks_test massage_msgs)
  target_include_directories(press_sample_checks_test PRIVATE
    include ${CMAKE_CURRENT_SOURCE_DIR}/../massage_motion/include)
  target_compile_features(press_sample_checks_test PRIVATE cxx_std_17)
  ament_add_gtest(real_task_node_config_test test/real_task_node_config_test.cpp)
  ament_target_dependencies(real_task_node_config_test massage_msgs)
  target_include_directories(real_task_node_config_test PRIVATE demo)
  target_compile_features(real_task_node_config_test PRIVATE cxx_std_17)
  ament_add_gtest(press_force_execution_test test/press_force_execution_test.cpp)
  target_link_libraries(press_force_execution_test ${PROJECT_NAME})
  ament_target_dependencies(press_force_execution_test rclcpp massage_motion massage_msgs)
  find_package(srdfdom REQUIRED)
  find_package(urdf REQUIRED)
  add_executable(press_force_route_check test/press_force_route_check.cpp)
  target_compile_features(press_force_route_check PRIVATE cxx_std_17)
  target_link_libraries(press_force_route_check ${PROJECT_NAME})
  ament_target_dependencies(press_force_route_check rclcpp massage_motion shape_msgs moveit_ros_planning_interface)
  ament_add_gtest(cycle_template_reuse_test test/cycle_template_reuse_test.cpp)
  target_link_libraries(cycle_template_reuse_test ${PROJECT_NAME})
  ament_target_dependencies(cycle_template_reuse_test srdfdom urdf)
  if(MASSAGE_TASK_BUILD_SIM_DEMOS)
    # 手法集成检查复用正式组件，不安装到日常运行入口。
    add_executable(massage_press_mujoco_test test/massage_press_mujoco_test.cpp)
    target_compile_features(massage_press_mujoco_test PRIVATE cxx_std_17)
    target_link_libraries(massage_press_mujoco_test ${PROJECT_NAME})
    ament_target_dependencies(massage_press_mujoco_test moveit_ros_planning_interface)
    add_library(technique_sim_fixture_support STATIC test/technique_sim_fixture_support.cpp)
    target_link_libraries(technique_sim_fixture_support PUBLIC technique_sim_runtime)
    foreach(fixture technique_suffix_sim_fixture technique_profile_sim_fixture)
      add_executable(${fixture} test/${fixture}.cpp)
      target_link_libraries(${fixture} technique_sim_fixture_support)
      install(TARGETS ${fixture} DESTINATION lib/${PROJECT_NAME})
    endforeach()
  endif()
  find_package(std_msgs REQUIRED)
  find_package(action_msgs REQUIRED)
  add_executable(mujoco_route_validation test/mujoco_route_validation.cpp)
  target_compile_features(mujoco_route_validation PRIVATE cxx_std_17)
  target_link_libraries(mujoco_route_validation ${PROJECT_NAME})
  ament_target_dependencies(mujoco_route_validation rclcpp sensor_msgs std_msgs action_msgs massage_motion
    moveit_ros_planning_interface)
  ament_add_gtest(press_force_profile_ros_test test/press_force_profile_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(press_force_profile_ros_test ${PROJECT_NAME})
  target_compile_definitions(press_force_profile_ros_test PRIVATE
    PRESS_FORCE_PROFILE_TEST_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../massage_bringup/config/press_force_profile.uniform_200ms_20261019.yaml")
  ament_target_dependencies(press_force_profile_ros_test rclcpp)
  if(MASSAGE_TASK_BUILD_REAL_DEMOS)
    # Explicit isolated integration probe; not registered as a standalone CTest.
    add_executable(real_contact_scene_check test/real_contact_scene_check.cpp)
    target_compile_features(real_contact_scene_check PRIVATE cxx_std_17)
    target_include_directories(real_contact_scene_check PRIVATE demo)
    target_link_libraries(real_contact_scene_check ${PROJECT_NAME})
    ament_target_dependencies(real_contact_scene_check rclcpp std_srvs shape_msgs
      moveit_ros_planning_interface)
    ament_add_gtest(real_ft_manager_test test/real_ft_manager_test.cpp
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
    target_include_directories(real_ft_manager_test PRIVATE demo)
    target_link_libraries(real_ft_manager_test ${PROJECT_NAME})
    ament_target_dependencies(real_ft_manager_test rclcpp std_srvs shape_msgs
      moveit_ros_planning_interface)
    add_executable(press_force_sim_fixture test/press_force_sim_fixture.cpp)
    target_compile_features(press_force_sim_fixture PRIVATE cxx_std_17)
    target_link_libraries(press_force_sim_fixture ${PROJECT_NAME})
    ament_target_dependencies(press_force_sim_fixture massage_jaka rclcpp massage_msgs)
    ament_add_gtest(real_motion_flow_test test/real_motion_flow_test.cpp
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
    target_include_directories(real_motion_flow_test PRIVATE demo)
    target_link_libraries(real_motion_flow_test ${PROJECT_NAME})
    ament_target_dependencies(real_motion_flow_test rclcpp std_srvs)
    target_compile_definitions(real_motion_flow_test PRIVATE
      MOTION_FLOW_CONFIG_TEST_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../massage_bringup/config/motion_flow.yaml")
    ament_add_gtest(real_readiness_gate_test test/real_readiness_gate_test.cpp)
    target_include_directories(real_readiness_gate_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/demo)
    ament_target_dependencies(real_readiness_gate_test massage_msgs massage_motion)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    add_test(NAME real_task_node_startup_test COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/real_task_node_startup_test.py
      $<TARGET_FILE:technique_task_real_node>)
    add_test(NAME massage_task_real_entry_test COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/massage_task_real_entry_test.py
      $<TARGET_FILE:massage_task_real_demo>)
    add_executable(native_force_fixture_client test/native_force_fixture_client.cpp)
    target_compile_features(native_force_fixture_client PRIVATE cxx_std_17)
    target_link_libraries(native_force_fixture_client ${PROJECT_NAME})
    ament_target_dependencies(native_force_fixture_client massage_jaka rclcpp)
    # 仅配合 test/native_force_fixture_bridge.py 运行，不连接真机话题。
  endif()
  ament_add_gtest(native_contact_motion_executor_test test/native_contact_motion_executor_test.cpp)
  target_link_libraries(native_contact_motion_executor_test ${PROJECT_NAME})
  ament_add_gtest(technique_circle_test test/technique_circle_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(technique_circle_test ${PROJECT_NAME})
  ament_target_dependencies(technique_circle_test srdfdom urdf)
  ament_add_gtest(live_plan_reuse_validator_test test/live_plan_reuse_validator_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(live_plan_reuse_validator_test ${PROJECT_NAME})
  ament_target_dependencies(live_plan_reuse_validator_test shape_msgs srdfdom urdf)

  ament_add_gtest(minimal_task_state_machine_test
    test/minimal_task_state_machine_test.cpp
  )

  target_link_libraries(minimal_task_state_machine_test
    ${PROJECT_NAME}
  )

  ament_add_gtest(massage_task_state_machine_test
    test/massage_task_state_machine_test.cpp
  )

  target_link_libraries(massage_task_state_machine_test
    ${PROJECT_NAME}
  )

  ament_add_gtest(technique_task_contract_test
    test/technique_task_contract_test.cpp
  )

  target_link_libraries(technique_task_contract_test
    ${PROJECT_NAME}
  )

  ament_add_gtest(motion_flow_test test/motion_flow_test.cpp)
  target_link_libraries(motion_flow_test ${PROJECT_NAME})

  if(MASSAGE_TASK_BUILD_REAL_DEMOS)
    ament_add_gtest(guarded_press_assembly_test test/guarded_press_assembly_test.cpp
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
    target_link_libraries(guarded_press_assembly_test ${PROJECT_NAME})
    ament_target_dependencies(guarded_press_assembly_test massage_jaka rclcpp)
    ament_add_gtest(native_current_assembly_test test/native_current_assembly_test.cpp
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
    target_link_libraries(native_current_assembly_test ${PROJECT_NAME})
    ament_target_dependencies(native_current_assembly_test massage_jaka rclcpp)
  endif()
  ament_add_gtest(current_native_recovery_ros_test test/current_native_recovery_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(current_native_recovery_ros_test ${PROJECT_NAME})
  ament_add_gtest(real_flow_feedback_test test/real_flow_feedback_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_include_directories(real_flow_feedback_test PRIVATE demo)
  target_link_libraries(real_flow_feedback_test ${PROJECT_NAME})
  ament_add_gtest(guarded_press_cycle_test test/guarded_press_cycle_test.cpp)
  target_link_libraries(guarded_press_cycle_test ${PROJECT_NAME})
  ament_add_gtest(current_nominal_preflight_test test/current_nominal_preflight_test.cpp)
  target_link_libraries(current_nominal_preflight_test ${PROJECT_NAME})
  ament_add_gtest(real_current_flow_contract_test test/real_current_flow_contract_test.cpp)
  target_include_directories(real_current_flow_contract_test PRIVATE demo)
  target_link_libraries(real_current_flow_contract_test ${PROJECT_NAME})
  ament_add_gtest(native_current_backend_test test/native_current_backend_test.cpp
    test/native_current_backend_stage_test.cpp)
  target_link_libraries(native_current_backend_test ${PROJECT_NAME})
  ament_add_gtest(force_approach_test test/force_approach_test.cpp)
  target_link_libraries(force_approach_test ${PROJECT_NAME})
  ament_add_gtest(force_approach_ros_test test/force_approach_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(force_approach_ros_test ${PROJECT_NAME})
  ament_target_dependencies(force_approach_ros_test massage_msgs rclcpp rclcpp_action)
  ament_add_gtest(current_roundtrip_contract_test test/current_roundtrip_contract_test.cpp)
  target_link_libraries(current_roundtrip_contract_test ${PROJECT_NAME})
  ament_add_gtest(current_technique_test test/current_technique_test.cpp)
  target_link_libraries(current_technique_test ${PROJECT_NAME})

  ament_add_gtest(current_technique_ros_test test/current_technique_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(current_technique_ros_test ${PROJECT_NAME})
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME readme_current_technique_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/readme_current_technique_test.py
    ${CMAKE_CURRENT_SOURCE_DIR}/../../README.md)

  ament_add_gtest(technique_task_flow_test test/technique_task_flow_test.cpp)
  target_link_libraries(technique_task_flow_test ${PROJECT_NAME})

  ament_add_gtest(technique_task_orchestrator_test
    test/technique_task_orchestrator_test.cpp
  )

  target_link_libraries(technique_task_orchestrator_test
    ${PROJECT_NAME}
  )

  ament_add_gtest(technique_task_ros_conversions_test
    test/technique_task_ros_conversions_test.cpp
  )
  target_link_libraries(technique_task_ros_conversions_test
    ${PROJECT_NAME}
  )

  ament_add_gtest(technique_task_ros_interface_test
    test/technique_task_ros_interface_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py"
  )
  target_link_libraries(technique_task_ros_interface_test
    ${PROJECT_NAME}
  )
  ament_target_dependencies(technique_task_ros_interface_test
    rclcpp rclcpp_action massage_msgs
  )
endif()

ament_package()
