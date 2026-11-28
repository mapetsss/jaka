cmake_minimum_required(VERSION 3.8)
project(massage_task_client)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
include(cmake/RealTechniqueClients.cmake)
if(MASSAGE_REAL_ONLY)
  ament_package()
  return()
endif()
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_action REQUIRED)

add_library(${PROJECT_NAME}
  src/task_request_client.cpp
  src/force_preparation_client.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  std_srvs
  action_msgs
  builtin_interfaces
  geometry_msgs
  massage_msgs
  rclcpp
  rclcpp_action
)

add_executable(manual_task_client
  src/manual_task_client.cpp
  src/manual/manual_segment_input.cpp
)
target_compile_features(manual_task_client PUBLIC cxx_std_17)
target_link_libraries(manual_task_client ${PROJECT_NAME})
ament_target_dependencies(manual_task_client rclcpp rclcpp_action)

add_executable(prepare_force_control src/prepare_force_control.cpp)
target_link_libraries(prepare_force_control ${PROJECT_NAME})
ament_target_dependencies(prepare_force_control rclcpp)

install(
  DIRECTORY include/
  DESTINATION include
)
install(PROGRAMS scripts/run_technique.py DESTINATION lib/${PROJECT_NAME} RENAME run_technique)

install(
  TARGETS ${PROJECT_NAME} manual_task_client prepare_force_control
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  std_srvs
  action_msgs
  builtin_interfaces
  geometry_msgs
  massage_msgs
  rclcpp
  rclcpp_action
)

if(BUILD_TESTING)
  # DDS 候选只供显式诊断使用，不进入正式 config 目录。
  install(DIRECTORY test/config/ DESTINATION share/${PROJECT_NAME}/test/config)
  add_executable(press_hold_cancel_sim_fixture test/press_hold_cancel_sim_fixture.cpp)
  target_link_libraries(press_hold_cancel_sim_fixture ${PROJECT_NAME})
  ament_target_dependencies(press_hold_cancel_sim_fixture rclcpp rclcpp_action geometry_msgs)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  option(MASSAGE_TASK_CLIENT_BUILD_FORCE_INTEGRATION
    "构建并注册三滑块按压力控集成回归（须已构建 massage_task 夹具）" OFF)
  if(MASSAGE_TASK_CLIENT_BUILD_FORCE_INTEGRATION)
    set(MASSAGE_TASK_CLIENT_FORCE_FIXTURE
      "${CMAKE_CURRENT_SOURCE_DIR}/../../build/massage_task/press_force_sim_fixture"
      CACHE FILEPATH "同工作区的 press_force_sim_fixture 构建产物")
    add_executable(press_force_sim_client test/press_force_sim_client.cpp)
    target_link_libraries(press_force_sim_client ${PROJECT_NAME})
    ament_target_dependencies(press_force_sim_client rclcpp rclcpp_action massage_msgs)
    add_test(NAME press_force_sim_integration
      COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_press_force_integration.py
        --client $<TARGET_FILE:press_force_sim_client>
        --server ${MASSAGE_TASK_CLIENT_FORCE_FIXTURE}
        --output-root ${CMAKE_CURRENT_BINARY_DIR}/Testing/press_force_integration)
    set_tests_properties(press_force_sim_integration PROPERTIES LABELS integration TIMEOUT 150)
  endif()
  ament_add_gtest(task_request_client_validation_test
    test/task_request_client_validation_test.cpp)
  target_link_libraries(task_request_client_validation_test ${PROJECT_NAME})
  ament_target_dependencies(task_request_client_validation_test
    builtin_interfaces geometry_msgs massage_msgs)
  ament_add_gtest(task_request_client_ros_test
    test/task_request_client_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(task_request_client_ros_test ${PROJECT_NAME})
  ament_target_dependencies(task_request_client_ros_test rclcpp rclcpp_action)
  # Bounded test-only replay; no install or automatic performance acceptance.
  add_executable(protocol_refactor_benchmark test/protocol_refactor_benchmark.cpp)
  target_compile_features(protocol_refactor_benchmark PRIVATE cxx_std_17)
  target_link_libraries(protocol_refactor_benchmark ${PROJECT_NAME})

  ament_add_gtest(manual_task_protocol_test
    test/manual_task_protocol_test.cpp
    src/manual/manual_segment_input.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(manual_task_protocol_test ${PROJECT_NAME})
  ament_target_dependencies(manual_task_protocol_test rclcpp rclcpp_action)
  add_test(NAME manual_task_client_cli_test
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/manual_task_client_cli_test.py
      $<TARGET_FILE:manual_task_client>)
  add_test(NAME current_cadence_protocol_test
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
      ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/current_cadence_protocol_test.py
      $<TARGET_FILE:manual_task_client>)
  add_test(NAME run_technique_cli_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/run_technique_cli_test.py
      ${CMAKE_CURRENT_SOURCE_DIR}/scripts/run_technique.py)
  add_test(NAME run_technique_ros_test
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
      ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/run_technique_ros_test.py
      ${CMAKE_CURRENT_SOURCE_DIR}/scripts/run_technique.py)
  set_tests_properties(run_technique_ros_test PROPERTIES TIMEOUT 60)
endif()

ament_package()
