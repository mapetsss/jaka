cmake_minimum_required(VERSION 3.8)
project(jaka_driver)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(OpenSSL REQUIRED)

# Optionally find additional dependencies
# find_package(Boost REQUIRED)

# Declare executable targets
add_executable(jaka_driver
  src/jaka_driver.cpp
  src/runtime/driver_context.cpp
  src/configuration/driver_lifecycle_services.cpp
  src/configuration/driver_configuration_services.cpp
  src/configuration/force_sensor_modules.cpp
  src/configuration/force_sensor_services.cpp
  src/configuration/compliance_operation.cpp
  src/sdk/compliance_sdk.cpp
  src/configuration/compliance_server.cpp
  src/feedback/feedback_snapshot.cpp
  src/feedback/feedback_dispatcher.cpp
  src/runtime/lifecycle_preparation_server.cpp
  src/motion/manual_admittance_session.cpp
  src/motion/stop_control.cpp
  src/motion/native_force_session.cpp
  src/configuration/native_force_control_server.cpp
  src/motion/guarded_position_session.cpp
  src/configuration/guarded_position_control_server.cpp
  src/motion/follow_joint_trajectory_server.cpp
  src/motion/edg_transport.cpp
  src/motion/force_descent_server.cpp
  src/motion/native_cartesian_move_server.cpp
  src/motion/native_joint_move_server.cpp
  src/motion/native_joint_move_utils.cpp
  src/motion/trajectory_utils.cpp
)
add_executable(cabinet_driver_proxy src/cabinet_driver_proxy.cpp)
target_compile_features(cabinet_driver_proxy PRIVATE cxx_std_17)
target_link_libraries(cabinet_driver_proxy jsoncpp_lib)
ament_target_dependencies(cabinet_driver_proxy rclcpp rclcpp_action massage_msgs sensor_msgs std_srvs tf2)
add_executable(client src/client.cpp)
add_executable(trajectory_adapter_diagnostic
  src/trajectory_adapter_diagnostic.cpp
  src/motion/trajectory_utils.cpp
)

# Link libraries
ament_target_dependencies(jaka_driver
  tf2
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  massage_msgs
  action_msgs
  control_msgs
  trajectory_msgs
)
ament_target_dependencies(client
  rclcpp
  massage_msgs
)
ament_target_dependencies(trajectory_adapter_diagnostic trajectory_msgs)

# For including directories in ROS 2
target_include_directories(jaka_driver
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)

target_include_directories(client
  PUBLIC
    include
  PRIVATE
    ${ament_INCLUDE_DIRS}
)



target_include_directories(trajectory_adapter_diagnostic
  PUBLIC
    include
)




# One matched SDK for production; test doubles retain the explicit vendored ABI.
set(JAKA_DRIVER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
include(cmake/JakaSdk.cmake)
jaka_select_sdk()
jaka_use_sdk(jaka_driver)
target_link_libraries(jaka_driver jsoncpp_lib OpenSSL::Crypto ${CMAKE_DL_LIBS})

# Install executables
install(TARGETS
  jaka_driver
  cabinet_driver_proxy
  client
  trajectory_adapter_diagnostic
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING AND NOT MASSAGE_REAL_ONLY)
  find_package(ament_cmake_gtest REQUIRED)
  # D1 test-only apparatus. Normal driver targets still compile src/*.cpp.
  # No real SDK library is linked into either benchmark executable.
  set(state_refactor_overlay "${CMAKE_CURRENT_BINARY_DIR}/state_refactor_overlay")
  add_custom_command(
    OUTPUT "${state_refactor_overlay}/follow_joint_trajectory_server.cpp"
      "${state_refactor_overlay}/native_cartesian_move_server.cpp"
      "${state_refactor_overlay}/source-overlay.json"
    COMMAND /usr/bin/python3 "${CMAKE_CURRENT_SOURCE_DIR}/test/state_refactor/make_overlay.py"
      --source "${CMAKE_CURRENT_SOURCE_DIR}/src/motion" --output "${state_refactor_overlay}"
    DEPENDS test/state_refactor/make_overlay.py
      src/motion/follow_joint_trajectory_server.cpp src/motion/native_cartesian_move_server.cpp
    VERBATIM)
  add_library(state_refactor_calibration SHARED test/state_refactor/calibration_dso.cpp)
  set(state_refactor_benchmark_sources test/state_refactor_benchmark.cpp
    "${state_refactor_overlay}/follow_joint_trajectory_server.cpp"
    "${state_refactor_overlay}/native_cartesian_move_server.cpp"
    src/motion/stop_control.cpp src/motion/trajectory_utils.cpp src/motion/edg_transport.cpp
    src/motion/native_force_session.cpp src/motion/guarded_position_session.cpp
    src/configuration/guarded_position_control_server.cpp src/motion/native_joint_move_utils.cpp)
  foreach(benchmark_target state_refactor_benchmark state_refactor_benchmark_observer)
    add_executable(${benchmark_target} ${state_refactor_benchmark_sources})
    target_include_directories(${benchmark_target} PRIVATE include test/state_refactor)
    target_link_libraries(${benchmark_target} jsoncpp_lib OpenSSL::Crypto ${CMAKE_DL_LIBS})
    ament_target_dependencies(${benchmark_target} rclcpp rclcpp_action control_msgs
      trajectory_msgs massage_msgs std_srvs)
  endforeach()
  target_sources(state_refactor_benchmark_observer PRIVATE test/state_refactor/observer.cpp)
  target_compile_definitions(state_refactor_benchmark_observer PRIVATE STATE_BENCH_OBSERVER=1)
  target_link_libraries(state_refactor_benchmark_observer state_refactor_calibration)
  # Export observer executable symbols so DSO/libstdc++ calls are interposed.
  set_target_properties(state_refactor_benchmark_observer PROPERTIES ENABLE_EXPORTS ON)
  add_executable(compliance_sdk_stub test/compliance_sdk_stub.cpp src/configuration/compliance_operation.cpp src/configuration/compliance_server.cpp)
  target_include_directories(compliance_sdk_stub PRIVATE include)
  target_link_libraries(compliance_sdk_stub jsoncpp_lib)
  ament_target_dependencies(compliance_sdk_stub rclcpp massage_msgs std_srvs std_msgs geometry_msgs sensor_msgs)
  ament_add_gtest(compliance_sdk_test test/compliance_sdk_test.cpp src/sdk/compliance_sdk.cpp src/configuration/compliance_operation.cpp)
  target_include_directories(compliance_sdk_test PRIVATE include)
  ament_target_dependencies(compliance_sdk_test massage_msgs)
  target_link_libraries(compliance_sdk_test jsoncpp_lib OpenSSL::Crypto ${CMAKE_DL_LIBS})
  ament_add_gtest(compliance_operation_test test/compliance_operation_test.cpp src/configuration/compliance_operation.cpp)
  target_include_directories(compliance_operation_test PRIVATE include)
  ament_target_dependencies(compliance_operation_test massage_msgs)
  target_link_libraries(compliance_operation_test jsoncpp_lib)
  ament_add_gtest(sdk_diagnostic_test test/sdk_diagnostic_test.cpp)
  target_include_directories(sdk_diagnostic_test PRIVATE include)
  ament_target_dependencies(sdk_diagnostic_test rclcpp)
  ament_add_gtest(conversion_test test/conversion_test.cpp test/conversion_link_helper.cpp)
  target_include_directories(conversion_test PRIVATE include)
  ament_add_gtest(native_force_session_test test/native_force_session_test.cpp
    src/motion/native_force_session.cpp)
  target_include_directories(native_force_session_test PRIVATE include)
  ament_add_gtest(manual_admittance_session_test test/manual_admittance_session_test.cpp
    src/motion/manual_admittance_session.cpp src/motion/stop_control.cpp)
  ament_target_dependencies(manual_admittance_session_test massage_msgs)
  target_include_directories(manual_admittance_session_test PRIVATE include)
  ament_add_gtest(feedback_snapshot_test test/feedback_snapshot_test.cpp src/feedback/feedback_snapshot.cpp src/feedback/feedback_dispatcher.cpp)
  target_include_directories(feedback_snapshot_test PRIVATE include)
  target_link_libraries(feedback_snapshot_test jsoncpp_lib)
  ament_target_dependencies(feedback_snapshot_test rclcpp geometry_msgs sensor_msgs massage_msgs)
  ament_add_gtest(native_cartesian_server_test
    test/native_cartesian_server_test.cpp src/runtime/lifecycle_preparation_server.cpp src/motion/native_cartesian_move_server.cpp
    src/motion/force_descent_server.cpp
    src/motion/native_joint_move_server.cpp src/motion/stop_control.cpp
    src/motion/native_force_session.cpp
    src/configuration/native_force_control_server.cpp
  src/motion/guarded_position_session.cpp
  src/configuration/guarded_position_control_server.cpp
    src/motion/native_joint_move_utils.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  if(TARGET native_cartesian_server_test)
    target_include_directories(native_cartesian_server_test PUBLIC include)
    ament_target_dependencies(native_cartesian_server_test rclcpp rclcpp_action massage_msgs std_srvs tf2)
  endif()
  ament_add_gtest(feedback_server_test
    test/feedback_server_test.cpp
    src/motion/follow_joint_trajectory_server.cpp src/motion/stop_control.cpp
  src/motion/edg_transport.cpp
    src/motion/trajectory_utils.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py"
  )
  if(TARGET feedback_server_test)
    target_include_directories(feedback_server_test PUBLIC include)
    ament_target_dependencies(feedback_server_test massage_msgs)
    ament_target_dependencies(feedback_server_test rclcpp rclcpp_action control_msgs trajectory_msgs std_srvs)
  endif()
  ament_add_gtest(feedback_diagnostics_test test/feedback_diagnostics_test.cpp)
  if(TARGET feedback_diagnostics_test)
    target_include_directories(feedback_diagnostics_test PUBLIC include)
  endif()
  ament_add_gtest(trajectory_utils_test
    test/trajectory_utils_test.cpp
    src/motion/trajectory_utils.cpp
  )
  if(TARGET trajectory_utils_test)
    target_include_directories(trajectory_utils_test PUBLIC include)
    ament_target_dependencies(trajectory_utils_test trajectory_msgs)
  endif()

  # D3 uses real registration/callback/server code and test-defined SDK symbols.
  # Neither target links libjakaAPI or the production jaka_driver executable.
  set(driver_context_contract_sources
    src/runtime/driver_context.cpp src/configuration/driver_lifecycle_services.cpp
    src/configuration/driver_configuration_services.cpp
    src/configuration/force_sensor_modules.cpp
    src/configuration/force_sensor_services.cpp
    src/configuration/compliance_operation.cpp src/sdk/compliance_sdk.cpp src/configuration/compliance_server.cpp
    src/feedback/feedback_snapshot.cpp src/feedback/feedback_dispatcher.cpp
    src/runtime/lifecycle_preparation_server.cpp src/motion/manual_admittance_session.cpp
    src/motion/stop_control.cpp src/motion/native_force_session.cpp
    src/configuration/native_force_control_server.cpp src/motion/guarded_position_session.cpp
    src/configuration/guarded_position_control_server.cpp src/motion/follow_joint_trajectory_server.cpp
    src/motion/edg_transport.cpp src/motion/native_cartesian_move_server.cpp
    src/motion/native_joint_move_server.cpp src/motion/native_joint_move_utils.cpp src/motion/trajectory_utils.cpp)
  add_library(driver_context_contract_objects OBJECT ${driver_context_contract_sources})
  target_include_directories(driver_context_contract_objects PRIVATE include)
  target_link_libraries(driver_context_contract_objects jsoncpp_lib OpenSSL::Crypto ${CMAKE_DL_LIBS})
  ament_target_dependencies(driver_context_contract_objects rclcpp rclcpp_action
    std_msgs std_srvs geometry_msgs sensor_msgs massage_msgs action_msgs
    control_msgs trajectory_msgs)
  foreach(driver_context_test_target driver_context_test driver_approach_speed_limit_test)
    ament_add_gtest(${driver_context_test_target}
      test/${driver_context_test_target}.cpp $<TARGET_OBJECTS:driver_context_contract_objects>
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
    if(TARGET ${driver_context_test_target})
      target_include_directories(${driver_context_test_target} PRIVATE include)
      target_link_libraries(${driver_context_test_target} jsoncpp_lib OpenSSL::Crypto ${CMAKE_DL_LIBS})
      ament_target_dependencies(${driver_context_test_target} rclcpp rclcpp_action
        std_msgs std_srvs geometry_msgs sensor_msgs massage_msgs action_msgs
        control_msgs trajectory_msgs)
    endif()
  endforeach()

  ament_add_gtest(driver_state_context_test test/driver_state_context_test.cpp)
  target_include_directories(driver_state_context_test PRIVATE include)
  ament_add_gtest(stop_control_test test/stop_control_test.cpp src/motion/stop_control.cpp)
  target_include_directories(stop_control_test PRIVATE include)
  ament_target_dependencies(stop_control_test massage_msgs)
  ament_add_gtest(native_joint_recovery_test test/native_joint_recovery_test.cpp
    src/motion/native_joint_move_server.cpp src/motion/native_joint_move_utils.cpp src/motion/stop_control.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_include_directories(native_joint_recovery_test PRIVATE include)
  ament_target_dependencies(native_joint_recovery_test rclcpp rclcpp_action massage_msgs)
  ament_add_gtest(control_ownership_test
    test/control_ownership_test.cpp
  )
  if(TARGET control_ownership_test)
    target_include_directories(control_ownership_test PUBLIC include)
  endif()

  ament_add_gtest(native_joint_move_utils_test
    test/native_joint_move_utils_test.cpp
    src/motion/native_joint_move_utils.cpp
  )
  if(TARGET native_joint_move_utils_test)
    target_include_directories(native_joint_move_utils_test PUBLIC include)
  endif()
  # These targets define their own old vendor symbols and never link JakaSDK::API.
  get_property(local_targets DIRECTORY PROPERTY BUILDSYSTEM_TARGETS)
  foreach(test_target IN LISTS local_targets)
    if(NOT test_target STREQUAL "jaka_driver" AND NOT test_target STREQUAL "client")
      get_target_property(target_type ${test_target} TYPE)
      if(NOT target_type STREQUAL "UTILITY")
        target_compile_definitions(${test_target} PRIVATE JAKA_SDK_ABI=222 JAKA_HAS_EDG=0 JAKA_SDK_TEST_DOUBLE=1)
      endif()
    endif()
  endforeach()
  add_test(NAME sdk_selection_static COMMAND /usr/bin/python3
    "${CMAKE_CURRENT_SOURCE_DIR}/test/sdk_selection/test_selection.py")
endif()

if(BUILD_TESTING AND NOT MASSAGE_REAL_ONLY)
  ament_add_gtest(guarded_position_session_test
    test/guarded_position_session_test.cpp src/motion/guarded_position_session.cpp)
  target_include_directories(guarded_position_session_test PRIVATE include)
  ament_target_dependencies(guarded_position_session_test massage_msgs)
endif()

if(BUILD_TESTING AND MASSAGE_REAL_ONLY)
  include(cmake/RealOnlyTests.cmake)
endif()
if(BUILD_TESTING)
  foreach(force_test descent_force_policy_test force_descent_runner_test)
    ament_add_gtest(${force_test} test/${force_test}.cpp)
    target_include_directories(${force_test} PRIVATE include)
    ament_target_dependencies(${force_test} massage_msgs)
    set_tests_properties(${force_test} PROPERTIES LABELS real-only)
  endforeach()
endif()

if(BUILD_TESTING)
  find_package(Threads REQUIRED)
  add_executable(cabinet_mock_server cabinet/server.cpp cabinet/executor.cpp test/cabinet/mock_device.cpp)
  target_include_directories(cabinet_mock_server PRIVATE cabinet)
  target_compile_features(cabinet_mock_server PRIVATE cxx_std_17)
  target_link_libraries(cabinet_mock_server jsoncpp_lib Threads::Threads)
  add_test(NAME cabinet_proxy_ros_test COMMAND /usr/bin/python3
    "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/real-test-isolation.py" /usr/bin/python3
    "${CMAKE_CURRENT_SOURCE_DIR}/test/cabinet/proxy_ros_test.py"
    $<TARGET_FILE:cabinet_driver_proxy> $<TARGET_FILE:cabinet_mock_server>)
  set_tests_properties(cabinet_proxy_ros_test PROPERTIES LABELS "real-only;cabinet" TIMEOUT 60)
endif()

ament_package()
