cmake_minimum_required(VERSION 3.8)
project(massage_jaka)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(massage_motion REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(jsoncpp REQUIRED)

add_library(${PROJECT_NAME}
  src/feedback_source_registry.cpp
  src/force/force_control_session.cpp
  src/force/force_preparation_service.cpp
  src/force/force_hold_analysis.cpp
  src/force/jaka_compliance_controller.cpp
  src/force/jaka_native_force_controller.cpp
  src/force/guarded_position_controller.cpp
  src/force/jaka_compliance_guard.cpp
  src/jaka_error.cpp
  src/jaka_lifecycle_client.cpp
  src/motion/jaka_native_cartesian_executor.cpp
  src/motion/jaka_native_joint_executor.cpp
  src/jaka_tool_drive_client.cpp
  src/tool_response_analysis.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs
  std_msgs
  massage_msgs
  massage_motion
  rclcpp
  sensor_msgs
  std_srvs
  tf2
  tf2_ros
)

target_link_libraries(${PROJECT_NAME} jsoncpp_lib)

add_executable(hardware_readiness_node src/hardware_readiness_node.cpp)
target_compile_features(hardware_readiness_node PUBLIC cxx_std_17)
ament_target_dependencies(hardware_readiness_node
  control_msgs
  diagnostic_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  tf2_ros
)

add_executable(real_motion_smoke_demo demo/real_motion_smoke_demo.cpp)
target_compile_features(real_motion_smoke_demo PUBLIC cxx_std_17)
target_link_libraries(real_motion_smoke_demo ${PROJECT_NAME})
ament_target_dependencies(real_motion_smoke_demo
  massage_motion
  rclcpp
  sensor_msgs
)

add_executable(
  real_motion_repeatability_demo
  demo/real_motion_repeatability_demo.cpp
)
target_compile_features(real_motion_repeatability_demo PUBLIC cxx_std_17)
target_link_libraries(real_motion_repeatability_demo ${PROJECT_NAME})
ament_target_dependencies(real_motion_repeatability_demo
  massage_msgs
  massage_motion
  rclcpp
  sensor_msgs
)

add_executable(real_compliance_smoke_demo demo/real_compliance_smoke_demo.cpp)
target_compile_features(real_compliance_smoke_demo PUBLIC cxx_std_17)
target_link_libraries(real_compliance_smoke_demo ${PROJECT_NAME})
ament_target_dependencies(real_compliance_smoke_demo
  rclcpp
  tf2_ros
)

add_executable(
  real_contact_force_hold_demo
  demo/real_contact_force_hold_demo.cpp
)
target_compile_features(real_contact_force_hold_demo PUBLIC cxx_std_17)
target_link_libraries(real_contact_force_hold_demo ${PROJECT_NAME})
ament_target_dependencies(real_contact_force_hold_demo
  massage_msgs
  rclcpp
  std_srvs
  tf2_ros
)

add_executable(real_action_protocol_demo demo/real_action_protocol_demo.cpp)
target_compile_features(real_action_protocol_demo PUBLIC cxx_std_17)
ament_target_dependencies(real_action_protocol_demo
  control_msgs
  massage_msgs
  rclcpp
  rclcpp_action
  sensor_msgs
  std_srvs
)

add_executable(real_ft_observation_demo demo/real_ft_observation_demo.cpp)
target_compile_features(real_ft_observation_demo PUBLIC cxx_std_17)
ament_target_dependencies(real_ft_observation_demo
  geometry_msgs
  massage_motion
  rclcpp
)

add_executable(real_tool_drive_smoke_demo
  demo/real_tool_drive_smoke_demo.cpp
)
target_compile_features(real_tool_drive_smoke_demo PUBLIC cxx_std_17)
target_link_libraries(real_tool_drive_smoke_demo ${PROJECT_NAME})
ament_target_dependencies(real_tool_drive_smoke_demo
  massage_msgs
  massage_motion
  rclcpp
  sensor_msgs
  tf2_ros
)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS
    hardware_readiness_node
    real_action_protocol_demo
    real_compliance_smoke_demo
    real_contact_force_hold_demo
    real_ft_observation_demo
    real_motion_repeatability_demo
    real_motion_smoke_demo
    real_tool_drive_smoke_demo
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  geometry_msgs
  jsoncpp
  std_msgs
  massage_msgs
  massage_motion
  rclcpp
  rclcpp_action
  sensor_msgs
  std_srvs
  tf2
  tf2_ros
)

if(BUILD_TESTING AND NOT MASSAGE_REAL_ONLY)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(guarded_position_controller_test test/guarded_position_controller_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(guarded_position_controller_test ${PROJECT_NAME})
  ament_target_dependencies(guarded_position_controller_test rclcpp massage_msgs massage_motion)
  # A2 test-only adoption: identical work/hooks in raw and observer; only the
  # observer links the existing owned interposer. Production targets stay unchanged.
  find_package(OpenSSL REQUIRED)
  find_package(Threads REQUIRED)
  get_filename_component(A2_BENCH_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." REALPATH)
  set(a2_measurement_root "${CMAKE_CURRENT_SOURCE_DIR}/../jaka_driver/test/state_refactor")
  set(a2_callback_root "${CMAKE_CURRENT_SOURCE_DIR}/test/compliance_callback")
  set(a2_owned_root "${CMAKE_CURRENT_SOURCE_DIR}/test/compliance_measurement")
  set(a2_benchmark_overlay "${CMAKE_CURRENT_BINARY_DIR}/a2-benchmark-owned-overlay")
  set(a2_overlay_inputs
    "${CMAKE_CURRENT_SOURCE_DIR}/src/force/jaka_native_force_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/force/jaka_compliance_controller.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/jaka_tool_drive_client.cpp"
    "${A2_BENCH_ROOT}/src/massage_motion/src/wrench_subscriber.cpp"
    "${A2_BENCH_ROOT}/src/massage_motion/include/massage_motion/execution_callback_executor.hpp")
  add_custom_command(
    OUTPUT "${a2_benchmark_overlay}/generated.stamp"
    BYPRODUCTS
      "${a2_benchmark_overlay}/src/jaka_native_force_controller.cpp"
      "${a2_benchmark_overlay}/src/jaka_compliance_controller.cpp"
      "${a2_benchmark_overlay}/src/jaka_tool_drive_client.cpp"
      "${a2_benchmark_overlay}/src/wrench_subscriber.cpp"
      "${a2_benchmark_overlay}/include/massage_motion/execution_callback_executor.hpp"
      "${a2_benchmark_overlay}/source-overlay.json"
    COMMAND /usr/bin/python3 "${a2_callback_root}/make_overlay.py"
      --root "${A2_BENCH_ROOT}" --output "${a2_benchmark_overlay}"
    DEPENDS "${a2_callback_root}/make_overlay.py" ${a2_overlay_inputs}
    VERBATIM)
  add_custom_target(a2_benchmark_owned_overlay DEPENDS "${a2_benchmark_overlay}/generated.stamp")
  set(a2_generated_sources
    "${a2_benchmark_overlay}/src/jaka_native_force_controller.cpp"
    "${a2_benchmark_overlay}/src/jaka_compliance_controller.cpp"
    "${a2_benchmark_overlay}/src/jaka_tool_drive_client.cpp"
    "${a2_benchmark_overlay}/src/wrench_subscriber.cpp")
  set_source_files_properties(${a2_generated_sources} PROPERTIES GENERATED TRUE)
  add_library(a2_benchmark_owned_core STATIC "${a2_owned_root}/owned_measurement.cpp")
  target_compile_features(a2_benchmark_owned_core PUBLIC cxx_std_17)
  target_include_directories(a2_benchmark_owned_core PUBLIC "${a2_owned_root}")
  add_library(a2_benchmark_known_n SHARED "${a2_owned_root}/known_n_dso.cpp")
  target_compile_features(a2_benchmark_known_n PRIVATE cxx_std_17)
  target_link_libraries(a2_benchmark_known_n PRIVATE Threads::Threads)
  file(SHA256 "${a2_measurement_root}/measurement.hpp" a2_measurement_sha)
  file(SHA256 "${a2_owned_root}/owned_interposer.cpp" a2_observer_sha)
  foreach(a2_target compliance_refactor_benchmark compliance_refactor_benchmark_observer)
    add_executable(${a2_target}
      test/compliance_refactor_benchmark.cpp
      "${a2_callback_root}/production_hooks.cpp"
      ${a2_generated_sources}
      src/feedback_source_registry.cpp
      src/force/jaka_compliance_guard.cpp
      "${A2_BENCH_ROOT}/src/massage_motion/src/compliance_validation.cpp")
    add_dependencies(${a2_target} a2_benchmark_owned_overlay)
    target_compile_features(${a2_target} PRIVATE cxx_std_17)
    target_include_directories(${a2_target} BEFORE PRIVATE
      "${a2_benchmark_overlay}/include" "${a2_callback_root}" "${a2_owned_root}"
      "${A2_BENCH_ROOT}" "${CMAKE_CURRENT_SOURCE_DIR}/include"
      "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/src/force"
      "${A2_BENCH_ROOT}/src/massage_motion/include"
      "${A2_BENCH_ROOT}/src/massage_msgs/include" "${a2_measurement_root}")
    target_link_libraries(${a2_target} a2_benchmark_owned_core a2_benchmark_known_n
      jsoncpp_lib OpenSSL::Crypto Threads::Threads ${CMAKE_DL_LIBS})
    target_compile_definitions(${a2_target} PRIVATE
      A2_BENCH_ROOT="${A2_BENCH_ROOT}"
      A2_OWNED_OVERLAY_MANIFEST="${a2_benchmark_overlay}/source-overlay.json"
      A2_MEASUREMENT_SOURCE="${a2_measurement_root}/measurement.hpp"
      A2_OBSERVER_SOURCE="${a2_owned_root}/owned_interposer.cpp"
      A2_MEASUREMENT_SHA="${a2_measurement_sha}"
      A2_OBSERVER_SHA="${a2_observer_sha}")
    # Do not consume massage_motion's exported old archives: direct reviewed
    # support TUs above compile against the same overlay-first Executor header.
    ament_target_dependencies(${a2_target}
      geometry_msgs massage_msgs rclcpp sensor_msgs std_srvs tf2 tf2_ros)
  endforeach()
  target_sources(compliance_refactor_benchmark_observer PRIVATE "${a2_owned_root}/owned_interposer.cpp")
  target_compile_definitions(compliance_refactor_benchmark_observer PRIVATE STATE_BENCH_OBSERVER=1)
  set_target_properties(compliance_refactor_benchmark_observer PROPERTIES ENABLE_EXPORTS ON)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(
    NAME real_contact_force_hold_entry_test
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_command.py
      ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/real_contact_force_hold_entry_test.py
      $<TARGET_FILE:real_contact_force_hold_demo>
  )
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(a2_typed_transport_payload_test
    test/compliance_callback/typed_transport_payload_test.cpp)
  target_compile_features(a2_typed_transport_payload_test PRIVATE cxx_std_17)
  target_link_libraries(a2_typed_transport_payload_test jsoncpp_lib)
  ament_target_dependencies(a2_typed_transport_payload_test massage_msgs std_srvs)
  ament_add_gtest(a2_measurement_output_test
    test/compliance_callback/measurement_output_test.cpp)
  target_compile_features(a2_measurement_output_test PRIVATE cxx_std_17)
  target_link_libraries(a2_measurement_output_test jsoncpp_lib)
  ament_add_gtest(force_control_session_test test/force_control_session_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(force_control_session_test ${PROJECT_NAME} jsoncpp_lib)
  ament_target_dependencies(force_control_session_test rclcpp massage_msgs std_msgs std_srvs sensor_msgs geometry_msgs)
  ament_add_gtest(jaka_native_force_controller_test test/jaka_native_force_controller_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(jaka_native_force_controller_test ${PROJECT_NAME})
  ament_target_dependencies(jaka_native_force_controller_test rclcpp sensor_msgs geometry_msgs massage_msgs)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(native_circle_executor_test test/native_circle_executor_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  ament_add_gtest(native_executor_cancellation_test test/native_executor_cancellation_test.cpp
    TIMEOUT 120
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py")
  target_link_libraries(native_executor_cancellation_test ${PROJECT_NAME})
  target_link_libraries(native_circle_executor_test ${PROJECT_NAME})
  ament_add_gtest(jaka_error_test test/jaka_error_test.cpp)
  target_link_libraries(jaka_error_test ${PROJECT_NAME})

  ament_add_gtest(
    jaka_compliance_guard_test
    test/jaka_compliance_guard_test.cpp
  )
  target_link_libraries(jaka_compliance_guard_test ${PROJECT_NAME})

  ament_add_gtest(
    force_hold_analysis_test
    test/force_hold_analysis_test.cpp
  )
  target_link_libraries(force_hold_analysis_test ${PROJECT_NAME})

  ament_add_gtest(
    jaka_compliance_controller_test
    test/jaka_compliance_controller_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py"
  )
  target_link_libraries(jaka_compliance_controller_test ${PROJECT_NAME})
  ament_target_dependencies(jaka_compliance_controller_test
    geometry_msgs
    massage_msgs
    rclcpp
    sensor_msgs
    std_srvs
    tf2_ros
  )

  ament_add_gtest(
    tool_response_analysis_test
    test/tool_response_analysis_test.cpp
  )
  target_link_libraries(tool_response_analysis_test ${PROJECT_NAME})

  ament_add_gtest(
    jaka_tool_drive_client_test
    test/jaka_tool_drive_client_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_isolated_ros_gtest.py"
  )
  target_link_libraries(jaka_tool_drive_client_test ${PROJECT_NAME})
  ament_target_dependencies(jaka_tool_drive_client_test
    massage_msgs
    rclcpp
    std_srvs
  )
endif()

if(BUILD_TESTING AND MASSAGE_REAL_ONLY)
  include(cmake/RealOnlyTests.cmake)
endif()
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(cabinet_table_client_test test/cabinet_table_client_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
  target_link_libraries(cabinet_table_client_test ${PROJECT_NAME})
  ament_target_dependencies(cabinet_table_client_test rclcpp rclcpp_action massage_msgs)
  set_tests_properties(cabinet_table_client_test PROPERTIES LABELS "real-only;cabinet" TIMEOUT 30)
endif()
ament_package()
