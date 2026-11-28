# Explicit real-only library: no legacy simulation planner, fixture or runtime.
find_package(massage_jaka REQUIRED)
add_library(${PROJECT_NAME}
  src/descent_to_force_ros.cpp src/descent_driver_client.cpp src/real_technique_preparation.cpp
  src/native_contact_motion_executor.cpp
  src/minimal_task_state_machine.cpp
  src/flow/motion_flow.cpp src/real_technique_core.cpp src/real_technique_coordinator.cpp
  src/real_technique_position_backend.cpp src/real_technique_ros.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} massage_motion massage_msgs geometry_msgs moveit_msgs
  rclcpp rclcpp_action tf2 tf2_ros std_srvs)
add_executable(real_technique_modules_node demo/real_technique_modules_node.cpp)
target_link_libraries(real_technique_modules_node ${PROJECT_NAME})
target_compile_features(real_technique_modules_node PUBLIC cxx_std_17)
ament_target_dependencies(real_technique_modules_node massage_jaka moveit_ros_planning_interface
  rclcpp sensor_msgs std_srvs tf2 tf2_ros)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS real_technique_modules_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(massage_motion massage_msgs geometry_msgs moveit_msgs rclcpp rclcpp_action tf2 tf2_ros std_srvs)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(real_technique_execution_config_test test/real_technique_execution_config_test.cpp)
  target_include_directories(real_technique_execution_config_test PRIVATE demo)
  target_link_libraries(real_technique_execution_config_test ${PROJECT_NAME})
  ament_target_dependencies(real_technique_execution_config_test massage_jaka)
  set_tests_properties(real_technique_execution_config_test PROPERTIES LABELS real-only)
  ament_add_gtest(real_technique_model_frame_test test/real_technique_model_frame_test.cpp)
  target_include_directories(real_technique_model_frame_test PRIVATE include)
  target_compile_features(real_technique_model_frame_test PRIVATE cxx_std_17)
  ament_target_dependencies(real_technique_model_frame_test moveit_core)
  set_tests_properties(real_technique_model_frame_test PROPERTIES LABELS real-only)
  foreach(test_name real_technique_core_test real_technique_coordinator_test real_technique_position_backend_test real_technique_preparation_test native_contact_motion_executor_test)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME})
    set_tests_properties(${test_name} PROPERTIES LABELS real-only)
  endforeach()
  ament_add_gtest(descent_driver_client_test test/descent_driver_client_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
  target_link_libraries(descent_driver_client_test ${PROJECT_NAME})
  set_tests_properties(descent_driver_client_test PROPERTIES LABELS real-only TIMEOUT 90)
  ament_add_gtest(descent_to_force_ros_test test/descent_to_force_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
  target_link_libraries(descent_to_force_ros_test ${PROJECT_NAME})
  set_tests_properties(descent_to_force_ros_test PROPERTIES LABELS real-only TIMEOUT 50)
  ament_add_gtest(real_technique_ros_test test/real_technique_ros_test.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
  target_link_libraries(real_technique_ros_test ${PROJECT_NAME})
  set_tests_properties(real_technique_ros_test PROPERTIES LABELS real-only TIMEOUT 60)
  foreach(test_name real_flow_feedback_test real_task_shutdown_test)
    ament_add_gtest(${test_name} test/${test_name}.cpp
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
    target_link_libraries(${test_name} ${PROJECT_NAME})
    set_tests_properties(${test_name} PROPERTIES LABELS real-only TIMEOUT 60)
  endforeach()
  add_test(NAME real_task_shutdown_process_test COMMAND /usr/bin/python3
    "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/real-test-isolation.py" /usr/bin/python3
    "${CMAKE_CURRENT_SOURCE_DIR}/test/real_task_shutdown_process_test.py"
    $<TARGET_FILE:real_technique_modules_node>)
  set_tests_properties(real_task_shutdown_process_test PROPERTIES LABELS real-only TIMEOUT 60)
endif()
