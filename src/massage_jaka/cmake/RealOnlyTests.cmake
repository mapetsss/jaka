find_package(ament_cmake_gtest REQUIRED)
foreach(test_name guarded_position_controller_test native_circle_executor_test native_executor_cancellation_test)
  ament_add_gtest(${test_name} test/${test_name}.cpp
    RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
  target_link_libraries(${test_name} ${PROJECT_NAME})
  ament_target_dependencies(${test_name} rclcpp rclcpp_action massage_msgs massage_motion)
  set_tests_properties(${test_name} PROPERTIES LABELS real-only TIMEOUT 120)
endforeach()
