find_package(ament_cmake_gtest REQUIRED)
ament_add_gtest(circular_progress_test test/circular_progress_test.cpp)
target_include_directories(circular_progress_test PRIVATE include)
set_tests_properties(circular_progress_test PROPERTIES LABELS real-only)
ament_add_gtest(motion_capability_read_test test/motion_capability_read_test.cpp)
target_include_directories(motion_capability_read_test PRIVATE include)
set_tests_properties(motion_capability_read_test PROPERTIES LABELS real-only)
ament_add_gtest(force_sensor_modules_test test/force_sensor_modules_test.cpp
  src/configuration/force_sensor_modules.cpp)
target_include_directories(force_sensor_modules_test PRIVATE include)
target_compile_definitions(force_sensor_modules_test PRIVATE JAKA_SDK_ABI=222 JAKA_HAS_EDG=0 JAKA_SDK_TEST_DOUBLE=1)
ament_target_dependencies(force_sensor_modules_test massage_msgs std_srvs)
target_link_libraries(force_sensor_modules_test jsoncpp_lib)
set_tests_properties(force_sensor_modules_test PROPERTIES LABELS real-only)
ament_add_gtest(force_sensor_services_test test/force_sensor_services_test.cpp
  src/configuration/force_sensor_modules.cpp
  src/configuration/force_sensor_services.cpp
  RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
target_include_directories(force_sensor_services_test PRIVATE include)
target_compile_definitions(force_sensor_services_test PRIVATE JAKA_SDK_ABI=222 JAKA_HAS_EDG=0 JAKA_SDK_TEST_DOUBLE=1)
ament_target_dependencies(force_sensor_services_test rclcpp massage_msgs std_srvs)
target_link_libraries(force_sensor_services_test jsoncpp_lib)
set_tests_properties(force_sensor_services_test PROPERTIES LABELS real-only TIMEOUT 30)
# Test defines the SDK symbols itself; this target never links the vendor SDK.
ament_add_gtest(native_cartesian_server_test
  test/native_cartesian_server_test.cpp src/runtime/lifecycle_preparation_server.cpp
  src/motion/native_cartesian_move_server.cpp src/motion/native_joint_move_server.cpp
  src/motion/stop_control.cpp src/motion/native_force_session.cpp src/motion/force_descent_server.cpp
  src/configuration/native_force_control_server.cpp src/motion/guarded_position_session.cpp
  src/configuration/guarded_position_control_server.cpp src/motion/native_joint_move_utils.cpp
  RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/tests/run_real_ros_gtest.py")
target_include_directories(native_cartesian_server_test PUBLIC include)
target_compile_definitions(native_cartesian_server_test PRIVATE JAKA_SDK_ABI=222 JAKA_HAS_EDG=0 JAKA_SDK_TEST_DOUBLE=1)
ament_target_dependencies(native_cartesian_server_test rclcpp rclcpp_action massage_msgs std_srvs tf2)
set_tests_properties(native_cartesian_server_test PROPERTIES LABELS real-only TIMEOUT 180)
