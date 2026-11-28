find_package(ament_cmake_gtest REQUIRED)
foreach(test_name motion_validation_test execution_validation_test execution_timing_test
    native_ptp_contract_test guarded_trajectory_executor_test ptp_profile_test cartesian_path_verification_test)
  ament_add_gtest(${test_name} test/${test_name}.cpp)
  target_link_libraries(${test_name} ${PROJECT_NAME})
  set_tests_properties(${test_name} PROPERTIES LABELS real-only)
endforeach()
