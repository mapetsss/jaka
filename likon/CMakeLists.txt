cmake_minimum_required(VERSION 3.16)
project(likon_native_force VERSION 0.1.0 LANGUAGES CXX)

option(LIKON_WITH_ROS "Build the existing public controller bridge (no new node)" ON)
include(CTest)

add_library(${PROJECT_NAME} src/control.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Werror)
endif()

if(LIKON_WITH_ROS)
  find_package(ament_cmake REQUIRED)
  find_package(massage_motion REQUIRED)
  add_library(likon_existing_native_bridge src/existing_native_bridge.cpp)
  target_compile_features(likon_existing_native_bridge PUBLIC cxx_std_17)
  target_link_libraries(likon_existing_native_bridge ${PROJECT_NAME})
  ament_target_dependencies(likon_existing_native_bridge massage_motion)
  install(TARGETS likon_existing_native_bridge EXPORT export_${PROJECT_NAME}
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
endif()

if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(likon_control_test test/control_test.cpp)
  target_link_libraries(likon_control_test PRIVATE ${PROJECT_NAME} GTest::gtest_main)
  add_test(NAME likon_control_test COMMAND likon_control_test)
  if(LIKON_WITH_ROS)
    add_executable(likon_bridge_test test/existing_native_bridge_test.cpp)
    target_link_libraries(likon_bridge_test PRIVATE likon_existing_native_bridge GTest::gtest_main)
    add_test(NAME likon_bridge_test COMMAND likon_bridge_test)
  endif()
endif()

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
if(LIKON_WITH_ROS)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(massage_motion)
  ament_package()
else()
  install(EXPORT export_${PROJECT_NAME} DESTINATION lib/cmake/${PROJECT_NAME})
endif()
