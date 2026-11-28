cmake_minimum_required(VERSION 3.8)
project(massage_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(body_model "${CMAKE_CURRENT_BINARY_DIR}/jaka_s5_controller.urdf")
set(vendor_model "${CMAKE_CURRENT_SOURCE_DIR}/urdf/jaka_s5.urdf")
set(geometry_config "${CMAKE_CURRENT_SOURCE_DIR}/config/controller_example_kinematics.yaml")
add_custom_command(
  OUTPUT "${body_model}"
  COMMAND "${Python3_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_kinematic_model.py"
    "${vendor_model}" "${geometry_config}" "${body_model}"
  DEPENDS "${vendor_model}" "${geometry_config}"
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_kinematic_model.py"
  VERBATIM
)
add_custom_target(controller_kinematic_model ALL DEPENDS "${body_model}")
install(FILES "${body_model}" DESTINATION share/${PROJECT_NAME}/urdf)

# 安装 S5 原始本体、工具扩展模型、网格和动作配置。
install(
  DIRECTORY config meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(controller_kinematics test/test_controller_kinematics.py)
  ament_add_pytest_test(massage_tool_model test/test_massage_tool_model.py)
endif()

ament_package()
