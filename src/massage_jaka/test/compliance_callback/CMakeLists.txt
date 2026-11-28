cmake_minimum_required(VERSION 3.16)
project(a2_native_callback_controls LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64")
  message(FATAL_ERROR "Pinned Linux/glibc x86_64 observer only")
endif()
find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(massage_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)
get_filename_component(a2_root "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." REALPATH)
set(a2_core "${CMAKE_CURRENT_SOURCE_DIR}/../compliance_measurement")
set(a2_overlay "${CMAKE_CURRENT_BINARY_DIR}/native-overlay")
set(a2_native "${a2_root}/src/massage_jaka/src/force/jaka_native_force_controller.cpp")
set(a2_executor "${a2_root}/src/massage_motion/include/massage_motion/execution_callback_executor.hpp")
set(a2_legacy "${a2_root}/src/massage_jaka/src/force/jaka_compliance_controller.cpp")
set(a2_tool "${a2_root}/src/massage_jaka/src/jaka_tool_drive_client.cpp")
set(a2_wrench "${a2_root}/src/massage_motion/src/wrench_subscriber.cpp")
add_custom_command(
  OUTPUT "${a2_overlay}/generated.stamp"
  BYPRODUCTS "${a2_overlay}/src/force/jaka_native_force_controller.cpp"
    "${a2_overlay}/src/wrench_subscriber.cpp"
    "${a2_overlay}/include/massage_motion/execution_callback_executor.hpp"
    "${a2_overlay}/src/force/jaka_compliance_controller.cpp"
    "${a2_overlay}/src/jaka_tool_drive_client.cpp"
    "${a2_overlay}/source-overlay.json"
  COMMAND /usr/bin/python3 "${CMAKE_CURRENT_SOURCE_DIR}/make_overlay.py"
    --root "${a2_root}" --output "${a2_overlay}"
  DEPENDS make_overlay.py "${a2_native}" "${a2_executor}" "${a2_wrench}" "${a2_legacy}" "${a2_tool}"
  VERBATIM)
add_custom_target(a2_native_overlay DEPENDS "${a2_overlay}/generated.stamp")
set_source_files_properties("${a2_overlay}/src/force/jaka_native_force_controller.cpp"
  "${a2_overlay}/src/wrench_subscriber.cpp"
  "${a2_overlay}/src/force/jaka_compliance_controller.cpp"
  "${a2_overlay}/src/jaka_tool_drive_client.cpp" PROPERTIES GENERATED TRUE)
add_library(a2_native_owned_core STATIC "${a2_core}/owned_measurement.cpp")
target_include_directories(a2_native_owned_core PUBLIC "${a2_core}")
add_library(a2_native_known_n SHARED "${a2_core}/known_n_dso.cpp")
target_link_libraries(a2_native_known_n PRIVATE Threads::Threads)
add_executable(a2_native_callback_controls native_callback_controls.cpp production_hooks.cpp
  "${a2_core}/owned_interposer.cpp"
  "${a2_overlay}/src/force/jaka_native_force_controller.cpp"
  "${a2_overlay}/src/wrench_subscriber.cpp"
  # Original unmodified support TUs compile against the SAME overlay-first headers.
  # Do not link old libmassage_jaka/libmassage_motion archives with conflicting inline bodies.
  "${a2_root}/src/massage_jaka/src/feedback_source_registry.cpp"
  "${a2_root}/src/massage_motion/src/compliance_validation.cpp")
add_dependencies(a2_native_callback_controls a2_native_overlay)
target_include_directories(a2_native_callback_controls BEFORE PRIVATE
  "${a2_overlay}/include" "${CMAKE_CURRENT_SOURCE_DIR}" "${a2_core}"
  "${a2_root}" "${a2_root}/src/massage_jaka/include"
  "${a2_root}/src/massage_jaka/src" "${a2_root}/src/massage_motion/include"
  "${a2_root}/src/massage_msgs/include")
target_compile_definitions(a2_native_callback_controls PRIVATE
  A2_NATIVE_OVERLAY_MANIFEST="${a2_overlay}/source-overlay.json")
ament_target_dependencies(a2_native_callback_controls rclcpp massage_msgs geometry_msgs sensor_msgs)
target_link_libraries(a2_native_callback_controls a2_native_owned_core a2_native_known_n
  jsoncpp_lib Threads::Threads ${CMAKE_DL_LIBS})
set_target_properties(a2_native_callback_controls PROPERTIES ENABLE_EXPORTS ON)
foreach(target a2_native_owned_core a2_native_known_n a2_native_callback_controls)
  target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
# One named control per root-supervised invocation. No auto suite/P0/formal loop,
# install rule, package CMake change or implicit runtime receipt generation.

# New Legacy/Tool executable reuses the exact same core/interposer/DSO. Native
# source/output and its target's direct-source list/oracle remain unchanged.
add_executable(a2_legacy_tool_callback_controls legacy_tool_callback_controls.cpp production_hooks.cpp
  "${a2_core}/owned_interposer.cpp"
  "${a2_overlay}/src/force/jaka_compliance_controller.cpp"
  "${a2_overlay}/src/jaka_tool_drive_client.cpp"
  "${a2_overlay}/src/wrench_subscriber.cpp"
  "${a2_root}/src/massage_jaka/src/force/jaka_compliance_guard.cpp"
  "${a2_root}/src/massage_jaka/src/feedback_source_registry.cpp"
  "${a2_root}/src/massage_motion/src/compliance_validation.cpp")
add_dependencies(a2_legacy_tool_callback_controls a2_native_overlay)
target_include_directories(a2_legacy_tool_callback_controls BEFORE PRIVATE
  "${a2_overlay}/include" "${CMAKE_CURRENT_SOURCE_DIR}" "${a2_core}"
  "${a2_root}" "${a2_root}/src/massage_jaka/include"
  "${a2_root}/src/massage_jaka/src" "${a2_root}/src/massage_motion/include"
  "${a2_root}/src/massage_msgs/include")
target_compile_definitions(a2_legacy_tool_callback_controls PRIVATE
  A2_LEGACY_TOOL_OVERLAY_MANIFEST="${a2_overlay}/source-overlay.json")
ament_target_dependencies(a2_legacy_tool_callback_controls rclcpp massage_msgs geometry_msgs
  sensor_msgs tf2 tf2_ros std_srvs)
target_link_libraries(a2_legacy_tool_callback_controls a2_native_owned_core a2_native_known_n
  jsoncpp_lib Threads::Threads ${CMAKE_DL_LIBS})
set_target_properties(a2_legacy_tool_callback_controls PROPERTIES ENABLE_EXPORTS ON)
target_compile_options(a2_legacy_tool_callback_controls PRIVATE -Wall -Wextra -Wpedantic)
