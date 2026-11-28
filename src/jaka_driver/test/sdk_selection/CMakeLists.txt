cmake_minimum_required(VERSION 3.16)
project(jaka_sdk_static_link LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
get_filename_component(JAKA_DRIVER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
include("${JAKA_DRIVER_SOURCE_DIR}/cmake/JakaSdk.cmake")
jaka_select_sdk()
add_executable(sdk_abi_link probe.cpp "${JAKA_DRIVER_SOURCE_DIR}/src/motion/edg_transport.cpp")
target_include_directories(sdk_abi_link PRIVATE "${JAKA_DRIVER_SOURCE_DIR}/include")
jaka_use_sdk(sdk_abi_link)
# Deliberately no add_test / execute_process against sdk_abi_link.
add_executable(sdk_compat_contract adapter_contract.cpp)
target_include_directories(sdk_compat_contract BEFORE PRIVATE "${JAKA_SDK_FORWARD_INCLUDE}" "${JAKA_DRIVER_SOURCE_DIR}/include")
get_target_property(selected_definitions JakaSDK::API INTERFACE_COMPILE_DEFINITIONS)
target_compile_definitions(sdk_compat_contract PRIVATE ${selected_definitions} JAKA_SDK_TEST_DOUBLE=1)
# Assertion-based contract test must remain active even when built in Release.
target_compile_options(sdk_compat_contract PRIVATE -UNDEBUG)

install(TARGETS sdk_abi_link DESTINATION lib/jaka_driver)
