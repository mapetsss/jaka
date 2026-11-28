#!/usr/bin/env bash
# Compile deterministic state/configuration checks without ROS or the JAKA SDK.
set -euo pipefail
refactor_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
refactor_output="${1:-${refactor_repo}/.agents/refactor-core-tests}"
mkdir -p "${refactor_output}"
refactor_output="$(cd "${refactor_output}" && pwd)"
refactor_compiler="${CXX:-g++}"
refactor_flags=(-std=c++17 -Wall -Wextra -Wpedantic -pthread)

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/jaka_driver/include" \
  "${refactor_repo}/src/jaka_driver/test/native_force_session_test.cpp" \
  "${refactor_repo}/src/jaka_driver/src/motion/native_force_session.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/native_force_session_test"
"${refactor_output}/native_force_session_test" \
  "--gtest_output=xml:${refactor_output}/native_force_session.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/massage_task/demo" \
  "${refactor_repo}/src/massage_task/test/real_task_node_config_test.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/real_task_node_config_test"
"${refactor_output}/real_task_node_config_test" \
  "--gtest_output=xml:${refactor_output}/real_task_node_config.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/massage_task/include" \
  -I"${refactor_repo}/src/massage_motion/include" \
  "${refactor_repo}/src/massage_task/test/press_sample_checks_test.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/press_sample_checks_test"
"${refactor_output}/press_sample_checks_test" \
  "--gtest_output=xml:${refactor_output}/press_sample_checks.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/massage_task/include" \
  "${refactor_repo}/src/massage_task/test/ft_baseline_monitor_test.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/ft_baseline_monitor_test"
"${refactor_output}/ft_baseline_monitor_test" \
  "--gtest_output=xml:${refactor_output}/ft_baseline_monitor.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/massage_task/include" \
  "${refactor_repo}/src/massage_task/test/contact_scene_session_test.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/contact_scene_session_test"
"${refactor_output}/contact_scene_session_test" \
  "--gtest_output=xml:${refactor_output}/contact_scene_session.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  "${refactor_repo}/scripts/tests/isolated_ros_domain_test.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/isolated_ros_domain_test"
"${refactor_output}/isolated_ros_domain_test" \
  "--gtest_output=xml:${refactor_output}/isolated_ros_domain.xml"

"${refactor_compiler}" "${refactor_flags[@]}" \
  -I"${refactor_repo}/src/jaka_driver/include" \
  "${refactor_repo}/src/jaka_driver/test/conversion_test.cpp" \
  "${refactor_repo}/src/jaka_driver/test/conversion_link_helper.cpp" \
  -lgtest_main -lgtest -o "${refactor_output}/conversion_test"
"${refactor_output}/conversion_test" \
  "--gtest_output=xml:${refactor_output}/conversion.xml"
