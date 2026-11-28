#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${repo_dir}/scripts/native-env.bash"
cd "${repo_dir}"
test_domain="$(python3 src/massage_mujoco/massage_mujoco/test_isolation.py)"
export ROS_DOMAIN_ID="${test_domain}"
export ROS_LOCALHOST_ONLY=1

# Default to every workspace package; an explicit package list narrows a targeted run.
if (( $# )); then
    test_packages=("$@")
else
    test_packages=(massage_description jaka_s5_moveit_config massage_msgs
        massage_motion massage_jaka jaka_driver massage_task massage_task_client
        massage_bringup massage_mujoco)
fi
test_status=0
test_build_base="${JAKA_BUILD_BASE:-build}"
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 python3 "$(command -v colcon)" test \
    --build-base "${test_build_base}" \
    --executor sequential \
    --parallel-workers 1 \
    --packages-select "${test_packages[@]}" \
    --event-handlers console_cohesion+ \
    --return-code-on-test-failure || test_status=$?
for test_package in "${test_packages[@]}"; do
    python3 "$(command -v colcon)" test-result --verbose --test-result-base "${test_build_base}/${test_package}" || test_status=$?
done
exit "${test_status}"
