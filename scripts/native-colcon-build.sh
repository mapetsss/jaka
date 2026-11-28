#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${repo_dir}/scripts/native-env.bash"
cd "${repo_dir}"

# Run colcon with the activated interpreter so ament_python console scripts
# use this workspace's MuJoCo environment, not /usr/bin/python3.
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 python3 "$(command -v colcon)" build \
    --symlink-install \
    --executor sequential \
    --parallel-workers 1 \
    --packages-up-to massage_bringup massage_mujoco massage_task_client \
    --event-handlers console_cohesion+
