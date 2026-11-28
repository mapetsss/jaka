#!/usr/bin/env bash
set -euo pipefail
real_repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$real_repo_dir"
real_build_command=(colcon --log-base log-real build
  --base-paths src/massage_description src/jaka_s5_moveit_config src/massage_msgs
    src/massage_motion src/massage_jaka src/jaka_driver src/massage_task
    src/massage_task_client src/massage_bringup
  --build-base build-real --install-base install-real --symlink-install
  --executor sequential --event-handlers console_cohesion+
  --cmake-args --no-warn-unused-cli -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    -DMASSAGE_REAL_ONLY=ON -DMASSAGE_TASK_BUILD_SIM_DEMOS=OFF
    -DMASSAGE_TASK_CLIENT_BUILD_FORCE_INTEGRATION=OFF
    -DJAKA_SDK_VERSION=2.3.1-beta3 "-DJAKA_SDK_ROOT=$real_repo_dir/SDK V2.3.1_beta3")
if [[ "${1:-}" == --print-command && $# == 1 ]]; then
  printf '%q ' "${real_build_command[@]}"; printf '\n'
  exit 0
fi
[[ $# == 0 ]] || { echo "Usage: $0 [--print-command]" >&2; exit 2; }
source scripts/real-env.bash
exec "${real_build_command[@]}"
