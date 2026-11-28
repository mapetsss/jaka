#!/usr/bin/env bash
set -euo pipefail
real_repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$real_repo_dir"
source scripts/real-env.bash
/usr/bin/python3 scripts/real-test-audit.py
# Only real-only labelled, SDK-free test executables are registered in this build.
exec /usr/bin/python3 scripts/real-test-isolation.py colcon --log-base log-real-test test \
  --base-paths src/massage_description src/jaka_s5_moveit_config src/massage_msgs \
    src/massage_motion src/massage_jaka src/jaka_driver src/massage_task \
    src/massage_task_client src/massage_bringup \
  --build-base build-real --install-base install-real --executor sequential \
  --event-handlers console_cohesion+ --ctest-args -L real-only --output-on-failure
