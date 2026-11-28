#!/usr/bin/env bash
set -euo pipefail
demo_build_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$demo_build_workspace"
# Build against only Humble + the configured MoveIt shutdown patch, never an old workspace.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
set +u
source /opt/ros/humble/setup.bash
source .venv/bin/activate
source .native/moveit_shutdown_overlay/setup.bash
set -u
export CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1
python3 scripts/demo_runtime_manifest.py build "$@"
