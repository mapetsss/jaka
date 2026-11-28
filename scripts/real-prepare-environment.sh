#!/usr/bin/env bash
set -euo pipefail
real_repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$real_repo_dir"
[[ -f /opt/ros/humble/setup.bash ]] || { echo "ROS Humble is missing" >&2; exit 2; }
if [[ ! -f .native/moveit_shutdown_overlay/local_setup.bash ]]; then
  echo "Hardware environment incomplete: the existing MoveIt shutdown overlay is missing; restore its verified sources/artifact first. Offline real-colcon-build/test remain available; no Git fallback is performed." >&2
  exit 2
fi
command -v uv >/dev/null
if [[ ! -d .venv-real ]]; then
  uv venv .venv-real --python /usr/bin/python3 --system-site-packages
fi
source scripts/real-env.bash
/usr/bin/python3 -c 'import rclpy, ament_package, yaml; import rosidl_runtime_py'
echo "Real-only environment dependencies ready; no dependencies downloaded and no hardware contacted."
