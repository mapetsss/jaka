#!/usr/bin/env bash
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo '请直接执行 ./scripts/free-space-demo.sh' >&2
    return 1
fi
set -euo pipefail
demo_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$demo_workspace"
source scripts/native-env.bash
if [[ -f .native/free-space-demo-install/setup.bash ]]; then
    set +u
    source .native/free-space-demo-install/setup.bash
    set -u
fi
export ROS_DOMAIN_ID=66
export ROS_LOCALHOST_ONLY=0
exec python3 -u scripts/free_space_demo_runner.py "$@"
