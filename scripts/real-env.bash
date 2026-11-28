# Source only installed ROS and this checkout's real-only install. No build, Git or robot calls.
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "Use: source scripts/real-env.bash" >&2
  exit 2
fi
_real_repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
_real_restore_nounset=0
[[ $- == *u* ]] && { _real_restore_nounset=1; set +u; }
source /opt/ros/humble/setup.bash
if [[ -f "${_real_repo_dir}/.native/moveit_shutdown_overlay/local_setup.bash" ]]; then
  source "${_real_repo_dir}/.native/moveit_shutdown_overlay/local_setup.bash"
fi
if [[ -f "${_real_repo_dir}/.venv-real/bin/activate" ]]; then
  source "${_real_repo_dir}/.venv-real/bin/activate"
fi
if [[ -f "${_real_repo_dir}/install-real/local_setup.bash" ]]; then
  source "${_real_repo_dir}/install-real/local_setup.bash"
fi
[[ "${_real_restore_nounset}" == 1 ]] && set -u
unset _real_repo_dir _real_restore_nounset
