#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
    echo "请使用 source scripts/native-env.bash" >&2
    exit 1
fi

repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "未找到 ROS 2 Humble。" >&2
    return 1
fi
if [[ ! -f "${repo_dir}/.venv/bin/activate" ]]; then
    echo "未找到 MuJoCo Python 环境，请先运行 scripts/native-install-deps.sh。" >&2
    return 1
fi
if [[ ! -f "${repo_dir}/.native/moveit_shutdown_overlay/local_setup.bash" ]]; then
    echo "未找到 MoveIt 退出修复，请先运行 scripts/native-install-deps.sh。" >&2
    return 1
fi
native_install_prefix="${repo_dir}/install"
if [[ ${JAKA_INSTALL_PREFIX+x} ]]; then
    native_install_prefix="${JAKA_INSTALL_PREFIX}"
    if [[ -z "${native_install_prefix}" || ! -f "${native_install_prefix}/local_setup.bash" ]]; then
        echo "JAKA_INSTALL_PREFIX 无效：需要 ${native_install_prefix}/local_setup.bash。" >&2
        unset native_install_prefix
        return 1
    fi
elif [[ -d "${native_install_prefix}" && ! -f "${native_install_prefix}/local_setup.bash" ]]; then
    echo "安装目录缺少 ${native_install_prefix}/local_setup.bash，请先构建工作区。" >&2
    unset native_install_prefix
    return 1
fi

# ROS and virtualenv setup scripts may read optional, unset variables. Keep
# the caller's nounset policy, temporarily relaxing it only while sourcing.
_jaka_source_environment() {
    local restore_nounset=0 source_status=0 source_file
    [[ $- == *u* ]] && restore_nounset=1
    set +u
    for source_file in "$@"; do
        source "${source_file}" || { source_status=$?; break; }
    done
    if [[ ${restore_nounset} == 1 ]]; then
        set -u
    fi
    return "${source_status}"
}
native_environment_files=(/opt/ros/humble/setup.bash
    "${repo_dir}/.venv/bin/activate"
    "${repo_dir}/.native/moveit_shutdown_overlay/local_setup.bash")
# local_setup loads only the selected workspace; setup may replay a stale
# underlay recorded when that workspace was built.
if [[ -f "${native_install_prefix}/local_setup.bash" ]]; then
    native_environment_files+=("${native_install_prefix}/local_setup.bash")
fi
unset native_install_prefix
if _jaka_source_environment "${native_environment_files[@]}"; then
    unset -f _jaka_source_environment
    unset native_environment_files
else
    unset -f _jaka_source_environment
    unset native_environment_files
    return 1
fi

export JAKA_ARM_WORKSPACE="${repo_dir}"
