#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    echo '请使用 source scripts/free_space_demo_env.bash' >&2
    exit 1
fi

# Interactive command failures should leave the terminal available for diagnosis.
set +e
set -o pipefail

_free_space_demo_prepare() {
    local demo_workspace demo_record demo_pointer demo_head demo_pointer_temp
    demo_workspace="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || return 1
    cd "$demo_workspace" || return 1
    source "$demo_workspace/scripts/native-env.bash" || return 1
    demo_head="$(git rev-parse HEAD)" || return 1
    mkdir -p "$demo_workspace/.agents" || return 1
    demo_pointer="$demo_workspace/.agents/free-space-demo-current"

    if [[ -n "${DEMO_RECORD:-}" && "${DEMO_WS:-}" == "$demo_workspace" ]]; then
        demo_record="$DEMO_RECORD"
    elif [[ -f "$demo_pointer" ]]; then
        IFS= read -r demo_record < "$demo_pointer" || return 1
    else
        demo_record="$(mktemp -d "$demo_workspace/.agents/real-demo-$(date +%Y%m%d_%H%M%S%z)-XXXXXX")" || return 1
        printf '%s\n' "$demo_head" > "$demo_record/head.txt" || return 1
    fi
    case "$demo_record" in
        "$demo_workspace"/.agents/real-demo-*) ;;
        *) echo "记录目录不属于当前工作区：$demo_record" >&2; return 1 ;;
    esac
    if [[ ! -d "$demo_record" ]]; then
        echo "记录目录不存在：$demo_record" >&2
        return 1
    fi

    demo_pointer_temp="$(mktemp "$demo_workspace/.agents/.free-space-demo-current.XXXXXX")" || return 1
    if ! printf '%s\n' "$demo_record" > "$demo_pointer_temp" ||
       ! mv "$demo_pointer_temp" "$demo_pointer"; then
        rm -f "$demo_pointer_temp"
        return 1
    fi
    export DEMO_WS="$demo_workspace"
    export DEMO_RECORD="$demo_record"
    export ROS_DOMAIN_ID=66
    export ROS_LOCALHOST_ONLY=0
    printf '工作区：%s\n记录目录：%s\nHEAD：%s\nROS_DOMAIN_ID=66 ROS_LOCALHOST_ONLY=0\n' \
        "$DEMO_WS" "$DEMO_RECORD" "$demo_head"

    python3 - <<'PY'
from pathlib import Path

found = False
for p in Path('/proc').iterdir():
    if not p.name.isdigit():
        continue
    try:
        argv = (p/'cmdline').read_bytes().split(b'\0')
        if not argv[0]:
            continue
        exe = Path(argv[0].decode(errors='replace')).name
        text = b' '.join(argv[:2])
        if exe in ('bash', 'sh', 'timeout') or not any(
                m in text for m in (b'ros2', b'jaka_driver', b'move_group', b'massage_', b'rviz', b'mujoco')):
            continue
        env = dict(v.split(b'=', 1) for v in (p/'environ').read_bytes().split(b'\0') if b'=' in v)
        found = True
        print('现有进程', p.name, text.decode(errors='replace'),
              {k: env.get(k.encode(), b'<unset/unknown>').decode(errors='replace') for k in
               ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION')})
    except FileNotFoundError:
        continue
    except OSError as error:
        print('进程读取失败', p.name, error)
if not found:
    print('未发现匹配的活动 ROS 进程；已有系统时勿重复启动。')
PY
}

if _free_space_demo_prepare; then
    unset -f _free_space_demo_prepare
    return 0
else
    unset -f _free_space_demo_prepare
    echo '环境准备失败，请检查上方错误；终端保持打开。' >&2
    return 1
fi
