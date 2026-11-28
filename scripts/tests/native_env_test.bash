#!/usr/bin/env bash
# Pure shell fixtures: never source the host ROS/venv or start any ROS process.
set -euo pipefail
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
test_root="$(mktemp -d)"
trap 'rm -rf "$test_root"' EXIT
repo="$test_root/repo"
mkdir -p "$repo/scripts" "$repo/.venv/bin" "$repo/.native/moveit_shutdown_overlay" \
    "$repo/install" "$test_root/ros" "$test_root/selected prefix"
# Replace only the fixed ROS setup location so the production source logic runs
# with isolated shell stubs rather than the machine's ROS installation.
sed "s|/opt/ros/humble/setup.bash|$test_root/ros/setup.bash|g" \
    "$script_dir/../native-env.bash" > "$repo/scripts/native-env.bash"
printf '%s\n' 'TRACE="${TRACE-} ros"' > "$test_root/ros/setup.bash"
printf '%s\n' ': "${NATIVE_ENV_INTENTIONALLY_UNSET}"' 'TRACE="${TRACE-} venv"' > "$repo/.venv/bin/activate"
printf '%s\n' 'TRACE="${TRACE-} overlay-local"' > "$repo/.native/moveit_shutdown_overlay/local_setup.bash"
printf '%s\n' 'TRACE="${TRACE-} OLD-UNDERLAY"' > "$repo/.native/moveit_shutdown_overlay/setup.bash"
printf '%s\n' 'TRACE="${TRACE-} default-local"' > "$repo/install/local_setup.bash"
printf '%s\n' 'TRACE="${TRACE-} OLD-GLOBAL"' > "$repo/install/setup.bash"
printf '%s\n' 'TRACE="${TRACE-} selected-local"' > "$test_root/selected prefix/local_setup.bash"
printf '%s\n' 'TRACE="${TRACE-} OLD-PREFIX-CHAIN"' > "$test_root/selected prefix/setup.bash"
export NATIVE_ENV_FIXTURE="$repo" NATIVE_ENV_SELECTED="$test_root/selected prefix"
checks=0
run_case() {
    local name="$1" code="$2"
    if env -i PATH="$PATH" NATIVE_ENV_TEST_ROOT="$test_root" NATIVE_ENV_FIXTURE="$repo" \
        NATIVE_ENV_SELECTED="$test_root/selected prefix" \
        bash --noprofile --norc -c "$code"; then
        printf 'PASS %s\n' "$name"
        checks=$((checks + 1))
    else
        printf 'FAIL %s\n' "$name" >&2
        exit 1
    fi
}
run_case explicit_prefix_local_only '
    set -u
    export JAKA_INSTALL_PREFIX="$NATIVE_ENV_SELECTED"
    source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" || exit 1
    [[ "$TRACE" == " ros venv overlay-local selected-local" ]] || { echo "$TRACE"; exit 1; }
    [[ $- == *u* && "$JAKA_ARM_WORKSPACE" == "$NATIVE_ENV_FIXTURE" ]]
'
run_case default_prefix_local_only '
    source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" || exit 1
    [[ "$TRACE" == " ros venv overlay-local default-local" ]] || { echo "$TRACE"; exit 1; }
    [[ $- != *u* ]]
'
run_case invalid_explicit_never_falls_back '
    set -u
    export JAKA_INSTALL_PREFIX="$NATIVE_ENV_FIXTURE/missing"
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" 2>"$NATIVE_ENV_TEST_ROOT/error"; then exit 1; fi
    [[ $- == *u* && -z "${TRACE-}" ]] || exit 1
    grep -F "local_setup.bash" "$NATIVE_ENV_TEST_ROOT/error" >/dev/null
'
run_case empty_explicit_never_falls_back '
    export JAKA_INSTALL_PREFIX=""
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" 2>"$NATIVE_ENV_TEST_ROOT/error"; then exit 1; fi
    [[ -z "${TRACE-}" ]] || exit 1
    grep -F "JAKA_INSTALL_PREFIX" "$NATIVE_ENV_TEST_ROOT/error" >/dev/null
'
rm "$test_root/selected prefix/local_setup.bash"
run_case explicit_setup_is_not_local_setup '
    export JAKA_INSTALL_PREFIX="$NATIVE_ENV_SELECTED"
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" 2>"$NATIVE_ENV_TEST_ROOT/error"; then exit 1; fi
    [[ -z "${TRACE-}" ]] || exit 1
    grep -F "$JAKA_INSTALL_PREFIX/local_setup.bash" "$NATIVE_ENV_TEST_ROOT/error" >/dev/null
'
printf '%s\n' 'TRACE="${TRACE-} selected-local"' 'return 7' > "$test_root/selected prefix/local_setup.bash"
run_case failed_source_restores_nounset '
    set -u
    export JAKA_INSTALL_PREFIX="$NATIVE_ENV_SELECTED"
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash"; then exit 1; fi
    [[ $- == *u* && "$TRACE" == " ros venv overlay-local selected-local" ]]
'
run_case failed_source_preserves_nounset_disabled '
    export JAKA_INSTALL_PREFIX="$NATIVE_ENV_SELECTED"
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash"; then exit 1; fi
    [[ $- != *u* && "$TRACE" == " ros venv overlay-local selected-local" ]]
'
rm "$repo/install/local_setup.bash"
run_case existing_default_requires_local_setup '
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" 2>"$NATIVE_ENV_TEST_ROOT/error"; then exit 1; fi
    [[ -z "${TRACE-}" ]] || exit 1
    grep -F "$NATIVE_ENV_FIXTURE/install/local_setup.bash" "$NATIVE_ENV_TEST_ROOT/error" >/dev/null
'
rm -rf "$repo/install"
run_case unbuilt_default_keeps_dependency_environment '
    set -u
    source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" || exit 1
    [[ $- == *u* && "$TRACE" == " ros venv overlay-local" ]]
'
rm "$repo/.native/moveit_shutdown_overlay/local_setup.bash"
run_case overlay_setup_is_not_local_setup '
    set -u
    if source "$NATIVE_ENV_FIXTURE/scripts/native-env.bash" 2>"$NATIVE_ENV_TEST_ROOT/error"; then exit 1; fi
    [[ $- == *u* && -z "${TRACE-}" ]] || exit 1
    grep -F "MoveIt" "$NATIVE_ENV_TEST_ROOT/error" >/dev/null
'
printf '%s\n' "$checks pure environment checks passed"
