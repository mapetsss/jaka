#!/bin/bash
set -eu
cd "$(dirname "$0")/../.."
base="$PWD/tools/cabinet_sdk_monitor"
build="${JAKA_MONITOR_BUILD:-$base/build/v2}"
mkdir -p "$build/tmp"
export TMPDIR="$build/tmp"
cxx="$PWD/.native/cabinet-gcc12/x-tools/x86_64-centos7-linux-gnu/bin/x86_64-centos7-linux-gnu-g++"
inc="$PWD/src/jaka_driver/include/jaka_driver"
"$cxx" -std=c++17 -O2 -fPIC -shared -Wl,-z,now -I"$inc" "$base/monitor.cpp" -ldl -o "$build/libjaka_monitor.so"
"$cxx" -std=c++17 -O2 "$base/collector.cpp" -o "$build/collector"
"$cxx" -std=c++17 -O2 -fPIC -shared -I"$inc" "$base/fake.cpp" -o "$build/libfake.so"
"$cxx" -std=c++17 -O2 -I"$inc" "$base/probe.cpp" -L"$build" -lfake -pthread -Wl,-rpath,'$ORIGIN' -o "$build/probe"

"$cxx" -std=c++17 -O2 -I"$inc" "$base/layout_probe.cpp" -o "$build/layout_probe"
python3 "$base/build_identity.py" "$build"
