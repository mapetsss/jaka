#!/usr/bin/env bash
# Optional local Humble middleware candidate. Does not select a runtime RMW.
set -euo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
candidate_dir="${repo_dir}/.native/cyclonedds_candidate"
dds_commit="2cdd114cbd18340c606573b4cc8dc20cc161ec5a"
rmw_commit="e370e09ca76fc811e42ff07bd3a5e3b92f18c51e"
test -f /opt/ros/humble/setup.bash || { echo "需要ROS 2 Humble" >&2; exit 1; }
mkdir -p "${candidate_dir}/src"
fetch_source() {
  local source_name="$1" source_url="$2" source_commit="$3"
  local source_dir="${candidate_dir}/src/${source_name}"
  if [[ ! -d "${source_dir}/.git" ]]; then
    git init "${source_dir}"
    git -C "${source_dir}" remote add origin "${source_url}"
  fi
  if [[ -n "$(git -C "${source_dir}" status --porcelain)" ]]; then
    echo "候选源码有未提交修改，保留并退出：${source_dir}" >&2; exit 1
  fi
  if ! git -C "${source_dir}" cat-file -e "${source_commit}^{commit}" 2>/dev/null; then
    git -C "${source_dir}" fetch --depth=1 origin "${source_commit}"
  fi
  git -C "${source_dir}" checkout --detach "${source_commit}"
}
fetch_source cyclonedds https://github.com/eclipse-cyclonedds/cyclonedds.git "${dds_commit}"
fetch_source rmw_cyclonedds https://github.com/ros2/rmw_cyclonedds.git "${rmw_commit}"
cmake -S "${candidate_dir}/src/cyclonedds" -B "${candidate_dir}/dds-build" \
  -DCMAKE_INSTALL_PREFIX="${candidate_dir}/dds" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DENABLE_ICEORYX=OFF
cmake --build "${candidate_dir}/dds-build" --parallel 1
cmake --install "${candidate_dir}/dds-build"
set +u
source /opt/ros/humble/setup.bash
set -u
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon --log-base "${candidate_dir}/log" build \
  --base-paths "${candidate_dir}/src/rmw_cyclonedds" \
  --build-base "${candidate_dir}/rmw-build" --install-base "${candidate_dir}/ros" \
  --merge-install --executor sequential --parallel-workers 1 \
  --packages-select rmw_cyclonedds_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF -DCycloneDDS_DIR="${candidate_dir}/dds/lib/cmake/CycloneDDS"
test -f "${candidate_dir}/ros/lib/librmw_cyclonedds_cpp.so"
python3 - "${candidate_dir}" "${dds_commit}" "${rmw_commit}" <<'PY'
import hashlib, json, pathlib, sys
root=pathlib.Path(sys.argv[1])
files=[root/'ros/lib/librmw_cyclonedds_cpp.so',root/'dds/lib/libddsc.so']
manifest={'dds_version':'0.10.5','dds_commit':sys.argv[2],
          'rmw_version':'1.3.5','rmw_commit':sys.argv[3],
          'shared_memory':False,'runtime_default_changed':False,
          'sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}}
(root/'JAKA_BUILD_BASELINE.json').write_text(json.dumps(manifest,indent=2)+'\n')
PY
echo "候选已构建：${candidate_dir}；生产RMW默认未选择或修改。"
