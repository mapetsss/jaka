#!/usr/bin/env python3
"""显式运行三滑块按压力控集成回归，复用已有物理夹具编排。

业务请求由正式 C++ TaskRequestClient 发出；本入口只定位产物和证据目录。
夹具自行选择空闲非 66 域、核验唯一端点，并清理本次子进程。
该回归不验证 JAKA 固件、六轴运动学或真机接触效果。
"""

import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
import runpy
import sys
import uuid


ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--client', type=Path, required=True,
                        help='本次构建的 press_force_sim_client 可执行文件')
    parser.add_argument('--server', type=Path, required=True,
                        help='同工作区构建的 press_force_sim_fixture 可执行文件')
    parser.add_argument('--output-root', type=Path, required=True,
                        help='证据父目录；每次运行创建独立子目录，不覆盖旧记录')
    args = parser.parse_args()

    # 在加载 ROS 或物理求解器前拒绝真机环境和缺失的构建产物。
    for name in ('ROS_DOMAIN_ID', 'JAKA_TEST_DOMAIN_ID'):
        if os.environ.get(name) == '66':
            parser.error(f'{name}=66 is forbidden for contact simulation')
    if os.environ.get('ROS_LOCALHOST_ONLY') == '0':
        parser.error('contact simulation requires ROS_LOCALHOST_ONLY=1')
    for name in ('client', 'server'):
        path = getattr(args, name).resolve()
        if not path.is_file() or not os.access(path, os.X_OK):
            parser.error(f'{name} executable missing: {path}; build both integration fixtures first')
        setattr(args, name, path)

    bridge = ROOT / 'src/massage_task/test/press_force_mujoco_bridge.py'
    if not bridge.is_file():
        parser.error(f'physics fixture entry missing: {bridge}')
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')
    output = args.output_root.resolve() / f'{stamp}-{uuid.uuid4().hex[:8]}'
    print(f'press force integration evidence: {output}', flush=True)

    # 复用唯一编排入口，避免再实现 Goal、恢复和进程清理链。
    original_argv = sys.argv
    try:
        sys.argv = [str(bridge), '--client', str(args.client), '--server', str(args.server),
                    '--output', str(output)]
        runpy.run_path(str(bridge), run_name='__main__')
    finally:
        sys.argv = original_argv


if __name__ == '__main__':
    main()
