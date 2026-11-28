"""Select an unused local ROS domain before running an ament GTest."""

import os
from pathlib import Path
import runpy
import sys

import ament_cmake_test


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[2]
    isolation = runpy.run_path(str(
        root / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    domain = isolation['prepare_test_domain']()
    os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    print(f'Isolated ROS GTest: domain={domain}, localhost_only=1', flush=True)
    sys.exit(ament_cmake_test.main())
