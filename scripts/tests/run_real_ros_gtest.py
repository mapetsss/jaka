#!/usr/bin/env python3
import os
from pathlib import Path
import runpy
import sys
import ament_cmake_test

if __name__=='__main__':
    module=runpy.run_path(str(Path(__file__).resolve().parents[1]/'real-test-isolation.py'))
    print(f'Real-only isolated ROS test domain={module["prepare_test_domain"]()}',flush=True)
    sys.exit(ament_cmake_test.main())
