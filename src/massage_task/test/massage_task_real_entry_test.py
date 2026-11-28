#!/usr/bin/env python3
"""在隔离 ROS 通信域中验证真机任务入口门禁，不使用驱动。"""

import subprocess
import os
from pathlib import Path
import runpy
import sys
import unittest


EXECUTABLE = sys.argv[1]
del sys.argv[1]

# 在任何被测进程创建 ROS 节点前选取未占用域，不复用固定的历史测试域。
ROOT = Path(__file__).resolve().parents[3]
domain = runpy.run_path(str(
    ROOT / "src/massage_mujoco/massage_mujoco/test_isolation.py"
))["prepare_test_domain"]()
os.environ["JAKA_TEST_DOMAIN_ID"] = str(domain)


class MassageTaskRealEntryTest(unittest.TestCase):
    def run_entry(self, **parameters):
        command = [EXECUTABLE, "--ros-args"]
        for name, value in parameters.items():
            command.extend(("-p", f"{name}:={value}"))
        return subprocess.run(
            command, check=False, capture_output=True, text=True, timeout=5
        )

    def assert_missing_contact(self, **parameters):
        result = self.run_entry(**parameters)
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 6, output)
        self.assertIn("接触坐标未定义", output)
        self.assertNotIn("等待 /jaka_driver", output)
        self.assertNotIn("robot_description", output)

    def test_default_plan_requires_explicit_candidate(self):
        self.assert_missing_contact()

    def test_authorized_modes_reject_missing_contact_for_all_techniques(self):
        for mode in ("plan_only", "free_space"):
            for technique in ("press", "push", "knead"):
                with self.subTest(mode=mode, technique=technique):
                    self.assert_missing_contact(
                        execution_mode=mode, technique=technique,
                        execute="true", parameters_confirmed="true",
                    )

    def test_each_axis_is_required_and_must_be_finite(self):
        # 合成输入仅用于软件检查，不用于创建运动对象。
        for axis in ("contact_x", "contact_y", "contact_z"):
            for value in (None, ".nan", ".inf", "-.inf"):
                with self.subTest(axis=axis, value=value):
                    parameters = dict(
                        execution_mode="free_space", execute="true",
                        parameters_confirmed="true", contact_x="0.0",
                        contact_y="0.0", contact_z="0.3",
                    )
                    if value is None:
                        del parameters[axis]
                    else:
                        parameters[axis] = value
                    self.assert_missing_contact(**parameters)

    def test_safe_idle_does_not_require_contact(self):
        for mode in ("free_space",):
            for execute, confirmed in (("false", "false"),
                                       ("true", "false"), ("false", "true")):
                with self.subTest(mode=mode, execute=execute, confirmed=confirmed):
                    result = self.run_entry(
                        execution_mode=mode, execute=execute,
                        parameters_confirmed=confirmed,
                    )
                    output = result.stdout + result.stderr
                    self.assertEqual(result.returncode, 0, output)
                    self.assertIn("SAFE IDLE", output)

    def test_retired_contact_mode_never_creates_backend(self):
        result = self.run_entry(execution_mode="compliant_contact")
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 6, output)
        self.assertIn("旧通用接触入口已退役", output)
        self.assertNotIn("等待 /jaka_driver", output)
        self.assertNotIn("robot_description", output)

    def test_explicit_candidate_reaches_next_parameter_gate(self):
        # 即使几何参数均为有限值，无效速度也会在创建任何规划器或客户端前阻止继续。
        result = self.run_entry(
            contact_x="0.0", contact_y="0.0", contact_z="0.3", push_speed="-1.0"
        )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 6, output)
        self.assertNotIn("接触坐标未定义", output)
        self.assertIn("参数", output)


if __name__ == "__main__":
    unittest.main()
