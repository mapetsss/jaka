#!/usr/bin/env python3
"""Verify R10 rejects invalid startup parameters with actionable diagnostics."""

import subprocess
import sys
import unittest


EXECUTABLE = sys.argv[1]
del sys.argv[1]


class R10PrecontactEntryTest(unittest.TestCase):
    def assert_parameter_issue(self, output, parameter, actual, requirement):
        # Each issue must bind its own field, actual value and requirement on
        # one line; ROS severity/logger/timestamp wrappers may surround it.
        self.assertRegex(
            output,
            rf"(?im)^.*\b{parameter}\s*=\s*{actual}(?=[\s;,]|$)"
            rf"[^\r\n]*\brequired\s*[:=]\s*{requirement}[^\r\n]*$",
        )

    def test_missing_contact_position_is_rejected_before_ros_dependencies(self):
        result = subprocess.run(
            [EXECUTABLE, "--ros-args"],
            check=False,
            capture_output=True,
            text=True,
            timeout=5,
        )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 2, output)
        self.assertIn("必须显式提供有限的 contact_x/y/z", output)
        for parameter in ("contact_x", "contact_y", "contact_z"):
            with self.subTest(parameter=parameter):
                self.assert_parameter_issue(
                    output, parameter, r"[-+]?nan(?:\([^\r\n)]*\))?", r"finite\b"
                )

    def test_multiple_invalid_fields_report_every_issue_before_ros_dependencies(self):
        result = subprocess.run(
            [
                EXECUTABLE, "--ros-args",
                "-p", "contact_x:=0.0", "-p", "contact_y:=0.0",
                "-p", "contact_z:=0.0", "-p", "planning_attempts:=0",
                "-p", "velocity_scale:=0.0", "-p", "feedback_timeout:=0.0",
            ],
            check=False,
            capture_output=True,
            text=True,
            timeout=5,
        )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 2, output)
        zero = r"[-+]?0(?:\.0+)?(?:e[-+]?0+)?"
        issues = (
            ("planning_attempts", r"1\s*<=\s*value\s*<=\s*10\b"),
            ("velocity_scale", r"finite\s+and\s+0\s*<\s*value\s*<=\s*0\.20?\b"),
            ("feedback_timeout", r"finite\s+and\s+value\s*>\s*0\b"),
        )
        for parameter, requirement in issues:
            with self.subTest(parameter=parameter):
                self.assert_parameter_issue(output, parameter, zero, requirement)

    def test_invalid_backend_is_rejected_before_numeric_validation(self):
        result = subprocess.run(
            [EXECUTABLE, "--ros-args", "-p", "execution_backend:=unsupported"],
            check=False,
            capture_output=True,
            text=True,
            timeout=5,
        )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 2, output)
        self.assertIn("execution_backend must be moveit or native", output)


if __name__ == "__main__":
    unittest.main()
