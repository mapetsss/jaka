#!/usr/bin/env python3
"""Invalid-only startup diagnostics for the two home entry executables."""

import re
import subprocess
import sys
import unittest


RETURN_HOME = sys.argv[1]
HOME_SEGMENT = sys.argv[2]
del sys.argv[1:3]

ZERO = r"[-+]?0(?:\.0+)?(?:e[-+]?0+)?"
# Preserve word-token separation and reject decimal/exponent/sign continuations.
NUMERIC_END = r"(?![\w.+-])"
POSITIVE = rf"finite\s+and\s+value\s*>\s*0{NUMERIC_END}"
UNIT_SCALE = rf"finite\s+and\s+0\s*<\s*value\s*<=\s*1{NUMERIC_END}"


class StartupAssertions:
    def rejected(self, executable, parameters, original_message):
        argv = [executable, "--ros-args"]
        for parameter in parameters:
            argv.extend(["-p", parameter])
        result = subprocess.run(
            argv, check=False, capture_output=True, text=True, timeout=5
        )
        output = result.stdout + result.stderr
        # A timeout/type/load failure must not become a missing-diagnostic RED.
        self.assertEqual(result.returncode, 2, output)
        self.assertIn(original_message, output)
        return output

    def assert_parameter_issue(self, output, parameter, actual, requirement):
        issue_prefix = rf"(?im)^.*\b{parameter}\s*=\s*[^\r\n]*\brequired\s*[:=]"
        self.assertEqual(len(re.findall(issue_prefix, output)), 1, output)
        self.assertRegex(
            output,
            rf"(?im)^.*\b{parameter}\s*=\s*{actual}(?=[\s;,]|$)"
            rf"[^\r\n]*\brequired\s*[:=]\s*{requirement}[^\r\n]*$",
        )


class ReturnHomeStartupEntryTest(StartupAssertions, unittest.TestCase):
    def test_confirmation_gate_precedes_invalid_numeric_and_backend(self):
        # Both additional invalid parameters still reject if the gate regresses.
        # Never provide parameters_confirmed:=true or any valid motion input.
        output = self.rejected(
            RETURN_HOME,
            ["execute:=true", "parameters_confirmed:=false",
             "real_ptp_backend:=unsupported", "planning_attempts:=0"],
            "真机回待机执行需要 execute:=true 和 parameters_confirmed:=true",
        )
        self.assertNotIn("真机回待机参数无效", output)
        self.assertNotRegex(output, r"(?i)\brequired\s*[:=]")

    def test_invalid_backend_reports_actual_and_allowed_values(self):
        output = self.rejected(
            RETURN_HOME,
            ["execute:=false", "real_ptp_backend:=unsupported"],
            "真机回待机参数无效",
        )
        self.assert_parameter_issue(
            output, "real_ptp_backend", "unsupported",
            r"value\s+must\s+be\s+native_joint_move\s+or\s+moveit_servo\b",
        )

    def test_multiple_invalid_fields_report_all_four_issues(self):
        output = self.rejected(
            RETURN_HOME,
            ["execute:=false", "planning_attempts:=0", "velocity_scale:=0.0",
             "feedback_timeout:=0.0", "real_ptp_backend:=unsupported"],
            "真机回待机参数无效",
        )
        issues = (
            ("planning_attempts", ZERO, rf"1\s*<=\s*value\s*<=\s*10{NUMERIC_END}"),
            ("velocity_scale", ZERO, UNIT_SCALE),
            ("feedback_timeout", ZERO, POSITIVE),
            ("real_ptp_backend", "unsupported",
             r"value\s+must\s+be\s+native_joint_move\s+or\s+moveit_servo\b"),
        )
        for parameter, actual, requirement in issues:
            with self.subTest(parameter=parameter):
                self.assert_parameter_issue(output, parameter, actual, requirement)

    def test_endpoint_equality_reports_both_actual_values_and_strict_relation(self):
        output = self.rejected(
            RETURN_HOME,
            ["execute:=false", "maximum_joint_travel:=0.55",
             "endpoint_tolerance:=0.55"],
            "真机回待机参数无效",
        )
        # Decimal 0.55 and its round-trip %.17g spelling denote this same input.
        point55 = r"(?:0\.55|0\.55000000000000004)"
        self.assert_parameter_issue(
            output, "endpoint_tolerance", point55,
            rf"finite\s+and\s+0\s*<\s*value\s*<\s*"
            rf"maximum_joint_travel\s*=\s*{point55}(?=[\s;,]|$)",
        )
        # max is itself valid; the relation is one endpoint issue, not two.
        self.assertNotRegex(
            output,
            r"(?im)^.*\bmaximum_joint_travel\s*=[^\r\n]*\brequired\s*[:=]",
        )


class HomeSegmentStartupEntryTest(StartupAssertions, unittest.TestCase):
    def test_zero_ratio_reports_actual_and_original_unit_interval(self):
        output = self.rejected(
            HOME_SEGMENT, ["segment_ratio:=0.0"], "中距离只规划参数无效"
        )
        self.assert_parameter_issue(output, "segment_ratio", ZERO, UNIT_SCALE)

    def test_multiple_invalid_fields_report_all_seven_issues(self):
        output = self.rejected(
            HOME_SEGMENT,
            ["segment_ratio:=1.1", "planning_attempts:=0",
             "velocity_scale:=0.0", "acceleration_scale:=0.0",
             "planning_timeout:=0.0", "joint_state_timeout:=0.0",
             "maximum_joint_travel:=0.0"],
            "中距离只规划参数无效",
        )
        issues = (
            # %.17g may expose the binary representation of the input 1.1.
            ("segment_ratio", r"(?:1\.1|1\.1000000000000001)", UNIT_SCALE),
            ("planning_attempts", ZERO, rf"1\s*<=\s*value\s*<=\s*10{NUMERIC_END}"),
            ("velocity_scale", ZERO, UNIT_SCALE),
            ("acceleration_scale", ZERO, UNIT_SCALE),
            ("planning_timeout", ZERO, POSITIVE),
            ("joint_state_timeout", ZERO, POSITIVE),
            ("maximum_joint_travel", ZERO, POSITIVE),
        )
        for parameter, actual, requirement in issues:
            with self.subTest(parameter=parameter):
                self.assert_parameter_issue(output, parameter, actual, requirement)


if __name__ == "__main__":
    unittest.main()
