#!/usr/bin/env python3
"""Exercise R10 entry gates without starting a driver or contacting hardware."""

import subprocess
import sys
import tempfile
import unittest


EXECUTABLE = sys.argv[1]
del sys.argv[1]


class RealContactForceHoldEntryTest(unittest.TestCase):
    def run_entry(self, *parameters):
        command = [EXECUTABLE, "--ros-args"]
        for parameter in parameters:
            command.extend(("-p", parameter))
        return subprocess.run(
            command,
            check=False,
            capture_output=True,
            text=True,
            timeout=5,
        )

    def test_safe_idle_accepts_undefined_contact_position(self):
        result = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("SAFE IDLE", result.stdout + result.stderr)

    def test_contact_search_rejects_undefined_contact_position(self):
        result = self.run_entry(
            "activate:=true",
            "parameters_confirmed:=true",
            "execute_contact_search:=true",
        )
        self.assertEqual(result.returncode, 4, result.stdout + result.stderr)
        self.assertIn("接触坐标未定义", result.stdout + result.stderr)

    def test_configure_only_does_not_require_contact_position(self):
        # No driver exists in this test domain: reach the feedback readiness
        # gate, then exit without sending CONFIGURE or enabling force control.
        with tempfile.TemporaryDirectory(prefix="r10_configure_entry_") as directory:
            result = self.run_entry(
                "activate:=true", "parameters_confirmed:=true",
                "execute_contact_search:=false", "readiness_timeout:=0.05",
                "service_timeout:=0.05", f"csv_path:={directory}/entry.csv",
            )
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 4, output)
        self.assertIn("R10 就绪失败", output)
        self.assertNotIn("接触坐标未定义", output)


if __name__ == "__main__":
    unittest.main()
