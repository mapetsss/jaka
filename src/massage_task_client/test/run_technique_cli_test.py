#!/usr/bin/env python3
"""Run the short technique CLI without opening a ROS graph."""
import json
import subprocess
import sys
import unittest
import importlib.util
import os
import tempfile
from unittest import mock

SCRIPT = sys.argv[1]


class TechniqueCliTest(unittest.TestCase):
    def test_three_hundred_submissions_reuse_identity_with_increasing_revision(self):
        spec = importlib.util.spec_from_file_location("offline_short_cli_identity", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        emitted = []
        with tempfile.TemporaryDirectory() as state, \
                mock.patch.dict(os.environ, {"XDG_STATE_HOME": state}), \
                mock.patch.object(module, "execute", side_effect=lambda data: emitted.append(data) or 0):
            for _ in range(300):
                self.assertEqual(module.main(["press", "--frequency-per-min", "6", "--duration-s", "10"]), 0)
            restarted = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(restarted)
            with mock.patch.object(restarted, "execute", side_effect=lambda data: emitted.append(data) or 0):
                self.assertEqual(restarted.main(["press", "--frequency-per-min", "6", "--duration-s", "10"]), 0)
        self.assertEqual(len({g["task_id"] for g in emitted}), 1)
        self.assertEqual([g["revision"] for g in emitted], list(range(1, 302)))

    def command(self, technique, *options):
        return subprocess.run([sys.executable, SCRIPT, technique, *options, "--dry-run"],
                              text=True, capture_output=True, timeout=5, check=False)

    def test_only_the_requested_technique_parameters_are_needed(self):
        for technique, size, expected in (
            ("press", (), {}),
            ("push", ("--stroke-mm", "20"), {"stroke_mm": 20.0}),
            ("knead", ("--radius-mm", "2"), {"radius_mm": 2.0}),
        ):
            with self.subTest(technique=technique):
                out = self.command(technique, "--frequency-per-min", "6", "--duration-s", "35",
                                   "--force-n", "1.25", *size)
                self.assertEqual(out.returncode, 0, out.stderr)
                goal = json.loads(out.stdout)
                self.assertTrue(goal["task_id"].startswith(technique + "_"))
                self.assertEqual(goal["revision"], 1)
                self.assertEqual(goal["technique"], {"push": 0, "press": 1, "knead": 2}[technique])
                self.assertEqual(goal["parameters"], {
                    "enabled": True, "frequency_per_min": 6.0, "run_duration_s": 35.0,
                    "force_n": 1.25, **expected,
                })

    def test_force_zero_selects_configuration_and_identifiers_are_unique(self):
        first = self.command("press", "--frequency-per-min", "6", "--duration-s", "30", "--force-n", "0")
        second = self.command("press", "--frequency-per-min", "6", "--duration-s", "30", "--force-n", "0")
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertEqual(second.returncode, 0, second.stderr)
        a, b = json.loads(first.stdout), json.loads(second.stdout)
        self.assertEqual(a["parameters"]["force_n"], 0.0)
        self.assertNotEqual(a["task_id"], b["task_id"])

    def test_invalid_or_irrelevant_parameters_fail_before_any_ros_use(self):
        common = ("--frequency-per-min", "6", "--duration-s", "30", "--force-n", "1")
        for technique, options, message in (
            ("press", ("--frequency-per-min", "0", "--duration-s", "30", "--force-n", "1"), "frequency"),
            ("press", ("--frequency-per-min", "nan", "--duration-s", "30", "--force-n", "1"), "frequency"),
            ("press", ("--frequency-per-min", "6", "--duration-s", "9", "--force-n", "1"), "duration"),
            ("press", common + ("--radius-mm", "2"), "radius"),
            ("press", common + ("--stroke-mm", "20"), "stroke"),
            ("press", common + ("--cycles", "2"), "cycles"),
            ("press", common + ("--speed-mm-s", "5"), "speed"),
            ("push", common, "stroke"),
            ("knead", common, "radius"),
            ("knead", common + ("--radius-mm", "inf"), "radius"),
        ):
            with self.subTest(technique=technique, options=options):
                out = self.command(technique, *options)
                self.assertEqual(out.returncode, 2, out.stdout + out.stderr)
                self.assertIn(message, out.stderr)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
