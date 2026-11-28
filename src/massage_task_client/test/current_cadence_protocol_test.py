#!/usr/bin/env python3
"""Exercise current-parameter payloads and the actual offline manual client."""
import os
import subprocess
import sys
import unittest

import yaml
from massage_msgs.action import RunCurrentTechnique
from rosidl_runtime_py.set_message import set_message_fields


CLIENT = sys.argv[1]


class CadenceProtocolTest(unittest.TestCase):
    def test_action_accepts_frequency_total_time_and_stroke_without_legacy_fields(self):
        goal = RunCurrentTechnique.Goal()
        try:
            set_message_fields(goal, {
                "task_id": "offline_cadence", "revision": 1, "technique": 0,
                "parameters": {"enabled": True, "frequency_per_min": 3.0,
                               "run_duration_s": 45.0, "force_n": 1.0,
                               "stroke_mm": 12.0},
            })
        except (AttributeError, TypeError) as error:
            self.fail(f"cadence payload rejected: {error}")
        self.assertEqual(goal.parameters.frequency_per_min, 3.0)
        self.assertEqual(goal.parameters.run_duration_s, 45.0)
        self.assertEqual(goal.parameters.stroke_mm, 12.0)
        self.assertEqual(goal.parameters.cycles, 0)
        self.assertEqual(goal.parameters.speed_mm_s, 0.0)

    def command(self, *segments):
        args = [CLIENT, "--environment", "real", "--contact", "--dry-run"]
        for segment in segments:
            args += ["--current-segment", segment]
        result = subprocess.run(args, env=os.environ.copy(), text=True,
                                capture_output=True, timeout=10, check=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        payload = result.stdout.split("DRY_RUN_GOAL_BEGIN\n", 1)[1].split("DRY_RUN_GOAL_END", 1)[0]
        return yaml.safe_load(payload)["segments"]

    def test_composite_uses_the_same_parameters_in_declared_order(self):
        segments = self.command("p,press,0.3,0,0.3,6,35,1",
                                "t,push,0.3,0,0.3,2,60,1,20",
                                "r,knead,0.3,0,0.3,3,40,1,2")
        self.assertEqual([s["segment_id"] for s in segments], ["p", "t", "r"])
        a, b, c = (s["current"] for s in segments)
        self.assertEqual((a["frequency_per_min"], a["run_duration_s"]), (6.0, 35.0))
        self.assertEqual((b["stroke_mm"], b["radius_mm"]), (20.0, 0.0))
        self.assertEqual((c["radius_mm"], c["stroke_mm"]), (2.0, 0.0))
        for params in (a, b, c):
            self.assertEqual((params["cycles"], params["duration_s"],
                              params["speed_mm_s"], params["press_mode"]), (0, 0.0, 0.0, 0))


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
