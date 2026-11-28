#!/usr/bin/env python3
"""Check README payloads against generated messages without a ROS graph."""
import pathlib
import re
import json
import shlex
import subprocess
import sys
import unittest

from massage_msgs.action import RunCurrentTechnique
from rosidl_runtime_py.set_message import set_message_fields


class ReadmeCommandsTest(unittest.TestCase):
    def test_commands_match_generated_action(self):
        readme = pathlib.Path(sys.argv[1])
        text = readme.read_text()
        commands = [line.strip() for block in re.findall(r'```bash\n(.*?)```', text, re.S)
                    for line in block.replace('\\\n', ' ').splitlines()
                    if line.strip().startswith('ros2 run massage_task_client run_technique ')]
        self.assertEqual(len(commands), 3)
        techniques = set()
        script = readme.parent / 'src/massage_task_client/scripts/run_technique.py'
        for command in commands:
            out = subprocess.run([sys.executable, str(script), *shlex.split(command)[4:], '--dry-run'],
                                 text=True, capture_output=True, timeout=5, check=False)
            self.assertEqual(out.returncode, 0, out.stdout + out.stderr)
            goal = RunCurrentTechnique.Goal()
            set_message_fields(goal, json.loads(out.stdout))
            techniques.add(goal.technique)
            self.assertTrue(goal.parameters.enabled)
            self.assertEqual(goal.parameters.press_mode, 0)
            self.assertEqual(goal.parameters.cycles, 0)
            self.assertGreaterEqual(goal.parameters.force_n, 0.0)
            self.assertGreater(goal.parameters.frequency_per_min, 0.0)
            self.assertGreater(goal.parameters.run_duration_s, 0.0)
            self.assertEqual(goal.parameters.duration_s, 0.0)
            self.assertEqual(goal.parameters.speed_mm_s, 0.0)
            self.assertEqual(goal.parameters.radius_mm > 0.0, goal.technique == goal.KNEAD)
            self.assertEqual(goal.parameters.stroke_mm > 0.0, goal.technique == goal.PUSH)
        self.assertEqual(techniques, {0, 1, 2})
        for service in ('initial_to_ready', 'return_to_initial', 'return_to_ready', 'cancel_motion_flow'):
            self.assertIn(f'/massage_task/{service} std_srvs/srv/Trigger', text)
        self.assertLess(text.index('/massage_task/return_to_initial'), text.index('/jaka_driver/disable_robot'))


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]])
