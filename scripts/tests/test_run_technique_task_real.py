"""Check discovery gates without creating ROS nodes or sending robot goals."""

import importlib.util
import math
from pathlib import Path
import unittest
from unittest.mock import patch


SPEC = importlib.util.spec_from_file_location(
    "real_technique_client",
    Path(__file__).with_name("run_technique_task_real.py"),
)
CLIENT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CLIENT)


class RealTaskEndpointTest(unittest.TestCase):
    def test_short_work_paths_keep_geometry_and_match_existing_rates(self):
        goal = CLIENT.make_goal(False)
        push, press, knead = goal.segments
        self.assertAlmostEqual(push.push_length, 0.08)
        self.assertEqual(push.repetitions, 1)
        self.assertAlmostEqual(push.push_speed, 0.11270166537925831)
        self.assertAlmostEqual(200.0 / (1000.0 * push.push_speed) +
                               (1000.0 * push.push_speed) / 500.0, 2.0)
        self.assertAlmostEqual(press.press_stroke, 0.004)
        self.assertEqual(press.press_cycles, 1)
        self.assertAlmostEqual(press.press_cycle_duration, math.pi / 2.0)
        self.assertAlmostEqual(knead.knead_radius, 0.025)
        self.assertEqual(knead.knead_cycles, 1)
        self.assertAlmostEqual(knead.knead_cycle_duration, 1.0)

    def test_waits_for_missing_expected_server(self):
        expected = ("technique_task_real_node", "/")
        with patch.object(CLIENT, "action_owners", side_effect=[[], [expected]]):
            with patch.object(CLIENT.rclpy, "spin_once") as spin:
                CLIENT.require_endpoint(object(), "/massage_task/execute_technique_task",
                                        expected, timeout=1.0)
                spin.assert_called_once()

    def test_rejects_duplicate_or_foreign_server_without_waiting(self):
        expected = ("technique_task_real_node", "/")
        for owners in ([expected, expected], [("unknown", "/")]):
            with self.subTest(owners=owners):
                with patch.object(CLIENT, "action_owners", return_value=owners):
                    with patch.object(CLIENT.rclpy, "spin_once") as spin:
                        with self.assertRaisesRegex(RuntimeError, "端点不唯一或来源错误"):
                            CLIENT.require_endpoint(object(), "task", expected)
                        spin.assert_not_called()

    def test_missing_server_times_out_without_goal(self):
        with patch.object(CLIENT, "action_owners", return_value=[]):
            with patch.object(CLIENT.rclpy, "spin_once") as spin:
                with self.assertRaisesRegex(RuntimeError, "端点发现超时"):
                    CLIENT.require_endpoint(object(), "task", ("expected", "/"), timeout=0.0)
                spin.assert_not_called()


if __name__ == "__main__":
    unittest.main()
