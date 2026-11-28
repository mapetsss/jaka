import importlib.util
from pathlib import Path
import unittest
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument


spec = importlib.util.spec_from_file_location(
    "air_launch", Path(__file__).parents[1] / "launch/massage_air_real.launch.py")
air = importlib.util.module_from_spec(spec)
spec.loader.exec_module(air)


class PushProfileTest(unittest.TestCase):
    def arguments(self, **overrides):
        context = LaunchContext()
        for action in air.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        context.launch_configurations.update(overrides)
        return dict(air.launch_setup(context)[-1].launch_arguments)

    def test_repeated_push_and_existing_profiles(self):
        args = self.arguments(technique="push")
        self.assertEqual(args["use_massage_head"], "true")
        self.assertEqual(args["push_repetitions"], "3")
        self.assertEqual(args["return_to_standby"], "true")
        self.assertEqual(args["execute"], "false")
        self.assertAlmostEqual(float(args["push_speed"]), 0.1127016653792583)
        for technique in ("press", "knead"):
            args = self.arguments(technique=technique)
            self.assertEqual(args["use_massage_head"], "true")
            self.assertEqual(args[technique + "_cycles"], "10")
            self.assertNotIn("return_to_standby", args)
        for cycles in (1, 5, 20):
            args = self.arguments(technique="push", cycles=str(cycles))
            self.assertEqual(args["push_repetitions"], str(cycles))
            self.assertEqual(args["return_to_standby"], "true")
        for cycles in (0, 21):
            with self.assertRaises(ValueError):
                self.arguments(technique="push", cycles=str(cycles))

    def test_bare_flange_requires_explicit_override(self):
        args = self.arguments(
            technique="press", use_massage_head="false")
        self.assertEqual(args["use_massage_head"], "false")
        with self.assertRaises(ValueError):
            self.arguments(technique="press", use_massage_head="invalid")

    def test_minimum_rate_includes_acceleration_over_full_stroke_range(self):
        for length in (200, 300, 400, 500):
            speed, duration = air.push_speed(length, 30, 500)
            self.assertAlmostEqual(length / speed + speed / 500, 2.0)
            self.assertEqual(duration, 2.0)
            self.assertLessEqual(speed, 500)
            self.assertGreater(speed, length / duration)

    def test_transfer_parameters_respect_real_entry_limits(self):
        args = self.arguments(technique="push")
        self.assertEqual(float(args["free_space_velocity_scale"]), 1.0)
        self.assertEqual(float(args["free_space_acceleration_scale"]), 0.6)
        for technique in ("push", "press", "knead"):
            for travel in (15, 20, 25, 30, 50):
                args = self.arguments(technique=technique, travel_speed=str(travel))
                self.assertLessEqual(float(args["native_ptp_max_speed"]), 1.0)
                self.assertEqual(float(args["native_ptp_max_acceleration"]), 0.6)
            if technique != "push":
                args = self.arguments(technique=technique)
                self.assertEqual(float(args["free_space_velocity_scale"]), 1.0)
                self.assertEqual(float(args["free_space_acceleration_scale"]), 0.6)
        for scale in ("0", "1.1", "nan"):
            with self.assertRaises(ValueError):
                self.arguments(technique="push", travel_acceleration_scale=scale)

    def test_impossible_rate_and_invalid_inputs_are_rejected(self):
        for args in ((500, 60, 500), (200, 60, 500), (80, 30, 500),
                     (501, 30, 500), (200, 0, 500), (200, 30, float("nan"))):
            with self.assertRaises(ValueError):
                air.push_speed(*args)


if __name__ == "__main__":
    unittest.main()
