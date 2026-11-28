"""Evaluate launch composition without executing nodes or contacting hardware."""
import importlib.util
import math
from pathlib import Path
import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch_ros.utilities import evaluate_parameters
from launch_ros.actions import Node
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

spec = importlib.util.spec_from_file_location(
    "contact_launch", Path(__file__).parents[1] / "launch/massage_task_real.launch.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class ContactFeedbackLaunchTest(unittest.TestCase):
    def test_online_damping_opt_in_reaches_driver_without_starting_nodes(self):
        keys = ("native_force_online_damping_enabled",
                "native_force_damping_request_max_age_s",
                "native_force_damping_operation_timeout_s")
        entries = {}
        for name in ("real", "real_ptp_system"):
            entry_spec = importlib.util.spec_from_file_location(
                name, Path(__file__).parents[1] / "launch" / (name + ".launch.py"))
            entry = importlib.util.module_from_spec(entry_spec)
            entry_spec.loader.exec_module(entry)
            entries[name] = entry
        for values in (("false", "0.2", "0.2"), ("true", "0.15", "0.12")):
            context = LaunchContext()
            for action in entries["real_ptp_system"].generate_launch_description().entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(context)
            self.assertEqual(tuple(context.launch_configurations[k] for k in keys),
                             ("false", "0.2", "0.2"))
            context.launch_configurations.update(dict(zip(keys, values)))
            include = entries["real_ptp_system"]._launch_setup(context)[0]
            forwarded = {k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
                         for k, v in include.launch_arguments}
            self.assertEqual(tuple(forwarded[k] for k in keys), values)
            driver_context = LaunchContext()
            entities = entries["real"].generate_launch_description().entities
            for action in entities:
                if isinstance(action, DeclareLaunchArgument):
                    action.execute(driver_context)
            driver_context.launch_configurations.update(forwarded)
            driver = next(n for n in entities
                          if isinstance(n, Node) and n.node_executable == "jaka_driver")
            params = self.parameters(driver_context, driver)
            self.assertEqual(tuple(params[k] for k in keys),
                             (values[0] == "true", float(values[1]), float(values[2])))

    def test_real_launch_defaults_have_no_contact_point(self):
        for filename in ("massage_task_real.launch.py", "massage_task.launch.py",
                         "r10_precontact_real.launch.py", "real_contact_force_hold.launch.py"):
            with self.subTest(filename=filename):
                launch_spec = importlib.util.spec_from_file_location(
                    "entry_launch", Path(__file__).parents[1] / "launch" / filename)
                entry = importlib.util.module_from_spec(launch_spec)
                launch_spec.loader.exec_module(entry)
                context = LaunchContext()
                entities = entry.generate_launch_description().entities
                for action in entities:
                    if isinstance(action, DeclareLaunchArgument):
                        action.execute(context)
                for axis in ("contact_x", "contact_y", "contact_z"):
                    self.assertTrue(math.isnan(float(context.launch_configurations[axis])))
                if filename == "massage_task.launch.py":
                    real = [action for action in entities
                            if isinstance(action, IncludeLaunchDescription)][1]
                    arguments = dict(real.launch_arguments)
                    for axis in ("contact_x", "contact_y", "contact_z"):
                        self.assertTrue(math.isnan(float(perform_substitutions(
                            context, normalize_to_list_of_substitutions(arguments[axis])))))

    def test_task_parameters_preserve_undefined_and_explicit_coordinates(self):
        context, nodes = self.assemble()
        parameters = self.parameters(context, nodes[-1])
        for axis in ("contact_x", "contact_y", "contact_z"):
            self.assertTrue(math.isnan(parameters[axis]))
        context, nodes = self.assemble(contact_x="0.0", contact_y="0.0", contact_z="0.3")
        parameters = self.parameters(context, nodes[-1])
        self.assertEqual([parameters[axis] for axis in ("contact_x", "contact_y", "contact_z")],
                         [0.0, 0.0, 0.3])

    def assemble(self, **overrides):
        context = LaunchContext()
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        context.launch_configurations.update(overrides)
        return context, module.launch_setup(context)

    def executable(self, context, node):
        return node.node_executable

    def parameters(self, context, node):
        result = {}
        for value in evaluate_parameters(context, node._Node__parameters):
            if isinstance(value, dict):
                result.update(value)
        return result

    def test_retired_contact_mode_rejected_before_composition(self):
        for mode in ("compliant_contact", "typo"):
            with self.subTest(mode=mode), self.assertRaises(ValueError):
                self.assemble(execution_mode=mode)

    def test_air_and_plan_only_do_not_start_contact_pipeline(self):
        for mode in ("free_space", "plan_only"):
            context, nodes = self.assemble(execution_mode=mode)
            self.assertEqual([self.executable(context, node) for node in nodes],
                             ["massage_task_real_demo"])

    def test_position_entry_exposes_no_retired_force_parameters(self):
        context, nodes = self.assemble()
        parameters = self.parameters(context, nodes[0])
        self.assertFalse(any(name.startswith("native_force_") for name in parameters))
        self.assertNotIn("zero_ft_service", parameters)
        self.assertNotIn("contact_wrench_topic", parameters)


if __name__ == "__main__":
    unittest.main()
