"""Verify simulator selection without starting processes or using hardware."""
import importlib.util
import os
from pathlib import Path
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from launch import LaunchContext, LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

ROOT = Path(__file__).resolve().parents[3]
LAUNCH = ROOT / "src/massage_bringup/launch"


def load(name):
    spec = importlib.util.spec_from_file_location(name, LAUNCH / (name + ".launch.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def assemble(name):
    module = load(name)
    context = LaunchContext()
    actions = module.generate_launch_description().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return module, context, actions


class MujocoBackendLaunchTest(unittest.TestCase):
    def expand_node_environments(self, entry, inherited_domain, **arguments):
        """Traverse the real launch graph while preventing every Node execution."""
        records = []

        def capture(node, context):
            executable = perform_substitutions(
                context, normalize_to_list_of_substitutions(node.node_executable))
            records.append((executable, context.environment.get('ROS_DOMAIN_ID'),
                            context.environment.get('ROS_LOCALHOST_ONLY')))
            return []

        with patch.dict(os.environ, ROS_DOMAIN_ID=inherited_domain, ROS_LOCALHOST_ONLY='0'):
            service = LaunchService()
            service.include_launch_description(LaunchDescription([
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(str(LAUNCH / (entry + '.launch.py'))),
                    launch_arguments={'startup_delay': '0.001', 'use_rviz': 'true',
                                      'use_mujoco_viewer': 'false', **arguments}.items()),
            ]))
            with patch.object(Node, 'execute', capture):
                result = service.run()
        return result, records

    def test_push_entries_put_every_node_in_the_selected_simulation_domain(self):
        for entry, client in (('push_trajectory_sim', 'push_trajectory_sim'),
                              ('push_pose_tuner_sim', 'push_pose_tuner')):
            for inherited in ('66', '80'):
                for arguments, expected in (({}, '71'), ({'simulation_domain_id': '83'}, '83')):
                    with self.subTest(entry=entry, inherited=inherited, expected=expected):
                        result, records = self.expand_node_environments(entry, inherited, **arguments)
                        self.assertEqual(result, 0)
                        self.assertTrue({'mujoco_node', 'move_group', client, 'rviz2'}.issubset(
                            {name for name, _, _ in records}), records)
                        self.assertFalse({'servo_node_main', 'cartesian_jog_bridge', 'cartesian_jog_keyboard'} &
                                         {name for name, _, _ in records}, records)
                        self.assertEqual({(domain, local) for _, domain, local in records},
                                         {(expected, '1')}, records)

    def test_external_simulation_push_client_does_not_inherit_hardware_domain(self):
        result, records = self.expand_node_environments(
            'push_trajectory_sim', '66', start_simulation='false', simulation_domain_id='83')
        self.assertEqual(result, 0)
        self.assertEqual(records, [('push_trajectory_sim', '83', '1')])

    def test_push_entries_reject_invalid_domains_before_any_node(self):
        for entry in ('push_trajectory_sim', 'push_pose_tuner_sim'):
            for domain in ('0', '66', '-1', '233', 'invalid'):
                with self.subTest(entry=entry, domain=domain):
                    result, records = self.expand_node_environments(
                        entry, '80', simulation_domain_id=domain)
                    self.assertNotEqual(result, 0)
                    self.assertEqual(records, [])

    def test_simulator_rejects_hardware_domain(self):
        module, context, _ = assemble("mujoco_sim")
        self.assertEqual(context.launch_configurations["simulation_domain_id"], "71")
        self.assertEqual(module.validate_simulation_domain(context), [])
        for domain in ("0", "66", "-1", "233", "invalid"):
            context.launch_configurations["simulation_domain_id"] = domain
            with self.assertRaises((ValueError, RuntimeError)):
                module.validate_simulation_domain(context)

    def test_common_and_ft_entries_select_headless_mujoco(self):
        for name in ("sim", "ft_sensor_sim"):
            _, context, actions = assemble(name)
            includes = [a for a in actions if isinstance(a, IncludeLaunchDescription)]
            self.assertEqual(len(includes), 1)
            include = includes[0]
            include.launch_description_source.get_launch_description(context)
            location = include.launch_description_source.location
            self.assertTrue(location.endswith("/mujoco_sim.launch.py"), location)
            args = {k: perform_substitutions(context, normalize_to_list_of_substitutions(v))
                    for k, v in include.launch_arguments}
            for flag in ("use_mujoco_viewer",
                         "use_prone_mannequin"):
                self.assertEqual(args[flag], "false")
            if name == "sim":
                context.launch_configurations["allow_trajectory_execution"] = "false"
                args = dict(include.launch_arguments)
                self.assertEqual(perform_substitutions(
                    context, normalize_to_list_of_substitutions(args["allow_trajectory_execution"])), "false")

    def test_retired_contact_mode_rejected_before_start(self):
        module, context, _ = assemble("massage_task_sim")
        for mode in ("plan_only", "free_space"):
            context.launch_configurations["execution_mode"] = mode
            self.assertEqual(module.validate_mode(context), [])
        for mode in ("compliant_contact", "typo"):
            context.launch_configurations["execution_mode"] = mode
            with self.assertRaises(RuntimeError):
                module.validate_mode(context)

    def test_position_task_launch_has_no_synthetic_force_controls(self):
        _, context, _ = assemble("massage_task_sim")
        for name in ("simulated_contact_force_z", "simulated_contact_ramp_duration",
                     "target_normal_force", "maximum_joint_displacement",
                     "maximum_linear_displacement"):
            self.assertNotIn(name, context.launch_configurations)

    def test_no_simulator_dependencies_or_plugins_remain(self):
        forbidden = ("gazebo", "ign_ros", "ros_gz", "ignition")
        for path in (ROOT / "src").glob("*/package.xml"):
            tree = ET.parse(path)
            for element in tree.iter():
                if "depend" in element.tag or element.tag == "export":
                    text = ET.tostring(element, encoding="unicode").lower()
                    self.assertFalse(any(word in text for word in forbidden), str(path))
        for path in (ROOT / "src").rglob("*.urdf"):
            if path.is_file():
                tree = ET.parse(path)
                self.assertEqual(tree.findall(".//gazebo"), [], str(path))
        self.assertEqual(list((ROOT / "src").glob("*/launch/*gazebo*.py")), [])


if __name__ == "__main__":
    unittest.main()
