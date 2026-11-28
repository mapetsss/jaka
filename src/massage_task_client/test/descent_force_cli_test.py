"""Offline CLI contract checks: no ROS imports or hardware discovery."""
import contextlib
import importlib.util
import io
import pathlib
import json
import signal
from types import SimpleNamespace
import subprocess
import sys
import unittest
from unittest.mock import patch, Mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'scripts/run_descend_to_force.py'
spec = importlib.util.spec_from_file_location('descent_force_cli', SCRIPT)
client = importlib.util.module_from_spec(spec)
spec.loader.exec_module(client)


class DescentForceCliTest(unittest.TestCase):
    def test_single_required_target_without_defaults_or_abbreviation(self):
        self.assertEqual(client.payload(['--target-force-n', '5']), {'target_force_n': 5.0})
        for args in ([], ['--target', '5'], ['--target-force', '5'],
                     ['--target-force-n', '5', '--speed-mm-s', '1'],
                     ['--target-force-n', '5', '--timeout-s', '10']):
            with self.subTest(args=args), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
                client.payload(args)
            self.assertEqual(raised.exception.code, 2)

    def test_force_boundaries_and_finiteness(self):
        for value in ('0', '-1', '13', '14', 'nan', 'inf', '-inf', '1e999', 'bad'):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                client.payload(['--target-force-n=' + value])
        for value in ('0.0001', '12.9999'):
            self.assertEqual(client.payload(['--target-force-n', value])['target_force_n'], float(value))

    def test_parser_never_imports_ros(self):
        import builtins
        original = builtins.__import__

        def guard(name, *args, **kwargs):
            if name.split('.')[0] in ('rclpy', 'massage_msgs', 'action_msgs', 'unique_identifier_msgs', 'rosidl_runtime_py'):
                raise AssertionError('Offline parse imported ROS: ' + name)
            return original(name, *args, **kwargs)

        with patch('builtins.__import__', side_effect=guard):
            client.payload(['--target-force-n', '5'])
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as raised:
                client.main(['--help'])
            self.assertEqual(raised.exception.code, 0)

    def test_cancel_waits_for_flat_result_without_resending_goal(self):
        # Entire middleware is replaced; this test cannot discover or contact a robot.
        result = SimpleNamespace(success=False, target_reached=False, stop_confirmed=True,
                                 recovery_required=False, actual_pose_valid=True)
        wrapped = SimpleNamespace(status=5, result=result)
        finished = Mock()
        finished.done.side_effect = [False, True]
        finished.result.return_value = wrapped
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = finished
        accepted = Mock()
        accepted.done.return_value = True
        accepted.result.return_value = handle
        action = Mock()
        feedback_payload = {'phase': 'CONTACT', 'force_n': 1.0, 'speed_mm_s': 3.0, 'travel_mm': 2.0}

        def send(goal, **kwargs):
            self.assertEqual(goal.target_force_n, 5)
            kwargs['feedback_callback'](SimpleNamespace(feedback=SimpleNamespace(**feedback_payload)))
            signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
            return accepted

        action.send_goal_async.side_effect = send
        node = Mock()
        middleware = Mock()
        middleware.create_node.return_value = node
        modules = {
            'real_technique_client': self.shared_client(),
            'real_task_session': SimpleNamespace(RealTaskSession=Mock(return_value=Mock())),
            'rclpy': middleware,
            'rclpy.action': SimpleNamespace(ActionClient=Mock(return_value=action)),
            'rclpy.signals': SimpleNamespace(SignalHandlerOptions=SimpleNamespace(NO=0)),
            'massage_msgs': SimpleNamespace(),
            'massage_msgs.action': SimpleNamespace(DescendToForce=SimpleNamespace(Goal=SimpleNamespace)),
            'unique_identifier_msgs': SimpleNamespace(),
            'unique_identifier_msgs.msg': SimpleNamespace(UUID=SimpleNamespace),
            'action_msgs': SimpleNamespace(),
            'action_msgs.srv': SimpleNamespace(CancelGoal=object),
            'rosidl_runtime_py': SimpleNamespace(),
            'rosidl_runtime_py.convert': SimpleNamespace(message_to_ordereddict=vars),
        }
        output = io.StringIO()
        with patch.dict(sys.modules, modules), contextlib.redirect_stdout(output), contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(client.execute({'target_force_n': 5}), 130)
        action.send_goal_async.assert_called_once()
        handle.cancel_goal_async.assert_called_once_with()
        node.create_client.assert_called_once_with(object, client.ENDPOINT + '/_action/cancel_goal')
        self.assertEqual(json.loads(output.getvalue().splitlines()[1]), feedback_payload)
        self.assertEqual(json.loads(output.getvalue().splitlines()[-1]), vars(result))
        middleware.spin_once.assert_called_once()
        middleware.shutdown.assert_called_once_with()

    @staticmethod
    def shared_client():
        spec = importlib.util.spec_from_file_location(
            'shared_real_client', ROOT / 'scripts/real_technique_client.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_help_and_invalid_input_work_in_isolated_python(self):
        for args, code in ((['--help'], 0), ([], 2), (['--target-force-n', '13'], 2)):
            result = subprocess.run([sys.executable, '-I', str(SCRIPT), *args], capture_output=True, text=True)
            self.assertEqual(result.returncode, code, result.stderr)
            self.assertNotIn('ModuleNotFoundError', result.stderr)


if __name__ == '__main__':
    unittest.main()
