"""SDK-free CLI contracts; middleware calls are replaced before any execution."""
import builtins
import contextlib
import importlib.util
import io
import json
import pathlib
import signal
import subprocess
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch


ROOT = pathlib.Path(__file__).resolve().parents[1]
MODULE = ROOT / 'scripts/force_sensor_client.py'
OPERATIONS = ('check_force_sensor', 'zero_force_sensor')
STATUS = {
    'operation': 'get_ft_sensor_status', 'error_code': 0, 'message': 'read complete',
    'sensor_mode': 1,
    'original': {'data_type': 2, 'wrench': [1.0, -2.0, 3.0, .1, -.2, .3],
                 'status': 0, 'errorCode': 0},
    'compensated': {'data_type': 3, 'wrench': [.1, -.2, .3, .01, -.02, .03],
                    'status': 0, 'errorCode': 0},
    'health_known': False, 'health_state': 'UNKNOWN', 'healthy': None,
    'health_policy': {'healthy_status_codes': [], 'require_zero_error': True},
    'owner': 'Configuration',
}


class FakeMiddleware:
    """Only the external ROS boundary is fake; output and control flow stay real."""

    def __init__(self, response=None, *, ready=True, complete=True,
                 interrupt_at=None, failure_at=None):
        self.response = response
        self.ready = ready
        self.complete = complete
        self.interrupt_at = interrupt_at
        self.failure_at = failure_at
        self.events = []
        self.requests = []
        self.service = None
        self.now = 0.0
        self.future = SimpleNamespace(done=self.done, result=self.result)
        self.client = SimpleNamespace(wait_for_service=self.wait_for_service,
                                      call_async=self.call_async)
        self.node = SimpleNamespace(create_client=self.create_client,
                                    destroy_client=lambda _client: self.events.append('destroy_client'),
                                    destroy_node=lambda: self.events.append('destroy_node'))
        rclpy = ModuleType('rclpy')
        rclpy.init = lambda **kwargs: self.events.append('init')
        rclpy.create_node = lambda _name: self.node
        rclpy.spin_once = self.spin_once
        rclpy.shutdown = lambda: self.events.append('shutdown')
        signals = ModuleType('rclpy.signals')
        signals.SignalHandlerOptions = SimpleNamespace(NO=0)
        std_srvs = ModuleType('std_srvs')
        srv = ModuleType('std_srvs.srv')
        srv.Trigger = SimpleNamespace(Request=SimpleNamespace)
        self.modules = {'rclpy': rclpy, 'rclpy.signals': signals,
                        'std_srvs': std_srvs, 'std_srvs.srv': srv}

    def interrupt(self, at):
        if self.interrupt_at == at:
            signal.getsignal(signal.SIGINT)(signal.SIGINT, None)

    def create_client(self, _service_type, service):
        self.service = service
        return self.client

    def wait_for_service(self, *, timeout_sec):
        self.now += timeout_sec
        self.interrupt('discovery')
        return self.ready

    def call_async(self, request):
        self.requests.append(vars(request))
        self.interrupt('dispatch')
        if self.failure_at == 'dispatch':
            raise RuntimeError('send failure after possible dispatch')
        return self.future

    def done(self):
        return self.complete

    def result(self):
        if self.failure_at == 'result':
            raise RuntimeError('reply unavailable')
        return self.response

    def spin_once(self, _node, *, timeout_sec):
        self.now += timeout_sec
        self.interrupt('response')


class ForceSensorCliTest(unittest.TestCase):
    def load_client(self):
        self.assertTrue(MODULE.is_file(), 'force-sensor client is not implemented')
        spec = importlib.util.spec_from_file_location('force_sensor_client_under_test', MODULE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def execute(self, operation, middleware):
        client = self.load_client()
        output, errors = io.StringIO(), io.StringIO()
        with patch.dict(sys.modules, middleware.modules), \
                patch.object(client.time, 'monotonic', side_effect=lambda: middleware.now), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
            code = client.main(operation, [])
        lines = output.getvalue().splitlines()
        self.assertEqual(len(lines), 1, 'each call must print one authoritative result')
        return code, json.loads(lines[0]), errors.getvalue()

    def test_zero_inputs_and_help_never_import_ros(self):
        original = builtins.__import__

        def guard(name, *args, **kwargs):
            if name.split('.')[0] in ('rclpy', 'std_srvs'):
                raise AssertionError('Parser imported ROS: ' + name)
            return original(name, *args, **kwargs)

        with patch('builtins.__import__', side_effect=guard):
            client = self.load_client()
            for operation in OPERATIONS:
                self.assertEqual(client.payload(operation, []), {})
                with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(SystemExit) as raised:
                    client.main(operation, ['--help'])
                self.assertEqual(raised.exception.code, 0)

    def test_rejects_all_extra_inputs_and_help_abbreviation(self):
        client = self.load_client()
        for operation in OPERATIONS:
            for args in (['0'], ['--h'], ['--timeout-s', '5'], ['--sensor-id', '0'],
                         ['--ros-args'], ['--enable']):
                with self.subTest(operation=operation, args=args), \
                        contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as raised:
                    client.payload(operation, args)
                self.assertEqual(raised.exception.code, 2)

    def test_installed_entry_shapes_support_help_without_ros(self):
        for operation in OPERATIONS:
            script = ROOT / 'scripts' / (operation + '.py')
            self.assertTrue(script.is_file(), f'{operation} entry is not implemented')
            for args, expected in ((['--help'], 0), (['--h'], 2), (['5'], 2)):
                result = subprocess.run([sys.executable, '-I', str(script), *args],
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, expected, result.stderr)
                self.assertNotIn('ModuleNotFoundError', result.stderr)

    def test_successful_check_keeps_unknown_health_and_measured_values(self):
        middleware = FakeMiddleware(SimpleNamespace(success=True, message=json.dumps(STATUS)))
        code, document, errors = self.execute('check_force_sensor', middleware)
        self.assertEqual(code, 0)
        self.assertEqual(document, {**STATUS, 'operation': 'check_force_sensor', 'success': True})
        self.assertEqual(middleware.service, '/jaka_driver/get_ft_sensor_status')
        self.assertEqual(middleware.requests, [{}])
        self.assertEqual(errors, '')
        self.assertEqual(middleware.events, ['init', 'destroy_client', 'destroy_node', 'shutdown'])

    def test_driver_rejection_cannot_become_a_success(self):
        details = {'error': 'BUSY', 'success': True,
                   'health_known': True, 'health_state': 'UNHEALTHY', 'healthy': False}
        middleware = FakeMiddleware(SimpleNamespace(success=False, message=json.dumps(details)))
        code, document, _ = self.execute('check_force_sensor', middleware)
        self.assertEqual(code, 1)
        self.assertEqual(document, {**details, 'operation': 'check_force_sensor', 'success': False})

    def test_zero_prints_actual_before_and_after_without_inventing_zero(self):
        details = {'operation': 'zero_ft_sensor', 'before': STATUS,
                   'after': {**STATUS, 'original': None}, 'zero_attempted': True,
                   'zero_return_code': 0, 'calibration_epoch': 1, 'baseline_changed': True,
                   'reader_instance_id_before': 'sensor', 'reader_instance_id_after': 'sensor/1',
                   'task_node_restart_required': True}
        middleware = FakeMiddleware(SimpleNamespace(success=True, message=json.dumps(details)))
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 0)
        self.assertEqual(document, {**details, 'operation': 'zero_force_sensor', 'success': True})
        self.assertEqual(middleware.service, '/jaka_driver/zero_ft_sensor')
        self.assertEqual(middleware.requests, [{}])
        self.assertEqual(errors, '')

    def test_bad_json_and_non_object_replies_do_not_report_success(self):
        for message in ('not-json', 'null', '[]', '{"residual":NaN}',
                        '{"residual":1e309}', '{"residual":-1e309}',
                        '{"original":{"wrench":[1e309,0,0,0,0,0]}}',
                        '{"after":{"compensated":{"wrench":[0,-1e309,0,0,0,0]}}}'):
            with self.subTest(message=message):
                middleware = FakeMiddleware(SimpleNamespace(success=True, message=message))
                code, document, errors = self.execute('zero_force_sensor', middleware)
                self.assertEqual(code, 1)
                self.assertFalse(document['success'])
                self.assertTrue(document['response_success'])
                self.assertEqual(document['response_message'], message)
                self.assertIn('校零结果未知', errors)
                self.assertEqual(middleware.requests, [{}])

    def test_response_timeout_does_not_resubmit_zero(self):
        middleware = FakeMiddleware(complete=False)
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 2)
        self.assertFalse(document['success'])
        self.assertTrue(document['request_dispatched'])
        self.assertEqual(middleware.requests, [{}])
        self.assertIn('校零结果未知', errors)
        self.assertNotIn('未执行', errors)
        self.assertLessEqual(middleware.now, 5.2)

    def test_interrupt_after_dispatch_does_not_resubmit_or_claim_cancellation(self):
        middleware = FakeMiddleware(complete=False, interrupt_at='response')
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 130)
        self.assertFalse(document['success'])
        self.assertTrue(document['request_dispatched'])
        self.assertEqual(middleware.requests, [{}])
        self.assertIn('校零结果未知', errors)
        self.assertNotIn('已取消', errors)

    def test_discovery_timeout_keeps_request_unsubmitted(self):
        middleware = FakeMiddleware(ready=False)
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 2)
        self.assertFalse(document['success'])
        self.assertFalse(document['request_dispatched'])
        self.assertEqual(middleware.requests, [])
        self.assertIn('未提交校零请求', errors)
        self.assertNotIn('校零结果未知', errors)
        self.assertLessEqual(middleware.now, 5.2)

    def test_interrupt_before_dispatch_keeps_request_unsubmitted(self):
        middleware = FakeMiddleware(interrupt_at='discovery')
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 130)
        self.assertFalse(document['request_dispatched'])
        self.assertEqual(middleware.requests, [])
        self.assertIn('未提交校零请求', errors)
        self.assertNotIn('校零结果未知', errors)

    def test_ros_import_failure_confirms_zero_was_not_submitted(self):
        client = self.load_client()
        original = builtins.__import__

        def missing_ros(name, *args, **kwargs):
            if name == 'rclpy':
                raise ImportError('rclpy unavailable')
            return original(name, *args, **kwargs)

        output, errors = io.StringIO(), io.StringIO()
        with patch('builtins.__import__', side_effect=missing_ros), \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(errors):
            self.assertEqual(client.main('zero_force_sensor', []), 1)
        document = json.loads(output.getvalue())
        self.assertFalse(document['success'])
        self.assertFalse(document['request_dispatched'])
        self.assertIn('未提交校零请求', errors.getvalue())
        self.assertNotIn('校零结果未知', errors.getvalue())

    def test_valid_finite_exponents_keep_driver_fields_and_success(self):
        message = '{"original":{"wrench":[1e308,-1e308,0,0,0,0]},"health_state":"UNKNOWN"}'
        middleware = FakeMiddleware(SimpleNamespace(success=True, message=message))
        code, document, errors = self.execute('check_force_sensor', middleware)
        self.assertEqual(code, 0)
        self.assertEqual(document, {'operation': 'check_force_sensor', 'success': True,
                                   'original': {'wrench': [1e308, -1e308, 0, 0, 0, 0]},
                                   'health_state': 'UNKNOWN'})
        self.assertEqual(errors, '')

    def test_send_and_response_exceptions_have_unknown_zero_result(self):
        for failure_at in ('dispatch', 'result'):
            with self.subTest(failure_at=failure_at):
                middleware = FakeMiddleware(failure_at=failure_at)
                code, document, errors = self.execute('zero_force_sensor', middleware)
                self.assertEqual(code, 1)
                self.assertFalse(document['success'])
                self.assertTrue(document['request_dispatched'])
                self.assertEqual(middleware.requests, [{}])
                self.assertIn('校零结果未知', errors)

    def test_missing_response_does_not_report_success(self):
        middleware = FakeMiddleware(response=None)
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 1)
        self.assertFalse(document['success'])
        self.assertIn('校零结果未知', errors)
        self.assertEqual(middleware.requests, [{}])

    def test_cleanup_error_does_not_replace_received_result_or_dispatch_state(self):
        middleware = FakeMiddleware(SimpleNamespace(success=True, message=json.dumps(STATUS)))

        def failed_cleanup():
            raise RuntimeError('context was already shut down')

        middleware.node.destroy_node = failed_cleanup
        code, document, errors = self.execute('zero_force_sensor', middleware)
        self.assertEqual(code, 0)
        self.assertTrue(document['success'])
        self.assertEqual(middleware.requests, [{}])
        self.assertEqual(middleware.events[-1], 'shutdown')
        self.assertIn('context was already shut down', errors)
        self.assertNotIn('校零结果未知', errors)


if __name__ == '__main__':
    unittest.main()
