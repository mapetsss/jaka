"""Startup sequencing against a simulated ROS boundary; no robot calls."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch


class StartupTests(unittest.TestCase):
    def run_startup(self, power_delay=12.0, power_success=True, enable_success=True, enable_delay=0.1):
        clock = [100.0]
        sent = []
        waits = []
        class Future:
            def __init__(self, operation):
                self.operation = operation
                self.ready = clock[0] + (power_delay if operation == 'power_on' else enable_delay if operation == 'enable_robot' else 0.1)
            def done(self): return clock[0] >= self.ready
            def result(self):
                return types.SimpleNamespace(success=power_success if self.operation == 'power_on' else enable_success if self.operation == 'enable_robot' else True, message='fixture')
        class Client:
            def __init__(self, operation): self.operation = operation
            def wait_for_service(self, timeout_sec): return True
            def call_async(self, request):
                sent.append((self.operation, clock[0]))
                return Future(self.operation)
        class Node:
            def create_client(self, service_type, name): return Client(name.rsplit('/', 1)[-1])
            def destroy_client(self, client): pass
            def destroy_node(self): pass
        def spin_future(node, future, timeout_sec):
            waits.append(timeout_sec)
            deadline = clock[0] + timeout_sec
            while not future.done() and clock[0] < deadline:
                clock[0] += 0.1
        ros = types.SimpleNamespace(init=lambda:None, shutdown=lambda:None,
            create_node=lambda name:Node(),
            spin_until_future_complete=spin_future, ok=lambda:True)
        modules = {'rclpy':ros, 'std_srvs':types.ModuleType('std_srvs'),
            'std_srvs.srv':types.SimpleNamespace(Trigger=types.SimpleNamespace(Request=object))}
        spec = importlib.util.spec_from_file_location('startup_under_test', Path(__file__).resolve().parents[1] / 'real_enable_robot.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modules), patch.dict('os.environ', ROS_DOMAIN_ID='66', ROS_LOCALHOST_ONLY='0'):
            spec.loader.exec_module(module)
            def advance(seconds): clock[0] += seconds
            with patch('time.sleep', side_effect=advance):
                result = module.main()
        return result, sent, waits

    def test_delayed_power_response_is_awaited(self):
        result, sent, _ = self.run_startup()
        self.assertEqual(0, result)
        self.assertEqual(['login', 'power_on', 'enable_robot'], [op for op, _ in sent])
        self.assertGreaterEqual(sent[2][1] - sent[1][1], 13.0)
        self.assertLess(sent[2][1] - sent[1][1], 13.2)

    def test_successful_service_reply_needs_no_extra_topic_wait(self):
        result, sent, _ = self.run_startup(power_delay=0.1)
        self.assertEqual(0, result)
        self.assertEqual(['login', 'power_on', 'enable_robot'], [op for op, _ in sent])
        self.assertAlmostEqual(1.1, sent[2][1] - sent[1][1])

    def test_failed_power_never_enables(self):
        result, sent, _ = self.run_startup(power_delay=0.1, power_success=False)
        self.assertNotEqual(0, result)
        self.assertEqual(['login', 'power_on'], [op for op, _ in sent])

    def test_missing_power_reply_stops_without_enable_or_retry(self):
        result, sent, _ = self.run_startup(power_delay=30.0)
        self.assertEqual(2, result)
        self.assertEqual(['login', 'power_on'], [op for op, _ in sent])

    def test_enable_failure_is_reported_without_retry(self):
        result, sent, _ = self.run_startup(enable_success=False)
        self.assertEqual(1, result)
        self.assertEqual(['login', 'power_on', 'enable_robot'], [op for op, _ in sent])

    def test_enable_timeout_is_unknown_without_retry(self):
        result, sent, _ = self.run_startup(enable_delay=30.0)
        self.assertEqual(2, result)
        self.assertEqual(['login', 'power_on', 'enable_robot'], [op for op, _ in sent])


if __name__ == '__main__': unittest.main()
