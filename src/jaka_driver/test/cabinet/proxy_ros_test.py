"""ROS -> SDK-free TCP cabinet substitute; never starts the production driver."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
import rclpy
from rclpy.action import ActionClient
from massage_msgs.action import ExecutePointTable
from massage_msgs.msg import CartesianTablePoint
from massage_msgs.srv import NativeForceControl, GetRapidRate

PROXY, SERVER = map(lambda value: Path(value).resolve(), sys.argv[1:3])
del sys.argv[1:3]
for binary in (SERVER, PROXY):
    metadata = subprocess.check_output(['readelf', '-d', str(binary)], text=True)
    if 'libjakaAPI' in metadata or 'libjaka_api' in metadata:
        raise RuntimeError('test refuses any server linked to the manufacturer SDK')
if not os.environ.get('JAKA_TEST_DOMAIN_ID') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise RuntimeError('isolated localhost ROS domain required')


class ProxyTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(dir=Path.cwd())
        self.root = Path(self.tmp.name)
        probe = socket.socket(); probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]; probe.close()
        profile = dict(maximum_wrench=[5, 5, 13, 1, 1, 1], maximum_sensor_wrench=[5, 5, 13, 1, 1, 1], maximum_displacement_mm=20,
                       maximum_reference_lead_mm=1, endpoint_timeout_s=.2, feedback_timeout_s=.15,
                       target_force_n=1, native_force_sign=-1, damping=50, compliance_speed_mm_s=1, approach_speed_mm_s=1)
        config = self.root/'config.json'
        config.write_text(json.dumps({key: profile for key in ('press', 'push', 'knead', 'preparation')}))
        self.server = subprocess.Popen([str(SERVER), str(config), 'mock', str(port), str(self.root)],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        time.sleep(.05)
        self.proxy = subprocess.Popen([str(PROXY), '--ros-args', '-p', 'cabinet_host:=127.0.0.1',
                                       '-p', f'cabinet_port:={port}'], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        rclpy.init()
        self.node = rclpy.create_node('cabinet_proxy_test')
        self.state = self.node.create_client(NativeForceControl, '/jaka_driver/native_force_control')
        self.assertTrue(self.state.wait_for_service(timeout_sec=5))
        self.client = ActionClient(self.node, ExecutePointTable, '/jaka_driver/execute_point_table')
        self.assertTrue(self.client.wait_for_server(timeout_sec=5))

    def tearDown(self):
        self.client.destroy(); self.node.destroy_node(); rclpy.shutdown()
        for process in (self.proxy, self.server):
            process.terminate()
            try: process.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill(); process.communicate()
        self.tmp.cleanup()

    def wait(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        self.assertTrue(future.done())
        return future.result()

    def goal(self, count=8):
        goal = ExecutePointTable.Goal()
        goal.task_id = 'a'*32; goal.technique = 'press'; goal.tool_id = 1
        goal.translation_tolerance_mm = .1; goal.rotation_tolerance_rad = .01
        for i in range(count):
            point = CartesianTablePoint()
            point.stage = 'PRESS_RETURN'; point.cycle = 1
            point.stage_end = point.cycle_end = i == count-1
            goal.points.append(point)
        return goal

    def test_state_and_complete_table_preserve_evidence(self):
        request = NativeForceControl.Request(); request.command = request.STATE
        before = time.monotonic_ns()
        state = self.wait(self.state.call_async(request))
        self.assertTrue(state.success)
        self.assertEqual(state.read_batch.feedback_source, 'cabinet_sdk_proxy')
        self.assertGreater(state.read_batch.start_monotonic_ns, before)
        self.assertLessEqual(state.read_batch.end_monotonic_ns, time.monotonic_ns())
        self.assertTrue(state.control_released)
        handle = self.wait(self.client.send_goal_async(self.goal()))
        self.assertTrue(handle.accepted)
        value = self.wait(handle.get_result_async()).result
        self.assertTrue(value.success, value.message)
        self.assertEqual(value.completed_cycles, 1)
        self.assertTrue(value.stop_confirmed and value.force_disabled and value.configuration_restored)
        self.assertTrue(value.control_released)

    def test_rejected_read_does_not_disconnect_or_cancel_active_task(self):
        handle = self.wait(self.client.send_goal_async(self.goal(150)))
        self.assertTrue(handle.accepted)
        request = NativeForceControl.Request(); request.command = request.STATE
        until = time.monotonic() + 2
        while not self.wait(self.state.call_async(request)).motion_active:
            self.assertLess(time.monotonic(), until)
        rapid = self.node.create_client(GetRapidRate, '/jaka_driver/get_rapid_rate')
        self.assertTrue(rapid.wait_for_service(timeout_sec=2))
        rejected = self.wait(rapid.call_async(GetRapidRate.Request()))
        self.assertFalse(rejected.success)
        self.assertTrue(self.wait(self.state.call_async(request)).success)
        value = self.wait(handle.get_result_async()).result
        self.assertTrue(value.success, value.message)
        self.node.destroy_client(rapid)

    def test_directed_cancel_does_not_report_completed_cycle(self):
        handle = self.wait(self.client.send_goal_async(self.goal(150)))
        self.assertTrue(handle.accepted)
        self.wait(handle.cancel_goal_async())
        value = self.wait(handle.get_result_async()).result
        self.assertFalse(value.success)
        self.assertEqual(value.completed_cycles, 0)
        # A pre-start cancellation has no submission; post-start has stop evidence.
        self.assertLess(value.submitted_points, 150)


if __name__ == '__main__':
    unittest.main()
