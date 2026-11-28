"""Run only the task executable against SDK-free ROS substitutes in an isolated domain."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from massage_msgs.msg import RobotMsg
from massage_msgs.srv import NativeForceControl
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from std_srvs.srv import Trigger
import xacro
import yaml

EXECUTABLE = sys.argv.pop(1)
if (os.environ.get('JAKA_TEST_DOMAIN_ID') != os.environ.get('ROS_DOMAIN_ID')
        or not os.environ.get('JAKA_TEST_DOMAIN_ID')
        or os.environ.get('ROS_LOCALHOST_ONLY') != '1'):
    raise RuntimeError('process test requires the isolated ROS runner')


class RealTaskShutdownProcessTest(unittest.TestCase):
    def test_only_task_exits_after_responses_and_fresh_stopped_evidence(self):
        rclpy.init()
        driver = rclpy.create_node('jaka_driver_mock')
        move_group = rclpy.create_node('move_group')
        executor = SingleThreadedExecutor()
        executor.add_node(driver)
        executor.add_node(move_group)
        state = dict(idle=False, sequence=0, batch=0, receipt=0, stop_pending=False)
        host = socket.gethostname()
        boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
        publisher = driver.create_publisher(RobotMsg, '/jaka_driver/robot_states', 10)

        def safety():
            if state['stop_pending']:
                state['receipt'] = time.monotonic_ns()
                state['stop_pending'] = False
            message = RobotMsg()
            message.host_id, message.boot_id, message.reader_instance_id = host, boot, 'mock_safety'
            state['sequence'] += 1
            message.session_epoch, message.feedback_sequence = 1, state['sequence']
            message.read_start_monotonic_ns = time.monotonic_ns()
            message.read_end_monotonic_ns = message.read_start_monotonic_ns
            message.safety_valid = True
            message.power_state = message.servo_state = 1
            message.motion_state = 0 if state['idle'] else 3
            publisher.publish(message)

        def observe(request, response):
            self.assertEqual(request.command, NativeForceControl.Request.STATE)
            response.success = response.mode_valid = True
            response.control_released = state['idle']
            response.stop_move_response_monotonic_ns = state['receipt']
            batch = response.read_batch
            batch.host_id, batch.boot_id, batch.reader_instance_id = host, boot, 'mock_state'
            batch.feedback_source = 'state_sdk'
            state['batch'] += 1
            batch.batch_id = state['batch']
            batch.start_monotonic_ns = time.monotonic_ns()
            batch.end_monotonic_ns = batch.start_monotonic_ns
            batch.valid = batch.mode_valid = batch.joints_valid = batch.robot_state_valid = True
            batch.robot_idle = state['idle']
            return response

        def stop(request, response):
            state['stop_pending'] = True
            response.success = True
            response.message = 'mock stop submitted; physical stopping pending'
            return response

        def ping(request, response):
            response.success = True
            return response

        services = [driver.create_service(NativeForceControl, '/jaka_driver/native_force_control', observe),
                    driver.create_service(Trigger, '/jaka_driver/stop_move', stop),
                    driver.create_service(Trigger, '/test/driver_alive', ping),
                    move_group.create_service(Trigger, '/test/move_group_alive', ping)]
        timer = driver.create_timer(.01, safety)
        actions = [ActionServer(move_group, kind, name, execute_callback=lambda handle: None,
                                goal_callback=lambda goal: GoalResponse.REJECT)
                   for kind, name in ((MoveGroup, '/move_action'),
                                      (ExecuteTrajectory, '/execute_trajectory'))]

        def until(predicate, timeout=10):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
            self.assertTrue(predicate())

        def call(endpoint, expected_success=True):
            client = driver.create_client(Trigger, endpoint)
            until(client.service_is_ready)
            future = client.call_async(Trigger.Request())
            until(future.done)
            result = future.result()
            driver.destroy_client(client)
            self.assertEqual(result.success, expected_success, result.message)
            return result

        description = Path(get_package_share_directory('massage_description'))
        process = None
        try:
            urdf = xacro.process_file(str(description / 'urdf/jaka_s5_massage.urdf.xacro'),
                mappings={'use_rviz_sim': 'false', 'use_massage_head': 'true',
                          'initial_positions_file': str(description / 'config/initial_positions_massage_standby.yaml')}).toxml()
            parameters = {'/**': {'ros__parameters': {
                'robot_description': urdf,
                'robot_description_semantic': (description / 'config/jaka_s5_massage.srdf').read_text(),
                # Exercise actual plugin ownership, not only an empty loader.
                'robot_description_kinematics': {'jaka_s5': {
                    'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
                    'kinematics_solver_search_resolution': .005,
                    'kinematics_solver_timeout': .005}},
                'robot_state_timeout': .2}}}
            with tempfile.TemporaryDirectory(prefix='task_shutdown_test_') as directory:
                config = Path(directory) / 'parameters.yaml'
                config.write_text(yaml.safe_dump(parameters))
                with (Path(directory) / 'task.log').open('w+') as output:
                    process = subprocess.Popen([EXECUTABLE, '--ros-args', '--params-file', str(config)],
                                               stdout=output, stderr=subprocess.STDOUT)
                    # A second updated process must fail before creating Action servers,
                    # even when DDS has not yet discovered the first process.
                    until(lambda: '/massage_task/cancel_motion_flow' in {
                        name for name, _ in driver.get_service_names_and_types()})
                    duplicate = subprocess.Popen([EXECUTABLE, '--ros-args', '--params-file', str(config)],
                                                 stdout=output, stderr=subprocess.STDOUT)
                    try:
                        self.assertEqual(duplicate.wait(timeout=5), 2)
                        self.assertIsNone(process.poll())
                    finally:
                        if duplicate.poll() is None:
                            duplicate.terminate()
                            duplicate.wait(timeout=5)
                    cancel = call('/massage_task/cancel_motion_flow')
                    self.assertIn('new tasks disabled', cancel.message)
                    stop_response = call('/jaka_driver/stop_move')
                    self.assertIn('pending', stop_response.message)
                    call('/massage_task/cancel_motion_flow')
                    deadline = time.monotonic() + .3
                    while time.monotonic() < deadline:
                        executor.spin_once(timeout_sec=.01)
                        self.assertIsNone(process.poll(), 'submitted stop is not stopped evidence')
                    state['idle'] = True
                    until(lambda: process.poll() is not None)
                    output.seek(0)
                    log = output.read()
                    self.assertEqual(process.returncode, 0, log)
                    self.assertIn('REAL_TECHNIQUE_MODULES_EXIT', log)
                    self.assertNotIn('class_loader.ClassLoader', log)
                    self.assertNotIn('unloadLibrary', log)
                    self.assertTrue(rclpy.ok())
                    call('/test/driver_alive')
                    call('/test/move_group_alive')

                    # Start a new owned session after the previous task's destruction.
                    # No Goal is sent: its client closes unused admission, and normal
                    # completion review must use fresh idle evidence without stop_move.
                    identity = '1' * 32
                    parameters['/**']['ros__parameters'].update(
                        task_session_id=identity, task_endpoint='/massage_task/push')
                    config.write_text(yaml.safe_dump(parameters))
                    state['receipt'] = 0
                    process = subprocess.Popen([EXECUTABLE, '--ros-args', '--params-file', str(config)],
                                               stdout=output, stderr=subprocess.STDOUT)
                    # The shutdown-only substitute intentionally has no valid tool/TCP.
                    # Discoverable interfaces must not authorize business motion.
                    ready = call('/massage_task/session_' + identity + '/ready', False)
                    self.assertTrue(ready.message.startswith(identity + '; '))
                    self.assertIn('tool_valid=0', ready.message)
                    received = call('/massage_task/session_' + identity + '/result_received')
                    self.assertEqual(received.message, identity)
                    until(lambda: process.poll() is not None)
                    self.assertEqual(process.returncode, 0)
                    output.seek(0)
                    log = output.read()
                    self.assertNotIn('class_loader.ClassLoader', log)
                    self.assertNotIn('unloadLibrary', log)
                    self.assertEqual(state['receipt'], 0)
                    call('/test/driver_alive')
                    call('/test/move_group_alive')
        finally:
            # Only the child created by this test may be terminated on test failure.
            if process is not None and process.poll() is None:
                process.terminate()
                process.wait(timeout=10)
            for action in actions:
                action.destroy()
            driver.destroy_timer(timer)
            for service in services[:3]:
                driver.destroy_service(service)
            move_group.destroy_service(services[3])
            executor.remove_node(driver)
            executor.remove_node(move_group)
            driver.destroy_node()
            move_group.destroy_node()
            executor.shutdown()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
