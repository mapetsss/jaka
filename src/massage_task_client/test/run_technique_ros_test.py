#!/usr/bin/env python3
"""CLI transport tests against a localhost fake action server; no driver or SDK."""
import os
import signal
import subprocess
import sys
import threading
import time
import unittest
import uuid
import importlib.util
import tempfile
import io
from contextlib import redirect_stdout
from unittest import mock

if os.environ.get("ROS_DOMAIN_ID") in (None, "0", "66") or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
    raise RuntimeError("An isolated localhost test domain is required")

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from massage_msgs.action import RunCurrentTechnique

SCRIPT = sys.argv[1]


class TechniqueRosTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.state = tempfile.TemporaryDirectory()
        cls.environment = os.environ.copy()
        cls.environment["XDG_STATE_HOME"] = cls.state.name
        rclpy.init(args=[])
        cls.node = rclpy.create_node("offline_technique_cli_" + uuid.uuid4().hex[:10])
        cls.mode = "success"
        cls.started = threading.Event()
        cls.cancel_seen = threading.Event()
        cls.release = threading.Event()
        cls.request = None

        def execute(handle):
            cls.request = handle.request
            feedback = RunCurrentTechnique.Feedback()
            feedback.stage = "offline_running"
            handle.publish_feedback(feedback)
            cls.started.set()
            result = RunCurrentTechnique.Result()
            result.requested_duration_s = handle.request.parameters.run_duration_s
            if cls.mode == "cancel":
                limit = time.monotonic() + 10
                while not handle.is_cancel_requested and not cls.release.is_set() and time.monotonic() < limit:
                    time.sleep(.005)
                result.success = False
                result.recovery_required = True
                result.control_kind = 1
                result.position_guard_id = "offline_guard"
                handle.canceled()
            else:
                result.success = True
                result.recovery_required = cls.mode == "recovery"
                result.completed_cycles = 3
                handle.succeed()
            return result

        def cancel(_handle):
            cls.cancel_seen.set()
            return CancelResponse.ACCEPT

        cls.server = ActionServer(cls.node, RunCurrentTechnique, "/massage_task/run_current_technique",
                                  execute_callback=execute, cancel_callback=cancel,
                                  goal_callback=lambda _goal: GoalResponse.REJECT if cls.mode == "reject" else GoalResponse.ACCEPT)
        cls.executor = MultiThreadedExecutor(num_threads=3)
        cls.executor.add_node(cls.node)
        cls.worker = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.worker.start()

    @classmethod
    def tearDownClass(cls):
        cls.release.set()
        cls.executor.shutdown(timeout_sec=3)
        cls.worker.join(timeout=3)
        cls.server.destroy()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.state.cleanup()

    def setUp(self):
        type(self).mode = "success"
        self.started.clear()
        self.cancel_seen.clear()
        self.release.clear()

    def command(self):
        return [sys.executable, SCRIPT, "press", "--frequency-per-min", "6",
                "--duration-s", "35", "--force-n", "1.25"]

    def test_live_cli_sends_only_cadence_parameters_and_prints_feedback(self):
        out = subprocess.run(self.command(), env=self.environment, text=True, capture_output=True, timeout=15, check=False)
        self.assertEqual(out.returncode, 0, out.stdout + out.stderr)
        request = type(self).request
        self.assertEqual((request.parameters.frequency_per_min, request.parameters.run_duration_s), (6, 35))
        self.assertEqual(request.parameters.force_n, 1.25)
        self.assertEqual((request.parameters.cycles, request.parameters.speed_mm_s, request.parameters.press_mode), (0, 0, 0))
        self.assertIn("stage=offline_running", out.stdout)
        self.assertIn("completed_cycles=3", out.stdout)

    def test_rejection_is_reported_with_nonzero_exit(self):
        type(self).mode = "reject"
        out = subprocess.run(self.command(), env=self.environment, text=True, capture_output=True, timeout=15, check=False)
        self.assertEqual(out.returncode, 1, out.stdout + out.stderr)
        self.assertIn("Goal rejected", out.stderr)

    def test_recovery_debt_cannot_be_reported_as_successful_exit(self):
        type(self).mode = "recovery"
        out = subprocess.run(self.command(), env=self.environment, text=True, capture_output=True, timeout=15, check=False)
        self.assertEqual(out.returncode, 1, out.stdout + out.stderr)
        self.assertIn("recovery_required=True", out.stdout)

    def test_interrupt_before_submission_never_sends_a_goal(self):
        spec = importlib.util.spec_from_file_location("offline_short_cli", SCRIPT)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        data, _ = module.payload(self.command()[2:])
        for phase in ("init", "payload"):
            with self.subTest(phase=phase), mock.patch("rclpy.init") as init, \
                    mock.patch("rclpy.shutdown"), mock.patch("rclpy.create_node"), \
                    mock.patch("rclpy.action.ActionClient") as factory, \
                    mock.patch("rosidl_runtime_py.set_message.set_message_fields") as fields, \
                    redirect_stdout(io.StringIO()):
                client = factory.return_value
                client.wait_for_server.return_value = True
                future = client.send_goal_async.return_value
                future.done.return_value = True
                future.result.return_value.accepted = False
                (init if phase == "init" else fields).side_effect = lambda *a, **k: signal.raise_signal(signal.SIGINT)
                result = module.execute(data)
                self.assertEqual(result, 130)
                client.send_goal_async.assert_not_called()

    def test_ctrl_c_cancels_the_accepted_goal_and_preserves_recovery_identity(self):
        type(self).mode = "cancel"
        process = subprocess.Popen(self.command(), env=self.environment, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            self.assertTrue(self.started.wait(8), "offline server did not receive a goal")
            process.send_signal(signal.SIGINT)
            stdout, stderr = process.communicate(timeout=10)
            self.assertTrue(self.cancel_seen.is_set(), stdout + stderr)
            self.assertEqual(process.returncode, 130, stdout + stderr)
            self.assertIn("position_guard_id=offline_guard", stdout)
        finally:
            self.release.set()
            if process.poll() is None:
                process.terminate()
                process.communicate(timeout=5)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
