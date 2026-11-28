"""Reject invalid startup input before constructing any robot backend."""
import os
import subprocess
import sys
import unittest


EXECUTABLE = sys.argv[1]
del sys.argv[1]
if (os.environ.get("JAKA_TEST_DOMAIN_ID") != os.environ.get("ROS_DOMAIN_ID")
        or not os.environ.get("JAKA_TEST_DOMAIN_ID")
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"):
    raise RuntimeError("startup test requires the isolation runner")
domain = int(os.environ["JAKA_TEST_DOMAIN_ID"])
if not 1 <= domain <= 101 or domain == 66:
    raise RuntimeError("invalid isolated startup test domain")


class RealTaskNodeStartup(unittest.TestCase):
    def rejected(self, parameter, code, message):
        result = subprocess.run(
            [EXECUTABLE, "--ros-args", "-p", parameter],
            capture_output=True, text=True, timeout=5, check=False)
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, code, output)
        self.assertIn(message, output)
        self.assertNotIn("TECHNIQUE_TASK_REAL_READY", output)
        self.assertNotIn("robot_description", output)

    def test_speed_is_rejected_before_backend_construction(self):
        self.rejected("native_ptp_max_speed:=1.1", 2, "native_ptp_max_speed")

    def test_profile_shape_error_uses_controlled_shutdown(self):
        self.rejected("press_force.surface:=[1.0, 2.0]", 3, "surface length mismatch")

    def test_orientation_speed_is_rejected_before_loading_robot_model(self):
        self.rejected("native_cartesian_orientation_speed_rad_s:=0.0", 2,
                      "native_cartesian_orientation_speed_rad_s")

    def test_whole_task_deadline_is_validated_even_before_first_request(self):
        self.rejected("whole_task_planning_timeout:=86401.0", 2,
                      "whole_task_planning_timeout")


if __name__ == "__main__":
    unittest.main()
