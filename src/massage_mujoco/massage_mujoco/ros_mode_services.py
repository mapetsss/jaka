"""ROS mode services sharing the node's existing runtime, session and lock."""

from std_msgs.msg import String
from massage_mujoco.control_ownership import _ControlOwner


class RosModeServices:
    def _set_control_mode(self, mode, _request, response):
        with self._lock:
            if self._control_owner is _ControlOwner.CONTACT_TASK:
                response.success, response.message = False, 'cancel contact task and await unloading first'
                return response
            self._stop_teaching_replay(
                "interrupted by control mode switch"
            )
            with self._viewer_lock():
                self._interrupt_trajectory(
                    "trajectory interrupted by control mode switch to %s"
                    % mode.value
                )
                self._set_control_owner(_ControlOwner.IDLE)
                self._runtime.set_control_mode(mode)
                self._expected_joint_target = self._runtime.target_positions()
                self._expected_joint_torque = self._runtime.torque_controls()
                self._mouse_joint_index = None
                self._mouse_joint_body_id = None
            self._publish_control_mode()
        response.success = True
        response.message = "control mode set to %s" % mode.value
        self.get_logger().info(response.message)
        return response

    def _publish_control_mode(self) -> None:
        self._control_mode_publisher.publish(
            String(data=self._runtime.control_mode.value)
        )

    def _publish_control_owner(self) -> None:
        self._control_owner_publisher.publish(
            String(data=self._control_owner.value)
        )
