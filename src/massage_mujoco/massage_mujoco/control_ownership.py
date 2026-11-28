"""Existing actuator owner values and arbitration, independent of trajectory phase."""

from enum import Enum


class _ControlOwner(str, Enum):
    IDLE = "IDLE"
    ACTION = "FOLLOW_JOINT_TRAJECTORY"
    NATIVE_JOINT = "MUJOCO_JOINT_CONTROL"
    TEACH_REPLAY = "TEACH_REPLAY"
    CONTACT_TASK = "CONTACT_TASK"


class ControlOwnership:
    def _set_control_owner(self, owner: _ControlOwner) -> None:
        if self._control_owner is owner:
            return
        self._control_owner = owner
        self._publish_control_owner()
