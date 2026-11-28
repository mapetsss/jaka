"""FollowJointTrajectory callbacks on the node's single runtime and session."""

import math
import numpy as np
from builtin_interfaces.msg import Time
from control_msgs.action import FollowJointTrajectory
from rclpy.action import CancelResponse, GoalResponse
from trajectory_msgs.msg import JointTrajectoryPoint
from massage_mujoco.control_ownership import _ControlOwner
from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.runtime import ControlMode
from massage_mujoco.trajectory import prepare_trajectory
from massage_mujoco.trajectory_session import _ActiveTrajectory, TrajectoryPhase, TrajectorySession


# Bind Enum members once: Python 3.10 Enum class lookup allocates on each tick.
_RUNNING_PHASE = TrajectoryPhase.RUNNING
_GOAL_TOLERANCE_VIOLATED = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED

def _time_message(seconds: float) -> Time:
    whole_seconds = math.floor(seconds)
    nanoseconds = round((seconds - whole_seconds) * 1e9)
    if nanoseconds == 1_000_000_000:
        whole_seconds += 1
        nanoseconds = 0
    return Time(sec=whole_seconds, nanosec=nanoseconds)


class RosTrajectoryAdapter:
    def _interrupt_trajectory(self, reason: str) -> None:
        session = self._session
        if session is None or session.phase is TrajectoryPhase.COMPLETED:
            return
        if session.phase is TrajectoryPhase.INTERRUPTED_BEFORE_EXECUTION:
            return
        # All callers already hold the existing node/viewer lock domains.
        hold = self._runtime.hold_current_position()
        self._expected_joint_target = hold.copy()
        if session.active is not None:
            session.active.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
            session.active.error_string = reason
        session.interrupt(reason)

    def _goal_callback(self, goal_request):
        if self._contact_task_busy():
            return GoalResponse.REJECT
        try:
            points = prepare_trajectory(goal_request.trajectory)
            for point in points:
                self._runtime.validate_positions(point.positions)
        except ValueError as error:
            self.get_logger().warning(f"Rejecting trajectory: {error}")
            return GoalResponse.REJECT
        with self._lock:
            if self._runtime.control_mode is not ControlMode.POSITION:
                self.get_logger().warning(
                    "Rejecting trajectory: controller is in %s mode"
                    % self._runtime.control_mode.value
                )
                return GoalResponse.REJECT
            if (
                self._session is not None
                or self._teach_replay is not None
                or self._contact_task_busy()
            ):
                self.get_logger().warning("Rejecting trajectory: controller is busy")
                return GoalResponse.REJECT
            if self._control_owner in (
                _ControlOwner.NATIVE_JOINT,
                _ControlOwner.CONTACT_TASK,
            ):
                self.get_logger().warning(
                    "Rejecting trajectory: a MuJoCo local controller owns the actuators"
                )
                return GoalResponse.REJECT
            self._session = TrajectorySession(goal_request, points)
            self._set_control_owner(_ControlOwner.ACTION)
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _execute_callback(self, goal_handle):
        with self._lock:
            session = self._session
            if (session is None or session.goal_request is not goal_handle.request
                    or session.phase not in (TrajectoryPhase.RESERVED,
                                             TrajectoryPhase.INTERRUPTED_BEFORE_EXECUTION)):
                # A stale callback never consumes another admission or releases
                # its owner, even when both callbacks arrive on executor threads.
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = "trajectory no longer owns its reserved session"
                goal_handle.abort()
                return result
            if (session.phase is TrajectoryPhase.INTERRUPTED_BEFORE_EXECUTION
                    or self._runtime.control_mode is not ControlMode.POSITION):
                result = FollowJointTrajectory.Result()
                result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                result.error_string = session.reason or "trajectory interrupted before execution"
                session.finish(result.error_string)
                self._session = None
                if self._control_owner is _ControlOwner.ACTION:
                    self._set_control_owner(_ControlOwner.IDLE)
                goal_handle.abort()
                return result
            with self._viewer_lock():
                start_state = self._runtime.state()
            active = _ActiveTrajectory(
                goal_handle=goal_handle,
                points=session.points,
                start_positions=start_state.position,
                start_time=start_state.time,
                done=session.done,
            )
            session.active = active
            session.begin()

        while session.phase is _RUNNING_PHASE:
            notified = session.done.wait(0.02)
            if session.phase is not _RUNNING_PHASE:
                break
            if notified:
                # A wake is only synchronization; the session phase owns truth.
                with self._lock:
                    if session.phase is _RUNNING_PHASE:
                        session.done.clear()
            if not goal_handle.is_cancel_requested:
                continue
            with self._lock:
                if self._session is session and session.phase is TrajectoryPhase.RUNNING:
                    with self._viewer_lock():
                        target = self._runtime.hold_current_position()
                        self._expected_joint_target = target.copy()
                    active.error_string = "trajectory canceled"
                    session.finish(active.error_string)

        result = FollowJointTrajectory.Result()
        result.error_code = active.error_code
        result.error_string = active.error_string
        with self._lock:
            if self._session is session:
                self._session = None
                if self._control_owner is _ControlOwner.ACTION:
                    self._set_control_owner(_ControlOwner.IDLE)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif active.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _update_active_trajectory(self, active, state, desired) -> None:
        session = self._session
        if (session is None or session.active is not active
                or session.phase is not _RUNNING_PHASE):
            return
        elapsed = state.time - active.start_time
        target = np.asarray(active.points[-1].positions)
        error = target - state.position

        feedback = FollowJointTrajectory.Feedback()
        feedback.header.stamp = _time_message(
            self._clock_offset + state.time
        )
        feedback.joint_names = list(JOINT_NAMES)
        feedback.desired = JointTrajectoryPoint(positions=desired.tolist())
        feedback.actual = JointTrajectoryPoint(positions=state.position.tolist())
        feedback.error = JointTrajectoryPoint(positions=(desired - state.position).tolist())
        active.goal_handle.publish_feedback(feedback)

        final_time = active.points[-1].time_from_start
        # A position-only success can leave a moving arm and the last
        # acceleration feedforward active. The next MoveIt plan would then
        # start from a state that immediately changes after the Action result.
        settled = (np.max(np.abs(error)) <= min(self._goal_tolerance, 0.002)
                   and np.max(np.abs(state.velocity)) <= 0.02)
        if elapsed >= final_time and settled:
            # Keep the checked endpoint as a position hold and clear the
            # trajectory feedforward before reporting completion.
            with self._viewer_lock():
                self._runtime.set_target(target)
                self._expected_joint_target = target.copy()
            active.error_string = "trajectory reached within goal tolerance"
            session.finish(active.error_string)
        elif elapsed > final_time + self._goal_time_tolerance:
            # Failure must leave a position hold and no trajectory feedforward,
            # before ownership and the Action are released.
            with self._viewer_lock():
                hold = state.position.copy()
                self._runtime.set_target(hold)
                self._expected_joint_target = hold.copy()
            active.error_code = _GOAL_TOLERANCE_VIOLATED
            active.error_string = (
                "trajectory did not reach %.6f rad tolerance; maximum error %.6f rad"
                % (self._goal_tolerance, np.max(np.abs(error)))
            )
            session.finish(active.error_string)
