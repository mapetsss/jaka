"""Integration tests for the MuJoCo FollowJointTrajectory action server."""

from dataclasses import dataclass, field
import math
import threading
import time
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import TwistStamped, WrenchStamped
import mujoco
import numpy as np
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.ros_node import (
    MujocoNode,
    _joint_mouse_perturbation_active,
)
from massage_msgs.msg import ContactState
from massage_mujoco.test_isolation import prepare_test_domain, assert_mujoco_endpoints


def test_hardware_domain_rejected_before_node_creation():
    context = Mock()
    context.get_domain_id.return_value = 66
    with pytest.raises(RuntimeError, match="hardware ROS domain 66"):
        MujocoNode(context=context)


@dataclass
class _ActionHarness:
    server: MujocoNode
    client: ActionClient
    wrench_messages: list
    wrench_received: threading.Event
    joint_state_messages: list
    joint_state_received: threading.Event
    controller_state_messages: list
    controller_state_received: threading.Event
    mode_messages: list
    mode_received: threading.Event
    mode_clients: dict
    owner_messages: list
    owner_received: threading.Event
    contact_messages: list
    clock_messages: list
    clock_received: threading.Event
    # Keep per-test ROS entities alive until the shared executor is stopped.
    # Destroying them from a test thread while spin() is handling a callback
    # can invalidate an rclpy handle and kill the executor thread.
    temporary_entities: list = field(default_factory=list)

    def send_goal(self, positions, duration=1.0):
        assert_mujoco_endpoints(self.server)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        seconds = int(duration)
        nanoseconds = round((duration - seconds) * 1e9)
        goal.trajectory.points = [
            JointTrajectoryPoint(
                positions=[float(value) for value in positions],
                time_from_start=Duration(sec=seconds, nanosec=nanoseconds),
            )
        ]
        return _wait_for_future(self.client.send_goal_async(goal))


def _wait_for_future(future, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() >= deadline:
            raise TimeoutError("ROS future did not complete before the deadline")
        time.sleep(0.01)
    exception = future.exception()
    if exception is not None:
        raise exception
    return future.result()


@pytest.mark.parametrize(
    "perturbation",
    [
        mujoco.mjtPertBit.mjPERT_ROTATE,
        mujoco.mjtPertBit.mjPERT_TRANSLATE,
        int(mujoco.mjtPertBit.mjPERT_ROTATE)
        | int(mujoco.mjtPertBit.mjPERT_TRANSLATE),
    ],
)
def test_joint_mouse_control_accepts_rotate_and_right_drag(perturbation):
    assert _joint_mouse_perturbation_active(perturbation)


def test_joint_mouse_control_ignores_inactive_perturbation():
    assert not _joint_mouse_perturbation_active(0)


@pytest.fixture(scope="module")
def action_harness(request):
    rclpy.init(domain_id=prepare_test_domain())
    server = MujocoNode(parameter_overrides=[
        Parameter("realtime_factor", value=10.0),
    ])
    client_node = Node("massage_mujoco_action_test")
    client = ActionClient(
        client_node,
        FollowJointTrajectory,
        "/jaka_s5_controller/follow_joint_trajectory",
    )
    wrench_messages = []
    wrench_received = threading.Event()
    joint_state_messages = []
    joint_state_received = threading.Event()
    controller_state_messages = []
    controller_state_received = threading.Event()
    mode_messages = []
    mode_received = threading.Event()
    owner_messages = []
    owner_received = threading.Event()
    contact_messages = []
    clock_messages = []
    clock_received = threading.Event()
    contact_subscription = client_node.create_subscription(
        ContactState, '/massage_mujoco/contact_state', contact_messages.append, 10,
    )
    clock_subscription = client_node.create_subscription(
        Clock,
        "/clock",
        lambda message: (
            clock_messages.append(message),
            clock_received.set(),
        ),
        10,
    )

    def receive_wrench(message):
        wrench_messages.append(message)
        wrench_received.set()

    wrench_subscription = client_node.create_subscription(
        WrenchStamped,
        "/massage_ft_broadcaster/wrench",
        receive_wrench,
        10,
    )

    def receive_joint_state(message):
        joint_state_messages.append(message)
        joint_state_received.set()

    def receive_controller_state(message):
        controller_state_messages.append(message)
        controller_state_received.set()

    joint_state_subscription = client_node.create_subscription(
        JointState,
        "/joint_states",
        receive_joint_state,
        10,
    )
    controller_state_subscription = client_node.create_subscription(
        JointTrajectoryControllerState,
        "/jaka_s5_controller/controller_state",
        receive_controller_state,
        10,
    )
    state_qos = QoSProfile(
        depth=1,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )
    mode_subscription = client_node.create_subscription(
        String,
        "/massage_mujoco/control_mode",
        lambda message: (mode_messages.append(message), mode_received.set()),
        state_qos,
    )
    owner_subscription = client_node.create_subscription(
        String,
        "/massage_mujoco/control_owner",
        lambda message: (owner_messages.append(message), owner_received.set()),
        state_qos,
    )
    mode_clients = {
        mode: client_node.create_client(
            Trigger,
            "/massage_mujoco/set_%s_mode" % mode,
        )
        for mode in ("position", "hold", "gravity")
    }
    temporary_entities = []
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    executor.add_node(client_node)
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    def cleanup():
        executor.shutdown(timeout_sec=5.0)
        executor_thread.join(timeout=5.0)
        client.destroy()
        client_node.destroy_node()
        server.destroy_node()
        temporary_entities.clear()
        rclpy.shutdown()
        assert not executor_thread.is_alive(), 'MuJoCo test executor did not exit'

    # Register before discovery assertions so failed setup also releases ROS.
    request.addfinalizer(cleanup)
    assert client.wait_for_server(timeout_sec=10.0)
    assert all(
        mode_client.wait_for_service(timeout_sec=10.0)
        for mode_client in mode_clients.values()
    )
    assert_mujoco_endpoints(server)

    yield _ActionHarness(
        server,
        client,
        wrench_messages,
        wrench_received,
        joint_state_messages,
        joint_state_received,
        controller_state_messages,
        controller_state_received,
        mode_messages,
        mode_received,
        mode_clients,
        owner_messages,
        owner_received,
        contact_messages,
        clock_messages,
        clock_received,
        temporary_entities,
    )

def _cancel_and_wait(goal_handle):
    cancel_response = _wait_for_future(goal_handle.cancel_goal_async())
    assert cancel_response.goals_canceling
    return _wait_for_future(goal_handle.get_result_async())


def _set_mode(action_harness, mode):
    action_harness.mode_received.clear()
    response = _wait_for_future(
        action_harness.mode_clients[mode].call_async(Trigger.Request())
    )
    assert response.success
    assert response.message == "control mode set to %s" % mode.upper()
    assert action_harness.mode_received.wait(timeout=2.0)
    assert action_harness.mode_messages[-1].data == mode.upper()


def _wait_for_reference(action_harness, expected, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        action_harness.controller_state_received.clear()
        if not action_harness.controller_state_received.wait(timeout=0.2):
            continue
        reference = np.asarray(
            action_harness.controller_state_messages[-1].reference.positions
        )
        if np.allclose(reference, expected):
            return reference
    raise TimeoutError("controller reference did not reach the expected value")


def _stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def test_teaching_services_save_load_replay_and_stop(action_harness, tmp_path):
    harness = action_harness
    node = harness.client._node
    services = {}
    server = harness.server
    old_file, old_duration = server._teach_file, server._teach_minimum_duration
    old_tolerance = server._goal_tolerance
    statuses = []
    subscription = node.create_subscription(
        String, '/massage_mujoco/teach/status', lambda m: statuses.append(m.data), 10)
    harness.temporary_entities.append(subscription)

    def call(name):
        assert_mujoco_endpoints(server)
        if name not in services:
            services[name] = node.create_client(Trigger, '/massage_mujoco/teach/' + name)
            harness.temporary_entities.append(services[name])
        service = services[name]
        assert service.wait_for_service(timeout_sec=2.0)
        return _wait_for_future(service.call_async(Trigger.Request()))

    def wait_idle():
        deadline = time.monotonic() + 5.0
        while server._control_owner.value != 'IDLE':
            assert time.monotonic() < deadline, 'teaching replay did not release ownership'
            time.sleep(0.01)

    try:
        _set_mode(harness, 'position')
        with server._lock:
            server._teach_file = tmp_path / 'service_teaching.yaml'
            server._teach_minimum_duration = 5.0
            server._goal_tolerance = 0.001
            origin = server._runtime.state().position.copy()
        assert call('clear').success
        assert not call('replay').success
        assert call('record_point').success
        target = origin.copy()
        target[0] += 0.02
        goal = harness.send_goal(target, duration=1.0)
        assert goal.accepted
        assert _wait_for_future(goal.get_result_async()).result.error_code == 0
        assert call('record_point').success
        assert call('save').success
        assert server._teach_file.is_file()
        assert call('clear').success
        assert call('load').success
        assert len(server._teaching.waypoints) == 2
        recorded_target = np.asarray(server._teaching.waypoints[-1]).copy()
        assert call('replay').success
        assert not call('replay').success
        assert not call('clear').success
        assert not call('load').success
        competing = harness.send_goal(target, duration=1.0)
        assert not competing.accepted
        wait_idle()
        np.testing.assert_allclose(server._runtime.state().position, recorded_target, atol=0.001)
        deadline = time.monotonic() + 2.0
        while not any('trajectory completed' in status for status in statuses):
            assert time.monotonic() < deadline, 'replay completion status missing'
            time.sleep(0.01)
        assert call('replay').success
        assert call('stop').success
        wait_idle()
        assert not call('stop').success
        assert call('clear').success
    finally:
        pass
        if server._teach_replay is not None:
            call('stop')
        with server._lock:
            server._teach_file, server._teach_minimum_duration = old_file, old_duration
            server._goal_tolerance = old_tolerance


def test_tcp_diagnostic_topics_track_actual_motion(action_harness):
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseStamped
    from visualization_msgs.msg import MarkerArray

    harness = action_harness
    node = harness.client._node
    messages = {name: [] for name in ('target_pose', 'actual_pose', 'actual_velocity', 'diagnostics', 'traces')}
    types = (PoseStamped, PoseStamped, TwistStamped, DiagnosticArray, MarkerArray)
    subscriptions = []

    def wait_messages(predicate):
        deadline = time.monotonic() + 3.0
        while not predicate():
            assert time.monotonic() < deadline, 'TCP telemetry did not arrive'
            time.sleep(0.01)

    try:
        for (name, received), message_type in zip(messages.items(), types):
            subscription = node.create_subscription(
                message_type, '/massage_mujoco/tcp/' + name, received.append, 10)
            subscriptions.append(subscription)
            harness.temporary_entities.append(subscription)
        wait_messages(lambda: all(messages.values()))
        target = harness.server._runtime.state().position.copy()
        target[0] += 0.02
        goal = harness.send_goal(target, duration=2.0)
        assert goal.accepted
        assert _wait_for_future(goal.get_result_async()).result.error_code == 0
        wait_messages(lambda: any(abs(m.twist.linear.x) + abs(m.twist.linear.y) +
                                  abs(m.twist.linear.z) > 0.001 for m in messages['actual_velocity']))
        for name in ('target_pose', 'actual_pose', 'actual_velocity'):
            assert all(m.header.frame_id == 'world' for m in messages[name])
        diagnostics = messages['diagnostics'][-1].status[0]
        assert diagnostics.hardware_id == 'simulation'
        values = {item.key: item.value for item in diagnostics.values}
        for key in ('actual_speed_mps', 'position_error_m'):
            assert math.isfinite(float(values[key]))
        wait_messages(lambda: all(len(m.points) >= 2 for m in messages['traces'][-1].markers))
        assert len(messages['traces'][-1].markers) == 2
    finally:
        pass



def test_wrench_topic_uses_sensor_frame_and_six_finite_values(action_harness):
    assert action_harness.wrench_received.wait(timeout=2.0)
    message = action_harness.wrench_messages[-1]
    values = [
        message.wrench.force.x,
        message.wrench.force.y,
        message.wrench.force.z,
        message.wrench.torque.x,
        message.wrench.torque.y,
        message.wrench.torque.z,
    ]
    assert message.header.frame_id == "massage_head_link"
    assert all(math.isfinite(value) for value in values)


def test_joint_and_controller_state_publish_standard_telemetry(action_harness):
    assert action_harness.joint_state_received.wait(timeout=2.0)
    assert action_harness.controller_state_received.wait(timeout=2.0)
    joint_state = action_harness.joint_state_messages[-1]
    controller_state = action_harness.controller_state_messages[-1]

    assert joint_state.name == list(JOINT_NAMES)
    assert len(joint_state.effort) == len(JOINT_NAMES)
    assert all(math.isfinite(value) for value in joint_state.effort)
    assert controller_state.joint_names == list(JOINT_NAMES)
    np.testing.assert_allclose(
        controller_state.reference.positions,
        controller_state.desired.positions,
    )
    np.testing.assert_allclose(
        controller_state.feedback.positions,
        controller_state.actual.positions,
    )
    np.testing.assert_allclose(
        controller_state.error.positions,
        np.asarray(controller_state.reference.positions)
        - np.asarray(controller_state.feedback.positions),
    )
    np.testing.assert_allclose(
        controller_state.output.effort,
        controller_state.feedback.effort,
    )


def test_contact_state_publishes_world_frame_and_zero_free_space_force(action_harness):
    deadline = time.monotonic() + 2.0
    while not action_harness.contact_messages and time.monotonic() < deadline:
        time.sleep(0.01)
    message = action_harness.contact_messages[-1]
    assert message.header.frame_id == 'world'
    assert message.header.stamp.sec > 0 or message.header.stamp.nanosec > 0
    assert not message.in_contact
    assert not message.unexpected_contact
    assert message.normal_force == 0.0


def test_controller_reference_changes_during_trajectory(action_harness):
    assert action_harness.controller_state_received.wait(timeout=2.0)
    initial_reference = np.asarray(
        action_harness.controller_state_messages[-1].reference.positions
    )
    target = initial_reference + np.array([
        0.2,
        -0.15,
        0.15,
        -0.15,
        -0.15,
        0.2,
    ])
    action_harness.controller_state_received.clear()
    goal_handle = action_harness.send_goal(target, duration=1.0)
    assert goal_handle.accepted

    deadline = time.monotonic() + 2.0
    changed = False
    while time.monotonic() < deadline:
        assert action_harness.controller_state_received.wait(timeout=0.2)
        reference = np.asarray(
            action_harness.controller_state_messages[-1].reference.positions
        )
        if not np.allclose(reference, initial_reference):
            changed = True
            break
        action_harness.controller_state_received.clear()

    assert changed
    wrapped_result = _wait_for_future(goal_handle.get_result_async())
    assert wrapped_result.status == GoalStatus.STATUS_SUCCEEDED


def test_control_modes_interrupt_and_gate_trajectories(action_harness):
    long_goal = action_harness.send_goal(
        [-2.8, 1.3, -1.3, 1.3, 1.3, -1.0],
        duration=5.0,
    )
    assert long_goal.accepted

    _set_mode(action_harness, "hold")
    interrupted = _wait_for_future(long_goal.get_result_async())
    assert interrupted.status == GoalStatus.STATUS_ABORTED
    assert (
        "switch to HOLD" in interrupted.result.error_string
        or "interrupted before execution by control mode switch"
        in interrupted.result.error_string
    )
    rejected = action_harness.send_goal(
        [-3.0, 1.4, -1.4, 1.4, 1.4, -1.1],
    )
    assert not rejected.accepted

    _set_mode(action_harness, "gravity")
    rejected = action_harness.send_goal(
        [-3.0, 1.4, -1.4, 1.4, 1.4, -1.1],
    )
    assert not rejected.accepted

    _set_mode(action_harness, "position")
    target = action_harness.controller_state_messages[-1].feedback.positions
    accepted = action_harness.send_goal(target, duration=0.2)
    assert accepted.accepted
    completed = _wait_for_future(accepted.get_result_async())
    assert completed.status == GoalStatus.STATUS_SUCCEEDED






def test_native_joint_slider_takes_control(action_harness):
    _set_mode(action_harness, "position")
    server = action_harness.server
    with server._lock:
        target = server._runtime.target_positions()
        target[0] += 0.5
        server._runtime.set_target(target)

    start = len(action_harness.owner_messages)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        owners = [message.data for message in action_harness.owner_messages[start:]]
        if "MUJOCO_JOINT_CONTROL" in owners:
            break
        time.sleep(0.01)
    assert "MUJOCO_JOINT_CONTROL" in owners
    _set_mode(action_harness, "hold")
    _set_mode(action_harness, "position")


def test_native_torque_slider_releases_joint_until_position_slider_moves(
    action_harness,
):
    _set_mode(action_harness, "position")
    server = action_harness.server
    np.testing.assert_allclose(
        server._runtime.model.actuator_ctrlrange[
            server._runtime._torque_actuator_ids
        ],
        [
            [-5.0, 5.0],
            [-13.45, 13.45],
            [-3.504, 3.504],
            [-0.1105, 0.1105],
            [-0.01736, 0.01736],
            [-0.0002282, 0.0002282],
        ],
    )
    assert server._joint_mouse_control_maximum_torque == 50.0
    with server._lock:
        server._runtime.data.ctrl[server._runtime._torque_actuator_ids[1]] = 2.0

    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if (
            server._runtime.torque_controlled[1]
            and action_harness.controller_state_messages[-1].reference.effort[1]
            == 2.0
        ):
            break
        time.sleep(0.01)
    assert server._runtime.torque_controlled[1]
    assert action_harness.owner_messages[-1].data == "MUJOCO_JOINT_CONTROL"
    assert action_harness.controller_state_messages[-1].reference.effort[1] == 2.0

    with server._lock:
        target = server._runtime.target_positions()
        target[1] = server._runtime.state().position[1] + 0.01
        server._runtime.data.ctrl[server._runtime._position_actuator_ids[1]] = target[1]
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        if not server._runtime.torque_controlled[1]:
            break
        time.sleep(0.01)
    assert not server._runtime.torque_controlled[1]
    assert server._runtime.torque_controls()[1] == 0.0
    _set_mode(action_harness, "hold")
    _set_mode(action_harness, "position")




def test_native_reset_keeps_clock_monotonic_and_restores_initial_target(
    action_harness,
):
    _set_mode(action_harness, "position")
    assert action_harness.clock_received.wait(timeout=2.0)
    before = _stamp_seconds(action_harness.clock_messages[-1].clock)
    server = action_harness.server
    with server._lock:
        mujoco.mj_resetData(server._runtime.model, server._runtime.data)

    deadline = time.monotonic() + 2.0
    after = before
    while time.monotonic() < deadline:
        after = _stamp_seconds(action_harness.clock_messages[-1].clock)
        if after > before:
            break
        time.sleep(0.01)
    assert after > before
    expected = np.asarray([
        server._runtime.contract.initial_positions[name]
        for name in JOINT_NAMES
    ])
    _wait_for_reference(action_harness, expected)


def test_successful_trajectory(action_harness):
    _set_mode(action_harness, "position")
    goal_handle = action_harness.send_goal(
        [0.05, 1.5, -1.5, 1.5, 1.5, -0.05],
        duration=0.5,
    )
    assert goal_handle.accepted
    wrapped_result = _wait_for_future(goal_handle.get_result_async())
    assert wrapped_result.status == GoalStatus.STATUS_SUCCEEDED
    assert (
        wrapped_result.result.error_code
        == FollowJointTrajectory.Result.SUCCESSFUL
    )


def test_successful_trajectory_reports_settled_joint_state(action_harness):
    _set_mode(action_harness, "position")
    harness = action_harness
    target = harness.server._runtime.state().position.copy()
    target[0] += 0.05
    goal_handle = harness.send_goal(target, duration=0.5)
    assert goal_handle.accepted
    wrapped = _wait_for_future(goal_handle.get_result_async())
    assert wrapped.status == GoalStatus.STATUS_SUCCEEDED
    with harness.server._lock:
        state = harness.server._runtime.state()
        np.testing.assert_allclose(state.position, target, atol=0.002)
        assert np.max(np.abs(state.velocity)) <= 0.02
        np.testing.assert_array_equal(
            harness.server._runtime.model.actuator_biasprm[
                harness.server._runtime._actuator_ids, 0], 0.0)


def test_invalid_target_is_rejected(action_harness):
    goal_handle = action_harness.send_goal(
        [0.0, 5.0, 0.0, 0.0, 0.0, 0.0],
    )
    assert not goal_handle.accepted


def test_active_trajectory_can_be_canceled(action_harness):
    _set_mode(action_harness, "position")
    goal_handle = action_harness.send_goal(
        [-0.5, 1.0, -1.0, 1.0, 1.0, 0.5],
        duration=5.0,
    )
    assert goal_handle.accepted
    wrapped_result = _cancel_and_wait(goal_handle)
    assert wrapped_result.status == GoalStatus.STATUS_CANCELED
    assert wrapped_result.result.error_string == "trajectory canceled"


def test_second_goal_is_rejected_while_controller_is_busy(action_harness):
    _set_mode(action_harness, "position")
    first_goal = action_harness.send_goal(
        [0.5, 1.2, -1.2, 1.2, 1.2, -0.5],
        duration=5.0,
    )
    assert first_goal.accepted

    second_goal = action_harness.send_goal(
        [0.0, 1.4, -1.4, 1.4, 1.4, 0.0],
        duration=1.0,
    )
    assert not second_goal.accepted

    wrapped_result = _cancel_and_wait(first_goal)
    assert wrapped_result.status == GoalStatus.STATUS_CANCELED


def test_trajectory_timeout_clears_feedforward_and_holds_observed_position():
    from contextlib import nullcontext
    from types import SimpleNamespace
    from massage_mujoco.ros_node import _ActiveTrajectory
    from massage_mujoco.runtime import TrajectoryPoint

    observed = np.arange(6, dtype=float) * 0.001
    feedforward = np.ones(6)
    commanded = []

    def set_target(value):
        commanded.append(value.copy())
        feedforward[:] = 0.0

    proxy = SimpleNamespace(
        _clock_offset=0.0, _goal_tolerance=0.002, _goal_time_tolerance=0.1,
        _runtime=SimpleNamespace(set_target=set_target),
        _viewer_lock=lambda: nullcontext(), _expected_joint_target=np.ones(6))
    active = _ActiveTrajectory(Mock(), [TrajectoryPoint(1.0, np.ones(6))],
                               np.zeros(6), 0.0, threading.Event())
    from massage_mujoco.trajectory_session import TrajectorySession
    proxy._session = TrajectorySession(object(), active.points, done=active.done)
    proxy._session.active = active
    proxy._session.begin()
    state = SimpleNamespace(time=2.0, position=observed, velocity=np.zeros(6))
    MujocoNode._update_active_trajectory(proxy, active, state, np.ones(6))
    assert active.done.is_set()
    assert active.error_code == FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
    np.testing.assert_array_equal(commanded[-1], observed)
    np.testing.assert_array_equal(proxy._expected_joint_target, observed)
    np.testing.assert_array_equal(feedforward, np.zeros(6))


def _method_proxy(runtime):
    """Call actual production adapter methods without ROS entities/executor."""
    from types import MethodType, SimpleNamespace
    from contextlib import nullcontext
    proxy = SimpleNamespace(_runtime=runtime, _lock=threading.RLock(),
                            _viewer=None, _viewer_lock=nullcontext,
                            _clock_offset=0.0, _goal_tolerance=0.002,
                            _goal_time_tolerance=0.1)
    for name in dir(MujocoNode):
        method = getattr(MujocoNode, name)
        if name.startswith('_') and not name.startswith('__') and callable(method):
            setattr(proxy, name, MethodType(method, proxy))
    proxy._viewer_lock = nullcontext
    proxy.get_parameter = lambda _: SimpleNamespace(value=False)
    proxy.get_logger = lambda: Mock()
    proxy._publish_control_owner = lambda: None
    proxy._publish_control_mode = lambda: None
    proxy._initialize_control_state()
    return proxy


def _session_goal(offset=0.01):
    request = FollowJointTrajectory.Goal()
    request.trajectory.joint_names = list(JOINT_NAMES)
    request.trajectory.points = [JointTrajectoryPoint(
        positions=[offset, 1.4, -1.4, 1.4, 1.4, 0.0],
        time_from_start=Duration(sec=1))]
    handle = Mock(request=request, is_cancel_requested=False)
    return request, handle


def test_timeout_uses_protocol_error_without_resolving_constant_descriptor(monkeypatch):
    from massage_mujoco.runtime import MujocoRuntime
    from massage_mujoco.trajectory_session import _ActiveTrajectory, TrajectoryPhase

    runtime = MujocoRuntime()
    proxy = _method_proxy(runtime)
    request, handle = _session_goal()
    assert proxy._goal_callback(request).name == 'ACCEPT'
    session = proxy._session
    start = runtime.state()
    active = _ActiveTrajectory(handle, session.points, start.position,
                               start.time, session.done)
    session.active = active
    assert session.begin()

    nominal = np.asarray(session.points[-1].positions)
    runtime.data.qvel[runtime._joint_dof_addresses] = np.full(6, 0.3)
    runtime.set_trajectory_target(nominal, np.full(6, 0.3), np.ones(6))
    runtime.data.time = start.time + 2.0
    observed = runtime.state()
    assert np.max(np.abs(nominal - observed.position)) > proxy._goal_tolerance
    assert np.all(observed.velocity != 0.0)
    assert np.all(observed.target_velocity != 0.0)
    assert np.any(runtime.model.actuator_biasprm[runtime._actuator_ids, 0] != 0.0)

    # Normal module import has already occurred. Instrument only subsequent
    # access to the real generated protocol descriptor, preserving its value.
    result_type = FollowJointTrajectory.Result
    result_metaclass = type(result_type)
    constant_name = 'GOAL_TOLERANCE_VIOLATED'
    real_descriptor = result_metaclass.__dict__[constant_name]
    protocol_error = result_type.GOAL_TOLERANCE_VIOLATED
    descriptor_lookups = []

    def count_constant_lookup(message_class):
        descriptor_lookups.append(message_class)
        return real_descriptor.__get__(message_class, result_metaclass)

    with monkeypatch.context() as patch:
        patch.setattr(result_metaclass, constant_name, property(count_constant_lookup))
        with proxy._lock:
            proxy._update_active_trajectory(active, observed, nominal)
    assert result_metaclass.__dict__[constant_name] is real_descriptor

    np.testing.assert_array_equal(runtime.target_positions(), observed.position)
    np.testing.assert_array_equal(proxy._expected_joint_target, observed.position)
    np.testing.assert_array_equal(runtime.state().target_velocity, np.zeros(6))
    np.testing.assert_array_equal(
        runtime.model.actuator_biasprm[runtime._actuator_ids, 0], np.zeros(6))
    assert active.error_code == protocol_error
    assert 'trajectory did not reach' in active.error_string
    assert session.reason == active.error_string
    assert session.phase is TrajectoryPhase.COMPLETED
    assert session.done.is_set()
    assert proxy._session is session
    assert session.active is active
    assert proxy._control_owner.value == 'FOLLOW_JOINT_TRAJECTORY'
    assert descriptor_lookups == [], (
        'timeout callback resolved the stable generated error constant descriptor'
    )


def test_reserved_interrupt_cannot_finish_new_session():
    from types import SimpleNamespace
    from massage_mujoco.runtime import ControlMode, MujocoRuntime
    from rclpy.action import GoalResponse
    runtime = MujocoRuntime()
    proxy = _method_proxy(runtime)
    request, old_handle = _session_goal()
    assert proxy._goal_callback(request) == GoalResponse.ACCEPT
    proxy._set_control_mode(ControlMode.HOLD, None, SimpleNamespace())
    old_result = proxy._execute_callback(old_handle)
    assert old_result.error_code == FollowJointTrajectory.Result.INVALID_GOAL
    assert 'control mode switch' in old_result.error_string
    proxy._set_control_mode(ControlMode.POSITION, None, SimpleNamespace())
    new_request, _ = _session_goal(0.02)
    assert proxy._goal_callback(new_request) == GoalResponse.ACCEPT
    current = getattr(proxy, '_session', None)
    # A delayed/duplicate callback for the interrupted goal cannot consume the
    # new reservation or drop ACTION ownership. Immediate cancel bounds old code.
    old_handle.is_cancel_requested = True
    duplicate_result = proxy._execute_callback(old_handle)
    assert duplicate_result.error_code == FollowJointTrajectory.Result.INVALID_GOAL
    assert proxy._session is current
    assert proxy._session.goal_request is new_request
    assert not proxy._session.done.is_set()
    assert proxy._control_owner.value == 'FOLLOW_JOINT_TRAJECTORY'


@pytest.mark.parametrize("completion", ["timeout", "interrupt", "cancel"])
def test_timeout_holds_and_clears_feedforward_before_done(monkeypatch, completion):
    from types import SimpleNamespace
    from massage_mujoco.runtime import MujocoRuntime
    runtime = MujocoRuntime()
    proxy = _method_proxy(runtime)
    request, handle = _session_goal()
    events = []
    original_target = runtime.set_target
    original_clear = runtime.clear_trajectory_feedforward
    def hold(value):
        events.append('hold')
        original_target(value)
    def clear():
        events.append('clear feedforward')
        original_clear()
    monkeypatch.setattr(runtime, 'set_target', hold)
    monkeypatch.setattr(runtime, 'clear_trajectory_feedforward', clear)
    class OrderedEvent:
        def __init__(self):
            self.value = threading.Event()
        def set(self):
            events.append('done')
            self.value.set()
        def is_set(self):
            return self.value.is_set()
        def wait(self, timeout):
            return self.value.wait(timeout)
    assert proxy._goal_callback(request).name == 'ACCEPT'
    proxy._session.done = OrderedEvent()
    proxy._publish_control_owner = lambda: events.append('owner release')
    result = []
    worker = threading.Thread(target=lambda: result.append(proxy._execute_callback(handle)))
    worker.start()
    try:
        deadline = time.monotonic() + 2
        while proxy._session.active is None and time.monotonic() < deadline:
            time.sleep(.001)
        active = proxy._session.active
        assert active is not None
        observed = runtime.state().position.copy()
        runtime.set_trajectory_target(observed, np.ones(6), np.ones(6))
        events.clear()
        state = SimpleNamespace(time=active.start_time + 2.0,
                                position=observed, velocity=np.ones(6))
        with proxy._lock:
            if completion == "timeout":
                proxy._update_active_trajectory(active, state, np.ones(6))
            elif completion == "interrupt":
                proxy._interrupt_trajectory("test interruption")
            else:
                handle.is_cancel_requested = True
        worker.join(2)
        assert not worker.is_alive()
        assert events == ['hold', 'clear feedforward', 'done', 'owner release']
        np.testing.assert_array_equal(runtime.target_positions(), observed)
        np.testing.assert_array_equal(runtime.state().target_velocity, np.zeros(6))
        np.testing.assert_array_equal(runtime.model.actuator_biasprm[runtime._actuator_ids, 0], np.zeros(6))
        expected = {'timeout': FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                    'interrupt': FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED,
                    'cancel': FollowJointTrajectory.Result.SUCCESSFUL}[completion]
        assert result[0].error_code == expected
        assert active.error_string == result[0].error_string
    finally:
        if worker.is_alive():
            handle.is_cancel_requested = True
            worker.join(2)


def test_completion_signal_cannot_release_running_session():
    from massage_mujoco.runtime import MujocoRuntime
    from massage_mujoco.trajectory_session import TrajectoryPhase
    proxy = _method_proxy(MujocoRuntime())
    request, handle = _session_goal()
    proxy._goal_callback(request)
    session = proxy._session
    waited_again = threading.Event()
    class EarlyWake:
        def __init__(self):
            self.event = threading.Event()
            self.early = True
        def wait(self, timeout):
            if self.early:
                self.early = False
                return True  # A sync notification is not a phase transition.
            waited_again.set()
            return self.event.wait(timeout)
        def set(self):
            self.event.set()
        def clear(self):
            self.event.clear()
        def is_set(self):
            return self.event.is_set()
    session.done = EarlyWake()
    results = []
    worker = threading.Thread(target=lambda: results.append(proxy._execute_callback(handle)))
    worker.start()
    try:
        assert waited_again.wait(1), 'an Event wake incorrectly completed a RUNNING session'
        assert proxy._session is session
        assert session.phase is TrajectoryPhase.RUNNING
        assert proxy._control_owner.value == 'FOLLOW_JOINT_TRAJECTORY'
        assert not results
    finally:
        handle.is_cancel_requested = True
        worker.join(2)
        assert not worker.is_alive()
