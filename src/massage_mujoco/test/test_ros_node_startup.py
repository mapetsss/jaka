"""Check actual ROS/MuJoCo construction failures in an unused local domain."""

import pytest
import rclpy
from rclpy.context import Context
from rclpy.exceptions import InvalidHandle
from rclpy.node import Node
from rclpy.parameter import Parameter

from massage_mujoco.ros_node import MujocoNode
from massage_mujoco.test_isolation import prepare_test_domain


@pytest.fixture
def context():
    value = Context()
    rclpy.init(context=value, domain_id=prepare_test_domain())
    try:
        yield value
    finally:
        rclpy.try_shutdown(context=value)


@pytest.fixture
def destroyed_nodes(monkeypatch):
    destroyed = []
    original = Node.destroy_node

    def destroy(node):
        original(node)
        destroyed.append(node)

    monkeypatch.setattr(Node, "destroy_node", destroy)
    return destroyed


def assert_resources_destroyed(node):
    with pytest.raises(InvalidHandle):
        with node.handle:
            pass
    assert list(node.publishers) == []
    assert list(node.subscriptions) == []
    assert list(node.services) == []
    assert list(node.timers) == []
    assert list(node.waitables) == []
    assert node._viewer is None
    assert node._action_server is None


def test_bad_configuration_releases_actual_node_and_keeps_context(context, destroyed_nodes):
    with pytest.raises(ValueError, match="realtime_factor must be positive"):
        MujocoNode(context=context, parameter_overrides=[
            Parameter("realtime_factor", value=0.0)])
    assert len(destroyed_nodes) == 1
    assert_resources_destroyed(destroyed_nodes[0])
    assert rclpy.ok(context=context)


def test_failure_after_action_creation_releases_waitable(context, destroyed_nodes, monkeypatch):
    def fail_timer(*args, **kwargs):
        raise RuntimeError("injected timer creation failure")

    monkeypatch.setattr(MujocoNode, "create_timer", fail_timer)
    with pytest.raises(RuntimeError, match="injected timer creation failure"):
        MujocoNode(context=context)
    assert len(destroyed_nodes) == 1
    assert_resources_destroyed(destroyed_nodes[0])
    assert rclpy.ok(context=context)


def test_normal_construction_retains_resources_until_destroy(context, destroyed_nodes):
    node = MujocoNode(context=context)
    try:
        assert not destroyed_nodes
        assert node._action_server is not None
        assert list(node.waitables)
    finally:
        node.destroy_node()
    assert destroyed_nodes == [node]
    assert_resources_destroyed(node)


def test_partial_startup_cleans_only_owned_resources(context, destroyed_nodes, monkeypatch):
    events = []
    viewer = type('Viewer', (), {'m': None, 'close': lambda self: events.append('viewer close')})()
    def start_viewer(node):
        node._viewer = viewer
    monkeypatch.setattr(MujocoNode, '_start_viewer', start_viewer)
    monkeypatch.setattr(MujocoNode, 'create_timer', lambda *_args, **_kwargs:
                        (_ for _ in ()).throw(RuntimeError('partial startup')))
    with pytest.raises(RuntimeError, match='partial startup'):
        MujocoNode(context=context)
    assert events == ['viewer close']
    assert len(destroyed_nodes) == 1
    assert_resources_destroyed(destroyed_nodes[0])
    assert rclpy.ok(context=context)
    # A second node in the externally owned context remains usable.
    other = Node('unrelated_owner', context=context)
    try:
        assert other.get_name() == 'unrelated_owner'
    finally:
        other.destroy_node()


@pytest.mark.parametrize('cleanup_failure', [None, 'viewer', 'action', 'base'])
def test_active_session_hold_failure_still_attempts_owned_teardown(
    context, destroyed_nodes, monkeypatch, cleanup_failure,
):
    from contextlib import contextmanager
    from massage_mujoco.control_ownership import _ControlOwner
    from massage_mujoco.runtime import TrajectoryPoint
    from massage_mujoco.trajectory_session import (
        _ActiveTrajectory, TrajectoryPhase, TrajectorySession,
    )

    node = MujocoNode(context=context)
    events = []
    primary = RuntimeError('injected active-session hold failure')
    cleanup_error = RuntimeError('injected ' + str(cleanup_failure) + ' cleanup failure')

    class OwnedViewer:
        m = None

        @contextmanager
        def lock(self):
            assert node._lock._is_owned()
            events.append('viewer lock enter')
            try:
                yield
            finally:
                events.append('viewer lock exit')

        def close(self):
            assert node._lock._is_owned()
            events.append('viewer close')
            if cleanup_failure == 'viewer':
                raise cleanup_error

    node._viewer = OwnedViewer()
    state = node._runtime.state()
    points = [TrajectoryPoint(1.0, state.position)]
    session = TrajectorySession(object(), points)
    session.active = _ActiveTrajectory(
        object(), points, state.position, state.time, session.done)
    assert session.begin()
    node._session = session
    node._set_control_owner(_ControlOwner.ACTION)

    def fail_hold():
        assert node._lock._is_owned()
        events.append('hold failure')
        raise primary

    original_action = node._destroy_action_server
    original_base = Node.destroy_node

    def destroy_action():
        assert not node._lock._is_owned()
        events.append('action destroy')
        original_action()
        if cleanup_failure == 'action':
            raise cleanup_error

    def destroy_base(value):
        assert value is node
        assert not node._lock._is_owned()
        events.append('base destroy')
        original_base(value)
        if cleanup_failure == 'base':
            raise cleanup_error

    monkeypatch.setattr(node._runtime, 'hold_current_position', fail_hold)
    monkeypatch.setattr(node, '_destroy_action_server', destroy_action)
    monkeypatch.setattr(Node, 'destroy_node', destroy_base)
    with pytest.raises(RuntimeError) as caught:
        node.destroy_node()

    assert events == ['viewer lock enter', 'hold failure', 'viewer lock exit',
                      'viewer close', 'action destroy', 'base destroy']
    if cleanup_failure is None:
        assert caught.value is primary
    else:
        assert caught.value is cleanup_error
        assert caught.value.__context__ is primary
    assert destroyed_nodes == [node]
    assert_resources_destroyed(node)
    assert rclpy.ok(context=context)
    # Failed stopping is not proof of completion or permission to release owner.
    assert session.phase is TrajectoryPhase.RUNNING
    assert not session.done.is_set()
    assert node._control_owner is _ControlOwner.ACTION
