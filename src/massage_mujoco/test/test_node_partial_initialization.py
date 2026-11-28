"""Execute actual node lifecycle methods with injected startup/resource failures.

Extract only the lifecycle methods so this check needs neither ROS nor MuJoCo.
The production initializer is replaced, not the constructor or cleanup code.
Full simulator initialization remains a separate environment-dependent check.
"""

import ast
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
import threading

import pytest


def node_class(events, base_result=None, base_failure=False):
    source = Path(__file__).parents[1] / "massage_mujoco/ros_node.py"
    tree = ast.parse(source.read_text())
    node = next(item for item in tree.body if isinstance(item, ast.ClassDef)
                and item.name == "MujocoNode")
    lifecycle = {"__init__", "_close_viewer", "_destroy_action_server", "destroy_node"}
    node.body = [item for item in node.body if isinstance(item, ast.FunctionDef)
                 and item.name in lifecycle]

    class BaseNode:
        def __init__(self, name, **kwargs):
            events.append("base_create")

        def destroy_node(self):
            events.append("base_destroy")
            if base_failure:
                raise RuntimeError("base_destroy")
            return base_result

    namespace = {
        "Node": BaseNode, "ExitStack": ExitStack, "threading": threading,
        "rclpy": SimpleNamespace(get_default_context=lambda: SimpleNamespace(
            get_domain_id=lambda: 80)),
    }
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(source), "exec"), namespace)
    return namespace["MujocoNode"]


def initialized_node(events, failure=None, cleanup_failure=None):
    Node = node_class(events)

    class Resource:
        def __init__(self, name):
            self.name = name
            self.m = None  # Viewer has completed shutdown; no timing wait needed.

        def close(self):
            events.append("viewer_close")
            if (cleanup_failure or failure) == "viewer_close":
                raise RuntimeError("viewer_close")

        def destroy(self):
            events.append("action_destroy")
            if (cleanup_failure or failure) == "action_destroy":
                raise RuntimeError("action_destroy")

    class TestNode(Node):
        def _initialize(self):
            events.append("initialize")
            if failure == "before_viewer":
                raise RuntimeError(failure)
            self._viewer = Resource("viewer")
            if failure == "after_viewer":
                raise RuntimeError(failure)
            self._action_server = Resource("action")
            if failure == "after_action":
                raise RuntimeError(failure)

    # _close_viewer uses the real time module after viewer.close().
    import time
    Node._close_viewer.__globals__["time"] = time
    return TestNode()


@pytest.mark.parametrize("failure, cleanup", [
    ("before_viewer", ["base_destroy"]),
    ("after_viewer", ["viewer_close", "base_destroy"]),
    ("after_action", ["viewer_close", "action_destroy", "base_destroy"]),
])
def test_constructor_failure_releases_only_acquired_resources(failure, cleanup):
    events = []
    with pytest.raises(RuntimeError, match=failure):
        initialized_node(events, failure)
    assert events == ["base_create", "initialize", *cleanup]


@pytest.mark.parametrize("failure", [None, "viewer_close", "action_destroy"])
def test_normal_destruction_attempts_remaining_cleanup_after_failure(failure):
    events = []
    node = initialized_node(events, failure)
    assert events == ["base_create", "initialize"]  # construction retains resources
    if failure:
        with pytest.raises(RuntimeError, match=failure):
            node.destroy_node()
    else:
        node.destroy_node()
    assert events[2:] == ["viewer_close", "action_destroy", "base_destroy"]


def test_hardware_domain_rejected_before_base_node_creation():
    events = []
    Node = node_class(events)
    context = SimpleNamespace(get_domain_id=lambda: 66)
    with pytest.raises(RuntimeError, match="hardware ROS domain 66"):
        Node(context=context)
    assert events == []


@pytest.mark.parametrize("cleanup_failure", ["viewer_close", "action_destroy"])
def test_startup_and_cleanup_failure_preserve_error_chain_and_release_base(cleanup_failure):
    events = []
    with pytest.raises(RuntimeError, match=cleanup_failure) as error:
        initialized_node(events, failure="after_action", cleanup_failure=cleanup_failure)
    assert events == ["base_create", "initialize", "viewer_close", "action_destroy", "base_destroy"]
    assert str(error.value.__context__) == "after_action"


@pytest.mark.parametrize("result", [True, False])
def test_destroy_preserves_base_return_value(result):
    events = []
    Node = node_class(events, base_result=result)
    Node._initialize = lambda self: None
    assert Node().destroy_node() is result
    assert events == ["base_create", "base_destroy"]


def test_base_cleanup_failure_retains_prior_error_chain():
    events = []
    Node = node_class(events, base_failure=True)
    Node._initialize = lambda self: None
    node = Node()
    def fail():
        raise RuntimeError("action_destroy")
    node._destroy_action_server = fail
    with pytest.raises(RuntimeError, match="base_destroy") as error:
        node.destroy_node()
    assert str(error.value.__context__) == "action_destroy"
    assert events[-1] == "base_destroy"
