"""Check startup ownership and cleanup with failures, without creating ROS nodes."""

from pathlib import Path
import runpy
from unittest.mock import Mock

import pytest


run_ros_node = runpy.run_path(str(
    Path(__file__).parents[1] / "massage_mujoco/node_lifecycle.py"))["run_ros_node"]


def resources(failure=None):
    events = []

    def step(name, result=None):
        def operation(*args, **kwargs):
            events.append(name)
            if failure == name:
                raise RuntimeError(name)
            return result
        return operation

    ros = Mock()
    ros.init.side_effect = step("init")
    ros.ok.return_value = True
    ros.shutdown.side_effect = step("context_shutdown")
    node = Mock()
    node.destroy_node.side_effect = step("node_destroy")
    executor = Mock()
    executor.add_node.side_effect = step("add_node")
    executor.spin.side_effect = step("spin")
    executor.shutdown.side_effect = step("executor_shutdown")
    return events, ros, node, executor, step


@pytest.mark.parametrize("failure, expected", [
    ("init", ["init"]),
    ("node_create", ["init", "node_create", "context_shutdown"]),
    ("executor_create", ["init", "node_create", "executor_create",
                         "node_destroy", "context_shutdown"]),
    ("add_node", ["init", "node_create", "executor_create", "add_node",
                  "executor_shutdown", "node_destroy", "context_shutdown"]),
    ("spin", ["init", "node_create", "executor_create", "add_node", "spin",
              "executor_shutdown", "node_destroy", "context_shutdown"]),
    ("executor_shutdown", ["init", "node_create", "executor_create", "add_node", "spin",
                           "executor_shutdown", "node_destroy", "context_shutdown"]),
    ("node_destroy", ["init", "node_create", "executor_create", "add_node", "spin",
                      "executor_shutdown", "node_destroy", "context_shutdown"]),
])
def test_partial_startup_and_cleanup_failures_still_release_owned_resources(failure, expected):
    events, ros, node, executor, step = resources(failure)
    with pytest.raises(RuntimeError, match=failure):
        run_ros_node(ros=ros, node_factory=step("node_create", node),
                     executor_factory=step("executor_create", executor))
    assert events == expected


def test_normal_exit_keeps_cleanup_order_and_forwards_arguments():
    events, ros, node, executor, step = resources()
    run_ros_node(ros=ros, node_factory=step("node_create", node),
                 executor_factory=step("executor_create", executor), args=["--ros-args"])
    assert events == ["init", "node_create", "executor_create", "add_node", "spin",
                      "executor_shutdown", "node_destroy", "context_shutdown"]
    ros.init.assert_called_once_with(args=["--ros-args"])


def test_keyboard_interrupt_exits_cleanly_and_does_not_shutdown_context_twice():
    events, ros, node, executor, step = resources()
    executor.spin.side_effect = KeyboardInterrupt
    ros.ok.return_value = False
    run_ros_node(ros=ros, node_factory=step("node_create", node),
                 executor_factory=step("executor_create", executor))
    assert events[-2:] == ["executor_shutdown", "node_destroy"]
    ros.shutdown.assert_not_called()
