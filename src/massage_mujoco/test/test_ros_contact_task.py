"""Exercise simulator ownership and cancellation through real local ROS services."""
import json
import time

import pytest
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.ros_node import MujocoNode
from massage_mujoco.test_isolation import prepare_test_domain, assert_mujoco_endpoints


@pytest.mark.parametrize('outcome', ['complete', 'cancel', 'stale'])
def test_task_owns_simulator_and_exits_with_measured_unload(outcome):
    context = Context()
    rclpy.init(context=context, domain_id=prepare_test_domain())
    server = client = executor = action = None
    try:
        server = MujocoNode(context=context, parameter_overrides=[
            Parameter('contact_task_fixture', value=True),
            Parameter('contact_task_technique', value='knead'),
            Parameter('realtime_factor', value=2.0)])
        client = Node('physical_task_test', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(server)
        executor.add_node(client)
        start = client.create_client(Trigger, '/massage_mujoco/contact_task/start')
        stop = client.create_client(Trigger, '/massage_mujoco/contact_task/cancel')
        hold = client.create_client(Trigger, '/massage_mujoco/set_hold_mode')
        messages = []
        subscription = client.create_subscription(
            String, '/massage_mujoco/contact_task/status', lambda m: messages.append(json.loads(m.data)), 10)
        action = ActionClient(client, FollowJointTrajectory, '/jaka_s5_controller/follow_joint_trajectory')

        def wait_for(predicate, timeout=15):
            deadline = time.monotonic() + timeout
            while not predicate():
                assert time.monotonic() < deadline
                executor.spin_once(timeout_sec=0.01)

        def call(service):
            assert service.wait_for_service(timeout_sec=3)
            future = service.call_async(Trigger.Request())
            wait_for(future.done)
            return future.result()

        assert action.wait_for_server(timeout_sec=3)
        wait_for(lambda: client.count_publishers('/joint_states') == 1)
        assert_mujoco_endpoints(client)
        assert call(start).success
        assert not call(start).success
        assert not call(hold).success
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        point = JointTrajectoryPoint(positions=server._runtime.state().position.tolist())
        point.time_from_start.sec = 1
        goal.trajectory.points = [point]
        future = action.send_goal_async(goal)
        wait_for(future.done)
        assert not future.result().accepted
        wait_for(lambda: server._contact_task.state == 'TECHNIQUE')
        if outcome == 'cancel':
            assert call(stop).success
        elif outcome == 'stale':
            # Simulate a clock gap while the pad is physically compressed.
            server._contact_task.previous_time -= 0.201
        wait_for(lambda: server._contact_task.finished)
        expected = {'complete': 'COMPLETE', 'cancel': 'CANCELED', 'stale': 'FAULT'}[outcome]
        assert server._contact_task.state == expected, server._contact_task.fault
        wait_for(lambda: messages and messages[-1]['state'] == expected)
        if outcome == 'stale':
            assert not messages[-1]['recovery_confirmed']
            assert messages[-1]['force'] > 0.5
            assert server._control_owner.value == 'CONTACT_TASK'
            assert not call(hold).success
            assert not call(start).success
            future = action.send_goal_async(goal)
            wait_for(future.done)
            assert not future.result().accepted
        else:
            assert messages[-1]['recovery_confirmed']
            assert messages[-1]['force'] < 0.05
            assert server._control_owner.value == 'IDLE'
        assert not call(stop).success
    finally:
        if executor is not None:
            executor.shutdown()
        if action is not None:
            action.destroy()
        if client is not None:
            client.destroy_node()
        if server is not None:
            server.destroy_node()
        rclpy.try_shutdown(context=context)
