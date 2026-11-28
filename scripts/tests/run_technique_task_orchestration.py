#!/usr/bin/env python3
"""Exercise the resident technique-task Action server against MuJoCo/MoveIt."""

import json
import os
import sys
import time
import argparse

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.action import ActionClient, get_action_server_names_and_types_by_node
from massage_msgs.action import ExecuteTechniqueTask
from massage_msgs.msg import TechniqueSegment


RUNNING = 4


def require_isolated_domain():
    domain = int(os.environ.get("ROS_DOMAIN_ID", "-1"))
    if not 1 <= domain <= 232 or domain == 66:
        raise RuntimeError(f"测试域无效: {domain}")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("测试必须设置 ROS_LOCALHOST_ONLY=1")
    return domain


def action_servers(node, action_name):
    found = []
    for name, namespace in node.get_node_names_and_namespaces():
        for server_name, _ in get_action_server_names_and_types_by_node(
            node, name, namespace
        ):
            if server_name == action_name:
                found.append((name, namespace))
    return found


def endpoint_snapshot(node):
    expected = {
        "/execute_trajectory": [("move_group", "/")],
        "/jaka_s5_controller/follow_joint_trajectory": [("massage_mujoco", "/")],
        "/massage_task/execute_technique_task": [
            ("technique_task_sim_node", "/")
        ],
    }
    return {
        action_name: action_servers(node, action_name)
        for action_name in expected
    }, expected


def assert_endpoints(node, timeout=15.0):
    deadline = time.monotonic() + timeout
    actual = {}
    expected = {}
    while time.monotonic() < deadline:
        actual, expected = endpoint_snapshot(node)
        if all(actual[name] == expected[name] for name in expected):
            return
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError(f"Action 端点不唯一或来源错误: actual={actual}, expected={expected}")


def segment(segment_id, technique, point, **parameters):
    item = TechniqueSegment()
    item.segment_id = segment_id
    item.technique = technique
    item.work_point.target_id = f"{segment_id}_target"
    item.work_point.revision = 1
    item.work_point.position.x = point[0]
    item.work_point.position.y = point[1]
    item.work_point.position.z = point[2]
    item.work_point.frame_id = "world"
    item.work_point.source = "orchestration_sim_test"
    item.direction.revision = 1
    item.direction.surface_normal.z = 1.0
    item.direction.tangent_direction.y = 1.0
    item.direction.profile = "world_z_y"
    item.repetitions = parameters.pop("repetitions", 1)
    item.transition_policy = TechniqueSegment.TRANSITION_RETURN_TO_STANDBY

    if technique == TechniqueSegment.TECHNIQUE_PUSH:
        item.push_direction_y = 1.0
        item.push_length = parameters.pop("length", 0.02)
        item.push_speed = parameters.pop("speed", 0.01)
        item.push_sample_period = 0.02
        item.push_maximum_speed = 0.02
    elif technique == TechniqueSegment.TECHNIQUE_PRESS:
        item.press_stroke = parameters.pop("stroke", 0.002)
        item.press_cycle_duration = parameters.pop("cycle_duration", 0.6)
        item.press_cycles = parameters.pop("cycles", 1)
        item.press_sample_period = 0.02
        item.press_maximum_speed = 0.02
    elif technique == TechniqueSegment.TECHNIQUE_KNEAD:
        item.knead_initial_direction_x = 1.0
        item.knead_radius = parameters.pop("radius", 0.004)
        item.knead_cycle_duration = parameters.pop("cycle_duration", 1.6)
        item.knead_cycles = parameters.pop("cycles", 1)
        item.knead_sample_period = 0.02
        item.knead_maximum_speed = 0.02
    else:
        raise ValueError(f"unknown technique: {technique}")
    if parameters:
        raise ValueError(f"unused segment parameters: {parameters}")
    return item


def goal(task_id, segments):
    value = ExecuteTechniqueTask.Goal()
    value.task_id = task_id
    value.revision = 1
    value.environment = ExecuteTechniqueTask.Goal.ENVIRONMENT_SIMULATION
    value.execution_mode = ExecuteTechniqueTask.Goal.EXECUTION_FREE_SPACE
    value.execute = True
    value.parameters_confirmed = False
    value.segments = segments
    return value


def spin_until(node, future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError("ROS future 超时")
    return future.result()


def send_goal(node, client, value, label, cancel_after=None):
    feedback = []
    began = time.monotonic()

    def on_feedback(message):
        item = message.feedback
        feedback.append(
            {
                "time": time.monotonic() - began,
                "phase": int(item.phase),
                "segment": item.current_segment_id,
                "index": int(item.current_segment_index),
            }
        )

    handle = spin_until(node, client.send_goal_async(value, on_feedback), 15.0)
    if handle is None:
        return None, feedback, None
    if cancel_after is not None:
        deadline = time.monotonic() + cancel_after
        while time.monotonic() < deadline:
            if any(item["phase"] == RUNNING for item in feedback):
                break
            rclpy.spin_once(node, timeout_sec=0.05)
        else:
            raise TimeoutError(f"{label} 未进入 running 阶段")
        cancel_response = spin_until(node, handle.cancel_goal_async(), 10.0)
    else:
        cancel_response = None
    result = spin_until(node, handle.get_result_async(), 240.0)
    return result, feedback, cancel_response


def send_conflict_goal(node, client, value):
    handle = spin_until(node, client.send_goal_async(value), 15.0)
    if handle is not None and handle.accepted:
        raise RuntimeError("已有任务运行时，第二个 Goal 未被拒绝")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--scenario", choices=("all", "normal", "cancel"), default="all")
    args = parser.parse_args()
    domain = require_isolated_domain()
    rclpy.init()
    node = rclpy.create_node("technique_task_orchestration_test")
    client = ActionClient(node, ExecuteTechniqueTask, "/massage_task/execute_technique_task")
    fjt_state = {"active": False, "execution_starts": 0}

    def on_fjt_status(message):
        active = any(
            item.status in (
                GoalStatus.STATUS_ACCEPTED,
                GoalStatus.STATUS_EXECUTING,
            )
            for item in message.status_list
        )
        if active and not fjt_state["active"]:
            fjt_state["execution_starts"] += 1
        fjt_state["active"] = active

    node.create_subscription(
        GoalStatusArray,
        "/jaka_s5_controller/follow_joint_trajectory/_action/status",
        on_fjt_status,
        10,
    )
    try:
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("组合任务 Action server 未就绪")
        assert_endpoints(node)

        points = [
            (-0.4712386301, 0.1562750688, 0.2813817212),
            (-0.4512386301, 0.1562750688, 0.2813817212),
            (-0.4712386301, 0.1762750688, 0.2813817212),
        ]
        normal_result = None
        normal_feedback = []
        if args.scenario in ("all", "normal"):
            normal_goal = goal(
                "orchestration_normal",
                [
                    segment("push_p0", 0, points[0]),
                    segment("press_p1", 1, points[1], cycles=1),
                    segment("knead_p2", 2, points[2], cycles=1),
                ],
            )
            normal_result, normal_feedback, _ = send_goal(
                node, client, normal_goal, "normal")
            if normal_result is None or normal_result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f"多段任务失败: {normal_result}")
            if not normal_result.result.success:
                raise RuntimeError(f"多段任务业务失败: {normal_result.result.message}")
            if normal_result.result.completed_segments != 3:
                raise RuntimeError(
                    f"完成段数异常: {normal_result.result.completed_segments}"
                )
            normal_segments = [
                item["segment"] for item in normal_feedback if item["phase"] == RUNNING
            ]
            if not {"push_p0", "press_p1", "knead_p2"}.issubset(normal_segments):
                raise RuntimeError(f"未观察到全部段的 running 反馈: {normal_segments}")

        long_result = None
        long_feedback = []
        if args.scenario in ("all", "cancel"):
            assert_endpoints(node)
            long_goal = goal(
                "orchestration_cancel_owner",
                [segment("long_press", 1, points[0], cycles=20, cycle_duration=1.0)],
            )
            conflict_goal = goal(
                "orchestration_conflict", [segment("conflict_push", 0, points[1])]
            )
            began = time.monotonic()

            def on_long_feedback(message):
                item = message.feedback
                long_feedback.append(
                    {
                        "time": time.monotonic() - began,
                        "phase": int(item.phase),
                        "segment": item.current_segment_id,
                        "index": int(item.current_segment_index),
                    }
                )

            long_handle = spin_until(
                node, client.send_goal_async(long_goal, on_long_feedback), 15.0)
            if long_handle is None:
                raise RuntimeError("取消测试的首个 Goal 未被接受")
            deadline = time.monotonic() + 90.0
            while time.monotonic() < deadline:
                if any(item["phase"] == RUNNING for item in long_feedback):
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
            else:
                raise TimeoutError("取消测试未进入 running 阶段")
            assert_endpoints(node)
            deadline = time.monotonic() + 90.0
            # direct_joint_transfer uses PTP for standby, workpoint approach,
            # and return; the technique trajectory is the third FJT execution.
            required_execution_starts = 3
            while (time.monotonic() < deadline and
                   fjt_state["execution_starts"] < required_execution_starts):
                rclpy.spin_once(node, timeout_sec=0.05)
            if (fjt_state["execution_starts"] < required_execution_starts or
                not fjt_state["active"]):
                raise TimeoutError(
                    "取消测试未观察到进入手法轨迹的 FJT 执行")
            send_conflict_goal(node, client, conflict_goal)
            cancel_response = spin_until(node, long_handle.cancel_goal_async(), 10.0)
            long_result = spin_until(node, long_handle.get_result_async(), 240.0)
            if cancel_response is None or not cancel_response.goals_canceling:
                raise RuntimeError("取消请求没有被 Action server 接受")
            if long_result is None or long_result.status != GoalStatus.STATUS_CANCELED:
                raise RuntimeError(f"段间打断未返回 CANCELED: {long_result}")
            if long_result.result.success:
                raise RuntimeError("被取消任务错误地返回 success=true")
            if not any(item["phase"] == RUNNING for item in long_feedback):
                raise RuntimeError("取消测试未进入 running")
            deadline = time.monotonic() + 10.0
            while time.monotonic() < deadline and fjt_state["active"]:
                rclpy.spin_once(node, timeout_sec=0.05)
            if fjt_state["active"]:
                raise RuntimeError("取消后 FJT 仍保持活动")
            assert_endpoints(node)

        print(
            json.dumps(
                {
                    "domain": domain,
                    "normal": None if normal_result is None else {
                        "code": normal_result.status,
                        "completed_segments": normal_result.result.completed_segments,
                        "feedback_samples": len(normal_feedback),
                    },
                    "cancel": None if long_result is None else {
                        "code": long_result.status,
                        "completed_segments": long_result.result.completed_segments,
                        "stop_confirmed": long_result.result.stop_confirmed,
                        "recovery_confirmed": long_result.result.recovery_confirmed,
                        "feedback_samples": len(long_feedback),
                        "fjt_execution_starts": fjt_state["execution_starts"],
                    },
                    "endpoints": "unique",
                },
                ensure_ascii=False,
            )
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
