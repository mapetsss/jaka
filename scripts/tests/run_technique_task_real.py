#!/usr/bin/env python3
"""Run the composed push/press/knead task through the real backend."""

import argparse
import json
import math
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from massage_msgs.action import ExecuteTechniqueTask
from massage_msgs.msg import TechniqueSegment
from rclpy.action import ActionClient, get_action_server_names_and_types_by_node
from sensor_msgs.msg import JointState
from massage_msgs.msg import RobotMsg


def require_real_domain():
    domain = int(os.environ.get("ROS_DOMAIN_ID", "-1"))
    if domain != 66 or os.environ.get("ROS_LOCALHOST_ONLY") == "1":
        raise RuntimeError(
            "真机测试必须使用 ROS_DOMAIN_ID=66 且 ROS_LOCALHOST_ONLY=0")
    return domain


def spin_until(node, future, timeout):
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError("ROS future 超时")
    return future.result()


def action_owners(node, action_name):
    owners = []
    for name, namespace in node.get_node_names_and_namespaces():
        for server_name, _ in get_action_server_names_and_types_by_node(
            node, name, namespace):
            if server_name == action_name:
                owners.append((name, namespace))
    return owners


def require_endpoint(node, action_name, owner, timeout=10.0):
    deadline = time.monotonic() + timeout
    while True:
        actual = action_owners(node, action_name)
        if actual == [owner]:
            return
        if actual:
            raise RuntimeError(
                f"真机 Action 端点不唯一或来源错误: {action_name}: {actual}")
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"等待真机 Action 端点发现超时: {action_name}: {actual}")
        rclpy.spin_once(node, timeout_sec=0.1)


def segment(segment_id, technique, point):
    item = TechniqueSegment()
    item.segment_id = segment_id
    item.technique = technique
    item.work_point.target_id = f"{segment_id}_target"
    item.work_point.revision = 1
    item.work_point.position.x = point[0]
    item.work_point.position.y = point[1]
    item.work_point.position.z = point[2]
    item.work_point.frame_id = "world"
    item.work_point.source = "real_three_technique_experiment"
    item.direction.revision = 1
    item.direction.surface_normal.z = 1.0
    item.direction.tangent_direction.y = 1.0
    item.direction.profile = "world_z_y"
    item.repetitions = 1
    item.transition_policy = TechniqueSegment.TRANSITION_RETURN_TO_STANDBY

    if technique == TechniqueSegment.TECHNIQUE_PUSH:
        length_mm = 80.0
        # Keep the short stroke, but use massage_air_real's 200 mm, 30/min
        # speed profile. Recomputing speed from 80 mm would silently slow it.
        air_length_mm = 200.0
        single_stroke_seconds = 60.0 / 30.0
        acceleration_mm_s2 = 500.0
        discriminant = (single_stroke_seconds ** 2 -
                        4.0 * air_length_mm / acceleration_mm_s2)
        push_speed_mm_s = 2.0 * air_length_mm / (
            single_stroke_seconds + math.sqrt(discriminant))
        item.push_direction_y = 1.0
        item.push_length = length_mm / 1000.0
        item.push_speed = push_speed_mm_s / 1000.0
        item.push_sample_period = 0.02
        item.push_maximum_speed = 0.5
    elif technique == TechniqueSegment.TECHNIQUE_PRESS:
        item.press_stroke = 0.004
        item.press_cycle_duration = math.pi * 4.0 / 8.0
        item.press_cycles = 1
        item.press_sample_period = 0.02
        item.press_maximum_speed = 0.05
    elif technique == TechniqueSegment.TECHNIQUE_KNEAD:
        item.knead_initial_direction_x = 1.0
        item.knead_radius = 0.025
        item.knead_cycle_duration = 1.0
        item.knead_cycles = 1
        item.knead_sample_period = 0.02
        item.knead_maximum_speed = 0.5
    else:
        raise ValueError("unknown technique")
    return item


def make_goal(execute):
    # P0 is the previously used work point. P1/P2 are 20 mm world-frame
    # offsets used by the isolated MuJoCo combination test.
    points = [
        (-0.471238630147741, 0.156275068796867, 0.281381721182422),
        (-0.451238630147741, 0.156275068796867, 0.281381721182422),
        (-0.471238630147741, 0.176275068796867, 0.281381721182422),
    ]
    goal = ExecuteTechniqueTask.Goal()
    goal.task_id = "real_three_technique_combination"
    goal.revision = 1
    goal.environment = ExecuteTechniqueTask.Goal.ENVIRONMENT_REAL
    goal.execution_mode = (
        ExecuteTechniqueTask.Goal.EXECUTION_FREE_SPACE if execute else
        ExecuteTechniqueTask.Goal.EXECUTION_PLAN_ONLY)
    goal.execute = execute
    goal.parameters_confirmed = execute
    goal.segments = [
        segment("push_p0", TechniqueSegment.TECHNIQUE_PUSH, points[0]),
        segment("press_p1", TechniqueSegment.TECHNIQUE_PRESS, points[1]),
        segment("knead_p2", TechniqueSegment.TECHNIQUE_KNEAD, points[2]),
    ]
    return goal


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--execute-real", action="store_true",
        help="send the real free-space Goal; without this flag only plan")
    parser.parse_args()
    print("旧真机组合客户端已退役；请使用 massage_task_client 正式常驻客户端。未创建节点或发送 Goal。", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main())
