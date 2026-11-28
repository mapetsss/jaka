#!/usr/bin/env python3
"""Run the real short-path task profile against isolated MuJoCo/MoveIt."""

import json
import math
from pathlib import Path
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PoseStamped
from massage_mujoco.test_isolation import assert_mujoco_endpoints
from massage_msgs.action import ExecuteTechniqueTask
from massage_msgs.msg import TechniqueSegment
from rclpy.action import ActionClient

from run_technique_task_orchestration import assert_endpoints, require_isolated_domain
from run_technique_task_orchestration import send_goal
from run_technique_task_real import make_goal


def match_air_speed_profile(goal):
    """Keep short geometry, but use the confirmed air-test speed settings."""
    push, press, knead = goal.segments
    assert push.technique == TechniqueSegment.TECHNIQUE_PUSH
    assert press.technique == TechniqueSegment.TECHNIQUE_PRESS
    assert knead.technique == TechniqueSegment.TECHNIQUE_KNEAD
    # massage_air_real's 200 mm, 30/min, 500 mm/s^2 push profile.
    air_length_mm = 200.0
    air_period_s = 60.0 / 30.0
    air_acceleration_mm_s2 = 500.0
    discriminant = air_period_s ** 2 - 4.0 * air_length_mm / air_acceleration_mm_s2
    air_speed = (
        2.0 * air_length_mm / (air_period_s + math.sqrt(discriminant)) / 1000.0
    )
    if not math.isclose(push.push_speed, air_speed, rel_tol=1e-6):
        raise RuntimeError("短推程速度未对齐空中轨迹")
    if not math.isclose(push.push_length, 0.080, abs_tol=1e-9):
        raise RuntimeError("短推程尺寸意外改变")
    if not math.isclose(press.press_stroke, 0.004, abs_tol=1e-9):
        raise RuntimeError("按法短行程意外改变")
    if not math.isclose(
        math.pi * press.press_stroke / press.press_cycle_duration,
        0.008, rel_tol=1e-6
    ):
        raise RuntimeError("按法速度未对齐空中轨迹 8 mm/s")
    if not math.isclose(knead.knead_cycle_duration, 1.0, abs_tol=1e-9):
        raise RuntimeError("揉法节拍未对齐空中轨迹 60 rpm")
    if not math.isclose(knead.knead_radius, 0.025, abs_tol=1e-9):
        raise RuntimeError("揉法半径未对齐空中轨迹 25 mm")
    return {
        "push_length_mm": push.push_length * 1000.0,
        "push_speed_mm_s": round(push.push_speed * 1000.0, 3),
        "press_stroke_mm": press.press_stroke * 1000.0,
        "press_nominal_speed_mm_s": 8.0,
        "press_period_s": round(press.press_cycle_duration, 3),
        "knead_radius_mm": knead.knead_radius * 1000.0,
        "knead_rpm": 60.0 / knead.knead_cycle_duration,
        "knead_nominal_tangential_speed_mm_s": round(
            2.0 * math.pi * knead.knead_radius * 1000.0 /
            knead.knead_cycle_duration, 3),
    }


def main():
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--samples-output")
    parser.add_argument("--target-samples-output")
    parser.add_argument("--joint-samples-output")
    args = parser.parse_args()
    if args.rounds < 1:
        raise ValueError("--rounds 必须为正整数")
    domain = require_isolated_domain()
    rclpy.init(domain_id=domain)
    node = rclpy.create_node("technique_task_profile_sim_test")
    client = ActionClient(
        node, ExecuteTechniqueTask, "/massage_task/execute_technique_task")
    samples = []
    target_samples = []
    joint_samples = []

    def on_tcp(message):
        position = message.pose.position
        samples.append([time.time(), position.x, position.y, position.z])

    tcp_subscription = node.create_subscription(
        PoseStamped, "/massage_mujoco/tcp/actual_pose", on_tcp, 10)
    def on_target_tcp(message):
        position = message.pose.position
        target_samples.append([time.time(), position.x, position.y, position.z])

    target_subscription = node.create_subscription(
        PoseStamped, "/massage_mujoco/tcp/target_pose", on_target_tcp, 10)
    def on_joint_state(message):
        joint_samples.append([
            time.time(), list(message.reference.positions),
            list(message.feedback.positions), list(message.output.effort)])

    joint_subscription = node.create_subscription(
        JointTrajectoryControllerState,
        "/jaka_s5_controller/controller_state", on_joint_state, 10)
    try:
        if not client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("MuJoCo 组合任务 Action server 未就绪")
        assert_endpoints(node)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            publishers = node.get_publishers_info_by_topic("/joint_states")
            if publishers:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        assert_mujoco_endpoints(node)

        rounds = []
        profile = None
        for round_index in range(args.rounds):
            goal = make_goal(True)
            profile = match_air_speed_profile(goal)
            goal.task_id = f"short_real_profile_in_mujoco_round_{round_index + 1}"
            goal.environment = ExecuteTechniqueTask.Goal.ENVIRONMENT_SIMULATION
            goal.parameters_confirmed = False
            assert_endpoints(node)
            assert_mujoco_endpoints(node)
            began = time.monotonic()
            result, feedback, _ = send_goal(
                node, client, goal, f"real_short_profile_round_{round_index + 1}")
            elapsed = time.monotonic() - began
            if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(
                    f"第 {round_index + 1} 轮同参数仿真组合失败: {result}")
            if not result.result.success or result.result.completed_segments != 3:
                raise RuntimeError(f"仿真业务失败: {result.result}")
            observed = {item["segment"] for item in feedback if item["phase"] == 4}
            if observed != {"push_p0", "press_p1", "knead_p2"}:
                raise RuntimeError(f"仿真反馈未覆盖三种手法: {sorted(observed)}")
            assert_endpoints(node)
            assert_mujoco_endpoints(node)
            rounds.append({
                "round": round_index + 1,
                "status": result.status,
                "completed_segments": result.result.completed_segments,
                "elapsed_s": round(elapsed, 3),
                "running_segments": sorted(observed),
                "feedback_samples": len(feedback),
            })
        print(json.dumps({
            "domain": domain,
            "profile": profile,
            "backend": "MuJoCo/MoveIt; short geometry with air-test speed settings",
            "rounds": rounds,
            "tcp_samples": len(samples),
            "endpoints": "unique",
        }, ensure_ascii=False))
        if args.samples_output:
            Path(args.samples_output).write_text(json.dumps(samples))
        if args.target_samples_output:
            Path(args.target_samples_output).write_text(json.dumps(target_samples))
        if args.joint_samples_output:
            Path(args.joint_samples_output).write_text(json.dumps(joint_samples))
        return 0
    finally:
        node.destroy_subscription(tcp_subscription)
        node.destroy_subscription(target_subscription)
        node.destroy_subscription(joint_subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    exit_code = main()
    print(f"PROFILE_SIM_EXIT {exit_code}", flush=True)
    raise SystemExit(exit_code)
