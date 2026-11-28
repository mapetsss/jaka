#!/usr/bin/env python3
"""Run one isolated MuJoCo profile case and verify launch teardown."""

import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy

from run_technique_task_orchestration import endpoint_snapshot
from run_technique_task_orchestration import require_isolated_domain


def circle_metrics(samples):
    points = np.asarray([sample[1:4] for sample in samples], dtype=float)
    x, y, z = points.T
    design = np.column_stack((2.0 * x, 2.0 * y, np.ones(len(points))))
    center_x, center_y, constant = np.linalg.lstsq(
        design, x * x + y * y, rcond=None)[0]
    radius = math.sqrt(constant + center_x * center_x + center_y * center_y)
    radial_error = np.hypot(x - center_x, y - center_y) - radius
    return {
        "radius_mm": round(radius * 1000.0, 3),
        "radial_rms_mm": round(math.sqrt(np.mean(radial_error**2)) * 1000.0, 3),
        "z_span_mm": round(np.ptp(z) * 1000.0, 3),
    }


def verify_execution_log(log_text, rounds, tcp_samples, target_tcp_samples):
    """Prove direct workpoint transfers, speed settings and serialized execution."""
    ready = re.search(r"TECHNIQUE_TASK_SIM_READY .*ptp_max_speed=([0-9.]+) "
                      r"ptp_max_acceleration=([0-9.]+) velocity_scale=([0-9.]+) "
                      r"acceleration_scale=([0-9.]+)", log_text)
    if not ready or tuple(map(float, ready.groups())) != (1.0, 0.6, 1.0, 0.6):
        raise RuntimeError("PTP 转场参数未与空中轨迹一致")
    if "TECHNIQUE_TASK_SIM_STOP max_concurrent_execution=1" not in log_text:
        raise RuntimeError("执行器未确认单轨迹串行和正常退出")
    events = re.findall(
        r"TECHNIQUE_EXECUTION_END request=([^ ]+) motion=([^ ]+) "
        r"success=(true|false)", log_text)
    timed_events = re.findall(
        r"\[([0-9]+\.[0-9]+)\].*TECHNIQUE_EXECUTION_(BEGIN|END) "
        r"request=([^ ]*execute_technique_1_segment_1) motion=(LIN|CIRC)",
        log_text)
    expected_suffixes = [
        ("push_p0", "move_standby", "PTP"),
        ("push_p0", "move_technique_start", "PTP"),
        ("push_p0", "execute_technique", "LIN"),
        ("press_p1", "move_technique_start", "PTP"),
        ("press_p1", "execute_technique", "LIN"),
        ("knead_p2", "move_technique_start", "PTP"),
        ("knead_p2", "execute_technique", "CIRC"),
        ("knead_p2", "return_standby", "PTP"),
    ]
    counts = []
    technique_durations = []
    tcp_geometry = []
    circle_tracking = []
    for round_index in range(1, rounds + 1):
        prefix = f"short_real_profile_in_mujoco_round_{round_index}/segment/"
        actual = []
        rejected_starts = 0
        for request, motion, success in events:
            if not request.startswith(prefix):
                continue
            path = request[len(prefix):]
            segment = path.split("/", 1)[0]
            phase = path.split("/", 2)[-1]
            if success == "false":
                if motion != "PTP" or "move_technique_start_execution" not in phase:
                    raise RuntimeError(f"非起点门禁失败: {request}")
                rejected_starts += 1
                continue
            matched = next((name for name in (
                "move_standby", "move_technique_start", "execute_technique",
                "return_standby") if name in phase), None)
            actual.append((segment, matched, motion))
        if actual != expected_suffixes:
            raise RuntimeError(
                f"第 {round_index} 轮执行顺序不是直接段间 PTP: {actual}")
        counts.append(rejected_starts)
        if rejected_starts:
            raise RuntimeError(
                f"第 {round_index} 轮段间起点仍需拒绝重规划 {rejected_starts} 次")
        durations = {}
        geometry = {}
        circle = None
        expected_times = {
            "push_p0": 0.080 / 0.11270166537925831,
            "press_p1": math.pi * 0.004 / 0.008,
            "knead_p2": 1.0,
        }
        for segment, expected in expected_times.items():
            relevant = [(float(stamp), event) for stamp, event, request, _ in timed_events
                        if request.startswith(prefix + segment + "/")]
            if len(relevant) != 2 or [event for _, event in relevant] != ["BEGIN", "END"]:
                raise RuntimeError(f"第 {round_index} 轮 {segment} 缺少执行时序证据")
            elapsed = relevant[1][0] - relevant[0][0]
            if not 0.90 * expected <= elapsed <= 1.25 * expected:
                raise RuntimeError(
                    f"第 {round_index} 轮 {segment} 执行时间 {elapsed:.3f}s "
                    f"偏离目标 {expected:.3f}s")
            durations[segment] = round(elapsed, 3)
            actual = [sample for sample in tcp_samples
                      if relevant[0][0] <= sample[0] <= relevant[1][0]]
            if len(actual) < 5:
                raise RuntimeError(f"第 {round_index} 轮 {segment} TCP 采样不足")
            spans = [max(sample[axis] for sample in actual) -
                     min(sample[axis] for sample in actual)
                     for axis in (1, 2, 3)]
            if segment == "push_p0" and not 0.065 <= spans[1] <= 0.090:
                raise RuntimeError(f"推法实际 Y 行程异常: {spans[1]:.4f}m")
            if segment == "press_p1" and not 0.003 <= spans[2] <= 0.005:
                raise RuntimeError(f"按法实际 Z 行程异常: {spans[2]:.4f}m")
            if segment == "knead_p2" and not (
                0.049 <= spans[0] <= 0.051 and 0.049 <= spans[1] <= 0.051 and
                spans[2] <= 0.001):
                raise RuntimeError(
                    f"揉法实际 XYZ 跨度异常: {spans}")
            geometry[segment] = {
                "samples": len(actual),
                "span_xyz_mm": [round(value * 1000.0, 2) for value in spans],
            }
            if segment == "knead_p2":
                target = [sample for sample in target_tcp_samples
                          if relevant[0][0] <= sample[0] <= relevant[1][0]]
                if len(target) < 5:
                    raise RuntimeError(f"第 {round_index} 轮揉法目标 TCP 采样不足")
                circle = {
                    "actual": circle_metrics(actual),
                    "target": circle_metrics(target),
                }
                if not (24.5 <= circle["actual"]["radius_mm"] <= 25.5 and
                        circle["actual"]["radial_rms_mm"] <= 0.2 and
                        circle["target"]["z_span_mm"] <= 0.1):
                    raise RuntimeError(
                        f"第 {round_index} 轮揉法圆轨迹精度异常: {circle}")
        technique_durations.append(durations)
        tcp_geometry.append(geometry)
        circle_tracking.append(circle)
    return {"route": "initial standby -> push -> PTP press -> PTP knead -> final standby",
            "ptp_max_speed_rad_s": 1.0, "ptp_effective_acceleration_rad_s2": 0.36,
            "start_refreshes_by_round": counts,
            "technique_action_durations_s": technique_durations,
            "tcp_geometry_by_round": tcp_geometry,
            "circle_tracking_by_round": circle_tracking,
            "successful_motions_per_round": len(expected_suffixes)}


def stop_launch(process):
    if process is None or process.poll() is not None:
        return {"returncode": None if process is None else process.returncode,
                "forced": False}
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=20)
        return {"returncode": process.returncode, "forced": False}
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
            return {"returncode": process.returncode, "forced": True}
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
            return {"returncode": process.returncode, "forced": True}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--rounds", type=int, default=1)
    parser.add_argument("--tcp-sample-period", type=float, default=0.05)
    args = parser.parse_args()
    if args.rounds < 1:
        raise ValueError("--rounds 必须为正整数")
    if not 0.005 <= args.tcp_sample_period <= 0.05:
        raise ValueError("--tcp-sample-period 必须在 [0.005, 0.05] 秒")
    domain = require_isolated_domain()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init(domain_id=domain)
    monitor = rclpy.create_node("technique_profile_session_monitor")
    launch = None
    case = None
    summary = {"domain": domain, "hardware": False, "viewer": False}
    try:
        rclpy.spin_once(monitor, timeout_sec=0.3)
        if monitor.get_node_names_and_namespaces() != [
                ("technique_profile_session_monitor", "/")]:
            raise RuntimeError("测试域已有 ROS 节点，拒绝启动仿真")
        with (output / "launch.log").open("w") as launch_log:
            # 观测专用入口与正式入口共用装配实现；日志验收不再依赖生产装饰器。
            source = Path("src/massage_bringup/launch/technique_task_orchestration_sim.launch.py").read_text()
            marker = 'executable="technique_task_sim_node"'
            if source.count(marker) != 1:
                raise RuntimeError("仿真 launch 入口结构不符")
            fixture_launch = output / "profile.launch.py"
            fixture_launch.write_text(source.replace(marker,
                'executable="technique_profile_sim_fixture"'))
            launch = subprocess.Popen(
                ["ros2", "launch", str(fixture_launch),
                 f"simulation_domain_id:={domain}",
                 f"tcp_diagnostic_publish_period:={args.tcp_sample_period}"],
                stdout=launch_log, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, start_new_session=True)
            deadline = time.monotonic() + 60.0
            while time.monotonic() < deadline:
                if launch.poll() is not None:
                    raise RuntimeError("仿真系统启动期间退出")
                actual, expected = endpoint_snapshot(monitor)
                if all(actual[name] == expected[name] for name in expected):
                    break
                for name in expected:
                    if actual[name] and actual[name] != expected[name]:
                        raise RuntimeError(
                            f"仿真 Action 端点来源错误: {name}: {actual[name]}")
                rclpy.spin_once(monitor, timeout_sec=0.1)
            else:
                raise TimeoutError("仿真 Action 端点发现超时")

            with (output / "probe.log").open("w") as probe_log:
                case = subprocess.run(
                    [sys.executable, "-B",
                     "scripts/tests/run_technique_task_profile_sim.py",
                     "--rounds", str(args.rounds),
                     "--samples-output", str(output / "tcp_samples.json"),
                     "--target-samples-output", str(output / "target_tcp_samples.json"),
                     "--joint-samples-output", str(output / "joint_samples.json")],
                    stdout=probe_log, stderr=subprocess.STDOUT,
                    stdin=subprocess.DEVNULL, timeout=120,
                    start_new_session=True, check=False)
            summary["probe_returncode"] = case.returncode
            print((output / "probe.log").read_text(), end="", flush=True)
    except BaseException as error:
        summary["error"] = repr(error)
    finally:
        summary["launch_cleanup"] = stop_launch(launch)
        if summary.get("probe_returncode") == 0:
            try:
                summary["route_verification"] = verify_execution_log(
                    (output / "launch.log").read_text(), args.rounds,
                    json.loads((output / "tcp_samples.json").read_text()),
                    json.loads((output / "target_tcp_samples.json").read_text()))
            except Exception as error:
                summary["route_error"] = repr(error)
        deadline = time.monotonic() + 5.0
        remaining = []
        while time.monotonic() < deadline:
            rclpy.spin_once(monitor, timeout_sec=0.1)
            remaining = [entry for entry in monitor.get_node_names_and_namespaces()
                         if entry != ("technique_profile_session_monitor", "/")]
            if not remaining:
                break
        summary["remaining_nodes"] = remaining
        monitor.destroy_node()
        rclpy.shutdown()
        summary["pass"] = (
            summary.get("probe_returncode") == 0 and
            not summary.get("error") and
            not summary.get("route_error") and
            not summary["launch_cleanup"]["forced"] and
            summary["launch_cleanup"]["returncode"] == 0 and
            not remaining)
        (output / "summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2))
        print("PROFILE_SESSION_RESULT", json.dumps(summary, ensure_ascii=False),
              flush=True)
    return 0 if summary["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
