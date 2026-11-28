#!/usr/bin/env python3
"""Submit one current-position technique using cadence, time, force and size."""
import argparse
import json
import math
import signal
import sys
import time
import uuid
import os
import fcntl
import tempfile
from pathlib import Path


def allocate_identity(technique):
    """Reuse a private client identity and atomically advance its replay revision."""
    state_home = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
    if not state_home.is_absolute():
        raise ValueError("XDG_STATE_HOME must be an absolute path")
    directory = state_home / "Zomassage_jaka"
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    state_file = directory / "current_technique_client.json"
    with (directory / "current_technique_client.lock").open("a") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
        if state_file.exists():
            try:
                state = json.loads(state_file.read_text())
                identity = state["client_id"]
                revision = state["last_revision"]
                if uuid.UUID(hex=identity).hex != identity or type(revision) is not int or \
                        revision < 1 or revision >= (1 << 64) - 1:
                    raise ValueError("invalid identity or exhausted revision")
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                raise ValueError(f"Invalid client state at {state_file}: {error}") from error
        else:
            identity, revision = uuid.uuid4().hex, 0
        revision += 1
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode="w", dir=directory, prefix=".current_technique_",
                                             delete=False) as stream:
                temporary = Path(stream.name)
                json.dump({"client_id": identity, "last_revision": revision}, stream)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, state_file)
            directory_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        return f"{technique}_{identity}", revision


def payload(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("technique", choices=("press", "push", "knead"))
    parser.add_argument("--frequency-per-min", type=float, required=True, help="complete cycles/min")
    parser.add_argument("--duration-s", type=float, required=True, help="total technique run time in s")
    parser.add_argument("--force-n", type=float, default=0.0, help="target N; 0 uses the configured default")
    parser.add_argument("--radius-mm", type=float, help="KNEAD radius in mm")
    parser.add_argument("--stroke-mm", type=float, help="PUSH outward stroke in mm")
    parser.add_argument("--dry-run", action="store_true", help="print payload without starting ROS")
    args = parser.parse_args(argv)
    for name, value in (("frequency-per-min", args.frequency_per_min), ("duration-s", args.duration_s)):
        if not math.isfinite(value) or value <= 0:
            parser.error(f"{name} must be finite > 0")
    if args.duration_s > 86400:
        parser.error("duration-s must be <= 86400")
    period = 60.0 / args.frequency_per_min
    if not math.isfinite(period) or period <= 0:
        parser.error("frequency-per-min produces an invalid period")
    count = args.duration_s / period
    if not math.isfinite(count) or count >= 257:
        parser.error("derived cycles exceed 256; reduce frequency or duration")
    if count < 1.0 and not math.isclose(count, 1.0, rel_tol=8 * sys.float_info.epsilon):
        parser.error(f"duration-s must cover a complete cycle ({period:g} s)")
    if not math.isfinite(args.force_n) or args.force_n < 0:
        parser.error("force-n must be finite >= 0")
    params = {"enabled": True, "frequency_per_min": args.frequency_per_min,
              "run_duration_s": args.duration_s, "force_n": args.force_n}
    for name, value, applicable in (("radius", args.radius_mm, "knead"),
                                     ("stroke", args.stroke_mm, "push")):
        if args.technique == applicable:
            if value is None or not math.isfinite(value) or value <= 0:
                parser.error(f"{name}-mm must be finite > 0 for {applicable}")
            params[f"{name}_mm"] = value
        elif value is not None:
            parser.error(f"{name}-mm applies only to {applicable}")
    goal = {"task_id": f"{args.technique}_{uuid.uuid4().hex}", "revision": 1,
            "technique": {"push": 0, "press": 1, "knead": 2}[args.technique], "parameters": params}
    return goal, args.dry_run


def execute(data):
    # A dry run never imports middleware or discovers a server.
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from massage_msgs.action import RunCurrentTechnique
    from rosidl_runtime_py.set_message import set_message_fields

    cancel_requested = False

    def interrupt(_signal, _frame):
        nonlocal cancel_requested
        cancel_requested = True

    old_handler = signal.signal(signal.SIGINT, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("run_technique_client_" + uuid.uuid4().hex[:12])
    client = ActionClient(node, RunCurrentTechnique, "/massage_task/run_current_technique")
    print(f"task_id={data['task_id']} revision={data['revision']}", flush=True)
    try:
        ready_deadline = time.monotonic() + 5.0
        while not client.wait_for_server(timeout_sec=0.1):
            if cancel_requested:
                return 130
            if time.monotonic() >= ready_deadline:
                print("Action server unavailable: /massage_task/run_current_technique", file=sys.stderr)
                return 1
        if cancel_requested:
            return 130
        goal = RunCurrentTechnique.Goal()
        set_message_fields(goal, data)

        def feedback(message):
            value = message.feedback
            print(f"stage={value.stage} completed_cycles={value.completed_cycles}", flush=True)

        if cancel_requested:
            return 130
        submitted = client.send_goal_async(goal, feedback_callback=feedback)
        acceptance_deadline = time.monotonic() + 5.0
        while not submitted.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= acceptance_deadline:
                print("Goal acceptance unknown; query the task and control identity", file=sys.stderr)
                return 1
        handle = submitted.result()
        if not handle.accepted:
            print("Goal rejected; check task-node diagnostics", file=sys.stderr)
            return 1
        finished = handle.get_result_async()
        cancellation = None
        cancel_deadline = None
        while not finished.done():
            if cancel_requested and cancellation is None:
                cancellation = handle.cancel_goal_async()
                cancel_deadline = time.monotonic() + 5.0
                print("Cancel requested; waiting for stop/recovery result", flush=True)
            rclpy.spin_once(node, timeout_sec=0.05)
            if cancel_deadline is not None and time.monotonic() >= cancel_deadline and not finished.done():
                print("Cancellation outcome unknown; query the task and control identity", file=sys.stderr)
                return 1
        wrapped = finished.result()
        value = wrapped.result
        print(f"success={value.success} completed_cycles={value.completed_cycles} "
              f"requested_s={value.requested_duration_s:g} run_s={value.actual_run_duration_s:g} "
              f"total_s={value.actual_duration_s:g} peak_force_n={value.maximum_force_n:g}", flush=True)
        print(value.message, flush=True)
        if not value.success or value.recovery_required:
            print(f"control_kind={value.control_kind} position_guard_id={value.position_guard_id} "
                  f"force_session_id={value.force_session_id} recovery_required={value.recovery_required}",
                  flush=True)
        complete = wrapped.status == 4 and value.success and not value.recovery_required
        return 130 if wrapped.status == 5 else (0 if complete else 1)
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        signal.signal(signal.SIGINT, old_handler)


def main(argv=None):
    data, dry_run = payload(argv)
    if dry_run:
        print(json.dumps(data, ensure_ascii=True, indent=2))
        return 0
    try:
        technique = {0: "push", 1: "press", 2: "knead"}[data["technique"]]
        data["task_id"], data["revision"] = allocate_identity(technique)
        return execute(data)
    except Exception as error:
        print(f"Technique client failed: {error}; task_id={data['task_id']}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
