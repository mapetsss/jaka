#!/usr/bin/env python3
"""Send a single force descent goal; parsing never initializes ROS."""
import argparse
import json
import math
import signal
import sys
import time
import uuid

ENDPOINT = '/massage_task/descend_to_force'


def payload(argv=None):
    parser = argparse.ArgumentParser(description='Descend from the current pose to the target force.', allow_abbrev=False)
    parser.add_argument('--target-force-n', type=float, required=True)
    values = vars(parser.parse_args(argv))
    target = values['target_force_n']
    if not math.isfinite(target) or not 0 < target < 13:
        parser.error('target_force_n must be finite and satisfy 0 < target_force_n < 13')
    return values


def execute(values):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from massage_msgs.action import DescendToForce
    from unique_identifier_msgs.msg import UUID
    from action_msgs.srv import CancelGoal
    from rosidl_runtime_py.convert import message_to_ordereddict
    from real_task_session import RealTaskSession

    identifier = uuid.uuid4()
    goal_uuid = UUID(uuid=list(identifier.bytes))
    interrupted = False

    def interrupt(_signal, _frame):
        nonlocal interrupted
        interrupted = True

    old_handler = signal.signal(signal.SIGINT, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('run_descend_to_force_' + identifier.hex[:12])
    client = ActionClient(node, DescendToForce, ENDPOINT)
    cancel_client = node.create_client(CancelGoal, ENDPOINT + '/_action/cancel_goal')
    print(json.dumps({'action': ENDPOINT, 'goal_uuid': identifier.hex}), flush=True)
    session = RealTaskSession(node, identifier.hex, ENDPOINT, lambda: interrupted)
    try:
        if not session.start():
            return 130
        deadline = time.monotonic() + 5.0  # Server discovery only; no motion timeout.
        while not client.wait_for_server(timeout_sec=.1):
            session.check()
            if interrupted:
                return 130
            if time.monotonic() >= deadline:
                print('Action server unavailable: ' + ENDPOINT, file=sys.stderr)
                return 1
        if interrupted:
            return 130
        goal = DescendToForce.Goal()
        goal.target_force_n = values['target_force_n']

        def feedback(message):
            print(json.dumps(message_to_ordereddict(message.feedback), ensure_ascii=False), flush=True)

        session.before_submit()
        accepted = client.send_goal_async(goal, feedback_callback=feedback, goal_uuid=goal_uuid)
        cancel_pending = None
        warned = False
        while not accepted.done():
            session.check()
            rclpy.spin_once(node, timeout_sec=.05)
            if time.monotonic() >= deadline and not warned:
                print('Goal acceptance delayed; retaining UUID and waiting for the actual outcome', file=sys.stderr)
                warned = True
            if interrupted and cancel_pending is None and cancel_client.service_is_ready():
                request = CancelGoal.Request()
                request.goal_info.goal_id = goal_uuid
                cancel_pending = cancel_client.call_async(request)
        handle = accepted.result()
        if not handle.accepted:
            print('Goal rejected; check task-node diagnostics', file=sys.stderr)
            return 1
        finished = handle.get_result_async()
        cancel_sent = False
        while not finished.done():
            session.check()
            if interrupted and not cancel_sent:
                handle.cancel_goal_async()
                cancel_sent = True
                print('Cancel requested; waiting for actual stop/ownership result', file=sys.stderr)
            rclpy.spin_once(node, timeout_sec=.05)
        wrapped = finished.result()
        result = wrapped.result
        print(json.dumps(message_to_ordereddict(result), ensure_ascii=False), flush=True)
        session.result_received()
        if result.recovery_required:
            print('Task recovery unresolved; task node retained', file=sys.stderr)
            return 130 if wrapped.status == 5 else 1
        if not session.wait_for_exit():
            return 1
        if wrapped.status == 5:
            return 130
        return 0 if (wrapped.status == 4 and result.success and result.target_reached
                     and result.stop_confirmed and not result.recovery_required) else 1
    finally:
        try:
            session.close()
        except Exception as error:
            print('Task session cleanup unknown: ' + str(error), file=sys.stderr)
        client.destroy()
        node.destroy_client(cancel_client)
        node.destroy_node()
        rclpy.shutdown()
        signal.signal(signal.SIGINT, old_handler)


def main(argv=None):
    values = payload(argv)
    try:
        return execute(values)
    except Exception as error:
        print('Descent client failed: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
