#!/usr/bin/env python3
"""Strict independent real-technique clients; middleware is imported only to run."""
import argparse
import json
import math
import signal
import sys
import time
import uuid

FIELDS = {
    'press': ('maximum_force_n', 'duration_s', 'frequency_per_min'),
    'push': ('maximum_force_n', 'duration_s', 'frequency_per_min', 'stroke_mm', 'direction_deg'),
    'knead': ('maximum_force_n', 'duration_s', 'frequency_per_min', 'radius_mm'),
}


def payload(technique, argv=None):
    parser = argparse.ArgumentParser(description=f'Run one {technique} module through the external cycle coordinator.', allow_abbrev=False)
    for field in FIELDS[technique]:
        parser.add_argument('--' + field.replace('_', '-'), type=float, required=True)
    values = vars(parser.parse_args(argv))
    for field, value in values.items():
        if not math.isfinite(value):
            parser.error(f'{field} must be finite')
        if field == 'direction_deg':
            if not 0 <= value <= 359:
                parser.error('direction_deg must be in [0,359]; no modulo conversion')
        elif value <= 0:
            parser.error(f'{field} must be > 0')
    try:
        cycle_schedule(values)
    except ValueError as error:
        parser.error(str(error))
    return values


def cycle_schedule(values):
    period = 60.0 / values['frequency_per_min']
    if not math.isfinite(period) or period <= 0:
        raise ValueError('unrepresentable cycle period')
    ratio = values['duration_s'] / period
    if not math.isfinite(ratio) or ratio >= 2**64:
        raise ValueError('cycle count cannot be represented')
    nearest = round(ratio)
    if abs(ratio-nearest) <= 8*sys.float_info.epsilon*max(1, ratio):
        ratio = nearest
    count = math.floor(ratio)
    if count < 1:
        raise ValueError('duration_s must cover at least one complete module')
    return {'requested_period_s': period, 'requested_cycles': count,
            'remainder_s': max(0.0, values['duration_s']-count*period)}


def offline_plan(technique, values):
    result = {'technique': technique, 'inputs': values, **cycle_schedule(values),
              'force_role': 'PREPARATION_ONLY' if technique == 'push' else 'DEPTH_REFERENCE',
              'preparation': 'outer force descent to maximum_force_n; measured endpoints only',
              'hardware_verified': False, 'device_timing': 'requires actual context and device capability evidence'}
    if technique == 'push':
        theta = math.radians(values['direction_deg'])
        result['one_way_displacement_mm'] = [values['stroke_mm']*math.cos(theta), values['stroke_mm']*math.sin(theta), 0.0]
        result['return_inside_module'] = False
        result['force_control_inside_module'] = 'RESERVED_UNUSED'
        result['between_pushes'] = 'outer planned return to measured prepared start; not counted'
    elif technique == 'knead':
        result['single_cycle'] = ['clockwise expand 2 turns', 'clockwise outer 1 circle', 'clockwise contract 2 turns']
        result['depth'] = 'unchanged prepared current depth'
        result['required_context'] = 'measured depth matching requested force, center and tool'
    else:
        result['requested_period_s'] = values['duration_s'] / result['requested_cycles']
        result['remainder_s'] = 0.0
        result['single_cycle'] = ['measured upper to deepest', 'deepest back to upper']
        result['required_context'] = 'measured upper/deepest positions matching requested force, point and tool'
    return result


def _execute_action(action_type, endpoint, make_goal, feedback_json, result_value, is_success):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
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
    node = rclpy.create_node('run_' + endpoint.rsplit('/', 1)[-1] + '_' + identifier.hex[:12])
    client = ActionClient(node, action_type, endpoint)
    cancel_client = node.create_client(CancelGoal, endpoint + '/_action/cancel_goal')
    print(json.dumps({'action': endpoint, 'goal_uuid': identifier.hex}), flush=True)
    session = RealTaskSession(node, identifier.hex, endpoint, lambda: interrupted)
    try:
        if not session.start():
            return 130
        deadline = time.monotonic()+5.0  # Existing client communication budget, not technique timing.
        while not client.wait_for_server(timeout_sec=.1):
            session.check()
            if interrupted:
                return 130
            if time.monotonic() >= deadline:
                print('Action server unavailable: '+endpoint, file=sys.stderr)
                return 1
        if interrupted:
            return 130
        goal = make_goal()

        def feedback(message):
            print(feedback_json(message.feedback), flush=True)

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
        value = result_value(wrapped.result)
        print(json.dumps(message_to_ordereddict(value), ensure_ascii=False), flush=True)
        session.result_received()
        if value.recovery_required:
            print('Task recovery unresolved; task node retained', file=sys.stderr)
            return 130 if wrapped.status == 5 else 1
        if not session.wait_for_exit():
            return 1
        if wrapped.status == 5:
            return 130
        return 0 if (wrapped.status == 4 and is_success(value) and value.stop_confirmed
                     and not value.recovery_required) else 1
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


def execute(technique, values):
    from massage_msgs.action import RunPress, RunPush, RunKnead
    from rosidl_runtime_py.convert import message_to_ordereddict

    action_type = {'press': RunPress, 'push': RunPush, 'knead': RunKnead}[technique]

    def make_goal():
        goal = action_type.Goal()
        for field, value in values.items():
            # A bounded sequence distinguishes an omitted direction from the valid value 0 degrees.
            setattr(goal, field, [value] if field == 'direction_deg' else value)
        return goal

    return _execute_action(
        action_type, '/massage_task/' + technique, make_goal,
        lambda feedback: json.dumps(message_to_ordereddict(feedback.progress)),
        lambda result: result.result, lambda value: value.success)


def main(technique, argv=None, *, plan_only=False):
    values = payload(technique, argv)
    if plan_only:
        print(json.dumps(offline_plan(technique, values), ensure_ascii=False, indent=2))
        return 0
    try:
        return execute(technique, values)
    except Exception as error:
        print('Technique client failed: '+str(error), file=sys.stderr)
        return 1
