#!/usr/bin/env python3
"""Send a single force descent goal; parsing never initializes ROS."""
import argparse
import json
import math
import sys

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
    from massage_msgs.action import DescendToForce
    from rosidl_runtime_py.convert import message_to_ordereddict
    from real_technique_client import _execute_action

    def make_goal():
        goal = DescendToForce.Goal()
        goal.target_force_n = values['target_force_n']
        return goal

    return _execute_action(
        DescendToForce, ENDPOINT, make_goal,
        lambda feedback: json.dumps(message_to_ordereddict(feedback), ensure_ascii=False),
        lambda result: result, lambda value: value.success and value.target_reached)


def main(argv=None):
    values = payload(argv)
    try:
        return execute(values)
    except Exception as error:
        print('Descent client failed: ' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
