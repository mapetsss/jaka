#!/usr/bin/env python3
"""Zero-input force-sensor clients using the existing unique ROS driver."""
import argparse
import json
import math
import signal
import sys
import time
import uuid


SERVICES = {
    'check_force_sensor': '/jaka_driver/get_ft_sensor_status',
    'zero_force_sensor': '/jaka_driver/zero_ft_sensor',
}
COMMUNICATION_TIMEOUT_SECONDS = 5.0


def payload(operation, argv=None):
    descriptions = {
        'check_force_sensor': 'Read force-sensor status and measured force/torque.',
        'zero_force_sensor': 'Set the current stationary force/torque readings as the zero reference.',
    }
    parser = argparse.ArgumentParser(description=descriptions[operation], allow_abbrev=False)
    return vars(parser.parse_args(argv))


def _report_failure(operation, reason, dispatched, *, response=None):
    document = {'operation': operation, 'success': False, 'error': reason,
                'request_dispatched': dispatched}
    if response is not None:
        document['response_success'] = response.success
        document['response_message'] = response.message
    print(json.dumps(document, ensure_ascii=False, allow_nan=False), flush=True)
    if operation == 'zero_force_sensor':
        state = '校零结果未知，不自动重发' if dispatched else '未提交校零请求'
        print(f'{reason}；{state}。', file=sys.stderr)
    else:
        print(f'{reason}；检测结果不可用。', file=sys.stderr)


def _response_document(operation, response):
    # The driver owns the sensor/health interpretation; do not infer it here.
    def invalid_constant(value):
        raise ValueError('non-JSON numeric constant: ' + value)

    def finite_float(value):
        parsed = float(value)
        if not math.isfinite(parsed):
            raise ValueError('JSON number is not finite: ' + value)
        return parsed

    details = json.loads(response.message, parse_constant=invalid_constant, parse_float=finite_float)
    if not isinstance(details, dict):
        raise ValueError('driver response must be a JSON object')
    return {**details, 'operation': operation, 'success': response.success}


def execute(operation):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import Trigger

    interrupted = False
    dispatched = False
    initialized = False
    node = None
    client = None

    def interrupt(_signal, _frame):
        nonlocal interrupted
        interrupted = True

    old_handler = signal.signal(signal.SIGINT, interrupt)
    try:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = rclpy.create_node(operation + '_' + uuid.uuid4().hex[:12])
        client = node.create_client(Trigger, SERVICES[operation])
        deadline = time.monotonic() + COMMUNICATION_TIMEOUT_SECONDS
        while not client.wait_for_service(timeout_sec=.1):
            if interrupted:
                _report_failure(operation, '客户端中断', dispatched)
                return 130
            if time.monotonic() >= deadline:
                _report_failure(operation, '等待服务超时：' + SERVICES[operation], dispatched)
                return 2
        if interrupted:
            _report_failure(operation, '客户端中断', dispatched)
            return 130

        # A send exception may occur after dispatch, so mark it before calling.
        dispatched = True
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + COMMUNICATION_TIMEOUT_SECONDS
        while not future.done():
            if interrupted:
                _report_failure(operation, '客户端中断', dispatched)
                return 130
            if time.monotonic() >= deadline:
                _report_failure(operation, '等待服务响应超时', dispatched)
                return 2
            rclpy.spin_once(node, timeout_sec=.05)

        response = future.result()
        if response is None:
            _report_failure(operation, '未收到服务响应', dispatched)
            return 1
        try:
            document = _response_document(operation, response)
        except (TypeError, ValueError) as error:
            _report_failure(operation, '服务响应JSON无效：' + str(error), dispatched, response=response)
            return 1
        print(json.dumps(document, ensure_ascii=False, allow_nan=False), flush=True)
        return 0 if response.success else 1
    except KeyboardInterrupt:
        _report_failure(operation, '客户端中断', dispatched)
        return 130
    except Exception as error:
        _report_failure(operation, '服务调用异常：' + str(error), dispatched)
        return 1
    finally:
        try:
            cleanup_steps = []
            if node is not None:
                if client is not None:
                    cleanup_steps.append(lambda: node.destroy_client(client))
                cleanup_steps.append(node.destroy_node)
            if initialized:
                cleanup_steps.append(rclpy.shutdown)
            for cleanup in cleanup_steps:
                try:
                    cleanup()
                except Exception as error:
                    print('ROS客户端清理异常：' + str(error), file=sys.stderr)
        finally:
            signal.signal(signal.SIGINT, old_handler)


def main(operation, argv=None):
    payload(operation, argv)
    try:
        return execute(operation)
    except KeyboardInterrupt:
        _report_failure(operation, '客户端中断', False)
        return 130
    except Exception as error:
        _report_failure(operation, '客户端启动失败：' + str(error), False)
        return 1
