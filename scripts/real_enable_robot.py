#!/usr/bin/env python3
"""Log in, power on and enable through the existing unique JAKA driver."""

import os
import sys
import time

import rclpy
from std_srvs.srv import Trigger


# Match JakaLifecycleClient's response budget; the driver transition budget is 20 s.
RESPONSE_TIMEOUT_SECONDS = 25.0
POWER_CONFIRMED_SETTLE_SECONDS = 1.0


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '66' or os.environ.get('ROS_LOCALHOST_ONLY') != '0':
        print('需要 ROS_DOMAIN_ID=66、ROS_LOCALHOST_ONLY=0。', file=sys.stderr)
        return 1

    rclpy.init()
    node = rclpy.create_node('real_enable_robot')
    try:
        for operation in ('login', 'power_on', 'enable_robot'):
            service = '/jaka_driver/' + operation
            client = node.create_client(Trigger, service)
            try:
                if not client.wait_for_service(timeout_sec=10.0):
                    print(f'{service}: 服务不可用，停止。', file=sys.stderr)
                    return 1
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(
                    node, future, timeout_sec=RESPONSE_TIMEOUT_SECONDS)
                if not future.done():
                    print(f'{service}: 响应超时，结果未知；停止且不重试。', file=sys.stderr)
                    return 2
                result = future.result()
                if result is None or not result.success:
                    message = result.message if result is not None else '无响应'
                    print(f'{service}: 失败：{message}；停止。', file=sys.stderr)
                    return 1
                print(f'{service}: success=true，{result.message}', flush=True)
                if operation == 'power_on':
                    print('已收到上电成功反馈，等待 1 秒后发送使能请求。', flush=True)
                    time.sleep(POWER_CONFIRMED_SETTLE_SECONDS)
            finally:
                node.destroy_client(client)
        print('使能请求返回成功；请继续核对新鲜机器人状态。')
        return 0
    except KeyboardInterrupt:
        print('操作中断，当前状态须核对；不自动重试。', file=sys.stderr)
        return 130
    except Exception as error:
        print(f'操作异常：{error}；停止，核对当前状态后再处理。', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
