#!/usr/bin/env python3
"""Explicit integration run in a previously isolated, private-network container.

No SDK/driver launch. Records production MoveIt -> six-axis MuJoCo execution,
including in-motion task cancellation. All child process groups are run-owned.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from massage_msgs.msg import ContactState
from massage_mujoco.test_isolation import assert_mujoco_endpoints
from moveit_configs_utils import MoveItConfigsBuilder
from rclpy.action import get_action_server_names_and_types_by_node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
import yaml


def stop(process):
    if process is None:
        return {'returncode': None, 'forced': False}
    forced = False
    if process.poll() is None:
        # ROS launch propagates SIGINT to its children. Sending it to both the
        # launch parent and children would deliver duplicate shutdown signals.
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=20)
        except subprocess.TimeoutExpired:
            forced = True
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
    return {'returncode': process.returncode, 'forced': forced}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--techniques', nargs='+', default=['press', 'push', 'knead'])
    parser.add_argument('--modes', nargs='+', default=['normal', 'cancel'])
    args = parser.parse_args()
    domain = int(os.environ.get('ROS_DOMAIN_ID', '-1'))
    if domain < 1 or domain > 232 or domain == 66 or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('explicit isolated domain and localhost-only required')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('route_run_monitor')
    summary = {'domain': domain, 'cases': [], 'hardware': False, 'viewer': False}
    simulation = client = None
    phase = {'name': 'startup', 'owner': '', 'unexpected': 0, 'contacts': 0, 'fjt_status': []}
    trace = (output / 'tcp.csv').open('w')
    csv_trace = csv.writer(trace)
    csv_trace.writerow(['wall_s', 'case', 'owner', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
    began = time.monotonic()

    def on_pose(message):
        p, q = message.pose.position, message.pose.orientation
        csv_trace.writerow([time.monotonic()-began, phase['name'], phase['owner'],
                            p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def on_contact(message):
        phase['unexpected'] += int(message.unexpected_contact)
        phase['contacts'] += int(message.in_contact)

    subscriptions = [
        node.create_subscription(GoalStatusArray,
                                 '/jaka_s5_controller/follow_joint_trajectory/_action/status',
                                 lambda value: phase.update(fjt_status=value.status_list),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        node.create_subscription(PoseStamped, '/massage_mujoco/tcp/actual_pose', on_pose, 10),
        node.create_subscription(ContactState, '/massage_mujoco/contact_state', on_contact, 10),
        node.create_subscription(String, '/massage_mujoco/control_owner',
                                 lambda value: phase.update(owner=value.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    ]

    def check_endpoints():
        assert_mujoco_endpoints(node)
        servers = []
        for name, namespace in node.get_node_names_and_namespaces():
            for action, _ in get_action_server_names_and_types_by_node(node, name, namespace):
                if action == '/execute_trajectory':
                    servers.append((name, namespace))
        if servers != [('move_group', '/')]:
            raise RuntimeError(f'unexpected MoveIt execution servers: {servers}')

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    try:
        spin_for(.3)
        if node.get_node_names_and_namespaces() != [('route_run_monitor', '/')]:
            raise RuntimeError('domain has pre-existing ROS nodes; refusing to launch')
        description = Path(get_package_share_directory('massage_description'))
        initial = description / 'config/initial_positions_massage_standby.yaml'
        robot = description / 'urdf/jaka_s5_massage.urdf.xacro'
        semantic = description / 'config/jaka_s5_massage.srdf'
        config = (MoveItConfigsBuilder('jaka_s5', package_name='jaka_s5_moveit_config')
                  .robot_description(file_path=str(robot), mappings={
                      'use_rviz_sim': 'false', 'use_massage_head': 'true',
                      'initial_positions_file': str(initial)})
                  .robot_description_semantic(file_path=str(semantic))
                  .joint_limits(file_path='config/joint_limits_sim.yaml').to_moveit_configs())
        with (output / 'simulation.log').open('w') as sim_log:
            simulation = subprocess.Popen([
                'ros2', 'launch', 'massage_bringup', 'sim.launch.py',
                f'simulation_domain_id:={domain}', f'initial_positions_file:={initial}',
                'use_rviz:=false', 'use_mujoco_viewer:=false', 'run_demo:=false',
                'allow_trajectory_execution:=true'],
                stdout=sim_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                start_new_session=True)
            deadline = time.monotonic()+45
            while True:
                spin_for(.2)
                if simulation.poll() is not None:
                    raise RuntimeError('simulation exited during startup')
                try:
                    check_endpoints()
                    break
                except RuntimeError:
                    if time.monotonic() >= deadline:
                        raise
            spin_for(2)
            for mode in args.modes:
                for technique in args.techniques:
                    if technique not in ('press', 'push', 'knead') or mode not in ('normal', 'cancel'):
                        raise ValueError('unsupported case')
                    check_endpoints()
                    name = f'{technique}_{mode}'
                    phase.update(name=name, unexpected=0, contacts=0)
                    params = config.to_dict()
                    params.update(use_sim_time=True, technique=technique,
                                  cancel_test=mode == 'cancel', trace_path=str(output / f'{name}_joints.csv'))
                    parameter_path = output / f'{name}.yaml'
                    parameter_path.write_text(yaml.safe_dump({'mujoco_route_validation': {'ros__parameters': params}}))
                    print(f'ROUTE_CASE_START {name}', flush=True)
                    with (output / f'{name}.log').open('w') as run_log:
                        client = subprocess.Popen([
                            '/workspace/jaka_ros2/build/massage_task/mujoco_route_validation',
                            '--ros-args', '--params-file', str(parameter_path)],
                            stdout=run_log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True)
                        deadline = time.monotonic()+240
                        while client.poll() is None and time.monotonic() < deadline:
                            spin_for(.1)
                        timed_out = client.poll() is None
                        outcome = stop(client)
                        outcome['timed_out'] = timed_out
                    text = (output / f'{name}.log').read_text()
                    results = [line for line in text.splitlines() if 'ROUTE_RESULT ' in line or 'ROUTE_FAILURE ' in line]
                    outcome.update(case=name, result=results, unexpected_contact_samples=phase['unexpected'],
                                   contact_samples=phase['contacts'], owner=phase['owner'])
                    outcome['pass'] = (outcome['returncode'] == 0 and not outcome['forced'] and
                                       not timed_out and phase['unexpected'] == 0 and
                                       any('pass=true' in line for line in results))
                    summary['cases'].append(outcome)
                    print('ROUTE_CASE_RESULT', json.dumps(outcome, ensure_ascii=False), flush=True)
                    (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
                    client = None
                    if outcome['forced'] or phase['owner'].lower() != 'idle':
                        raise RuntimeError('execution did not release ownership; stopping run')
                    spin_for(.5)
    except BaseException as error:
        summary['error'] = repr(error)
        raise
    finally:
        summary['client_cleanup'] = stop(client)
        # A failed production cancel must remain a failed test. This separately
        # identified cleanup cancels only this isolated simulator's active Goal
        # so launch can shut down without destroying a running action worker.
        if simulation is not None and simulation.poll() is None and phase['owner'] != 'IDLE':
            try:
                check_endpoints()
                active = [status for status in phase['fjt_status'] if status.status in (1, 2, 3)]
                if len(active) != 1:
                    raise RuntimeError(f'cleanup expected exactly one owned FJT Goal, got {len(active)}')
                cancel_client = node.create_client(CancelGoal,
                    '/jaka_s5_controller/follow_joint_trajectory/_action/cancel_goal')
                if not cancel_client.wait_for_service(timeout_sec=1):
                    raise RuntimeError('simulator cancel endpoint unavailable')
                request = CancelGoal.Request()
                request.goal_info = active[0].goal_info
                future = cancel_client.call_async(request)
                rclpy.spin_until_future_complete(node, future, timeout_sec=2)
                response = future.result() if future.done() else None
                deadline = time.monotonic()+3
                while phase['owner'] != 'IDLE' and time.monotonic() < deadline:
                    spin_for(.05)
                summary['separate_fjt_cleanup'] = dict(
                    uuid=[int(value) for value in request.goal_info.goal_id.uuid],
                    return_code=response.return_code if response else None, owner=phase['owner'])
                node.destroy_client(cancel_client)
            except Exception as error:
                summary['separate_fjt_cleanup_error'] = repr(error)
        summary['simulation_cleanup'] = stop(simulation)
        spin_for(2)
        remaining = [item for item in node.get_node_names_and_namespaces() if item != ('route_run_monitor', '/')]
        summary['remaining_nodes'] = remaining
        sim_text = (output / 'simulation.log').read_text() if (output / 'simulation.log').exists() else ''
        summary['abnormal_child_exit'] = [line for line in sim_text.splitlines()
                                          if 'process has died' in line or 'escalating to' in line]
        summary['pass'] = (len(summary['cases']) == len(args.techniques)*len(args.modes) and
                           all(item['pass'] for item in summary['cases']) and not summary.get('error') and
                           not remaining and not summary['simulation_cleanup']['forced'] and
                           summary['simulation_cleanup']['returncode'] == 0 and
                           not summary['abnormal_child_exit'])
        try:
            (output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2))
            print('ROUTE_RUN_FINISHED', json.dumps({k:v for k,v in summary.items() if k != 'cases'}, ensure_ascii=False), flush=True)
        finally:
            trace.close()
            for subscription in subscriptions:
                node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
    return 0 if summary['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
