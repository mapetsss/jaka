#!/usr/bin/env python3
"""Check production scene transactions against isolated MoveGroup, without Goals."""
import argparse
import json
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time


class SceneNotReady(RuntimeError):
    """Expected startup gap; unexpected owners remain fatal."""


def launch_identity(pid):
    # start_ticks guards against PID reuse; start_new_session owns this group.
    stat = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return (os.getpgid(pid), stat[19])


def cleanup_scene_run(output, helper, before, domain, ros, node, launch, identity, spin, result):
    """Attempt each owned cleanup/evidence step even if another step fails."""
    errors = result.setdefault('cleanup_errors', [])

    def attempt(step, operation):
        try:
            return operation()
        except BaseException as error:
            errors.append({'step': step, 'error': repr(error)})
            return None

    def signal_owned(sig):
        if identity is None or launch_identity(launch.pid) != identity or identity[0] != launch.pid:
            raise RuntimeError('launch identity unavailable or changed; refusing signal')
        os.killpg(launch.pid, sig)

    if launch is not None:
        running = attempt('launch_poll', lambda: launch.poll() is None)
        if running:
            attempt('launch_sigint', lambda: signal_owned(signal.SIGINT))
            try:
                launch.wait(25)
            except subprocess.TimeoutExpired:
                result['forced_shutdown'] = True
                attempt('launch_sigterm', lambda: signal_owned(signal.SIGTERM))
                # A failed signal must not skip the second wait or ROS cleanup.
                attempt('launch_wait_after_sigterm', lambda: launch.wait(10))
            except BaseException as error:
                errors.append({'step': 'launch_wait', 'error': repr(error)})
        result['launch_exit'] = launch.returncode
    if node is not None:
        attempt('monitor_spin', lambda: spin(1))
        def remaining_nodes():
            result['remaining_nodes'] = [item for item in node.get_node_names_and_namespaces()
                                         if item != ('refactor_scene_monitor', '/')]
        attempt('graph_observation', remaining_nodes)
        attempt('destroy_node', node.destroy_node)
    if ros is not None:
        # Also handles init/create_node failure; no acquired context is leaked.
        attempt('ros_shutdown', ros.try_shutdown)

    def observe_processes():
        after = helper['snapshot']()
        prior_zombies = {(item['pid'], item['start_ticks']) for item in before if item['state'] == 'Z'}
        result['new_zombies'] = [item for item in after if item['state'] == 'Z' and
                                 (item['pid'], item['start_ticks']) not in prior_zombies]
        result['active_domain_processes'] = [item for item in after if item['ros'] and
                                             item['state'] != 'Z' and item['domain'] == str(domain)]
        helper['write'](output / 'after.json', {'domain': domain, 'processes': after})
    attempt('process_observation', observe_processes)

    def observe_log():
        text = (output / 'launch.log').read_text() if (output / 'launch.log').exists() else ''
        result['abnormal_child_exit'] = [line for line in text.splitlines()
                                         if 'process has died' in line or 'escalating to' in line]
    attempt('launch_log_observation', observe_log)
    result['pass'] = (result.get('probe_exit') == 0 and result.get('launch_exit') == 0 and
                      not any(result.get(key) for key in ('error', 'cleanup_errors', 'forced_shutdown',
                          'remaining_nodes', 'new_zombies', 'active_domain_processes', 'abnormal_child_exit')))
    attempt('summary_write', lambda: helper['write'](output / 'summary.json', result))
    if errors:
        result['pass'] = False
    attempt('summary_print', lambda: print(json.dumps(result, ensure_ascii=False), flush=True))
    if errors:
        result['pass'] = False
        # Best effort fallback if writing or displaying evidence failed. Keep
        # every recorded error in the saved result, including print failures.
        try:
            (output / 'summary.json').write_text(json.dumps(result, ensure_ascii=False, indent=2))
        except BaseException as error:
            errors.append({'step': 'summary_fallback', 'error': repr(error)})


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = (root / args.output).resolve()
    if not output.is_relative_to(root / '.agents'):
        parser.error('raw evidence must stay under .agents')
    output.mkdir(parents=True, exist_ok=False)
    helper = runpy.run_path(str(root / 'scripts/tests/run_planning_performance_ab.py'))
    helper['require_shutdown_overlay']()
    isolation = runpy.run_path(str(root / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    domain = isolation['prepare_test_domain']()
    os.environ['JAKA_TEST_DOMAIN_ID'] = str(domain)
    before = helper['snapshot']()
    helper['write'](output / 'before.json', {'domain': domain, 'processes': before})
    rclpy = None
    node = None
    launch = None
    identity = None
    original_error = None
    result = {'domain': domain, 'motion_goals': 0, 'hardware': False}

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    def verify():
        if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('isolation changed')
        nodes = node.get_node_names_and_namespaces()
        allowed = {'refactor_scene_monitor', 'massage_mujoco', 'move_group',
                   'robot_state_publisher', 'moveit_simple_controller_manager'}
        if len(nodes) != len(set(nodes)) or any(
                name not in allowed and not name.startswith(('transform_listener_impl_', 'move_group_private_'))
                for name, _ in nodes):
            raise RuntimeError(f'unexpected nodes: {nodes}')
        for service in ('/get_planning_scene', '/apply_planning_scene'):
            owners = [(name, namespace) for name, namespace in nodes
                      if service in dict(node.get_service_names_and_types_by_node(name, namespace))]
            if not owners:
                raise SceneNotReady(f'{service} not discovered')
            if (len(owners) != 1 or owners[0][1] != '/' or
                    not (owners[0][0] == 'move_group' or owners[0][0].startswith('move_group_private_'))):
                raise RuntimeError(f'unexpected {service} owners: {owners}')
        isolation['assert_mujoco_endpoints'](node)
        children = []
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                if os.getpgid(int(proc.name)) != launch.pid or not (proc / 'cmdline').read_bytes():
                    continue
                env = dict(item.split(b'=', 1) for item in (proc / 'environ').read_bytes().split(b'\0')
                           if b'=' in item)
                if env.get(b'ROS_DOMAIN_ID') != str(domain).encode() or env.get(b'ROS_LOCALHOST_ONLY') != b'1':
                    raise RuntimeError('launch child lost isolation')
                children.append(int(proc.name))
            except (FileNotFoundError, ProcessLookupError):
                continue
        if launch.poll() is not None or len(children) < 4:
            raise SceneNotReady('simulation launch incomplete')
        return {'nodes': nodes, 'pids': children}

    try:
        import rclpy
        rclpy.init(domain_id=domain)
        node = rclpy.create_node('refactor_scene_monitor')
        spin(.5)
        if node.get_node_names_and_namespaces() != [('refactor_scene_monitor', '/')]:
            raise RuntimeError('domain has pre-existing nodes')
        with (output / 'launch.log').open('w') as stream:
            launch = subprocess.Popen([
                'ros2', 'launch', 'massage_bringup', 'mujoco_sim.launch.py',
                f'simulation_domain_id:={domain}', 'use_servo:=false', 'use_keyboard:=false',
                'use_tcp_control_ball:=false', 'allow_trajectory_execution:=false',
                'use_rviz:=false', 'use_mujoco_viewer:=false'],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            identity = launch_identity(launch.pid)
        deadline = time.monotonic() + 45
        while True:
            spin(.2)
            try:
                result['preflight'] = verify()
                break
            except SceneNotReady:
                if time.monotonic() >= deadline or launch.poll() is not None:
                    raise
        with (output / 'scene.log').open('w') as stream:
            # The child also validates domain agreement before rclcpp::init.
            probe = subprocess.run([str(root / 'build/massage_task/real_contact_scene_check')],
                                   stdout=stream, stderr=subprocess.STDOUT, timeout=35)
        result['probe_exit'] = probe.returncode
        text = (output / 'scene.log').read_text()
        if probe.returncode != 0 or text.count('SCENE_PASS original_allowed=') != 2:
            raise RuntimeError('scene transaction failed; preserve evidence')
    except BaseException as error:
        result['error'] = repr(error)
        original_error = error
    finally:
        cleanup_scene_run(output, helper, before, domain, rclpy, node, launch, identity, spin, result)
    if original_error is not None:
        raise original_error
    if not result['pass']:
        raise RuntimeError('scene regression or cleanup incomplete; see summary.json')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
