"""Fail-closed domain selection for local, non-hardware ROS tests.

Read-only preflight: never uses ROS discovery in an existing domain. Container
tests additionally use a private network and IPC namespace in the test runner.
"""
import os
from pathlib import Path


def occupied_domains(proc=Path('/proc')):
    occupied = {0, 66}
    for entry in proc.iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            env = dict(part.split(b'=', 1) for part in
                       (entry / 'environ').read_bytes().split(b'\0') if b'=' in part)
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError:
            command = (entry / 'cmdline').read_bytes().lower()
            if any(token in command for token in
                   (b'ros2', b'move_group', b'mujoco', b'jaka', b'component_container')):
                raise RuntimeError(f'Cannot inspect ROS process environment: {entry.name}')
            # UDP inspection below also covers processes outside our PID namespace.
            continue
        if b'ROS_DOMAIN_ID' in env:
            occupied.add(int(env[b'ROS_DOMAIN_ID']))
        elif b'ROS_DISTRO' in env:
            occupied.add(0)
    for name in ('udp', 'udp6'):
        for row in (proc / 'net' / name).read_text().splitlines()[1:]:
            port = int(row.split()[1].split(':')[1], 16)
            if 7400 <= port < 32768:
                occupied.add((port - 7400) // 250)
    return occupied


def prepare_test_domain():
    occupied = occupied_domains()
    requested = os.environ.get('JAKA_TEST_DOMAIN_ID')
    candidates = [int(requested)] if requested is not None else range(80, 101)
    for domain in candidates:
        if 1 <= domain <= 101 and domain not in occupied:
            os.environ['ROS_LOCALHOST_ONLY'] = '1'
            os.environ['ROS_DOMAIN_ID'] = str(domain)
            return domain
    raise RuntimeError('No unused ROS test domain; refusing to create ROS nodes')


def assert_mujoco_endpoints(node):
    """Require exactly the expected simulator before sending any trajectory."""
    from rclpy.action import get_action_server_names_and_types_by_node
    owners = []
    for name, namespace in node.get_node_names_and_namespaces():
        if 'driver' in name.lower():
            raise RuntimeError('Unexpected driver in simulation test domain')
        for action, _ in get_action_server_names_and_types_by_node(node, name, namespace):
            if action == '/jaka_s5_controller/follow_joint_trajectory':
                owners.append((name, namespace))
    if owners != [('massage_mujoco', '/')]:
        raise RuntimeError(f'Unexpected trajectory servers: {owners}')
    publishers = node.get_publishers_info_by_topic('/joint_states')
    if [(p.node_name, p.node_namespace) for p in publishers] != [('massage_mujoco', '/')]:
        raise RuntimeError('Unexpected joint feedback source in simulation domain')


if __name__ == '__main__':
    print(prepare_test_domain())
