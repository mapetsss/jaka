#!/usr/bin/env python3
"""Measure the installed C++ task client in isolated Humble/MuJoCo batches.

No hardware calls, parameter writes, automatic Goal retries, or ROS daemon.
Raw data belongs in the ignored .agents directory. A small pilot is supported;
the default matrix records 30 formal requests per case and configuration.
"""

import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import runpy
import signal
import subprocess
import threading
import time
import traceback

ROOT = Path(__file__).resolve().parents[2]
CASES = {
    'push': [('push', 2)], 'press': [('press', 2)], 'knead': [('knead', 3)],
    'combo': [('push', 2), ('press', 2), ('knead', 3)],
}
POINTS = {
    'push': '-0.471238630147741,0.156275068796867,0.281381721182422',
    'press': '-0.451238630147741,0.156275068796867,0.281381721182422',
    'knead': '-0.471238630147741,0.176275068796867,0.281381721182422',
}
ACTION_OWNERS = {
    '/execute_trajectory': [('move_group', '/')],
    '/jaka_s5_controller/follow_joint_trajectory': [('massage_mujoco', '/')],
    '/massage_task/execute_technique_task': [('technique_task_sim_node', '/')],
}
SERVICES = ('/massage_task/update_technique_task', '/massage_task/get_technique_task_state')


def require_shutdown_overlay():
    """Accept the documented container overlay or the pinned native build."""
    prefix = Path(subprocess.check_output(
        ['ros2', 'pkg', 'prefix', 'moveit_ros_move_group'], text=True).strip()).resolve()
    if os.getenv('ROS_DISTRO') != 'humble':
        raise RuntimeError('ROS 2 Humble is required')
    if prefix == Path('/opt/moveit_shutdown_overlay'):
        return prefix
    native = ROOT / '.native/moveit_shutdown_overlay'
    marker = native / 'JAKA_BUILD_BASELINE'
    patch = ROOT / 'patches/moveit2-2.5.9-clean-shutdown.patch'
    if not patch.is_file():
        patch = ROOT / 'docker/patches/moveit2-2.5.9-clean-shutdown.patch'
    if prefix != native.resolve() or not marker.is_file() or not patch.is_file():
        raise RuntimeError('Load the MoveIt shutdown overlay before simulation')
    baseline = dict(line.split('=', 1) for line in marker.read_text().splitlines() if '=' in line)
    if (baseline.get('moveit2_commit') != '85dd2cf47bc97613b3e7196eb618ba6a243e8d72' or
            baseline.get('patch_sha256') != hashlib.sha256(patch.read_bytes()).hexdigest()):
        raise RuntimeError('Native MoveIt overlay baseline or patch identity changed; rebuild it')
    return prefix


def snapshot():
    rows = []
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            stat = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
            raw = (proc / 'cmdline').read_bytes()
            names = [Path(v.decode(errors='replace')).name for v in raw.split(b'\0')[:5]]
            ros = any(n in {'ros2', '_ros2_daemon', 'move_group', 'jaka_driver',
                           'massage_mujoco', 'mujoco_node', 'robot_state_publisher',
                           'technique_task_sim_node',
                           'technique_task_real_node', 'technique_suffix_sim_fixture', 'manual_task_client'} or
                      n.startswith('real_ptp') for n in names)
            if ros or stat[0] == 'Z':
                # Zombie environ may fail even though its stat still exists.
                env = {} if stat[0] == 'Z' else dict(v.split(b'=', 1) for v in
                           (proc / 'environ').read_bytes().split(b'\0') if b'=' in v)
                rows.append({'pid': int(proc.name), 'ppid': int(stat[1]),
                             'state': stat[0], 'start_ticks': stat[19], 'ros': ros,
                             'command': raw.replace(b'\0', b' ').decode(errors='replace')[:300],
                             'domain': env.get(b'ROS_DOMAIN_ID', b'unset').decode(),
                             'localhost_only': env.get(b'ROS_LOCALHOST_ONLY', b'unset').decode()})
        except (OSError, ValueError):
            continue
    return rows


def resources():
    mem = dict((s.split(':')[0], int(s.split()[1])) for s in
               Path('/proc/meminfo').read_text().splitlines())
    return {'monotonic': time.monotonic(), 'load': os.getloadavg(),
            'mem_available_mb': mem['MemAvailable'] / 1024,
            'swap_used_mb': (mem['SwapTotal'] - mem['SwapFree']) / 1024,
            'cpu': [int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]}


def write(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def emit(output, event, **values):
    row = {'event': event, 'time': datetime.datetime.now().astimezone().isoformat(), **values}
    with (output / 'events.jsonl').open('a') as stream:
        stream.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(json.dumps(row, ensure_ascii=False), flush=True)


def timing_rows(text):
    rows = []
    for line in text.splitlines():
        for marker, kind in [('PLANNING TIMING: ', 'timer'), ('TASK TIMING: ', 'event'),
                             ('CLIENT TIMING: ', 'client')]:
            if marker in line:
                fields = dict(re.findall(r'(\w+)=([^\s]+)', line.split(marker, 1)[1]))
                rows.append({'kind': kind, **fields})
                break
    return rows


def sample_processes(pids):
    cpu, rss = 0, 0
    alive = []
    for pid in pids:
        try:
            stat = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
            cpu += int(stat[11]) + int(stat[12])
            rss += int(stat[21]) * os.sysconf('SC_PAGE_SIZE')
            alive.append(pid)
        except OSError:
            pass
    return {'cpu_ticks': cpu, 'rss_mb': rss / (1024 * 1024), 'alive': alive}


def host(args, output):
    isolate = runpy.run_path(str(ROOT / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    occupied = sorted(isolate['occupied_domains']())
    write(output / 'host-before.json', {'occupied_domains': occupied, 'processes': snapshot()})
    stop = threading.Event()

    def sample():
        with (output / 'host-resources.jsonl').open('w') as stream:
            while not stop.is_set():
                observed = sorted(isolate['occupied_domains']())
                domain_file = output / 'host-domains.current.tmp'
                write(domain_file, {'domains': observed, 'monotonic': time.monotonic()})
                domain_file.replace(output / 'host-domains.current.json')
                stream.write(json.dumps(resources() | {'occupied_domains': observed}) + '\n')
                stream.flush()
                stop.wait(2)

    sampler = threading.Thread(target=sample, daemon=True)
    sampler.start()
    command = ['docker', 'exec', args.container, 'bash', '-c',
               'set -e\ncd /workspace/jaka_ros2\n'
               'source /opt/ros/humble/setup.bash\n'
               'source /opt/moveit_shutdown_overlay/setup.bash\n'
               'source install/setup.bash\nexec python3 "$@"', 'planning-ab',
               '/workspace/jaka_ros2/scripts/tests/run_planning_performance_ab.py',
               '--inside', '--output', str(output.relative_to(ROOT)),
               '--batches', args.batches, '--samples-per-batch', str(args.samples_per_batch),
               '--warmup', str(args.warmup), '--host-domains', ','.join(map(str, occupied)),
               '--deduplicate-ptp', args.deduplicate_ptp, '--cases', args.cases]
    try:
        return subprocess.call(command, cwd=ROOT)
    finally:
        stop.set()
        sampler.join(5)
        write(output / 'host-after.json', {'occupied_domains': sorted(isolate['occupied_domains']()),
                                          'processes': snapshot()})


def inside(args, output):
    import rclpy
    from rclpy.action import get_action_server_names_and_types_by_node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from moveit_msgs.srv import GetPlanningScene
    from rclpy.serialization import serialize_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    isolate = runpy.run_path(str(ROOT / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    require_shutdown_overlay()
    batches = [int(v) for v in args.batches.split(',')]
    for batch_index, attempts in enumerate(batches):
        dedup_values = args.deduplicate_ptp.split(',')
        dedup = dedup_values[0 if len(dedup_values) == 1 else batch_index]
        occupied = isolate['occupied_domains']() | set(map(int, args.host_domains.split(',')))
        host_scan = output / 'host-domains.current.json'
        if host_scan.exists():
            latest_host = json.loads(host_scan.read_text())
            if time.monotonic() - latest_host['monotonic'] > 10:
                raise RuntimeError('Host domain preflight became stale')
            occupied |= set(latest_host['domains'])
        domain = next((d for d in range(80, 101) if d not in occupied), None)
        if domain is None or domain == 66:
            raise RuntimeError('No unused non-hardware domain')
        os.environ['ROS_DOMAIN_ID'] = str(domain)
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        before = snapshot()
        rclpy.init(domain_id=domain)
        node = rclpy.create_node('planning_performance_monitor')
        latest = {}
        node.create_subscription(JointState, '/joint_states',
                                 lambda msg: latest.update(message=msg, time=time.monotonic()),
                                 qos_profile_sensor_data)
        scene_client = node.create_client(GetPlanningScene, '/get_planning_scene')
        launch = None
        batch = output / f'batch_{batch_index + 1:02d}_attempts_{attempts}'
        batch.mkdir()
        write(batch / 'before.json', {'domain': domain, 'occupied': sorted(occupied), 'processes': before})
        log_path = batch / 'simulation.launch.log'
        failure = None
        cleanup = {}

        def spin(duration):
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)

        def graph():
            if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
                raise RuntimeError('Isolation environment changed')
            nodes = node.get_node_names_and_namespaces()
            if len(nodes) != len(set(nodes)) or any('real' in n or 'driver' in n for n, _ in nodes):
                raise RuntimeError(f'Unexpected or duplicate nodes: {nodes}')
            owners = {name: [] for name in ACTION_OWNERS}
            for name, ns in nodes:
                for action, _ in get_action_server_names_and_types_by_node(node, name, ns):
                    if action in owners:
                        owners[action].append((name, ns))
            if owners != ACTION_OWNERS:
                raise RuntimeError(f'Unexpected Action owners: {owners}')
            for service in SERVICES:
                owners_for_service = [(n, ns) for n, ns in nodes if service in
                                      dict(node.get_service_names_and_types_by_node(n, ns))]
                if owners_for_service != [('technique_task_sim_node', '/')]:
                    raise RuntimeError(f'Unexpected Service owners: {owners_for_service}')
            if [(p.node_name, p.node_namespace) for p in node.get_publishers_info_by_topic('/joint_states')] != [('massage_mujoco', '/')]:
                raise RuntimeError('Joint feedback does not have exactly one simulator source')
            return nodes

        def processes():
            children = []
            for proc in Path('/proc').glob('[0-9]*'):
                try:
                    if os.getpgid(int(proc.name)) != launch.pid or not (proc / 'cmdline').read_bytes():
                        continue
                    env = dict(v.split(b'=', 1) for v in (proc / 'environ').read_bytes().split(b'\0') if b'=' in v)
                    if env.get(b'ROS_DOMAIN_ID') != str(domain).encode() or env.get(b'ROS_LOCALHOST_ONLY') != b'1':
                        raise RuntimeError('Launch child lost domain isolation')
                    children.append(int(proc.name))
                except (ProcessLookupError, FileNotFoundError):
                    continue
            if launch.poll() is not None or len(children) < 5:
                raise RuntimeError('Simulation process tree is incomplete')
            return children

        try:
            spin(2)
            if node.get_node_names_and_namespaces() != [(node.get_name(), '/')]:
                raise RuntimeError('Selected domain is not empty')
            command = ['ros2', 'launch', 'massage_bringup', 'technique_task_orchestration_sim.launch.py',
                       f'simulation_domain_id:={domain}', f'planning_attempts:={attempts}',
                       'enable_whole_task_preplanning:=true',
                       f'deduplicate_deterministic_ptp:={dedup}']
            with log_path.open('w') as log:
                launch_started = time.monotonic()
                launch = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                          start_new_session=True)
                emit(output, 'launch_started', batch=batch_index + 1, attempts=attempts,
                     domain=domain, pid=launch.pid, command=command)
                deadline = time.monotonic() + 70
                while time.monotonic() < deadline:
                    spin(0.2)
                    if launch.poll() is not None:
                        raise RuntimeError('Launch failed')
                    try:
                        graph()
                        processes()
                        if latest and scene_client.service_is_ready():
                            break
                    except RuntimeError:
                        pass
                else:
                    raise RuntimeError('Endpoints did not become ready')
                emit(output, 'endpoints_ready', batch=batch_index + 1, attempts=attempts,
                     launch_to_ready_s=time.monotonic() - launch_started)
                reference = dict(zip(latest['message'].name, latest['message'].position))
                scene_hash = None
                for ordinal in range(args.warmup + args.samples_per_batch):
                    warmup = ordinal < args.warmup
                    for case in args.cases.split(','):
                        segments = CASES[case]
                        spin(0.1)
                        endpoints = graph()
                        pids = processes()
                        if not latest or time.monotonic() - latest['time'] > 0.25:
                            raise RuntimeError('No fresh starting feedback')
                        joints = dict(zip(latest['message'].name, latest['message'].position))
                        error = max(abs(joints[k] - v) for k, v in reference.items())
                        if error > 0.002:
                            raise RuntimeError(f'Starting state differs from standby by {error} rad')
                        scene_request = GetPlanningScene.Request()
                        scene_request.components.components = 1023
                        future = scene_client.call_async(scene_request)
                        deadline = time.monotonic() + 5
                        while not future.done() and time.monotonic() < deadline:
                            rclpy.spin_once(node, timeout_sec=0.05)
                        if not future.done():
                            raise RuntimeError('Pre-request scene inspection timed out')
                        scene = future.result().scene
                        scene_fields = {
                            'world': message_to_ordereddict(scene.world),
                            'acm': message_to_ordereddict(scene.allowed_collision_matrix),
                            'attached': [message_to_ordereddict(v) for v in scene.robot_state.attached_collision_objects],
                        }
                        # Compare every message field, rather than CDR padding bytes.
                        digest = hashlib.sha256(json.dumps(scene_fields, sort_keys=True,
                                                separators=(',', ':'), allow_nan=False).encode()).hexdigest()
                        write(batch / f'scene_{ordinal:02d}_{case}.json', {
                            **scene_fields, 'canonical_hash': digest,
                            'serialized_hash': hashlib.sha256(serialize_message(scene.world) +
                                serialize_message(scene.allowed_collision_matrix)).hexdigest(),
                        })
                        if scene_hash is None:
                            scene_hash = digest
                        if digest != scene_hash:
                            raise RuntimeError('World or collision permissions changed')
                        task = f'ab_{output.name}_b{batch_index + 1:02d}_a{attempts}_{case}_{ordinal:02d}'
                        cli = ['ros2', 'run', 'massage_task_client', 'manual_task_client',
                               '--environment', 'simulation', '--task-id', task]
                        if case == 'combo':
                            cli.append('--execute')
                        for technique, cycles in segments:
                            cli += ['--cycle-segment', f'{technique}_1,{technique},{POINTS[technique]},{cycles}']
                        offset = log_path.stat().st_size
                        resource_before = sample_processes(pids)
                        started = time.monotonic()
                        emit(output, 'request_started', task=task, case=case, attempts=attempts,
                             warmup=warmup, domain=domain)
                        client_log = batch / f'{task}.client.log'
                        with client_log.open('w') as stream:
                            client = subprocess.Popen(cli, cwd=ROOT, stdout=stream, stderr=subprocess.STDOUT,
                                                      start_new_session=True)
                            peak_rss = resource_before['rss_mb']
                            timed_out = False
                            try:
                                while client.poll() is None:
                                    rclpy.spin_once(node, timeout_sec=0.1)
                                    peak_rss = max(peak_rss, sample_processes(pids)['rss_mb'])
                                    if launch.poll() is not None or time.monotonic() - started > 180:
                                        timed_out = True
                                        break
                            finally:
                                if client.poll() is None:
                                    os.killpg(client.pid, signal.SIGINT)
                                    try:
                                        client.wait(10)
                                    except subprocess.TimeoutExpired:
                                        os.killpg(client.pid, signal.SIGTERM)
                                        client.wait(5)
                        wall = time.monotonic() - started
                        spin(0.1)
                        with log_path.open('rb') as stream:
                            stream.seek(offset)
                            server = stream.read().decode(errors='replace')
                        text = client_log.read_text()
                        success = not timed_out and client.returncode == 0 and 'success=true phase=8' in text
                        if case == 'combo':
                            success = success and 'completed_cycles=7 ' in text
                        timers = timing_rows(server) + timing_rows(text)
                        after = sample_processes(pids)
                        row = {'task': task, 'case': case, 'attempts': attempts, 'batch': batch_index + 1,
                               'domain': domain, 'warmup': warmup, 'command': cli,
                               'deduplicate_ptp': dedup,
                               'client_wall_s': wall, 'success': success, 'timeout': timed_out,
                               'exit_code': client.returncode, 'start_error_rad': error,
                               'scene_hash': digest, 'graph': endpoints, 'timings': timers,
                               'cpu_seconds': (after['cpu_ticks'] - resource_before['cpu_ticks']) / os.sysconf('SC_CLK_TCK'),
                               'process_rss_peak_mb': peak_rss, 'host_resources': resources(),
                               'log': str(client_log.relative_to(output))}
                        with (output / 'requests.jsonl').open('a') as stream:
                            stream.write(json.dumps(row, ensure_ascii=False) + '\n')
                        emit(output, 'request_done', task=task, warmup=warmup, case=case,
                             attempts=attempts, wall_s=wall, success=success)
                        if not success:
                            graph()
                            processes()
                            query = subprocess.run(['ros2', 'run', 'massage_task_client', 'manual_task_client',
                                                    '--environment', 'simulation', '--task-id', task, '--query-state'],
                                                   capture_output=True, text=True, timeout=25)
                            (batch / f'{task}.failure-query.log').write_text(query.stdout + query.stderr)
                            # The response-send failure leaves a 30 s reservation.
                            # Never resend that Goal. Only advance to another predeclared
                            # sample after the guard expires and absence of execution is
                            # confirmed through both state and request-correlated events.
                            received = [int(t['steady_ns']) / 1e9 for t in timers
                                        if t.get('event') == 'received']
                            pending_response = (
                                'Goal acceptance timed out' in text and
                                'Failed to send goal response' in server and
                                query.returncode == 0 and 'state active=false' in query.stdout and
                                received and not any(t.get('scope') in ('segment_dispatch', 'whole_plan')
                                                     and t.get('phase') == 'begin' for t in timers))
                            if pending_response:
                                until = max(received) + 32.0
                                emit(output, 'response_failure_quarantine', task=task,
                                     remaining_seconds=max(0, until - time.monotonic()))
                                while time.monotonic() < until:
                                    spin(min(0.2, until - time.monotonic()))
                                    processes()
                                graph()
                                checked = subprocess.run([
                                    'ros2', 'run', 'massage_task_client', 'manual_task_client',
                                    '--environment', 'simulation', '--task-id', task, '--query-state'],
                                    capture_output=True, text=True, timeout=25)
                                (batch / f'{task}.post-quarantine-query.log').write_text(checked.stdout + checked.stderr)
                                with log_path.open('rb') as stream:
                                    stream.seek(offset)
                                    later = timing_rows(stream.read().decode(errors='replace'))
                                started_task = any(t.get('context', '').startswith(task + '/') and
                                                   t.get('phase') == 'begin' and
                                                   t.get('scope') in ('segment_dispatch', 'whole_plan') for t in later)
                                if checked.returncode == 0 and 'state active=false' in checked.stdout and not started_task:
                                    emit(output, 'unexecuted_failure_retained', task=task,
                                         next_goal='next independent sample; failed Goal is never resent')
                                    continue
                            raise RuntimeError('Failed request retained; queried state and stopped subsequent Goals')
                        if case == 'combo' and not any(t.get('scope') == 'whole_plan' and t.get('phase') == 'total' for t in timers):
                            raise RuntimeError('Whole-task timing is missing from the installed build')
        except Exception as exc:
            failure = str(exc)
            write(batch / 'failure.json', {'error': failure, 'traceback': traceback.format_exc()})
        finally:
            cleanup_started = time.monotonic()
            if launch is not None:
                if launch.poll() is None:
                    launch.send_signal(signal.SIGINT)
                    try:
                        launch.wait(25)
                    except subprocess.TimeoutExpired:
                        cleanup['sigterm_required'] = True
                        os.killpg(launch.pid, signal.SIGTERM)
                        launch.wait(10)
                cleanup['launch_exit_code'] = launch.returncode
            deadline = time.monotonic() + 15
            others = []
            while time.monotonic() < deadline:
                spin(0.2)
                others = [(n, ns) for n, ns in node.get_node_names_and_namespaces() if n != node.get_name()]
                if not others:
                    break
            node.destroy_node()
            rclpy.shutdown()
            after = snapshot()
            prior_zombies = {(p['pid'], p['start_ticks']) for p in before if p['state'] == 'Z'}
            cleanup.update(remaining_nodes=others,
                           active_domain_processes=[p for p in after if p['ros'] and p['state'] != 'Z' and p['domain'] == str(domain)],
                           new_zombies=[p for p in after if p['state'] == 'Z' and (p['pid'], p['start_ticks']) not in prior_zombies])
            cleanup['wall_seconds'] = time.monotonic() - cleanup_started
            write(batch / 'after.json', {'error': failure, 'cleanup': cleanup, 'processes': after})
            emit(output, 'batch_cleanup', batch=batch_index + 1, attempts=attempts, error=failure, **cleanup)
        if failure or cleanup.get('launch_exit_code') != 0 or cleanup.get('sigterm_required') or any(
                cleanup[k] for k in ('remaining_nodes', 'active_domain_processes', 'new_zombies')):
            raise RuntimeError(f'Batch did not finish cleanly: {batch.name}')
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container')
    parser.add_argument('--deduplicate-ptp', default='true',
                        help='true/false, or one value per batch for same-build interleaving')
    parser.add_argument('--cases', default='push,press,knead,combo')
    parser.add_argument('--output', required=True)
    parser.add_argument('--inside', action='store_true')
    parser.add_argument('--host-domains', default='0,66')
    parser.add_argument('--batches', default='5,1,1,5,5,1')
    parser.add_argument('--samples-per-batch', type=int, default=10)
    parser.add_argument('--warmup', type=int, default=3)
    args = parser.parse_args()
    if any(case not in CASES for case in args.cases.split(',')):
        parser.error('Unknown case')
    if any(v not in ('1', '5') for v in args.batches.split(',')) or args.samples_per_batch < 1 or args.warmup < 1:
        parser.error('Only attempts 1/5 and positive sample counts are allowed')
    dedup_values = args.deduplicate_ptp.split(',')
    if any(v not in ('true', 'false') for v in dedup_values) or len(dedup_values) not in (1, len(args.batches.split(','))):
        parser.error('PTP dedup must be true/false, once or once per batch')
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT / '.agents'):
        parser.error('Raw output must be stored under .agents')
    output.mkdir(parents=True, exist_ok=True)
    if not args.inside and not args.container:
        parser.error('--container is required on the host')
    return inside(args, output) if args.inside else host(args, output)


if __name__ == '__main__':
    raise SystemExit(main())
