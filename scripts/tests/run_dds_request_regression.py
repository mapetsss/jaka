#!/usr/bin/env python3
"""Formal C++ cold/session/probe regression in a checked local MuJoCo domain.

Only probes may retry. Real task errors stop sampling; raw evidence stays local.
Fault injection is opt-in, local, guarded, and applies only to the task node.
"""
import argparse
import ctypes
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import runpy
import signal
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--host-domains', default='0,1,66')
    parser.add_argument('--reply-profile', choices=('default', '1s'), default='default')
    parser.add_argument('--fault', choices=('none', 'probe', 'task'), default='none')
    parser.add_argument('--fault-hook', default='')
    parser.add_argument('--communication-only', action='store_true')
    parser.add_argument('--acceptance', action='store_true',
                        help='one final-version regression plus controlled late replies')
    parser.add_argument('--cancel-recovery', action='store_true',
                        help='four targeted cancellation/recovery scenarios, once each')
    parser.add_argument('--compatibility', action='store_true',
                        help='small middleware compatibility run; default replies, no injection')
    parser.add_argument('--baseline-only', action='store_true',
                        help='compatibility baseline: cold/resident/restart/cancel only')
    parser.add_argument('--observe-interval', type=float, default=10,
                        help='seconds between requests during a finite observation')
    parser.add_argument('--remaining-only', action='store_true',
                        help='resume only the unstarted result-late case and observation')
    parser.add_argument('--observe-seconds', type=float, default=0,
                        help='one bounded resident observation after regression')
    args = parser.parse_args()
    if args.baseline_only and not args.compatibility:
        parser.error('baseline-only requires compatibility')
    if args.compatibility and (args.acceptance or args.cancel_recovery or args.remaining_only or
            args.fault != 'none' or args.reply_profile != 'default' or args.samples > 5):
        parser.error('compatibility uses 1..5 cold/resident samples and no fault injection')
    if not 1 <= args.observe_interval <= 60:
        parser.error('observe-interval must be 1..60')
    if args.cancel_recovery and (args.acceptance or args.communication_only or
            args.remaining_only or args.observe_seconds or args.fault != 'none' or
            args.reply_profile != 'default'):
        parser.error('cancel-recovery uses default replies and its own four scenarios')
    # Reap only descendants created by this runner if a launch child exits late.
    if ctypes.CDLL(None).prctl(36, 1, 0, 0, 0) != 0:
        raise RuntimeError('Cannot establish test child cleanup ownership')
    if not 1 <= args.samples <= 1000:
        parser.error('samples must be 1..1000')
    if args.remaining_only and not args.acceptance:
        parser.error('remaining-only requires acceptance')
    if args.observe_seconds < 0 or args.observe_seconds > 7200:
        parser.error('observe-seconds must be 0..7200')
    if args.acceptance and (args.fault != 'none' or args.reply_profile != 'default'):
        parser.error('acceptance uses default replies and its own controlled faults')
    out = (ROOT / args.output).resolve()
    if not out.is_relative_to(ROOT / '.agents'):
        parser.error('raw output must be under .agents')
    out.mkdir(parents=True, exist_ok=False)
    helper = runpy.run_path(str(ROOT / 'scripts/tests/run_planning_performance_ab.py'))
    isolation = runpy.run_path(str(ROOT / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    occupied = isolation['occupied_domains']() | set(map(int, args.host_domains.split(',')))
    domain = next(d for d in range(80, 101) if d not in occupied)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    helper['require_shutdown_overlay']()
    before = helper['snapshot']()
    helper['write'](out / 'before.json', dict(domain=domain, occupied=sorted(occupied), processes=before))
    source_paths = ['src/massage_msgs/action/ExecuteTechniqueTask.action',
                    'src/massage_task/src/technique_task_ros_interface.cpp',
                    'src/massage_task_client/src/task_request_client.cpp',
                    'src/massage_task_client/src/manual_task_client.cpp',
                    'src/massage_task_client/include/massage_task_client/task_request_client.hpp',
                    'scripts/tests/run_dds_request_regression.py',
                    'src/massage_motion/include/massage_motion/execution_callback_executor.hpp',
                    'src/massage_motion/include/massage_motion/action_execution_lifecycle.hpp',
                    'src/massage_motion/src/execution/moveit_trajectory_executor.cpp',
                    'src/massage_jaka/src/motion/jaka_native_joint_executor.cpp',
                    'src/massage_jaka/src/motion/jaka_native_cartesian_executor.cpp',
                    'install/massage_task/lib/massage_task/technique_task_sim_node',
                    'install/massage_task_client/lib/massage_task_client/manual_task_client']
    source_sha = {p: hashlib.sha256((ROOT / p).read_bytes()).hexdigest() for p in source_paths}
    source_sha['scripts/tests/observe_dds_resources.py'] = hashlib.sha256(
        (ROOT / 'scripts/tests/observe_dds_resources.py').read_bytes()).hexdigest()
    helper['write'](out / 'products-sha.json', source_sha)
    control = out / 'fault-control.txt'
    import rclpy
    from rclpy.action import get_action_server_names_and_types_by_node
    rclpy.init(domain_id=domain)
    from rclpy.utilities import get_rmw_implementation_identifier
    expected_rmw = os.getenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    if get_rmw_implementation_identifier() != expected_rmw:
        raise RuntimeError('Loaded monitor RMW differs from requested implementation')
    helper['write'](out / 'middleware.json', dict(rmw=expected_rmw,
        cyclone_uri=os.getenv('CYCLONEDDS_URI'),
        fastdds_xml=os.getenv('FASTRTPS_DEFAULT_PROFILES_FILE')))
    observer_module = runpy.run_path(str(ROOT / 'scripts/tests/observe_dds_resources.py'))
    observer = observer_module['ResourceObservation'](out / 'observation')
    node = rclpy.create_node('dds_request_regression_monitor')
    launch = None
    session = None
    session_thread = None
    session_index = 0
    rows = []
    exits = []
    launch_count = 0
    shutdown_anomalies = []
    session_queue = queue.Queue()

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
            observer.sample()

    def verify():
        if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Isolation changed')
        nodes = node.get_node_names_and_namespaces()
        allowed = {'dds_request_regression_monitor', 'manual_task_client', 'move_group',
                   'massage_mujoco', 'robot_state_publisher', 'technique_task_sim_node',
                   'moveit_simple_controller_manager'}
        internal = ('transform_listener_impl_', 'move_group_private_',
                    'technique_task_sim_node_private_')
        if len(nodes) != len(set(nodes)) or any(
                n not in allowed and not n.startswith(internal) for n, _ in nodes):
            raise RuntimeError(f'Unexpected or duplicated nodes: {nodes}')
        owners = {a: [] for a in helper['ACTION_OWNERS']}
        for n, ns in nodes:
            for a, _ in get_action_server_names_and_types_by_node(node, n, ns):
                if a in owners:
                    owners[a].append((n, ns))
        if owners != helper['ACTION_OWNERS']:
            raise RuntimeError(f'Unexpected action owners: {owners}')
        for service in helper['SERVICES']:
            actual = [(n, ns) for n, ns in nodes if service in dict(node.get_service_names_and_types_by_node(n, ns))]
            if actual != [('technique_task_sim_node', '/')]:
                raise RuntimeError(f'Unexpected service owners: {actual}')
        isolation['assert_mujoco_endpoints'](node)
        pids = []
        for entry in Path('/proc').glob('[0-9]*'):
            try:
                if os.getpgid(int(entry.name)) != launch.pid or not (entry / 'cmdline').read_bytes():
                    continue
                env = dict(p.split(b'=', 1) for p in (entry / 'environ').read_bytes().split(b'\0') if b'=' in p)
                if env.get(b'ROS_DOMAIN_ID') != str(domain).encode() or env.get(b'ROS_LOCALHOST_ONLY') != b'1':
                    raise RuntimeError('Launch child lost isolation')
                if env.get(b'RMW_IMPLEMENTATION', b'rmw_fastrtps_cpp').decode() != expected_rmw:
                    raise RuntimeError('Launch child has inconsistent RMW')
                pids.append(int(entry.name))
            except (FileNotFoundError, ProcessLookupError):
                pass
        if launch.poll() is not None or len(pids) < 5:
            raise RuntimeError('Launch process group incomplete')
        observer.register(pids)
        return {'nodes': nodes, 'pids': pids}

    def start_launch(index, inject_faults=True):
        nonlocal launch, launch_count
        index = launch_count
        launch_count += 1
        path = ROOT / 'src/massage_bringup/launch/technique_task_orchestration_sim.launch.py'
        text = path.read_text()
        extra = {}
        if args.reply_profile == '1s':
            extra['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(ROOT / 'install/massage_task_client/share/massage_task_client/test/config/goal_response_1s.xml')
            extra['RMW_FASTRTPS_USE_QOS_FROM_XML'] = '0'
        if args.fault != 'none' or ((args.acceptance or args.cancel_recovery) and inject_faults):
            hook = Path(args.fault_hook).resolve()
            if not hook.is_file() or not hook.is_relative_to(ROOT / 'build/dds_reliability'):
                raise RuntimeError('Fault hook must be a local test build artifact')
            extra['LD_PRELOAD'] = str(hook)
            extra['JAKA_TEST_REPLY_DROP'] = args.fault
            if args.acceptance or args.cancel_recovery:
                extra['JAKA_TEST_REPLY_CONTROL'] = str(control)
        if extra:
            original = 'executable="technique_task_sim_node",'
            if text.count(original) != 1:
                raise RuntimeError('Unexpected task launch structure')
            text = text.replace(original, original + '\n        additional_env=' + repr(extra) + ',')
        file = out / f'launch_{index}.launch.py'
        file.write_text(text)
        stream = (out / f'launch_{index}.log').open('w')
        launch = subprocess.Popen(['ros2', 'launch', str(file), f'simulation_domain_id:={domain}',
                                   'enable_whole_task_preplanning:=true'],
                                  stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        stream.close()
        deadline = time.monotonic() + 70
        last_error = ''
        while time.monotonic() < deadline:
            spin(.1)
            if launch.poll() is not None:
                raise RuntimeError('Simulation launch failed')
            try:
                verify()
                return
            except RuntimeError as error:
                last_error = str(error)
        raise RuntimeError('Simulation endpoints not ready: ' + last_error)

    def stop_launch():
        nonlocal launch
        if launch is None:
            return
        if launch.poll() is None:
            # All members were created and verified as this run's launch group.
            # ros2 launch forwards the signal once to its children.
            os.kill(launch.pid, signal.SIGINT)
            try:
                launch.wait(25)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGTERM)
                launch.wait(10)
                raise RuntimeError('Launch required SIGTERM')
        exits.append(launch.returncode)
        launch_log = (out / f'launch_{launch_count-1}.log').read_text(errors='replace')
        abnormal = [line for line in launch_log.splitlines()
                    if 'escalating to' in line or 'process has died' in line]
        if abnormal:
            shutdown_anomalies.append(dict(launch=launch_count-1, lines=abnormal))
        if launch.returncode != 0:
            raise RuntimeError('Launch did not exit cleanly')
        launch = None
        until = time.monotonic() + 12
        while time.monotonic() < until:
            spin(.1)
            names = {n for n, _ in node.get_node_names_and_namespaces()}
            if names <= {'dds_request_regression_monitor', 'manual_task_client'}:
                return
        raise RuntimeError('Stopped launch left graph entries')

    def segment(name, cycles):
        return ['--cycle-segment', f'{name}_1,{name},{helper["POINTS"][name]},{cycles}']

    def record(case, started, code, text, command, graph):
        session_pids = []
        if session is not None:
            for entry in Path('/proc').glob('[0-9]*'):
                try:
                    if os.getpgid(int(entry.name)) == session.pid:
                        session_pids.append(int(entry.name))
                except (FileNotFoundError, ProcessLookupError):
                    pass
        row = dict(case=case, exit_code=code, wall_ms=(time.monotonic()-started)*1000,
                   command=command, graph=graph, timings=helper['timing_rows'](text),
                   session_resources=helper['sample_processes'](session_pids),
                   host_resources=helper['resources']())
        observer.register(session_pids)
        observer.sample(force=True)
        rows.append(row)
        helper['write'](out / 'requests.json', rows)
        (out / f'{case}.client.log').write_text(text)
        print(json.dumps(row | {'timings': len(row['timings'])}, ensure_ascii=False), flush=True)

    def cold(case):
        spin(.1)
        graph = verify()
        command = ['ros2', 'run', 'massage_task_client', 'manual_task_client', '--task-id', case, *segment('press', 1)]
        started = time.monotonic()
        result = subprocess.run(command, capture_output=True, text=True, timeout=60)
        text = result.stdout + result.stderr
        record(case, started, result.returncode, text, command, graph)
        if result.returncode or 'success=true phase=8' not in text:
            raise RuntimeError('Cold request failed; stop, never resend')
        spin(.15)

    def start_session():
        nonlocal session, session_thread, session_index
        session_index += 1
        session = subprocess.Popen(['ros2', 'run', 'massage_task_client', 'manual_task_client', '--session'],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, bufsize=1, start_new_session=True)
        def read():
            with (out / f'session_{session_index}.log').open('w') as log:
                for line in session.stdout:
                    log.write(line); log.flush(); session_queue.put(line)
            session_queue.put(None)
        session_thread = threading.Thread(target=read)
        session_thread.start()
        read_until('session ready', 15)

    def stop_session():
        nonlocal session, session_thread
        session.stdin.write('quit\n'); session.stdin.flush()
        session.wait(10)
        session_thread.join(10)
        session = None
        session_thread = None
        while not session_queue.empty():
            session_queue.get_nowait()

    def read_until(marker, timeout):
        lines = []
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            spin(.02)
            try:
                line = session_queue.get(timeout=.03)
            except queue.Empty:
                continue
            if line is None:
                raise RuntimeError('Session exited unexpectedly')
            lines.append(line)
            if marker in line:
                return ''.join(lines)
        raise RuntimeError('Session reply timed out; never resend')

    def resident(case, flags, expected=0, required=('success=true phase=8',)):
        spin(.1)
        graph = verify()
        started = time.monotonic()
        command = ['--task-id', case, *flags]
        session.stdin.write(' '.join(command) + '\n'); session.stdin.flush()
        text = read_until('session command_exit=', 330)
        code = int(text.rsplit('session command_exit=', 1)[1].split()[0])
        record(case, started, code, text, command, graph)
        if code != expected or any(s not in text for s in required):
            raise RuntimeError('Session request failed; stop, never resend')
        return text

    def acceptance_faults(modes):
        for mode in modes:
            control.write_text(mode + '\n')
            flags = segment('press', 1)
            expected_error = 'Goal acceptance timed out'
            if mode == 'update_late':
                flags = combo + ['--update-index', '2', '--update-cycle-segment',
                                 f'late,knead,{helper["POINTS"]["knead"]},4']
                expected_error = 'task update timed out'
            elif mode == 'cancel_late':
                flags = ['--execute', *segment('knead', 20), '--cancel-after', '6']
                expected_error = 'cancel timed out'
            elif mode == 'result_late':
                flags = ['--execute', *segment('press', 1)]
                expected_error = 'task result timed out'
            resident(mode, flags, 2, (expected_error, 'state_unknown=true'))
            resident('blocked_' + mode, segment('press', 1), 2,
                     ('previous task state is uncertain', 'state_unknown=true'))
            spin(25 if mode == 'result_late' else 10 if mode == 'update_late' else 3)
            # Query the exact task; preserve UNKNOWN even after a late reply.
            text = resident(mode + '_state', ['--task-id', mode, '--query-state'], 0,
                            ('state_unknown=true',))
            state = next((line for line in text.splitlines() if line.startswith('state ')), '')
            fields = dict(re.findall(r'(active|phase|task)=([^ ]+)', state))
            allowed_phases = {'9', '11'} if mode == 'cancel_late' else {'8'}
            if fields.get('active') != 'false' or fields.get('task') != mode or \
                    fields.get('phase') not in allowed_phases:
                raise RuntimeError('Exact task state does not meet the terminal contract')
            if control.exists():
                raise RuntimeError('Requested fault did not trigger')
            server = '\n'.join(p.read_text(errors='replace') for p in out.glob('launch_*.log'))
            if f'ACCEPTANCE_LATE_REPLY mode={mode}' not in server:
                raise RuntimeError('Late reply was not delivered before session teardown')
            if server.count(f'组合任务请求：task={mode} revision=') != 1 or \
                    f'组合任务请求：task=blocked_{mode} ' in server:
                raise RuntimeError('Actual task was repeated or blocked task was transmitted')
            # New test session only after exact terminal identity and server
            # evidence; never unlock or reuse the UNKNOWN production session.
            stop_session()
            if fields['phase'] == '11':
                helper['write'](out / 'cancel-recovery-failure.json', dict(
                    state=state, communication_unknown_preserved=True,
                    note='Recovery failed under controlled 16 s reply hold; not a success result'))
                stop_launch()
                start_launch(0)
            start_session()

    def observe():
        if args.observe_seconds:
            if args.acceptance:
                stop_launch()
                start_launch(2, inject_faults=False)
            from std_srvs.srv import Trigger
            def load_reply(request, response):
                response.success = True
                return response
            endpoint_load = [node.create_service(Trigger, f'/dds_acceptance_load/service_{i}', load_reply)
                             for i in range(150)]
            observation_started = time.monotonic()
            n = 0
            while time.monotonic() - observation_started < args.observe_seconds:
                resident(f'observe_{n}', segment('press', 1))
                if n % 20 == 0:
                    resident(f'observe_state_{n}', ['--query-state'], required=('state active=false',))
                if n == 50:
                    stop_launch()
                    start_launch(3, inject_faults=False)
                n += 1
                spin(args.observe_interval)
            helper['write'](out / 'observation.json', dict(
                seconds=time.monotonic()-observation_started, requests=n,
                endpoint_load=len(endpoint_load), profile=args.reply_profile,
                note='Bounded observation; not indefinite stability acceptance'))
            for service in endpoint_load:
                node.destroy_service(service)

    def compatibility():
        for n in range(args.samples):
            cold(f'compat_cold_{n}')
        start_session()
        for n in range(args.samples):
            resident(f'compat_resident_{n}', segment('press', 1))
        if not args.baseline_only:
            combo = ['--execute', *segment('push', 2), *segment('press', 2), *segment('knead', 3)]
            resident('compat_combo', combo, required=('success=true phase=8', 'completed_cycles=7'))
            resident('compat_update', combo + ['--update-index', '2', '--update-cycle-segment',
                     f'changed,knead,{helper["POINTS"]["knead"]},4'],
                     required=('update accepted=true revision=2', 'success=true phase=8', 'completed_cycles=8'))
            resident('compat_rejected', combo + ['--update-index', '0', '--update-cycle-segment',
                     f'locked,press,{helper["POINTS"]["press"]},1'], 4,
                     ('update accepted=false', 'success=true phase=8', 'state_unknown=false'))
        resident('compat_cancel', ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                 3, ('success=false phase=9', 'stop_confirmed=true',
                     'recovery_confirmed=true', 'state_unknown=false'))
        resident('compat_after_cancel', ['--execute', *segment('press', 1)])
        stop_launch()
        start_launch(1)
        resident('compat_after_restart', segment('press', 1))
        observe()

    def cancel_recovery():
        def check_state(case, phase, unknown):
            text = resident(case + '_state', ['--task-id', case, '--query-state'], 0,
                            (f'state_unknown={str(unknown).lower()}',))
            state = next(line for line in text.splitlines() if line.startswith('state '))
            fields = dict(re.findall(r'(active|phase|task)=([^ ]+)', state))
            if fields != dict(active='false', phase=str(phase), task=case):
                raise RuntimeError('Wrong task identity or recovery phase: ' + state)

        start_session()
        resident('normal_cancel', ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                 3, ('success=false phase=9', 'stop_confirmed=true',
                     'recovery_confirmed=true', 'state_unknown=false'))
        resident('after_normal_cancel', ['--execute', *segment('press', 1)])
        scenarios = []
        for mode in ('cancel_late', 'cancel', 'stop_result_missing'):
            control.write_text(mode + '\n')
            expected = ('cancel timed out', 'state_unknown=true') if mode != 'stop_result_missing' else (
                'success=false phase=11', 'stop_confirmed=false', 'recovery_confirmed=false',
                'state_unknown=true')
            resident(mode, ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                     2 if mode != 'stop_result_missing' else 3, expected)
            resident('blocked_' + mode, segment('press', 1), 2,
                     ('previous task state is uncertain', 'state_unknown=true'))
            spin(3)
            check_state(mode, 11 if mode == 'stop_result_missing' else 9, True)
            # A late reply and an exact query must both leave UNKNOWN fenced.
            resident('still_blocked_' + mode, segment('press', 1), 2,
                     ('previous task state is uncertain', 'state_unknown=true'))
            server = (out / f'launch_{launch_count-1}.log').read_text(errors='replace')
            if control.exists() or f'ACCEPTANCE_FAULT mode={mode} ' not in server:
                raise RuntimeError('Requested cancellation fault was not observed')
            if mode == 'cancel_late' and 'ACCEPTANCE_LATE_REPLY mode=cancel_late' not in server:
                raise RuntimeError('Delayed reply was not returned before the exact state query')
            if server.count(f'组合任务请求：task={mode} revision=') != 1 or any(
                    f'组合任务请求：task={prefix}{mode} ' in server
                    for prefix in ('blocked_', 'still_blocked_')):
                raise RuntimeError('Task was repeated or a fenced task was transmitted')
            cancel = re.search(rf'context={mode} scope=task_goal event=cancel_received steady_ns=(\d+)', server)
            terminal = re.search(rf'context={mode}/revision/1 scope=task_goal event=terminal '
                                 r'steady_ns=(\d+).*phase=(\d+) stop_confirmed=(\d+) recovery_confirmed=(\d+)', server)
            expected_terminal = ('11', '0', '0') if mode == 'stop_result_missing' else ('9', '1', '1')
            if not cancel or not terminal or terminal.groups()[1:] != expected_terminal:
                raise RuntimeError('Stop/recovery confirmation does not match expected terminal')
            lower_cancel = re.search(rf'context={mode}/[^\n]*event=cancel_submit '
                                     r'steady_ns=(\d+)[^\n]*uuid=([0-9a-f]+)', server)
            if not lower_cancel:
                raise RuntimeError('Missing exact lower Action cancellation identity')
            confirmed = re.search(rf'context={mode}/[^\n]*event=result_confirmed '
                                  rf'steady_ns=(\d+)[^\n]*uuid={lower_cancel[2]} stop_confirmed=1', server)
            confirmation_ms = None
            if mode == 'stop_result_missing':
                if confirmed or f'uuid={lower_cancel[2]} status=' not in server:
                    raise RuntimeError('Missing-result fault did not cover the canceled lower Goal')
            else:
                if not confirmed:
                    raise RuntimeError('Canceled lower Goal has no confirmed result')
                confirmation_ms = (int(confirmed[1]) - int(cancel[1])) / 1e6
                if not 0 <= confirmation_ms < 2000:
                    raise RuntimeError('Valid stop result was not consumed within existing grace')
            scenarios.append(dict(mode=mode, phase=11 if mode == 'stop_result_missing' else 9,
                                  unknown_preserved=True, lower_uuid=lower_cancel[2],
                                  stop_confirmation_ms=confirmation_ms,
                                  cancel_to_terminal_ms=(int(terminal[1])-int(cancel[1]))/1e6))
            stop_session()
            if mode != 'stop_result_missing':
                start_session()
        helper['write'](out / 'cancel-recovery-summary.json', dict(scenarios=scenarios,
            normal_cancel_and_next_task=True, note='One sample per scenario; software/simulation only'))

    try:
        spin(2)
        if node.get_node_names_and_namespaces() != [(node.get_name(), '/')]:
            raise RuntimeError('Selected domain is occupied')
        start_launch(0)
        if args.compatibility:
            compatibility()
            if any(hashlib.sha256((ROOT / p).read_bytes()).hexdigest() != sha
                   for p, sha in source_sha.items()):
                raise RuntimeError('Source or build products changed during verification')
            return 0
        if args.cancel_recovery:
            cancel_recovery()
            if any(hashlib.sha256((ROOT / p).read_bytes()).hexdigest() != sha
                   for p, sha in source_sha.items()):
                raise RuntimeError('Source or build products changed during verification')
            return 0
        if args.remaining_only:
            start_session()
            acceptance_faults(('result_late',))
            observe()
            if any(hashlib.sha256((ROOT / p).read_bytes()).hexdigest() != sha
                   for p, sha in source_sha.items()):
                raise RuntimeError('Source or build products changed during verification')
            return 0
        if args.fault == 'none':
            for n in range(args.samples):
                cold(f'cold_{out.name}_{n}')
        start_session()
        if args.fault == 'task':
            text = resident('uncertain_'+out.name, segment('press', 1), 2,
                            ('Goal acceptance timed out', 'state_unknown=true'))
            resident('blocked_'+out.name, segment('press', 1), 2,
                     ('previous task state is uncertain', 'state_unknown=true'))
            resident('uncertain_'+out.name, ['--query-state'], 0, ('state active=false', 'state_unknown=true'))
            # No automatically resubmitted task; keep the server reservation intact.
            server = (out / 'launch_0.log').read_text()
            if server.count('isolated test dropped one reply') < 1 or 'context=blocked_' in server:
                raise RuntimeError('Unexpected fault/blocked task trace')
        else:
            if args.fault == 'probe':
                resident('probe_retry_'+out.name, segment('press', 1), required=(
                    'probe_reply_timeout attempt=1', 'probe_attempts=2', 'success=true phase=8'))
            for n in range(args.samples):
                resident(f'session_{out.name}_{n}', segment('press', 1))
            if args.communication_only:
                resident('state_'+out.name, ['--query-state'], required=('state active=false',))
                return 0
            combo = ['--execute', *segment('push', 2), *segment('press', 2), *segment('knead', 3)]
            resident('combo_'+out.name, combo, required=('success=true phase=8', 'completed_cycles=7'))
            resident('update_'+out.name, combo + ['--update-index', '2', '--update-cycle-segment',
                     f'changed,knead,{helper["POINTS"]["knead"]},4'],
                     required=('update accepted=true revision=2', 'success=true phase=8', 'completed_cycles=8'))
            resident('rejected_update_'+out.name, combo + ['--update-index', '0', '--update-cycle-segment',
                     f'locked,press,{helper["POINTS"]["press"]},1'], 4,
                     ('update accepted=false', 'success=true phase=8', 'state_unknown=false'))
            resident('unreachable_'+out.name, ['--execute', '--cycle-segment', 'bad,press,10,10,10,1'],
                     3, ('success=false phase=10', 'state_unknown=false'))
            resident('after_failure_'+out.name, ['--execute', *segment('press', 1)])
            resident('cancel_'+out.name, ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                     3, ('success=false phase=9', 'state_unknown=false'))
            resident('after_cancel_'+out.name, ['--execute', *segment('press', 1)])
            stop_launch()
            start_launch(1)
            resident('after_restart_'+out.name, ['--execute', *segment('press', 1)])
            if args.acceptance:
                control.write_text('probe_all\n')
                resident('probe_exhausted', segment('press', 1), 2,
                         ('probe_reply_timeout attempt=3', 'no task Goal sent',
                          'state_unknown=false', 'unanswered_probes=3'))
                control.unlink()
                acceptance_faults(('task_late', 'update_late', 'cancel_late', 'result_late'))
            observe()
            if any(hashlib.sha256((ROOT / p).read_bytes()).hexdigest() != sha
                   for p, sha in source_sha.items()):
                raise RuntimeError('Source or build products changed during verification')
    finally:
        cleanup_errors = []
        if session is not None:
            if session.poll() is None:
                try:
                    session.stdin.write('quit\n'); session.stdin.flush()
                    session.wait(10)
                except (BrokenPipeError, subprocess.TimeoutExpired):
                    try:
                        os.killpg(session.pid, signal.SIGINT); session.wait(10)
                    except (ProcessLookupError, subprocess.TimeoutExpired) as error:
                        cleanup_errors.append(str(error))
                        if session.poll() is None:
                            os.killpg(session.pid, signal.SIGTERM); session.wait(10)
            if session_thread:
                session_thread.join(10)
        try:
            stop_launch()
        except Exception as error:
            cleanup_errors.append(str(error))
        until = time.monotonic() + 12
        others = []
        while time.monotonic() < until:
            spin(.1)
            others = [(n, ns) for n, ns in node.get_node_names_and_namespaces() if n != node.get_name()]
            if not others:
                break
        node.destroy_node(); rclpy.shutdown()
        observer.finish(sorted(out.glob('session_*.log')))
        while True:
            try:
                if os.waitpid(-1, os.WNOHANG)[0] == 0:
                    break
            except ChildProcessError:
                break
        after = helper['snapshot']()
        prior = {(p['pid'], p['start_ticks']) for p in before if p['state'] == 'Z'}
        cleanup = dict(launch_exit_codes=exits, shutdown_anomalies=shutdown_anomalies,
                       remaining_nodes=others, errors=cleanup_errors,
                       session_exit_code=session.returncode if session else None,
                       active_domain_processes=[p for p in after if p['ros'] and p['state'] != 'Z' and p['domain'] == str(domain)],
                       new_zombies=[p for p in after if p['state'] == 'Z' and (p['pid'], p['start_ticks']) not in prior],
                       processes=after)
        helper['write'](out / 'cleanup.json', cleanup)
        print(json.dumps(cleanup, ensure_ascii=False), flush=True)
        if any(cleanup[k] for k in ('errors', 'shutdown_anomalies', 'remaining_nodes', 'active_domain_processes', 'new_zombies')):
            raise RuntimeError('Cleanup incomplete')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
