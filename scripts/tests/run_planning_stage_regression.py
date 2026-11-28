#!/usr/bin/env python3
"""Formal C++ client regression in an unused, localhost-only MuJoCo domain.

Load the native environment or the Humble development container. --fixture selects the
BUILD_TESTING server that injects one cache invalidation after a confirmed Goal;
it does not replace feedback or create another controller endpoint.
"""
import argparse
import json
import math
import os
from pathlib import Path
import runpy
import signal
import shlex
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def validate_demo_observations(observations, task, p):
    """Pure evidence check; segment feedback cycles reset at each segment boundary."""
    feedbacks = [f for f in observations['feedback'] if f['task'] == task]
    order = []
    for f in feedbacks:
        if f['segment'] and (not order or order[-1] != f['segment']):
            order.append(f['segment'])
    if order != ['push_1', 'press_1', 'knead_1']:
        raise RuntimeError(f'Unexpected segment order: {order}')
    if not all(any(f['known'] and f['cycles'] == 1 and f['total'] == 1 and
                   f['segment'] == segment for f in feedbacks) for segment in order):
        raise RuntimeError('Missing three confirmed cycle boundaries')
    if len({f['goal_uuid'] for f in feedbacks}) != 1 or not any(
            f['completed'] == 3 and f['cycles'] == 1 for f in feedbacks):
        raise RuntimeError('Missing one-task completed-segment/final-phase evidence')
    if any(b['segment'] == a['segment'] and b['cycles'] < a['cycles']
           for a, b in zip(feedbacks, feedbacks[1:])):
        raise RuntimeError('Cycle progress regressed')
    def samples(segment):
        rows, index = [], 0
        completed_at = next(f['time'] for f in feedbacks if f['segment'] == segment and
                            f['known'] and f['cycles'] == 1)
        for row in observations['tcp']:
            while index+1 < len(feedbacks) and feedbacks[index+1]['time'] <= row['time']:
                index += 1
            if feedbacks and feedbacks[index]['time'] <= row['time'] <= completed_at and feedbacks[index]['segment'] == segment:
                if row['frame'] != 'world':
                    raise RuntimeError('TCP diagnostics are not world framed')
                rows.append(row['xyz'])
        return rows
    push = [q for q in samples('push_1') if abs(q[0]-p[0]) < .001 and abs(q[2]-p[2]) < .001]
    press = [q for q in samples('press_1') if math.hypot(q[0]-p[0], q[1]-p[1]) < .001]
    circle = [q for q in samples('knead_1') if abs(q[2]-p[2]) < .001 and
              abs(math.hypot(q[0]-p[0], q[1]-p[1])-.025) < .001]
    if not push or min(abs(q[1]-p[1]) for q in push) > .001 or min(abs(q[1]-p[1]-.08) for q in push) > .001:
        raise RuntimeError('Push start/end observations missing')
    if not press or min(abs(q[2]-p[2]+.004) for q in press) > .0005:
        raise RuntimeError('Press lowest-point observation missing')
    lowest = min(range(len(press)), key=lambda i: press[i][2])
    if min((abs(q[2]-p[2]) for q in press[lowest:]), default=1) > .0005:
        raise RuntimeError('Press return observation missing')
    angles = [math.atan2(q[1]-p[1], q[0]-p[0]) for q in circle]
    sweep = sum(math.atan2(math.sin(b-a), math.cos(b-a)) for a, b in zip(angles, angles[1:]))
    if sweep < 2*math.pi-.15:
        raise RuntimeError(f'Full circle not observed: sweep={sweep}')
    first_point = [p[0]+.025, p[1], p[2]]
    closure_error = math.dist(circle[-1], first_point)
    if math.dist(circle[0], first_point) > .001 or closure_error > .001:
        raise RuntimeError('Circle first/last point observation missing')
    import yaml
    expected = yaml.safe_load((ROOT / 'src/massage_description/config/initial_positions_massage_standby.yaml').read_text())['initial_positions']
    final = observations['joints'][-1]
    actual = dict(zip(final['names'], final['position']))
    error = max(abs(actual[name]-value) for name, value in expected.items())
    tail = [q for q in observations['joints'] if q['time'] >= final['time']-.5]
    if error > .002 or len(tail) < 3 or any(len(q['velocity']) != 6 or
            any(not math.isfinite(v) or abs(v) > .001 for v in q['velocity']) for q in tail):
        raise RuntimeError('Final standby/settled observation missing')
    return dict(task=task, point_m=p,
        point_source='historical simulation point only', order=order, completed_cycles=3,
        press_depth_observed_m=p[2]-press[lowest][2], knead_sweep_rad=sweep,
        knead_closure_error_m=closure_error,
        final_joint_error_rad=error, stopped_tail_samples=len(tail),
        whole_task_preplanning=False, scope='production six-axis simulation, not hardware',
        goal_uuid=feedbacks[0]['goal_uuid'], segment_cycles={segment: 1 for segment in order})


def run_split_demo(output, case, cancel_second, observations, log_path, spin,
                   endpoints, processes, helper, domain):
    """Exercise production group orchestration with only the human/read-only gates adapted.

    The C++ session, task server, MoveGroup and joint controller remain production
    simulation processes. Historical simulation points and standby replace real
    manual sampling/FK, cabinet services and physical work; no hardware endpoint
    is created or called here.
    """
    sys.path.insert(0, str(ROOT / 'scripts'))
    import free_space_demo_runner as runner
    from ament_index_python.packages import get_package_prefix
    import yaml

    expected = yaml.safe_load((ROOT / 'src/massage_description/config/'
        'initial_positions_massage_standby.yaml').read_text())['initial_positions']
    expected_list = [expected[f'joint_{i}'] for i in range(1, 7)]
    started = time.monotonic()
    confirmations = []
    canceled = False
    execution_offset = 0
    demo = None

    def isolated():
        if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Split demo lost isolation')
        endpoints(); processes()
        if time.monotonic() - started > 240:
            raise RuntimeError('Bounded split demo timed out; never resend')

    class Observation:
        def spin(self):
            nonlocal canceled
            spin(.025)
            if demo is None:
                return
            if time.monotonic() - started > 240:
                raise RuntimeError('Bounded split demo timed out; never resend')
            action = demo.action
            current = observations['joints'][-1] if observations['joints'] else None
            moving = current and time.monotonic() - current['time'] < .25 and any(
                abs(v) > .002 for v in current['velocity'])
            if (cancel_second and not canceled and action and action.spec.kind == 'press'
                    and action.submitted and moving and
                    'repeat/1_execute_technique_1_segment_1/moveit_execution phase=start_state_gate'
                    in log_path.read_text()[execution_offset:]):
                isolated()
                demo.record.event('fixture_interrupt', action='press', moving_sample=current,
                    mechanism='production interrupt -> check -> formal client SIGINT')
                canceled = True
                demo.interrupt()

        def idle(self, expected_joints=None, check=None):
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                if check:
                    check()
                self.spin()
                if not observations['joints']:
                    continue
                current = observations['joints'][-1]
                tail = [row for row in observations['joints'] if row['time'] >= current['time']-.3]
                if (time.monotonic() - current['time'] > .25 or
                        not -.05 <= current['header_age_s'] <= .25 or len(tail) < 3):
                    continue
                if any(len(row['velocity']) != 6 or any(
                        not math.isfinite(v) or abs(v) > .001 for v in row['velocity']) for row in tail):
                    continue
                actual = dict(zip(current['names'], current['position']))
                error = max(abs(actual[name]-value) for name, value in expected.items())
                if expected_joints is not None and error > .002:
                    continue
                isolated()
                demo.record.event('fixture_idle_observation', joints=current,
                    tail_samples=len(tail), expected_simulation_standby=expected_list
                    if expected_joints is not None else None, standby_error_rad=error,
                    scope='read-only MuJoCo feedback; physical work gate is not tested')
                return current
            raise RuntimeError('Fresh stopped simulation feedback missing')

        def parameters(self, name, check, directory=''):
            check(); isolated()
            demo.record.event('fixture_parameters', requested_real_node=name,
                scope='real cabinet parameter reads replaced; production simulation launch unchanged')

        def close(self):
            pass  # Outer harness owns the sole ROS monitor/context.

    class SimulationDemo(runner.Demo):
        def startup(self):
            isolated()
            self.record.archive()
            self.record.save('fixture-scope.json', dict(domain=domain, localhost_only=1,
                source='production Demo.run/execute and formal C++ persistent session',
                adapted=['human Enter', 'manual sampling/FK', 'cabinet configuration/parameters',
                         'real work replaced by production simulation standby'],
                hardware_called=False))
            self.client_exe = str(Path(get_package_prefix('massage_task_client')) /
                'lib/massage_task_client/manual_task_client')
            self.observer = Observation()
            self.client = self.spawn('client', [self.client_exe, '--environment', 'simulation',
                '--session', '--cancel-on-interrupt', '--event-log',
                str(self.record.path/'client.events.jsonl')], stdin=True)
            self.wait_event('session_ready', 15)
            self.query()

        def verify_sources(self):
            import hashlib
            isolated()
            for path, sha in self.record.manifest.items():
                if hashlib.sha256((ROOT/path).read_bytes()).hexdigest() != sha:
                    raise RuntimeError('Archived source changed during isolated run')

        def configuration(self):
            isolated()
            self.observer.idle(check=self.check)
            self.sample_configuration = dict(rapid_rate=1, tool='production simulation model')
            self.record.event('fixture_configuration', value=self.sample_configuration,
                scope='simulation; cabinet login/power/enable and tool services are not called')
            return 1

        def confirm(self, text, expected=''):
            self.check()
            if expected != '':
                raise RuntimeError('Production split prompt still requires a non-Enter answer')
            confirmations.append(dict(prompt=text, answer='', action=self.action.spec.kind))
            self.record.event('operator_confirmation', prompt=text, answer='', fixture=True)
            self.observer.idle(check=self.check)

        def prepare_point(self):
            action = self.action
            current = self.observer.idle(check=self.check)
            point = helper['POINTS'][action.spec.kind]
            args = ['--task-id', action.task_id, '--revision', '1', '--execute',
                '--cycle-segment', f'{action.spec.kind}_1,{action.spec.kind},{point},{action.spec.cycles}' +
                (',0' if action.spec.kind == 'press' else '')]
            self.record.save(f'{action.directory}/joint_sample.json', dict(
                source='read-only actual simulation joints', observation=current,
                point_source='historical simulation fixture, not manual FK',
                point_m=list(map(float, point.split(',')))))
            self.record.save(f'{action.directory}/request.json', dict(task_id=action.task_id,
                revision=1, session_args=args, point_m=list(map(float, point.split(',')))))
            return shlex.join(args)

        def execute(self, line):
            nonlocal execution_offset
            isolated()
            execution_offset = log_path.stat().st_size
            return super().execute(line)

        def hold(self):
            raise RuntimeError('Protected fixture outcome; no later group is submitted')

    demo = SimulationDemo(ROOT)
    target = output / case / demo.record.path.name
    target.parent.mkdir(mode=0o700, parents=True, exist_ok=False)
    os.replace(demo.record.path, target)
    demo.record.path = target
    old_handlers = {signum: signal.getsignal(signum) for signum in (signal.SIGINT, signal.SIGTERM)}
    try:
        code = demo.run()
        journal = [json.loads(line) for line in (target/'client.events.jsonl').read_text().splitlines()]
        requests = [row for row in journal if row['event'] == 'goal_request']
        accepted = [row for row in journal if row['event'] == 'goal_accepted']
        results = [row for row in journal if row['event'] == 'result']
        wanted = 2 if cancel_second else 3
        if (code != (3 if cancel_second else 0) or len(requests) != wanted or
                len(accepted) != wanted or len(results) != wanted or
                len({row['goal_uuid'] for row in accepted}) != wanted or
                len([row for row in journal if row['event'] == 'session_ready']) != 1 or
                len(confirmations) != 2*wanted):
            raise RuntimeError('Split demo submission/session/Enter count mismatch')
        if cancel_second and (not canceled or not any(row['event'] == 'cancel_response' and
                row['accepted'] for row in journal) or results[-1]['phase'] != 9):
            raise RuntimeError('Second-group SIGINT did not confirm Action cancellation')
        if cancel_second and any('knead_1,knead,' in row.get('command', '') for row in
                [json.loads(line) for line in (target/'events.jsonl').read_text().splitlines()]):
            raise RuntimeError('Canceled split run submitted knead')
        summary = json.loads((target/'summary.json').read_text())
        if not summary['logging_complete'] or summary['cleanup_errors'] or summary['owned_remaining']:
            raise RuntimeError('Split demo evidence/client cleanup incomplete')
        acceptance = dict(case=case, runner_exit=code, confirmations=confirmations,
            business_goals=wanted, one_session=True, distinct_goal_uuids=[row['goal_uuid'] for row in accepted],
            actions=summary['actions'], canceled_during_press=canceled,
            hardware_called=False, scope='production supervisor and formal C++ client in six-axis simulation')
        helper['write'](output / f'{case}.acceptance.json', acceptance)
        print(json.dumps(acceptance, ensure_ascii=False), flush=True)
        return acceptance
    finally:
        # Even a protected fixture outcome has a bounded, identity-scoped software cleanup.
        for child in reversed(demo.children):
            if child.process.poll() is None:
                child.shutdown()
        if demo.event_reader:
            demo.event_reader.close()
        for fd in (demo.record.fd, demo.record.fault_fd):
            os.close(fd)
        for signum, handler in old_handlers.items():
            signal.signal(signum, handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--host-domains', default='0,1,66')
    parser.add_argument('--fixture', action='store_true')
    parser.add_argument('--scenario', choices=('all', 'cancel-recovery', 'free-space-demo', 'single-terminal', 'split-actions'), default='all')
    parser.add_argument('--visual', action='store_true',
                        help='Show the production MuJoCo viewer for one free-space demo')
    args = parser.parse_args()
    if args.visual and (args.scenario != 'free-space-demo' or args.fixture):
        parser.error('--visual requires the production free-space-demo scenario')
    if args.visual and not os.environ.get('DISPLAY'):
        parser.error('--visual requires the current desktop DISPLAY')
    output = (ROOT / args.output).resolve()
    if not output.is_relative_to(ROOT / '.agents'):
        parser.error('Raw output must be under .agents')
    output.mkdir(parents=True, exist_ok=False)
    helper = runpy.run_path(str(ROOT / 'scripts/tests/run_planning_performance_ab.py'))
    isolation = runpy.run_path(str(ROOT / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    occupied = isolation['occupied_domains']() | set(map(int, args.host_domains.split(',')))
    domain = next(d for d in range(80, 101) if d not in occupied)
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    helper['require_shutdown_overlay']()
    before = helper['snapshot']()
    helper['write'](output / 'before.json', dict(domain=domain, occupied=sorted(occupied), processes=before))
    import rclpy
    from rclpy.action import get_action_server_names_and_types_by_node
    rclpy.init(domain_id=domain)
    from rclpy.parameter import Parameter
    node = rclpy.create_node('planning_stage_regression_monitor', parameter_overrides=[
        Parameter('use_sim_time', value=args.scenario == 'split-actions')])
    launch = None
    log_path = output / 'simulation.launch.log'
    results = []
    cleanup = {}
    observations = {'feedback': [], 'tcp': [], 'joints': []}
    if args.scenario in ('free-space-demo', 'single-terminal', 'split-actions'):
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import JointState
        from massage_msgs.action._execute_technique_task import ExecuteTechniqueTask_FeedbackMessage
        def feedback(message):
            f = message.feedback
            observations['feedback'].append(dict(time=time.monotonic(), task=f.task_id,
                goal_uuid=bytes(message.goal_id.uuid).hex(),
                phase=f.phase, segment=f.current_segment_id, completed=f.completed_segments,
                cycles=f.completed_cycles, total=f.total_cycles, known=f.cycle_progress_known))
        def tcp(message):
            p = message.pose.position
            observations['tcp'].append(dict(time=time.monotonic(), frame=message.header.frame_id,
                                           xyz=[p.x, p.y, p.z]))
        def joints(message):
            stamp_ns = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            observations['joints'].append(dict(time=time.monotonic(), names=list(message.name),
                position=list(message.position), velocity=list(message.velocity), stamp_ns=stamp_ns,
                header_age_s=(node.get_clock().now().nanoseconds-stamp_ns)/10**9))
        node.create_subscription(ExecuteTechniqueTask_FeedbackMessage,
            '/massage_task/execute_technique_task/_action/feedback', feedback, 100)
        node.create_subscription(PoseStamped, '/massage_mujoco/tcp/actual_pose', tcp, 100)
        node.create_subscription(JointState, '/joint_states', joints, 100)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    def endpoints():
        if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Isolation changed')
        nodes = node.get_node_names_and_namespaces()
        if len(nodes) != len(set(nodes)) or any('real' in n or 'driver' in n for n, _ in nodes):
            raise RuntimeError(f'Unexpected nodes: {nodes}')
        owners = {action: [] for action in helper['ACTION_OWNERS']}
        for name, ns in nodes:
            for action, _ in get_action_server_names_and_types_by_node(node, name, ns):
                if action in owners:
                    owners[action].append((name, ns))
        if owners != helper['ACTION_OWNERS']:
            raise RuntimeError(f'Unexpected action ownership: {owners}')
        for service in helper['SERVICES']:
            actual = [(n, ns) for n, ns in nodes if service in dict(node.get_service_names_and_types_by_node(n, ns))]
            if actual != [('technique_task_sim_node', '/')]:
                raise RuntimeError(f'Unexpected service ownership: {actual}')
        if args.scenario in ('single-terminal', 'split-actions') and not (output/'graph-endpoints.json').exists():
            helper['write'](output/'graph-endpoints.json', [dict(name=n, namespace=ns,
                publishers=node.get_publisher_names_and_types_by_node(n, ns),
                services=node.get_service_names_and_types_by_node(n, ns),
                actions=get_action_server_names_and_types_by_node(node, n, ns)) for n, ns in nodes])
        pubs = [(p.node_name, p.node_namespace) for p in node.get_publishers_info_by_topic('/joint_states')]
        if pubs != [('massage_mujoco', '/')]:
            raise RuntimeError(f'Unexpected feedback publishers: {pubs}')
        if args.scenario in ('free-space-demo', 'single-terminal', 'split-actions'):
            for topic, owner in (('/massage_mujoco/tcp/actual_pose', 'massage_mujoco'),
                                ('/massage_task/execute_technique_task/_action/feedback', 'technique_task_sim_node')):
                pubs = [(p.node_name, p.node_namespace) for p in node.get_publishers_info_by_topic(topic)]
                if pubs != [(owner, '/')]:
                    raise RuntimeError(f'Unexpected observation publisher for {topic}: {pubs}')
        return nodes

    def processes():
        children = []
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                if os.getpgid(int(proc.name)) != launch.pid or not (proc / 'cmdline').read_bytes():
                    continue
                env = dict(p.split(b'=', 1) for p in (proc / 'environ').read_bytes().split(b'\0') if b'=' in p)
                if env.get(b'ROS_DOMAIN_ID') != str(domain).encode() or env.get(b'ROS_LOCALHOST_ONLY') != b'1':
                    raise RuntimeError('Launch child lost isolation')
                children.append(int(proc.name))
            except (ProcessLookupError, FileNotFoundError):
                pass
        if launch.poll() is not None or len(children) < 5:
            raise RuntimeError('Launch process group incomplete')
        return children

    def request(case, flags, expected_code=0, required=('success=true phase=8',)):
        spin(.2)
        graph, pids = endpoints(), processes()
        task = f'planning_{output.name}_{case}'
        command = ['ros2', 'run', 'massage_task_client', 'manual_task_client',
                   '--environment', 'simulation', '--task-id', task, '--revision', '1', *flags]
        session = args.scenario == 'single-terminal'
        journal = output / f'{case}.events.jsonl'
        if session:
            from ament_index_python.packages import get_package_prefix
            command = [str(Path(get_package_prefix('massage_task_client')) / 'lib/massage_task_client/manual_task_client'),
                       '--environment', 'simulation', '--session', '--cancel-on-interrupt', '--event-log', str(journal)]
        offset = log_path.stat().st_size
        started = time.monotonic()
        with (output / f'{case}.client.log').open('w') as stream:
            client = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True,
                                      stdin=subprocess.PIPE if session else subprocess.DEVNULL)
            sent, canceled, queried, exited = False, False, False, False
            events = []
            business_code = None
            try:
                while client.poll() is None:
                    spin(.1)
                    if session and journal.exists():
                        events = [json.loads(line) for line in journal.read_text().splitlines() if line.endswith('}')]
                        if not sent and any(e['event'] == 'session_ready' for e in events):
                            endpoints(); processes()
                            client.stdin.write((shlex.join(['--task-id', task, '--revision', '1', *flags]) + '\n').encode())
                            client.stdin.flush()
                            sent = True
                        moving = observations['joints'] and any(abs(v) > .002 for v in observations['joints'][-1]['velocity'])
                        execution_started = (case == 'interrupt_cancel' and
                            'repeat/1_execute_technique_1_segment_1/moveit_execution phase=start_state_gate' in
                            log_path.read_text()[offset:])
                        if case == 'interrupt_cancel' and not canceled and moving and execution_started:
                            endpoints(); processes()
                            client.send_signal(signal.SIGINT)
                            canceled = True
                        completes = [e for e in events if e['event'] == 'command_complete']
                        if completes and not queried:
                            business_code = completes[0]['exit_code']
                            if completes[0]['state_unknown'] or completes[0]['recovery_required']:
                                raise RuntimeError('Protected client state; never resend')
                            client.stdin.write(f'--task-id {task} --query-state\n'.encode())
                            client.stdin.flush()
                            queried = True
                        if len(completes) == 2 and not exited:
                            client.stdin.write(b'quit\n')
                            client.stdin.flush()
                            exited = True
                    if launch.poll() is not None or time.monotonic() - started > 180:
                        raise RuntimeError('Client or launch timed out')
            finally:
                if client.poll() is None:
                    os.killpg(client.pid, signal.SIGINT)
                    try:
                        client.wait(10)
                    except subprocess.TimeoutExpired:
                        if not session or os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
                            raise
                        helper['write'](output / f'{case}.cleanup-escalation.json', dict(pid=client.pid,
                            domain=domain, command=command, reason='isolated fixture UNKNOWN retention', signal='SIGTERM'))
                        client.terminate()
                        try:
                            client.wait(5)
                        except subprocess.TimeoutExpired:
                            client.kill(); client.wait(3)
                if session:
                    client.stdin.close()
        text = (output / f'{case}.client.log').read_text()
        with log_path.open('rb') as stream:
            stream.seek(offset)
            server = stream.read().decode(errors='replace')
        row = dict(case=case, task=task, command=command, exit_code=client.returncode,
                   business_exit_code=business_code if session else client.returncode,
                   wall_seconds=time.monotonic() - started, graph=graph, pids=pids,
                   timings=helper['timing_rows'](server) + helper['timing_rows'](text))
        results.append(row)
        helper['write'](output / 'requests.json', results)
        print(json.dumps(row | {'timings': len(row['timings'])}, ensure_ascii=False), flush=True)
        query = subprocess.run(['ros2', 'run', 'massage_task_client', 'manual_task_client',
                                '--environment', 'simulation', '--task-id', task, '--query-state'],
                               capture_output=True, text=True, timeout=25)
        (output / f'{case}.state.log').write_text(query.stdout + query.stderr)
        if query.returncode != 0 or 'state active=false' not in query.stdout:
            raise RuntimeError(f'Unexpected active state after {case}')
        if session:
            if len([e for e in events if e['event'] == 'goal_request']) != 1 or client.returncode != 0:
                raise RuntimeError('Expected exactly one business Goal and clean session exit')
            result = next(e for e in events if e['event'] == 'result')
            state = next(e for e in events if e['event'] == 'state')
            if not result['stop_confirmed'] or not result['recovery_confirmed'] or state['active']:
                raise RuntimeError('Session did not confirm stop/recovery/idle')
            if case == 'interrupt_cancel' and (not canceled or not any(
                    e['event'] == 'cancel_response' and e['accepted'] for e in events)):
                raise RuntimeError('SIGINT did not traverse Action cancellation')
        if (business_code if session else client.returncode) != expected_code or any(s not in text for s in required):
            raise RuntimeError(f'Unexpected result {case}; preserve context and stop, never resend the Goal')
        return task, server

    def segment(technique, cycles, identity=None):
        return ['--cycle-segment', f'{identity or technique+"_1"},{technique},{helper["POINTS"][technique]},{cycles}']

    try:
        spin(2)
        if node.get_node_names_and_namespaces() != [(node.get_name(), '/')]:
            raise RuntimeError('Chosen domain is occupied')
        launch_args = ['ros2', 'launch', 'massage_bringup', 'technique_task_orchestration_sim.launch.py']
        if args.fixture:
            original = ROOT / 'src/massage_bringup/launch/technique_task_orchestration_sim.launch.py'
            fixture_launch = output / 'fixture.launch.py'
            source = original.read_text()
            if 'executable="technique_task_sim_node"' not in source:
                raise RuntimeError('Unexpected simulation launch structure')
            fixture_launch.write_text(source.replace('executable="technique_task_sim_node"',
                                                     'executable="technique_suffix_sim_fixture"'))
            launch_args = ['ros2', 'launch', str(fixture_launch)]
        launch_args += [f'simulation_domain_id:={domain}',
                        'use_mujoco_viewer:=' + ('true' if args.visual else 'false'),
                        'enable_whole_task_preplanning:=' + ('false' if args.scenario in ('free-space-demo', 'single-terminal', 'split-actions') else 'true')]
        with log_path.open('w') as log:
            launch = subprocess.Popen(launch_args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + 70
            while time.monotonic() < deadline:
                spin(.2)
                if launch.poll() is not None:
                    raise RuntimeError('Launch failed')
                try:
                    endpoints(); processes(); break
                except RuntimeError:
                    pass
            else:
                raise RuntimeError('Endpoints not ready')
            if args.scenario == 'split-actions':
                normal = run_split_demo(output, 'split_normal', False, observations, log_path,
                    spin, endpoints, processes, helper, domain)
                canceled = run_split_demo(output, 'split_second_cancel', True, observations, log_path,
                    spin, endpoints, processes, helper, domain)
                helper['write'](output / 'split-actions.acceptance.json', dict(
                    normal=normal, second_group_cancel=canceled, domain=domain, localhost_only=1))
                return 0
            if args.scenario in ('free-space-demo', 'single-terminal', 'split-actions'):
                # Historical free-space simulation P, never a substitute for a user's new sample.
                point = helper['POINTS']['push']
                p = list(map(float, point.split(',')))
                combo = ['--execute']
                if args.visual:
                    print('Viewer ready: one push, press and complete knead circle; starting in 3 seconds.', flush=True)
                    spin(3)
                for technique in ('push', 'press', 'knead'):
                    combo += ['--cycle-segment', f'{technique}_1,{technique},{point},1' +
                              (',0' if technique == 'press' else '')]
                task, server = request('free_space_demo', combo,
                    required=('success=true phase=8', 'completed_cycles=3 stop_confirmed=true '
                              'recovery_confirmed=true recovery_required=false'))
                spin(1)
                if args.scenario == 'single-terminal':
                    events = [json.loads(line) for line in (output/'free_space_demo.events.jsonl').read_text().splitlines()]
                    result = next(row for row in events if row['event'] == 'result')
                    import yaml
                    payload = yaml.safe_load(result['ros_message_yaml'])
                    feedback = [yaml.safe_load(row['ros_message_yaml']) for row in events if row['event'] == 'feedback']
                    segments = {row['current_segment_id'] for row in feedback if row['cycle_progress_known'] and row['completed_cycles'] == 1}
                    if segments != {'push_1', 'press_1', 'knead_1'} or any(
                            payload[key] != 3 for key in ('completed_segments', 'completed_repetitions', 'completed_cycles')):
                        raise RuntimeError('Journal lacks three completed segments/cycles')
                    expected = yaml.safe_load((ROOT/'src/massage_description/config/initial_positions_massage_standby.yaml').read_text())['initial_positions']
                    final = observations['joints'][-1]
                    actual = dict(zip(final['names'], final['position']))
                    error = max(abs(actual[name]-value) for name, value in expected.items())
                    if error > .002 or any(abs(v) > .001 for v in final['velocity']):
                        raise RuntimeError('Final standby/stopped observation missing')
                    acceptance = dict(task=task, point_m=p, segment_cycles={key:1 for key in segments},
                        final_joint_error_rad=error, goal_uuid=result['goal_uuid'], completed_cycles=3,
                        scope='formal session/events with six-axis simulation; hardware not tested')
                else:
                    acceptance = validate_demo_observations(observations, task, p)
                state = (output / 'free_space_demo.state.log').read_text()
                if 'phase=8' not in state or 'stop_confirmed=true recovery_confirmed=true' not in state:
                    raise RuntimeError('Final state confirmation missing')
                terminals = [r for r in helper['timing_rows'](server) if r.get('event') == 'motion_terminal']
                if len(terminals) != 8 or any(r.get('success') != '1' or
                        r.get('stop_confirmed') != '1' for r in terminals):
                    raise RuntimeError('Missing five transfers and three completed technique operations')
                helper['write'](output / 'operation-evidence.json', terminals)
                acceptance.update(client_exit=0, final_phase=8, active=False, stop_confirmed=True,
                                  recovery_confirmed=True, recovery_required=False)
                helper['write'](output / 'demo_acceptance.json', acceptance)
                if args.visual:
                    print('Task complete and stopped at standby. Keeping viewer open for 10 seconds.', flush=True)
                    spin(10)
                if args.scenario == 'single-terminal':
                    request('interrupt_cancel', ['--execute', *segment('knead', 20)], 3,
                            ('success=false phase=9', 'stop_confirmed=true recovery_confirmed=true recovery_required=false'))
                return 0
            if args.scenario == 'cancel-recovery':
                request('cancel_execution', ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                        3, ('success=false phase=9',))
                request('after_execution_cancel', ['--execute', *segment('press', 1)])
                return 0
            combo = ['--execute', *segment('push', 2), *segment('press', 2), *segment('knead', 3)]
            task, server = request('combo', combo, required=('success=true phase=8', 'completed_cycles=7'))
            if args.fixture:
                if 'SIM_TEST_INJECT_CACHE_REPLAN' not in server or 'WHOLE TASK SUFFIX READY' not in server:
                    raise RuntimeError('Fixture did not rebuild a complete suffix')
                events = helper['timing_rows'](server)
                totals = [int(t['steady_ns']) for t in events if t.get('scope') == 'whole_suffix_replan' and t.get('phase') == 'total']
                submits = [int(t['steady_ns']) for t in events if t.get('event') == 'submit']
                if len(totals) != 1 or not any(t > totals[0] for t in submits):
                    raise RuntimeError('Missing suffix-before-motion evidence')
            else:
                request('update', combo + ['--update-index', '2', '--update-cycle-segment',
                        f'knead_updated,knead,{helper["POINTS"]["knead"]},4'],
                        required=('success=true phase=8', 'update accepted=true revision=2', 'completed_cycles=8'))
                request('unreachable', ['--execute', '--cycle-segment', 'bad,press,10,10,10,1'], 3,
                        ('success=false phase=10', 'completed_cycles=0'))
                request('after_failure', ['--execute', *segment('press', 1)])
                planning_cancel = ['--execute', '--cancel-after', '.01']
                for n in range(8):
                    planning_cancel += segment('knead', 20, f'long_{n}')
                _, canceled_log = request('cancel_planning', planning_cancel, 3, ('success=false phase=9',))
                if any(t.get('event') == 'submit' for t in helper['timing_rows'](canceled_log)):
                    raise RuntimeError('Planning-cancel test submitted motion')
                request('after_planning_cancel', ['--execute', *segment('press', 1)])
                request('cancel_execution', ['--execute', *segment('knead', 20), '--cancel-after', '6'],
                        3, ('success=false phase=9',))
                request('after_execution_cancel', ['--execute', *segment('press', 1)])
    finally:
        if args.scenario in ('free-space-demo', 'single-terminal', 'split-actions'):
            helper['write'](output / 'observations.json', observations)
        if launch is not None:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(25)
                except subprocess.TimeoutExpired:
                    cleanup['sigterm_required'] = True
                    os.killpg(launch.pid, signal.SIGTERM); launch.wait(10)
            cleanup['launch_exit_code'] = launch.returncode
        deadline = time.monotonic() + 12
        others = []
        while time.monotonic() < deadline:
            spin(.2)
            others = [(n, ns) for n, ns in node.get_node_names_and_namespaces() if n != node.get_name()]
            if not others:
                break
        node.destroy_node(); rclpy.shutdown()
        after = helper['snapshot']()
        prior = {(p['pid'], p['start_ticks']) for p in before if p['state'] == 'Z'}
        cleanup.update(remaining_nodes=others,
                       active_domain_processes=[p for p in after if p['ros'] and p['state'] != 'Z' and p['domain'] == str(domain)],
                       new_zombies=[p for p in after if p['state'] == 'Z' and (p['pid'], p['start_ticks']) not in prior])
        helper['write'](output / 'cleanup.json', cleanup | {'processes': after})
        print(json.dumps(cleanup, ensure_ascii=False), flush=True)
        if cleanup.get('launch_exit_code') != 0 or cleanup.get('sigterm_required') or any(
                cleanup[k] for k in ('remaining_nodes', 'active_domain_processes', 'new_zombies')):
            raise RuntimeError('Regression cleanup incomplete')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
