#!/usr/bin/env python3
"""One bounded isolated run: 0/2/5 s holds, confirmed-hold cancel and recovery.

Goals use the production resident C++ CLI or production TaskRequestClient.
No retry of a real task, hardware domain, SDK session or long performance matrix.
"""
import argparse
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--host-domains', default='0,1,66')
    parser.add_argument('--resume-from', help='reanalyse completed 0/2 s samples and only run the unstarted cases')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    out = (root / args.output).resolve()
    if not out.is_relative_to(root / '.agents'):
        parser.error('evidence must stay under .agents')
    out.mkdir(parents=True, exist_ok=False)
    helper = runpy.run_path(str(root / 'scripts/tests/run_planning_performance_ab.py'))
    isolation = runpy.run_path(str(root / 'src/massage_mujoco/massage_mujoco/test_isolation.py'))
    occupied = isolation['occupied_domains']() | set(map(int, args.host_domains.split(',')))
    domain = next(d for d in range(80, 101) if d not in occupied)
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    helper['require_shutdown_overlay']()
    def write(name, value):
        (out / name).write_text(json.dumps(value, indent=2, ensure_ascii=False))
    write('before.json', dict(domain=domain, occupied=sorted(occupied), processes=helper['snapshot']()))
    import rclpy
    from rclpy.action import get_action_server_names_and_types_by_node
    from geometry_msgs.msg import PoseStamped
    rclpy.init(domain_id=domain)
    node = rclpy.create_node('press_hold_regression_monitor')
    samples = dict(actual=[], target=[])
    def sample(kind, message):
        p = message.pose.position
        t = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        samples[kind].append([t, p.x, p.y, p.z])
    subscriptions = [node.create_subscription(PoseStamped, '/massage_mujoco/tcp/' + kind + '_pose',
        lambda m, kind=kind: sample(kind, m), 100) for kind in ('actual', 'target')]
    launch = session = None
    reader = None
    replies = queue.Queue()
    rows = []
    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
    def verify():
        if os.getenv('ROS_DOMAIN_ID') != str(domain) or os.getenv('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('isolation changed')
        nodes = node.get_node_names_and_namespaces()
        allowed = {'press_hold_regression_monitor', 'manual_task_client', 'press_hold_cancel_sim_fixture',
                   'move_group', 'massage_mujoco', 'robot_state_publisher', 'technique_task_sim_node',
                   'moveit_simple_controller_manager'}
        prefixes = ('transform_listener_impl_', 'move_group_private_', 'technique_task_sim_node_private_')
        if len(nodes) != len(set(nodes)) or any(n not in allowed and not n.startswith(prefixes) for n, _ in nodes):
            raise RuntimeError(f'unexpected nodes: {nodes}')
        owners = {a: [] for a in helper['ACTION_OWNERS']}
        for n, ns in nodes:
            for action, _ in get_action_server_names_and_types_by_node(node, n, ns):
                if action in owners:
                    owners[action].append((n, ns))
        if owners != helper['ACTION_OWNERS']:
            raise RuntimeError(f'unexpected action owners: {owners}')
        for service in helper['SERVICES']:
            actual = [(n, ns) for n, ns in nodes if service in dict(node.get_service_names_and_types_by_node(n, ns))]
            if actual != [('technique_task_sim_node', '/')]:
                raise RuntimeError(f'unexpected service: {actual}')
        isolation['assert_mujoco_endpoints'](node)
        pids = []
        for entry in Path('/proc').glob('[0-9]*'):
            try:
                if os.getpgid(int(entry.name)) != launch.pid or not (entry / 'cmdline').read_bytes():
                    continue
                env = dict(p.split(b'=', 1) for p in (entry / 'environ').read_bytes().split(b'\0') if b'=' in p)
                if env.get(b'ROS_DOMAIN_ID') != str(domain).encode() or env.get(b'ROS_LOCALHOST_ONLY') != b'1':
                    raise RuntimeError('child lost isolation')
                pids.append(int(entry.name))
            except (FileNotFoundError, ProcessLookupError):
                pass
        if launch.poll() is not None or len(pids) < 5:
            raise RuntimeError('launch group incomplete')
        return dict(nodes=nodes, pids=pids)
    def read_until(marker, timeout=100):
        lines = []
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            spin(.01)
            try:
                line = replies.get(timeout=.02)
            except queue.Empty:
                continue
            if line is None:
                raise RuntimeError('resident client exited')
            lines.append(line)
            if marker in line:
                return ''.join(lines)
        raise RuntimeError('reply timeout; UNKNOWN; never resend')
    def resident(case, flags):
        graph = verify()
        for kind in samples:
            samples[kind].clear()
        command = ['--task-id', case, *flags]
        started = time.monotonic()
        session.stdin.write(' '.join(command) + '\n'); session.stdin.flush()
        text = read_until('session command_exit=')
        code = int(text.rsplit('session command_exit=', 1)[1].split()[0])
        row = dict(case=case, code=code, seconds=time.monotonic()-started, command=command, graph=graph, output=text)
        (out / (case+'.log')).write_text(text)
        write(case + '_samples.json', samples)
        rows.append(row); write('requests.json', rows)
        if code != 0 or 'success=true phase=8' not in text:
            raise RuntimeError('task failed; no retry')
        return json.loads(json.dumps(samples))
    def segment(name, cycles=1, hold=None):
        value = f'{name}_1,{name},{helper["POINTS"][name]},{cycles}'
        if hold is not None:
            value += f',{hold}'
        return ['--cycle-segment', value]
    def measure(case, data, expected_cycles, hold):
        px, py, pz = map(float, helper['POINTS']['press'].split(',')); pz -= .004
        runs = []; run = []
        previous = None
        for sample in data['target']:
            deep = max(abs(sample[1]-px), abs(sample[2]-py), abs(sample[3]-pz)) <= 5e-5
            stationary = previous is not None and max(abs(sample[j]-previous[j]) for j in (1,2,3)) < 1e-9
            contiguous = previous is not None and sample[0]-previous[0] <= .1
            if deep and stationary and contiguous:
                if not run:
                    run.append(previous)
                run.append(sample)
            elif run:
                runs.append(run); run=[]
            previous = sample
        if run:
            runs.append(run)
        runs = [r for r in runs if r[-1][0]-r[0][0] > .2]
        metrics = []
        for r in runs:
            actual = [s for s in data['actual'] if r[0][0] <= s[0] <= r[-1][0]]
            if not actual:
                raise RuntimeError('no actual TCP hold samples')
            duration = r[-1][0]-r[0][0]
            error = max(((s[1]-px)**2+(s[2]-py)**2+(s[3]-pz)**2)**.5 for s in actual)
            metrics.append(dict(target_plateau_seconds=duration, actual_max_error_mm=error*1000, samples=len(actual)))
        write(case+'_hold_metrics.json', metrics)
        if len(metrics) != expected_cycles or any(abs(m['target_plateau_seconds']-hold) > .1 or
                m['actual_max_error_mm'] > .5 for m in metrics):
            raise RuntimeError(f'hold verification failed: {metrics}')
    try:
        stream = (out / 'launch.log').open('w')
        launch = subprocess.Popen(['ros2','launch','massage_bringup','technique_task_orchestration_sim.launch.py',
            f'simulation_domain_id:={domain}', 'enable_whole_task_preplanning:=true',
            'tcp_diagnostic_publish_period:=0.01'], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        stream.close()
        deadline = time.monotonic()+70
        while True:
            spin(.1)
            try:
                verify(); break
            except RuntimeError:
                if time.monotonic() >= deadline or launch.poll() is not None:
                    raise
        client = root / 'install/massage_task_client/lib/massage_task_client/manual_task_client'
        session = subprocess.Popen([str(client),'--session','--environment','simulation'],stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,start_new_session=True)
        def read():
            with (out/'session.log').open('w') as log:
                for line in session.stdout:
                    log.write(line);log.flush();replies.put(line)
            replies.put(None)
        reader = threading.Thread(target=read);reader.start();read_until('session ready',15)
        if args.resume_from:
            prior = (root / args.resume_from).resolve()
            if not prior.is_relative_to(root / '.agents'):
                raise RuntimeError('prior evidence must be local')
            cleanup = json.loads((prior/'cleanup.json').read_text())
            after = json.loads((prior/'after.json').read_text())
            if cleanup != dict(launch_exit=0,abnormal=[]) or after['processes'] or after['graph']:
                raise RuntimeError('prior run did not cleanly stop')
            original = json.loads((prior/'requests.json').read_text())
            normal = [r for r in original if r['case'] in ('press_zero','press_two','combo_five')]
            failed = [r for r in original if r not in normal]
            completed_combo = len(normal) == 3
            if [r['case'] for r in normal] != (['press_zero','press_two','combo_five'] if completed_combo else ['press_zero','press_two']) or any(r['code'] for r in normal):
                raise RuntimeError('resume only supports these exact completed successful tasks')
            if failed and (failed != [dict(case='confirmed_hold_cancel',code=1)] or
              (prior/'cancel_fixture.log').read_text().strip() != 'unexpected task endpoint owner' or
              '组合任务请求：task=press_hold_cancel' in (prior/'launch.log').read_text()):
                raise RuntimeError('failed fixture may have sent a task; never retry')
            def prior_samples(case):
                evidence = prior
                while not (evidence/(case+'_samples.json')).exists():
                    evidence = Path(json.loads((evidence/'resume.json').read_text())['source']).resolve()
                    if not evidence.is_relative_to(root/'.agents'):
                        raise RuntimeError('invalid earlier evidence source')
                return json.loads((evidence/(case+'_samples.json')).read_text())
            rows.extend(normal)
            for case,cycles,hold in [('press_zero',0,0),('press_two',2,2)]:
                measure(case,prior_samples(case),cycles,hold)
            if completed_combo:
                measure('combo_five',prior_samples('combo_five'),1,5)
            write('resume.json',dict(source=str(prior),note='completed tasks not resent; failed fixture stopped before Goal send'))
        else:
            zero = resident('press_zero', ['--execute',*segment('press')]); measure('press_zero',zero,0,0)
            two = resident('press_two', ['--execute',*segment('press',2,2)]); measure('press_two',two,2,2)
        if not args.resume_from or not completed_combo:
            combo = resident('combo_five', ['--execute',*segment('push'),*segment('press',1,5),*segment('knead')])
            measure('combo_five',combo,1,5)
        verify()
        fixture = root / 'build/massage_task_client/press_hold_cancel_sim_fixture'
        with (out/'cancel_fixture.log').open('w') as log:
            proc = subprocess.Popen([str(fixture)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            deadline = time.monotonic()+65
            while proc.poll() is None and time.monotonic()<deadline:
                spin(.02)
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT);proc.wait(10)
                raise RuntimeError('cancel fixture timed out')
        rows.append(dict(case='confirmed_hold_cancel',code=proc.returncode));write('requests.json',rows)
        if proc.returncode != 0:
            raise RuntimeError('confirmed hold cancel did not pass')
        spin(.3)
        resident('after_cancel',['--execute',*segment('press')])
        text = (out/'launch.log').read_text()
        increments = [dict(re.findall(r'(\w+)=([^ ]+)',line)) for line in text.splitlines() if 'PLANNING TIMING:' in line]
        runtime_calls = [t for t in increments if t.get('phase') == 'begin' and t.get('scope') in ('motion_entry','technique') and t.get('context','').endswith('/dispatch')]
        if not increments or runtime_calls:
            raise RuntimeError('normal execution introduced planning')
        write('execution_planning.json',dict(runtime_planning_calls=len(runtime_calls)))
    finally:
        if session is not None and session.poll() is None:
            session.stdin.write('quit\n');session.stdin.flush();session.wait(10)
        if reader:
            reader.join(10)
        if launch is not None and launch.poll() is None:
            os.kill(launch.pid,signal.SIGINT)
            try:
                launch.wait(25)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid,signal.SIGTERM);launch.wait(10)
                raise RuntimeError('launch required SIGTERM')
        if launch:
            text = (out/'launch.log').read_text()
            abnormal = [s for s in text.splitlines() if 'process has died' in s or 'escalating to' in s]
            write('cleanup.json',dict(launch_exit=launch.returncode,abnormal=abnormal))
        deadline = time.monotonic()+12
        remaining = []
        while time.monotonic()<deadline:
            spin(.1)
            remaining = [n for n,_ in node.get_node_names_and_namespaces() if n != 'press_hold_regression_monitor']
            if not remaining:
                break
        node.destroy_node();rclpy.shutdown()
        write('after.json',dict(processes=helper['snapshot'](),graph=remaining))
        if remaining:
            raise RuntimeError(f'graph remains after cleanup: {remaining}')
        if launch and (launch.returncode != 0 or abnormal):
            raise RuntimeError('abnormal launch shutdown')
    print(json.dumps(rows,ensure_ascii=False))


if __name__ == '__main__':
    main()
