#!/usr/bin/env python3
"""Serial checks: stable E/build+install, append-only E/runs/ID evidence.

Environment: E/environment.json (or --environment), with python, pytest_python,
colcon, setup_files, prefixes and file_sha256 receipts. No native-env fallback.
Adapters: E/check_adapters.json (or --adapters), e.g.
{"ctest":{"package/safe_test":"external"},"pytest":{"path/test.py":"self"}}.
Modes: external = fresh isolated domain supplied to child, self = child selects
its own domain (parent clears ROS_DOMAIN_ID), pure = no ROS nodes permitted.
Only reviewed test names/paths may run; CTest enumeration itself starts no tests.
"""
import argparse
import ctypes
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import uuid
import xml.etree.ElementTree as ET
import time

ROOT = Path(__file__).resolve().parents[2]
# Persist only build/runtime metadata, never arbitrary caller credentials.
ENV_CAPTURE = "import json,os;print(json.dumps({k:v for k,v in os.environ.items() if k in ('PATH', 'PYTHONPATH', 'LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'COLCON_PREFIX_PATH', 'ROS_DISTRO', 'ROS_VERSION', 'ROS_PYTHON_VERSION', 'PKG_CONFIG_PATH', 'PYTHONHOME', 'RMW_IMPLEMENTATION', 'ROS_LOCALHOST_ONLY', 'ROS2CLI_DISABLE_DAEMON', 'ROS_LOG_DIR')}))"


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def start_ticks(pid):
    try:
        return int(Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def process_table():
    table = {}
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            fields = (path / 'stat').read_text().rsplit(')', 1)[1].split()
            table[int(path.name)] = {'pid': int(path.name), 'ppid': int(fields[1]),
                                     'start_ticks': int(fields[19]), 'state': fields[0]}
        except (OSError, ValueError, IndexError):
            continue
    return table


def track_owned(known, owner):
    table = process_table()
    parents = {owner} | {pid for pid, item in known.items()
                         if pid in table and table[pid]['start_ticks'] == item['start_ticks']}
    changed = True
    while changed:
        changed = False
        for pid, item in table.items():
            if item['ppid'] in parents and pid not in parents:
                known[pid] = item
                parents.add(pid)
                changed = True
    return [item for pid, item in known.items() if pid in table and
            table[pid]['start_ticks'] == item['start_ticks'] and table[pid]['state'] != 'Z']


def supervise(receipt, timeout, argv):
    """Dedicated Linux subreaper owns only this invocation, including setsid children."""
    result = {'status': 'inconclusive', 'returncode': None, 'descendants_cleanup': [],
              'remaining_descendants': [], 'owned_process_alive_after': False}
    child = None
    known = {}
    owner = os.getpid()
    def interrupted(signum, frame):
        raise InterruptedError('Supervisor interrupted')
    signal.signal(signal.SIGTERM, interrupted)
    try:
        # Descendants orphaned by double fork/setsid are adopted by this dedicated
        # supervisor, never the shared test runner. Failure to set this is closed.
        if ctypes.CDLL(None, use_errno=True).prctl(36, 1, 0, 0, 0) != 0:
            raise OSError(ctypes.get_errno(), 'PR_SET_CHILD_SUBREAPER failed')
        child = subprocess.Popen(argv, start_new_session=True)
        identity = start_ticks(child.pid)
        result.update(pid=child.pid, start_ticks=identity)
        if identity is None:
            raise RuntimeError('Cannot confirm child PID/start_ticks')
        known[child.pid] = {'pid': child.pid, 'start_ticks': identity, 'ppid': owner}
        deadline = time.monotonic() + timeout
        while True:
            track_owned(known, owner)
            code = child.poll()
            if code is not None:
                result['returncode'] = code
                result['status'] = 'pass' if code == 0 else 'fail'
                break
            if time.monotonic() >= deadline:
                result.update(status='fail', reason=f'Child timed out after {timeout}s; no retry')
                break
            time.sleep(.01)
    except (OSError, RuntimeError, InterruptedError) as exc:
        result['reason'] = str(exc)
    finally:
        alive = track_owned(known, owner)
        result['descendants_cleanup'] = [dict(item) for item in alive if child is None or item['pid'] != child.pid]
        if result['descendants_cleanup']:
            result.update(status='fail', reason=result.get('reason', 'Child left live descendants; owned identities cleaned'))
        for sig in (signal.SIGTERM, signal.SIGKILL):
            for item in track_owned(known, owner):
                if start_ticks(item['pid']) == item['start_ticks']:
                    try:
                        os.kill(item['pid'], sig)
                    except ProcessLookupError:
                        pass
            deadline = time.monotonic() + 1
            while track_owned(known, owner) and time.monotonic() < deadline:
                time.sleep(.01)
        if child is not None:
            try:
                result['returncode'] = child.wait(timeout=1)
            except subprocess.TimeoutExpired:
                result.update(status='inconclusive', reason='Owned payload cleanup unconfirmed')
        # Reap only children adopted by this dedicated supervisor.
        while True:
            try:
                pid, _ = os.waitpid(-1, os.WNOHANG)
                if pid == 0:
                    break
            except ChildProcessError:
                break
        result['remaining_descendants'] = track_owned(known, owner)
        result['owned_process_alive_after'] = bool(result['remaining_descendants'])
        if result['owned_process_alive_after']:
            result.update(status='inconclusive', reason='Owned descendant cleanup unconfirmed')
        result['tracked_identities'] = list(known.values())
        Path(receipt).write_text(json.dumps(result, indent=2) + '\n')
    return 0


def isolated_environment(env, mode):
    env = env.copy()
    env.pop('ROS_DOMAIN_ID', None)
    env['ROS_LOCALHOST_ONLY'] = '1'
    env['ROS2CLI_DISABLE_DAEMON'] = '1'
    if mode == 'pure':
        return env
    path = ROOT / 'src/massage_mujoco/massage_mujoco/test_isolation.py'
    spec = importlib.util.spec_from_file_location('refactor_isolation', path)
    isolation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(isolation)
    occupied = isolation.occupied_domains()
    requested = env.get('JAKA_TEST_DOMAIN_ID')
    candidates = [int(requested)] if requested is not None else range(80, 101)
    available = [d for d in candidates if 1 <= d <= 101 and d not in occupied]
    if not available:
        raise RuntimeError('No unused ROS test domain; refusing to start child')
    if mode == 'external':
        env['ROS_DOMAIN_ID'] = str(available[0])
        env['JAKA_TEST_DOMAIN_ID'] = str(available[0])
    elif mode != 'self':
        raise ValueError(f'Unknown isolation mode: {mode}')
    return env


def run_child(argv, evidence, env, ros=False, mode=None, cwd=None, timeout=600):
    """Preserve child code/output and own identity; never signal another group."""
    evidence = Path(evidence)
    evidence.mkdir(parents=True, exist_ok=True)
    mode = mode or ('external' if ros else 'pure')
    result = {'argv': [str(a) for a in argv], 'returncode': None, 'status': 'inconclusive', 'mode': mode,
              'pid': None, 'start_ticks': None, 'owned_process_alive_after': False}
    try:
        child_env = isolated_environment(env, mode)
        # A sanitized ROS environment has no HOME fallback. Every invocation
        # owns its log directory; never use a caller's HOME/ROS_LOG_DIR.
        child_env.pop('HOME', None)
        log_dir = evidence.resolve() / 'ros-logs'
        if log_dir.is_symlink() or log_dir.resolve().parent != evidence.resolve():
            raise ValueError('Child ROS log directory must remain inside its evidence directory')
        log_dir.mkdir(mode=0o700, exist_ok=True)
        probe = log_dir / ('.write-probe-' + uuid.uuid4().hex)
        with probe.open('x'):
            pass
        probe.unlink()
        child_env['ROS_LOG_DIR'] = str(log_dir)
        result['ros_log_dir'] = str(log_dir)
    except (OSError, RuntimeError, ValueError) as exc:
        result['reason'] = str(exc)
        (evidence / 'receipt.json').write_text(json.dumps(result, indent=2) + '\n')
        return result
    result['domain'] = child_env.get('ROS_DOMAIN_ID')
    result['started_ns'] = time.monotonic_ns()
    with (evidence / 'stdout.log').open('w') as stdout, (evidence / 'stderr.log').open('w') as stderr:
        try:
            supervisor_receipt = evidence.resolve() / 'supervisor.json'
            command = [sys.executable, str(Path(__file__).resolve()), '--supervise', str(supervisor_receipt), str(timeout), *[str(a) for a in argv]]
            process = subprocess.Popen(command, cwd=cwd, env=child_env, stdout=stdout, stderr=stderr, start_new_session=True)
            identity = start_ticks(process.pid)
            result['supervisor_identity'] = {'pid': process.pid, 'start_ticks': identity}
            try:
                process.wait()
            except BaseException:
                if identity is not None and start_ticks(process.pid) == identity:
                    os.kill(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)
                raise
            if not supervisor_receipt.is_file():
                raise RuntimeError('Missing ownership supervisor receipt')
            result.update(json.loads(supervisor_receipt.read_text()))
        except (OSError, RuntimeError, ValueError) as exc:
            result['reason'] = str(exc)
    result['finished_ns'] = time.monotonic_ns()
    (evidence / 'receipt.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def exit_status(results):
    if any(r['returncode'] not in (None, 0) or r.get('status') == 'fail' for r in results):
        return 1
    if not results or any(r.get('status') != 'pass' for r in results):
        return 2
    return 0


def build_command(python, colcon, evidence, packages, log_base=None):
    evidence = Path(evidence)
    return [str(python), str(colcon), '--log-base', str(log_base or evidence / 'log'), 'build',
            '--build-base', str(evidence / 'build'), '--install-base', str(evidence / 'install'),
            '--executor', 'sequential', '--parallel-workers', '1', '--packages-up-to', *packages,
            '--event-handlers', 'console_direct+', '--cmake-args', '-DCMAKE_BUILD_TYPE=Release',
            '-DBUILD_TESTING=ON', '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON',
            '-DPython3_EXECUTABLE=' + str(python), '-DPYTHON_EXECUTABLE=' + str(python)]


def select_tests(discovery, pattern, approved):
    chosen = []
    for test in discovery['tests']:
        name = test['name']
        if re.search(pattern, name):
            if approved.get(name) not in ('pure', 'self', 'external'):
                raise ValueError(f'Unreviewed test adapter: {name}')
            chosen.append((name, approved[name]))
    return chosen


def xml_counts(path):
    tree = ET.parse(path).getroot()
    cases = tree.findall('.//testcase')
    if tree.tag == 'testcase':
        cases = [tree]
    executed = sum(case.find('skipped') is None and case.get('status') not in ('notrun', 'disabled') for case in cases)
    failures = any(case.find('failure') is not None or case.find('error') is not None for case in cases)
    failures |= any(int(node.get(key, '0')) > 0 for node in tree.iter() for key in ('failures', 'errors'))
    return executed, failures


def run_ctest(build_dir, name, mode, evidence, env, timeout, framework_xml=None):
    evidence = Path(evidence)
    evidence.mkdir(parents=True, exist_ok=True)
    junit = evidence.resolve() / 'ctest.xml'
    before = None
    if framework_xml is not None and Path(framework_xml).exists():
        stat = Path(framework_xml).stat()
        before = (stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size)
    command = ['ctest', '--test-dir', str(build_dir), '--output-on-failure', '--no-tests=error',
               '--output-junit', str(junit), '-R', '^' + re.escape(name) + '$']
    result = run_child(command, evidence, env, mode=mode, timeout=timeout)
    result['executed_cases'] = 0
    try:
        if result['status'] != 'pass':
            return result
        executed, failed = xml_counts(junit)
        if failed:
            result.update(status='fail', reason='CTest XML reports failed validation')
        elif executed == 0:
            result.update(status='inconclusive', reason='Selected CTest skipped or executed zero cases')
        else:
            result['executed_cases'] = executed
            if framework_xml is not None:
                framework_xml = Path(framework_xml)
                stat = framework_xml.stat()
                if before == (stat.st_mtime_ns, stat.st_ctime_ns, stat.st_size):
                    raise ValueError('Framework XML was not refreshed by this invocation')
                raw = framework_xml.read_bytes()
                (evidence / 'framework.xml').write_bytes(raw)
                executed, failed = xml_counts(evidence / 'framework.xml')
                result['executed_cases'] = executed
                if failed:
                    result.update(status='fail', reason='Framework XML reports failed validation')
                elif executed == 0:
                    result.update(status='inconclusive', reason='Framework executed zero non-skipped cases')
    except (OSError, ValueError, ET.ParseError) as exc:
        result.update(status='inconclusive', reason=f'Missing/invalid validation result data: {exc}')
    finally:
        (evidence / 'validation.json').write_text(json.dumps(result, indent=2) + '\n')
    return result


def framework_result(test):
    for argument in test.get('command', []):
        if argument.startswith('--gtest_output=xml:'):
            return Path(argument.split(':', 1)[1])
        if argument.startswith(('--junitxml=', '--junit-xml=')):
            return Path(argument.split('=', 1)[1])
    return None


def environment(receipt, evidence):
    receipt = Path(receipt)
    config = json.loads(receipt.read_text())
    for path, expected in config['file_sha256'].items():
        if sha(path) != expected:
            raise ValueError(f'Environment SHA changed: {path}')
    for path in [config['python'], config['pytest_python'], config['colcon'], *config['setup_files']]:
        if path not in config['file_sha256']:
            raise ValueError(f'Missing environment SHA: {path}')
    env = {'PATH': '/usr/bin:/bin', 'LANG': 'C.UTF-8', 'PYTHONNOUSERSITE': '1'}
    # Source only the receipt's explicit dependency setups. No workspace overlay.
    script = 'set -e\n' + ''.join('source ' + shlex.quote(path) + '\n' for path in config['setup_files'])
    script += 'exec ' + shlex.quote(config['python']) + ' -c ' + shlex.quote(ENV_CAPTURE)
    prepared = run_child(['/bin/bash', '--noprofile', '--norc', '-c', script], evidence / 'environment', env)
    if prepared['status'] != 'pass':
        raise ValueError('Cannot load recorded dependency environment')
    env = json.loads((evidence / 'environment/stdout.log').read_text())
    for key, paths in config['prefixes'].items():
        if key not in ('AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'LD_LIBRARY_PATH', 'PYTHONPATH', 'PATH'):
            raise ValueError(f'Unsupported prefix variable: {key}')
        if not all(Path(p).is_dir() for p in paths):
            raise ValueError(f'Missing recorded prefix: {key}')
        env[key] = os.pathsep.join([*paths, *([env[key]] if env.get(key) else [])])
    env.update(PYTHONNOUSERSITE='1', MAKEFLAGS='-j1', CMAKE_BUILD_PARALLEL_LEVEL='1', ROS_LOCALHOST_ONLY='1', ROS2CLI_DISABLE_DAEMON='1')
    version = run_child([config['python'], '-c', 'import sys; assert sys.version_info[:2] == (3,10)'], evidence / 'python-version', env)
    if version['status'] != 'pass':
        raise ValueError('Recorded Python must be 3.10')
    return config, env


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--evidence', required=True, type=Path)
    parser.add_argument('--packages', required=True, nargs='+')
    parser.add_argument('--ctest', required=True)
    parser.add_argument('--pytest', nargs='*', default=[])
    parser.add_argument('--environment', type=Path)
    parser.add_argument('--adapters', type=Path)
    parser.add_argument('--build-timeout', type=float, default=3600, help='Serial build budget in seconds; baseline took 1732s')
    parser.add_argument('--timeout', type=float, default=600, help='Per-test budget in seconds (independent of build)')
    args = parser.parse_args()
    evidence = args.evidence.resolve()
    evidence.mkdir(parents=True, exist_ok=True)
    run_dir = evidence / 'runs' / (str(time.time_ns()) + '-' + uuid.uuid4().hex[:8])
    run_dir.mkdir(parents=True, exist_ok=False)
    report = {'status': 'inconclusive', 'exit_code': 2, 'results': [], 'build_root': str(evidence), 'run_directory': str(run_dir), 'build_timeout_s': args.build_timeout, 'per_test_timeout_s': args.timeout}
    try:
        adapters_path = args.adapters or evidence / 'check_adapters.json'
        environment_path = args.environment or evidence / 'environment.json'
        adapters = json.loads(adapters_path.read_text())
        if not all(re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', p) for p in args.packages):
            raise ValueError('Invalid package name')
        (run_dir / 'environment-input.json').write_bytes(Path(environment_path).read_bytes())
        (run_dir / 'adapters-input.json').write_bytes(Path(adapters_path).read_bytes())
        config, env = environment(environment_path, run_dir)
        report['environment_sha256'] = sha(environment_path)
        report['adapter_sha256'] = sha(adapters_path)
        build = run_child(build_command(config['python'], config['colcon'], evidence, args.packages, log_base=run_dir / 'colcon-log'), run_dir / 'build-run', env, cwd=ROOT, timeout=args.build_timeout)
        report['results'].append(build)
        if build['status'] != 'pass':
            report['exit_code'] = exit_status(report['results'])
        else:
            # Candidate setup is local to this evidence directory, never production install.
            setup = evidence / 'install/local_setup.bash'
            child_env = env.copy()
            if not setup.is_file():
                raise ValueError('Candidate install/local_setup.bash missing')
            script = 'set -e; source ' + shlex.quote(str(setup)) + '; exec ' + shlex.quote(config['python']) + ' -c ' + shlex.quote(ENV_CAPTURE)
            result = run_child(['/bin/bash', '--noprofile', '--norc', '-c', script], run_dir / 'candidate-environment', env)
            report['results'].append(result)
            if result['status'] != 'pass':
                raise ValueError('Cannot load candidate install')
            child_env.update(json.loads((run_dir / 'candidate-environment/stdout.log').read_text()))
            selected = 0
            for package in args.packages:
                build_dir = evidence / 'build' / package
                if not (build_dir / 'CTestTestfile.cmake').is_file():
                    continue
                discovery = run_child(['ctest', '--test-dir', str(build_dir), '--show-only=json-v1'], run_dir / f'discover-{package}', child_env)
                report['results'].append(discovery)
                if discovery['status'] != 'pass':
                    raise ValueError(f'CTest enumeration failed: {package}')
                approved = {key.split('/', 1)[1]: mode for key, mode in adapters.get('ctest', {}).items() if key.startswith(package + '/')}
                tests = select_tests(json.loads((run_dir / f'discover-{package}/stdout.log').read_text()), args.ctest, approved)
                for name, mode in tests:
                    selected += 1
                    registered = next(t for t in json.loads((run_dir / f'discover-{package}/stdout.log').read_text())['tests'] if t['name'] == name)
                    result = run_ctest(build_dir, name, mode, run_dir / f'test-{package}-{selected}', child_env, args.timeout, framework_xml=framework_result(registered))
                    report['results'].append(result)
                    if result['status'] != 'pass':
                        break
                if exit_status(report['results']) != 0:
                    break
            if not selected:
                raise ValueError('Empty or unmatched CTest selection is not a pass')
            for index, path in enumerate(args.pytest):
                mode = adapters.get('pytest', {}).get(path)
                if mode not in ('pure', 'self', 'external'):
                    raise ValueError(f'Unreviewed pytest adapter: {path}')
                if exit_status(report['results']) != 0:
                    break
                pytest_dir = run_dir / f'pytest-{index}'
                xml = pytest_dir / 'pytest.xml'
                result = run_child([config['pytest_python'], '-m', 'pytest', path, '-q', '--junitxml=' + str(xml)], pytest_dir, child_env, mode=mode, cwd=ROOT, timeout=args.timeout)
                if result['status'] == 'pass':
                    try:
                        count, failed = xml_counts(xml)
                        result['executed_cases'] = count
                        if failed:
                            result.update(status='fail', reason='Pytest XML reports failures')
                        elif count == 0:
                            result.update(status='inconclusive', reason='Pytest executed zero non-skipped cases')
                    except (OSError, ValueError, ET.ParseError) as exc:
                        result.update(status='inconclusive', reason=f'Missing/invalid pytest results: {exc}')
                report['results'].append(result)
            report['exit_code'] = exit_status(report['results'])
        report['status'] = {0: 'pass', 1: 'fail', 2: 'inconclusive'}[report['exit_code']]
    except (OSError, ValueError, KeyError, TypeError) as exc:
        report['reason'] = str(exc)
        report['exit_code'] = 1 if exit_status(report['results']) == 1 else 2
        report['status'] = 'fail' if report['exit_code'] == 1 else 'inconclusive'
    (run_dir / 'checks.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps({'status': report['status'], 'report': str(run_dir / 'checks.json')}))
    return report['exit_code']


if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--supervise':
        raise SystemExit(supervise(Path(sys.argv[2]), float(sys.argv[3]), sys.argv[4:]))
    raise SystemExit(main())
