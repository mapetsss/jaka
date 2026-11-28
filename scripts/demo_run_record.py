"""Durable run evidence and ownership-scoped subprocess supervision."""

import hashlib
import ast
import json
import math
import os
import re
import signal
import struct
import subprocess
import tempfile
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path


def process_identity(pid):
    try:
        raw = Path(f'/proc/{pid}/stat').read_text()
        fields = raw[raw.rfind(')') + 2:].split()
        return dict(pid=pid, state=fields[0], ppid=int(fields[1]),
                    pgid=int(fields[2]), sid=int(fields[3]), start_ticks=fields[19])
    except FileNotFoundError:
        return None


def process_inventory():
    markers = ('jaka_driver', 'move_group', 'technique_task', 'hardware_readiness',
               'robot_state_publisher', 'manual_task_client', 'rviz', 'mujoco')
    rows = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit():
            continue
        if int(p.name) == os.getpid():
            continue
        try:
            argv = [v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(b'\0') if v]
            if not argv:
                continue
            exe = Path(argv[0]).name
            if exe in ('bash', 'sh', 'timeout') or (len(argv) > 1 and argv[1] == '-'):
                continue
            match = any(v in exe for v in markers) or (
                len(argv) > 1 and any(v in argv[1] for v in markers)) or (
                exe.startswith('python') and len(argv) > 1 and 'ros2' in argv[1])
            if not match:
                try:
                    env_raw = (p/'environ').read_bytes()
                    maps = (p/'maps').read_text()
                    match = b'ROS_DOMAIN_ID=' in env_raw or 'libjakaAPI.so' in maps
                except PermissionError:
                    continue
            if not match:
                continue
            row = process_identity(int(p.name))
            if row is None:
                continue
            row['argv'] = argv
            row['role'] = ('ros_daemon' if argv[1:3] ==
                ['-c', 'from ros2cli.daemon.daemonize import main; main()'] else 'control_or_unknown')
            try:
                env = dict(v.split(b'=', 1) for v in (p/'environ').read_bytes().split(b'\0') if b'=' in v)
                row['domain'] = env.get(b'ROS_DOMAIN_ID', b'<unset>').decode()
                row['localhost'] = env.get(b'ROS_LOCALHOST_ONLY', b'<unset>').decode()
            except PermissionError:
                row['domain'] = '<unreadable>'
            rows.append(row)
        except FileNotFoundError:
            continue
        except PermissionError:
            rows.append(dict(pid=int(p.name), domain='<unreadable>', argv=['<unreadable>']))
    return rows


def write_all(fd, data):
    view = memoryview(data)
    while view:
        n = os.write(fd, view)
        if n <= 0:
            raise OSError('short log write')
        view = view[n:]


def json_log_value(value):
    """Keep non-finite observations in strict JSON without inventing a number.

    A tagged leaf is an invalid numeric observation, with its exact Python
    binary64 bits retained for re-reading/export. Finite values and surrounding
    ROS fields keep their existing representation. This is evidence encoding,
    not input validation or a claim that the observation is usable for control.
    """
    if isinstance(value, float) and not math.isfinite(value):
        classification = ('nan' if math.isnan(value) else
                          'positive_infinity' if value > 0 else 'negative_infinity')
        return {'$lkc_nonfinite_float64': {
            'classification': classification,
            'ieee754_binary64_be_hex': struct.pack('>d', value).hex(),
            'valid_numeric_observation': False,
        }}
    if isinstance(value, dict):
        return {key: json_log_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_log_value(item) for item in value]
    return value


class RunRecord:
    def __init__(self, workspace):
        self.workspace = Path(workspace).resolve()
        parent = self.workspace/'.agents'
        parent.mkdir(exist_ok=True)
        self.path = Path(tempfile.mkdtemp(prefix='real-demo-' + datetime.now().astimezone().strftime('%Y%m%d_%H%M%S%z-'), dir=parent))
        self.lock = threading.RLock()
        self.failed = threading.Event()
        self.failures = []
        self.stage = 'preparation'
        self.task_id = None
        self.goal_uuid = None
        self.fd = os.open(self.path/'events.jsonl', os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        try:
            self.fault_fd = os.open(self.path/'faults.jsonl', os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        except OSError:
            os.close(self.fd)
            raise
        self.fault_count = 0
        self.catalog = {}
        self.manifest = {}

    def failure(self, error):
        self.failed.set()
        self.failures.append(str(error))
        print(f'日志写入失败：{error}；不能宣称本次日志完整。', flush=True)

    def event(self, kind, **fields):
        with self.lock:
            row = dict(event=kind, captured_at=datetime.now().astimezone().isoformat(),
                       monotonic_ns=time.monotonic_ns(), stage=self.stage,
                       task_id=self.task_id, revision=1 if self.task_id else None,
                       goal_uuid=self.goal_uuid)
            row.update(fields)
            try:
                raw = (json.dumps(json_log_value(row), ensure_ascii=False, allow_nan=False) + '\n').encode()
                write_all(self.fd, raw)
                os.fsync(self.fd)
                if kind == 'fault':
                    self.fault_count += 1
                    write_all(self.fault_fd, raw)
                    os.fsync(self.fault_fd)
            except (OSError, ValueError, TypeError) as error:
                self.failure(error)

    def save(self, name, data):
        try:
            # Serialize before exclusive creation: an unsupported value must not
            # leave an empty file that could be mistaken for a saved response.
            raw = data if isinstance(data, bytes) else (json.dumps(
                json_log_value(data), ensure_ascii=False, indent=2, allow_nan=False) + '\n').encode()
            target = self.path/name
            target.parent.mkdir(parents=True, exist_ok=True)
            with target.open('xb') as f:
                f.write(raw)
                f.flush()
                os.fsync(f.fileno())
        except (OSError, ValueError, TypeError) as error:
            self.failure(error)
            raise

    def archive(self):
        text_extensions = {'.cpp', '.hpp', '.h', '.py', '.sh', '.bash', '.yaml', '.yml',
                           '.xml', '.xacro', '.srdf', '.urdf', '.txt', '.action', '.msg', '.srv'}
        for root in ('src', 'scripts'):
            for p in sorted((self.workspace/root).rglob('*')):
                if not p.is_file() or p.suffix not in text_extensions:
                    continue
                relative = str(p.relative_to(self.workspace))
                raw = p.read_bytes()
                self.save('source/' + relative, raw)
                self.manifest[relative] = hashlib.sha256(raw).hexdigest()
        self.save('source-manifest.json', self.manifest)
        official = 'src/jaka_driver/include/jaka_driver/jkerr.h'
        raw = (self.path/'source'/official).read_text()
        for symbol, code, meaning in re.findall(r'^#define\s+(ERR_\w+)\s+(-?\d+)\s*(?://([^\n]*))?', raw, re.M):
            self.catalog[int(code)] = dict(symbol=symbol, meaning=(meaning or '').strip() or '官方定义无说明',
                                          reference=official, sha256=self.manifest[official])
        for comments, symbol, code in re.findall(r'((?://[^\n]*\n)+)//\s+([A-Z_]+)\s*=\s*(\d+),', raw):
            if int(code) == 0:
                continue
            self.catalog[10000 + int(code)] = dict(symbol='GRPC_' + symbol,
                meaning=' '.join(re.findall(r'//\s*///\s?(.*)', comments)),
                reference=official, sha256=self.manifest[official], sdk_offset=10000)
        self.save('official-sdk-errors.json', self.catalog)
        self.save('git-head.txt', subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=self.workspace))
        self.save('git-status.txt', subprocess.check_output(['git', 'status', '--porcelain=v1'], cwd=self.workspace))
        self.save('git-diff.patch', subprocess.check_output(['git', 'diff', '--binary', 'HEAD', '--', 'src', 'scripts'], cwd=self.workspace))

    def source_excerpt(self, path, line):
        p = Path(path)
        if p.is_absolute():
            try:
                p = p.relative_to(self.workspace)
            except ValueError:
                return dict(location_unavailable='source outside archived workspace', path=str(path), line=line)
        archived = self.path/'source'/p
        if not archived.is_file():
            return dict(location_unavailable='source not archived', path=str(p), line=line)
        code = archived.read_text(errors='replace')
        lines = code.splitlines()
        lo, hi = max(1, line - 12), min(len(lines), line + 12)
        numbered = self.path/'source-numbered'/p
        with self.lock:
            if not numbered.exists():
                self.save(str(numbered.relative_to(self.path)),
                          '\n'.join(f'{i}: {text}' for i, text in enumerate(lines, 1)).encode())
        result = dict(path=str(p), line=line, archive=str(archived), sha256=self.manifest.get(str(p)),
                    excerpt_start=lo, excerpt_end=hi,
                    code='\n'.join(f'{i}: {lines[i-1]}' for i in range(lo, hi+1)),
                    full_source_preserved=True,
                    complete_code=str(numbered),
                    function_location_unavailable='完整文件包含相关函数和调用；未自动猜测函数边界')
        if p.suffix == '.py':
            functions = [node for node in ast.walk(ast.parse(code)) if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
                         and node.lineno <= line <= node.end_lineno]
            if functions:
                node = min(functions, key=lambda node: node.end_lineno-node.lineno)
                result.update(function=node.name, function_start=node.lineno, function_end=node.end_lineno,
                    complete_function='\n'.join(f'{i}: {lines[i-1]}' for i in range(node.lineno, node.end_lineno+1)))
                del result['function_location_unavailable']
        return result

    def fault(self, message, *, origin='project', code=None, source=None, trace=None, **fields):
        row = dict(message=str(message), origin=origin, raw_code=code, **fields)
        if origin == 'sdk' and code is not None:
            row['official'] = self.catalog.get(code, dict(symbol=None, meaning='官方解释待核实'))
        elif origin == 'controller':
            row['official'] = dict(symbol=None, meaning='对应固件官方解释待核实')
        else:
            row['official'] = None
        if source:
            row['source'] = source
        else:
            row['location_unavailable'] = '无法从原始错误确定精确发生行；完整相关源码已归档'
            row['complete_source_archive'] = str(self.path/'source')
            row['source_manifest'] = str(self.path/'source-manifest.json')
        if trace:
            row['traceback'] = trace
        self.event('fault', **row)

    def exception(self, error):
        frames = traceback.extract_tb(error.__traceback__)
        try:
            sources = [self.source_excerpt(f.filename, f.lineno) for f in frames]
        except Exception as archive_error:
            self.failure(archive_error)
            sources = [dict(location_unavailable='日志故障导致代码摘录失败', error=str(archive_error))]
        self.fault(str(error), trace=''.join(traceback.format_exception(type(error), error, error.__traceback__)),
                   source=sources, exception_type=type(error).__name__)

    def close(self):
        os.close(self.fd)
        os.close(self.fault_fd)


class ManagedProcess:
    def __init__(self, record, name, argv, *, stdin=False):
        self.record, self.name, self.argv = record, name, argv
        self.threads = []
        self.logs = {}
        # Open all logs before starting a process that may access hardware.
        try:
            for stream in ('stdout', 'stderr'):
                self.logs[stream] = os.open(record.path/(name + '.' + stream + '.log'),
                                           os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            if record.failed.is_set():
                raise RuntimeError('logging unavailable; process not started')
            self.process = subprocess.Popen(argv, cwd=record.workspace, start_new_session=True,
                                            stdin=subprocess.PIPE if stdin else subprocess.DEVNULL,
                                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except BaseException:
            for fd in self.logs.values():
                os.close(fd)
            raise
        self.identity = process_identity(self.process.pid)
        self.owned = {}
        self.members()
        record.event('process_started', name=name, argv=argv, identity=self.identity)
        for stream in ('stdout', 'stderr'):
            t = threading.Thread(target=self.pump, args=(stream,), daemon=True)
            t.start()
            self.threads.append(t)

    def pump(self, stream):
        pipe, fd = getattr(self.process, stream), self.logs[stream]
        pending = b''
        try:
            while True:
                raw = os.read(pipe.fileno(), 65536)
                if not raw:
                    break
                try:
                    write_all(fd, raw)
                    os.fsync(fd)
                except OSError as error:
                    self.record.failure(error)
                pending += raw
                while b'\n' in pending:
                    line, pending = pending.split(b'\n', 1)
                    try:
                        self.diagnose(line.decode(errors='replace'), stream)
                    except Exception as error:
                        self.record.failure(error)
            if pending:
                self.diagnose(pending.decode(errors='replace'), stream)
        except BaseException as error:
            self.record.failure(error)
        finally:
            os.close(fd)
            pipe.close()

    def diagnose(self, line, stream):
        # Lifecycle errors remain in the raw log only, per the requested scope.
        if self.name == 'enable-sequence':
            return
        match = re.search(r'JAKA_(SDK|CONTROLLER)_FAILURE.*?\b(sdk_code|controller_code)=(-?\d+).*?source=(.*?):(\d+)', line)
        if match:
            origin = 'sdk' if match[1] == 'SDK' else 'controller'
            self.record.fault(line, origin=origin, code=int(match[3]),
                              source=self.record.source_excerpt(match[4], int(match[5])),
                              process=self.name, raw_log=self.name + '.' + stream + '.log')
        elif '[ERROR]' in line or 'Traceback (most recent call last)' in line:
            location = re.search(r'source=(.*?):(\d+)', line)
            source = self.record.source_excerpt(location[1], int(location[2])) if location else None
            self.record.fault(line, source=source, process=self.name, raw_log=self.name + '.' + stream + '.log')

    def send(self, line):
        self.record.event('client_input', command=line)
        if self.record.failed.is_set() and line != 'quit' and '--query-state' not in line:
            raise RuntimeError('logging failed before client input')
        self.process.stdin.write((line + '\n').encode())
        self.process.stdin.flush()

    def members(self):
        if not self.identity:
            return []
        # start_new_session gives this launch an exclusive session. Descendants
        # retain it even when the launch parent exits before cleanup.
        rows = []
        for p in Path('/proc').iterdir():
            if not p.name.isdigit():
                continue
            row = process_identity(int(p.name))
            if row and row['sid'] == self.identity['sid'] and int(row['start_ticks']) >= int(self.identity['start_ticks']):
                self.owned[(row['pid'], row['start_ticks'])] = row
                rows.append(row)
        return rows

    def signal(self, signum, *, group=False):
        if group:
            rows = self.members()
            self.record.event('process_signal', name=self.name, signal=signum, members=rows)
            for row in rows:
                current = process_identity(row['pid'])
                if current and current['start_ticks'] == row['start_ticks']:
                    try:
                        os.kill(row['pid'], signum)
                    except ProcessLookupError:
                        pass
            return
        current = process_identity(self.process.pid)
        if not current or current['start_ticks'] != self.identity['start_ticks']:
            return
        self.record.event('process_signal', name=self.name, signal=signum, group=group)
        try:
            if group:
                os.killpg(self.identity['pgid'], signum)
            else:
                os.kill(self.process.pid, signum)
        except ProcessLookupError:
            pass

    def finish(self, timeout=10):
        code = self.process.wait(timeout=timeout)
        for t in self.threads:
            t.join(timeout)
            if t.is_alive():
                self.record.failure(f'{self.name}: output collector did not finish')
        self.record.event('process_exited', name=self.name, exit_code=code)
        return code

    def shutdown(self):
        for signum, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
            if not any(p['state'] != 'Z' for p in self.members()):
                break
            self.signal(signum, group=True)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                self.process.poll()
                if not any(p['state'] != 'Z' for p in self.members()):
                    break
                time.sleep(.05)
        remains = self.members()
        self.record.event('owned_processes_after_shutdown', name=self.name, members=remains)
        if any(p['state'] != 'Z' for p in remains):
            raise RuntimeError(f'{self.name}: shutdown incomplete')
        return self.finish()
