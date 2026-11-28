#!/usr/bin/env python
"""Temporary authenticated lifecycle service. Never imports or calls the SDK."""
from __future__ import print_function
import hashlib
import hmac
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import time
try:
    from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer
except ImportError:
    from http.server import BaseHTTPRequestHandler, HTTPServer
sys.dont_write_bytecode = True
import addon_precheck
import bounded_state
import tarfile

stop_requested = False


def stop_signal(signum, frame):
    global stop_requested
    stop_requested = True


def emit(value):
    print('JAKA_TIMING_CAPTURE ' + json.dumps(value, sort_keys=True))
    sys.stdout.flush()


class Session(object):
    def __init__(self, root, app_dir, expected, capacity=1024, seconds=120):
        self.root = root
        self.package_audit = bounded_state.verify_package(root) if os.path.isfile(os.path.join(root, 'package-manifest.json')) else None
        self.app_dir = app_dir
        self.expected = expected
        self.capacity = capacity
        self.seconds = seconds
        self.worker = None
        self.collector = None
        self.output_files = []
        self.public = {'phase': 'precheck', 'sdk_calls_by_supervisor': 0}
        self.baseline = addon_precheck.collect(app_dir, expected)
        if not self.baseline['ok']:
            raise RuntimeError(json.dumps(self.baseline))
        row = self.baseline['executors'][0]
        if row['loader_environment']['LD_PRELOAD']:
            raise RuntimeError('original LD_PRELOAD must be empty')
        self.argv = row['argv']
        self.cwd = row['cwd']
        if len(self.argv) != 5 or self.argv[2:4] != ['127.0.0.1', '39001']:
            raise RuntimeError('unexpected original executor arguments')
        with open('/proc/' + str(row['pid']) + '/environ', 'rb') as stream:
            self.environment = {}
            for part in stream.read().split(b'\0'):
                if b'=' in part:
                    key, value = part.split(b'=', 1)
                    self.environment[key.decode('utf-8')] = value.decode('utf-8')
        self.run_dir = os.path.join(root, 'runs', time.strftime('%Y%m%d-%H%M%S'))
        os.makedirs(self.run_dir)
        available = os.statvfs(root).f_bavail * os.statvfs(root).f_frsize
        if available < (64 + capacity * 256) * 3 + 10485760:
            raise RuntimeError('insufficient diagnostic disk budget')
        self.public.update(phase='ready', baseline=self.baseline, run_dir=self.run_dir,
                           package_audit=self.package_audit,
                           disk_available_bytes=available,
                           tool_sha256={name: addon_precheck.digest(os.path.join(root, name))
                                        for name in ['collector', 'libjaka_monitor.so']})
        self.started = None
        self.sampled = False

    def status(self):
        result = dict(self.public)
        result['worker_pid'] = self.worker.pid if self.worker else None
        result['worker_returncode'] = self.worker.poll() if self.worker else None
        result['collector_pid'] = self.collector.pid if self.collector else None
        result['collector_returncode'] = self.collector.poll() if self.collector else None
        return result

    def start(self):
        if self.public['phase'] != 'ready':
            raise RuntimeError('capture cannot be started twice')
        report = addon_precheck.collect(self.app_dir, self.expected)
        if any(error != 'expected exactly one existing executor' for error in report['errors']):
            raise RuntimeError('process inspection incomplete')
        if report['executors']:
            raise RuntimeError('original executor still exists; no child started')
        if any(not row['matched'] for row in report['files'].values()) or len(report['files']) != len(self.expected):
            raise RuntimeError('original file identity changed')
        probe = socket.socket()
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('0.0.0.0', 39001))
        finally:
            probe.close()
        shm = os.path.join(self.run_dir, 'calls.shm')
        capture = os.path.join(self.run_dir, 'calls.bin')
        log = open(os.path.join(self.run_dir, 'collector.log'), 'ab', 0)
        self.output_files.append(log)
        self.collector = subprocess.Popen([os.path.join(self.root, 'collector'), shm, capture,
                                           str(self.capacity)], stdout=log, stderr=log,
                                          close_fds=True)
        deadline = time.time() + 5
        while True:
            if self.collector.poll() is not None:
                raise RuntimeError('collector initialization failed')
            if os.path.exists(shm) and os.path.getsize(shm) == 64 + self.capacity * 256:
                with open(shm, 'rb') as stream:
                    header = stream.read(64)
                if struct.unpack('<8s7Q', header)[:3] == (b'JKMON002', 2, self.capacity):
                    break
            if time.time() > deadline:
                self.finish('collector timeout')
                raise RuntimeError('collector not ready')
            time.sleep(.01)
        env = dict(self.environment)
        env['LD_PRELOAD'] = os.path.join(self.root, 'libjaka_monitor.so')
        env['JAKA_MONITOR_SHM'] = shm
        log = open(os.path.join(self.run_dir, 'executor.log'), 'ab', 0)
        self.output_files.append(log)
        try:
            self.worker = subprocess.Popen([os.path.join(self.app_dir, 'jaka_cabinet_executor')] + self.argv[1:],
                                           cwd=self.cwd, env=env, stdout=log, stderr=log,
                                           close_fds=True)
            self.started = time.time()
            self.public['phase'] = 'capturing'
            time.sleep(.15)
            if self.worker.poll() is not None:
                self.finish('executor startup failed')
                raise RuntimeError('executor startup failed')
            with open('/proc/' + str(self.worker.pid) + '/maps') as stream:
                paths = sorted(set(line.split(None, 5)[5].strip() for line in stream
                                   if len(line.split(None, 5)) == 6 and
                                   ('libjaka_monitor.so' in line or 'libjakaAPI.so' in line)))
            if os.path.join(self.root, 'libjaka_monitor.so') not in paths or os.path.join(self.app_dir, 'libjakaAPI.so') not in paths:
                self.finish('library mapping mismatch')
                raise RuntimeError('expected SDK/monitor mappings not established')
            self.public['capture_library_paths'] = paths
            self.public['capture_library_sha256'] = {path: addon_precheck.digest(path) for path in paths}
        except Exception:
            self.finish('start exception')
            raise
        emit(self.status())
        return self.status()

    def sample(self):
        if self.sampled or self.public['phase'] != 'capturing':
            raise RuntimeError('sample window cannot be repeated')
        self.sampled = True
        output = os.path.join(self.run_dir, 'sampling')
        def health():
            if self.worker.poll() is not None or self.collector.poll() is not None:
                raise RuntimeError('producer or collector exited')
            if time.time() - self.started > self.seconds:
                raise RuntimeError('diagnostic window expired')
            for path, digest in self.public['capture_library_sha256'].items():
                if addon_precheck.digest(path) != digest:
                    raise RuntimeError('loaded library identity changed')
        result = bounded_state.capture(
            output, bounded_state.request_state,
            lambda target: bounded_state.snapshot(os.path.join(self.run_dir, 'calls.shm'), target),
            health, verify=lambda: bounded_state.verify_package(self.root))
        self.public['sampling'] = result
        # Sampling is sealed first. Lifecycle remains an explicit, separate action.
        return self.status()

    def finish(self, reason):
        if self.worker and self.worker.poll() is None:
            self.worker.terminate()
            deadline = time.time() + 20
            while self.worker.poll() is None and time.time() < deadline:
                time.sleep(.05)
            if self.worker.poll() is None:
                self.public.update(phase='stop_unconfirmed', reason=reason)
                emit(self.status())
                return self.status()
        if self.collector and self.collector.poll() is None:
            self.collector.terminate()
            deadline = time.time() + 10
            while self.collector.poll() is None and time.time() < deadline:
                time.sleep(.05)
            if self.collector.poll() is None:
                self.public.update(phase='collector_stop_unconfirmed', reason=reason)
                return self.status()
        sampling = os.path.join(self.run_dir, 'sampling')
        archive = os.path.join(self.run_dir, 'sampling.tar')
        if os.path.isdir(sampling) and not os.path.exists(archive):
            with tarfile.open(archive, 'w') as stream:
                stream.add(sampling, arcname='sampling')
        self.public.update(phase='closed', reason=reason)
        for stream in self.output_files:
            stream.flush()
        with open(os.path.join(self.run_dir, 'session.json'), 'w') as stream:
            json.dump(self.status(), stream, indent=2)
        emit(self.status())
        return self.status()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def authorized(self):
        token = self.headers.get('X-Jaka-Monitor-Token', '')
        return hmac.compare_digest(token, self.server.token)

    def reply(self, status, value):
        data = json.dumps(value).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self.authorized():
            return self.reply(403, {'error': 'authentication required'})
        if self.path == '/status':
            return self.reply(200, self.server.session.status())
        allowed = {'/calls.bin': 'calls.bin', '/calls.shm': 'calls.shm', '/session.json': 'session.json',
                   '/executor.log': 'executor.log', '/collector.log': 'collector.log', '/sampling.tar': 'sampling.tar'}
        if self.path not in allowed or self.server.session.public['phase'] != 'closed':
            return self.reply(409, {'error': 'immutable capture available only after confirmed closure'})
        path = os.path.join(self.server.session.run_dir, allowed[self.path])
        try:
            size = os.path.getsize(path)
            self.send_response(200)
            self.send_header('Content-Length', str(size))
            self.end_headers()
            with open(path, 'rb') as stream:
                while True:
                    block = stream.read(65536)
                    if not block:
                        break
                    self.wfile.write(block)
        except IOError:
            pass

    def do_POST(self):
        if not self.authorized():
            return self.reply(403, {'error': 'authentication required'})
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if self.path != '/control' or not 0 < size < 1024:
                raise ValueError('unsupported request')
            action = json.loads(self.rfile.read(size)).get('action')
            if action == 'start':
                value = self.server.session.start()
            elif action == 'sample':
                value = self.server.session.sample()
            elif action == 'stop_capture':
                value = self.server.session.finish('operator authorized capture completion')
            else:
                raise ValueError('unsupported action')
            self.reply(200, value)
        except Exception as error:
            self.reply(409, {'error': str(error), 'state': self.server.session.status()})


def main():
    root = os.path.dirname(os.path.realpath(__file__))
    bounded_state.verify_package(root)
    with open(os.path.join(root, 'expected.json')) as stream:
        expected = json.load(stream)
    with open(os.path.join(root, 'token.txt')) as stream:
        token = stream.read().strip()
    server = HTTPServer(('0.0.0.0', 39002), Handler)
    server.timeout = .5
    server.token = token
    session = Session(root, os.path.join(os.path.dirname(root), 'JakaMassageExecutor'), expected)
    server.session = session
    signal.signal(signal.SIGTERM, stop_signal)
    signal.signal(signal.SIGINT, stop_signal)
    emit(session.status())
    try:
        while not stop_requested:
            if session.started and session.public['phase'] == 'capturing':
                if session.worker.poll() is not None or session.collector.poll() is not None or time.time() - session.started > session.seconds:
                    session.finish('child exit or diagnostic window limit')
            server.handle_request()
    finally:
        if session.worker or session.collector:
            session.finish('supervisor stop')
        server.server_close()


if __name__ == '__main__':
    main()
