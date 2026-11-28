#!/usr/bin/env python
"""Serial STATE evidence gate. No SDK import, lifecycle signal, or automatic retry."""
from __future__ import print_function
import argparse
import hashlib
import json
import math
import os
import socket
import struct
import time
import sys
sys.dont_write_bytecode = True
import analyze


def write_new(path, data):
    with analyze.exclusive(path, binary=True) as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def verify_package(root):
    with open(os.path.join(root, 'package-manifest.json')) as stream:
        manifest = json.load(stream)
    expected = manifest['files']
    declared = manifest.get('platform_directories', {})
    if declared and declared != {'customprograms': 'empty',
                                'log': ['AddOnerrlog.log', 'AddOnlog.log']}:
        raise ValueError('unsupported platform directory contract')
    directory_audit = {}
    for name in os.listdir(root):
        path = os.path.join(root, name)
        if os.path.islink(path):
            raise ValueError('package symlink refused: ' + name)
        if not os.path.isdir(path):
            continue
        if name == 'runs':
            continue
        if name not in declared:
            raise ValueError('unexpected package directory')
        contents = os.listdir(path)
        if declared[name] == 'empty' and contents:
            raise ValueError('platform customprograms must be empty')
        if name == 'log':
            if set(contents) - set(declared[name]):
                raise ValueError('unexpected platform log file')
            if any(not os.path.isfile(os.path.join(path, item)) or
                   os.path.islink(os.path.join(path, item)) for item in contents):
                raise ValueError('platform log must contain regular files only')
        directory_audit[name] = sorted(contents)
    actual = set(name for name in os.listdir(root) if os.path.isfile(os.path.join(root, name)))
    if actual != set(expected) | {'package-manifest.json'}:
        raise ValueError('package membership mismatch')
    for name, digest in expected.items():
        with open(os.path.join(root, name), 'rb') as stream:
            if hashlib.sha256(stream.read()).hexdigest() != digest:
                raise ValueError('package identity mismatch: ' + name)
    return dict(payload_sha256_verified=expected,
                platform_directory_audit=directory_audit,
                config_policy='exact byte hash; no normalization or assigned-port exception')


def snapshot(mapping, target):
    with open(mapping, 'rb') as stream:
        first = stream.read(64)
        h = analyze.parse_header(first)
        if h[1] != 2 or not h[7] or h[4] or h[3] > h[2]:
            raise ValueError('mapping identity/readiness/loss failure')
        rows = stream.read(h[3] * 256)
        stream.seek(0)
        if stream.read(64) != first:
            raise ValueError('producer changed during snapshot')
    write_new(target, first + rows)


def validate(path, prefix, number, previous):
    report = analyze.analyze(path, prefix)
    h, events, bad, trailing = analyze.load(path)
    motion_returns = [r for r in events if r['api'] == 1 and r['kind'] in (2, 3)]
    for motion in motion_returns[-1:]:
        raw = motion['motion_raw']
        short = dict(sample=number, call=motion['call'], sequence=motion['sequence'],
                     file=os.path.abspath(path), file_offset=motion['file_offset'],
                     ret=motion['ret'] if motion['kind'] == 2 else None,
                     event_version=motion['version'], motion=raw, paused_offset=28,
                     paused_hex=raw['raw_hex'][56:64] if raw['available'] else None)
        with analyze.exclusive(prefix + '.short.json') as stream:
            json.dump(short, stream, indent=2)
    if h[1] != 2 or not report['complete']:
        raise ValueError('incomplete or wrong-version records')
    if len(report['inferred_batches']) != number or report['events'] != number * 26:
        raise ValueError('STATE sequence count mismatch')
    if report['motion_evidence']['raw_available'] != number:
        raise ValueError('MotionStatus raw evidence missing')
    if any(r['api'] == 13 for r in events):
        raise ValueError('unexpected servo event')
    batch = report['inferred_batches'][-1]
    returns = [r for r in events if r['kind'] == 2 and r['call'] in batch['calls']]
    motion = returns[1]
    signature = [r['i'][:7] if r['api'] == 0 else
                 r['motion_raw']['fields'] if r['api'] == 1 else r['i'][:2]
                 for r in returns if r['api'] not in (3, 4, 6)]
    if report['failures'] or report['exceptions'] or report['output_contract_warnings']:
        raise ValueError('SDK failure/exception/noncanonical BOOL; see raw analysis')
    fields = motion['motion_raw']['fields']
    if fields['inpos'] != 1 or fields['queue'] != 0 or fields['active_queue'] != 0:
        raise ValueError('unexpected motion/queue state')
    if returns[0]['i'][0] != 0 or any(returns[0]['i'][3:7]) or returns[2]['i'][0] != 0:
        raise ValueError('unexpected controller/program/protection state')
    if returns[8]['i'][0] != 0 or returns[9]['i'][0] != 0:
        raise ValueError('unexpected force/servo mode')
    if returns[12]['i'][:2] != [1, 0]:
        raise ValueError('force sensor status/error changed or invalid')
    if any((math.isnan(value) or math.isinf(value)) for r in returns for value in r['d']):
        raise ValueError('nonfinite SDK feedback')
    if previous is not None and previous != signature:
        raise ValueError('unexpected state/configuration change')
    return signature


def request_state():
    connection = socket.create_connection(('127.0.0.1', 39001), 2)
    deadline = time.time() + 2
    connection.settimeout(2)
    def receive(size):
        data = b''
        while len(data) < size:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise socket.timeout('STATE total response timeout')
            connection.settimeout(remaining)
            block = connection.recv(size - len(data))
            if not block:
                raise ValueError('STATE response EOF')
            data += block
        return data
    try:
        payload = b'{"command":"state"}'
        connection.sendall(struct.pack('!I', len(payload)) + payload)
        length = struct.unpack('!I', receive(4))[0]
        if not 0 < length <= 1048576:
            raise ValueError('invalid STATE response length')
        return json.loads(receive(length).decode('utf-8'))
    finally:
        connection.close()


def capture(output, request, collect, health, limit=10, verify=lambda: None):
    if not 1 <= limit <= 10:
        raise ValueError('STATE limit must be 1..10')
    os.mkdir(output)
    result = dict(requests=0, validated=0, phase='stopped', sdk_exit_confirmed=False)
    previous = None
    try:
        verify()
        health()
        for number in range(1, limit + 1):
            health()
            result['requests'] += 1
            write_new(os.path.join(output, '%02d-request.json' % number),
                      json.dumps(dict(command='state', host_wall_time_s=time.time(),
                                      request_number=number)).encode('utf-8'))
            response = request()
            write_new(os.path.join(output, '%02d-response.json' % number),
                      json.dumps(response, sort_keys=True).encode('utf-8'))
            path = os.path.join(output, '%02d-calls.bin' % number)
            collect(path)
            previous = validate(path, os.path.join(output, '%02d' % number), number, previous)
            if response.get('busy') is not False or response.get('recovery_required') is not False:
                raise ValueError('busy/recovery state missing or changed')
            actual = response.get('actual', {})
            if actual.get('valid') is not True or actual.get('idle') is not True or actual.get('mode_valid') is not True:
                raise ValueError('application feedback invalid/nonidle/mode invalid')
            health()
            result['validated'] += 1
            if number < limit:
                time.sleep(.1)
        result['reason'] = 'sample limit reached'
    except Exception as error:
        result['reason'] = type(error).__name__ + ': ' + str(error)
    finally:
        if result['requests']:
            try:
                collect(os.path.join(output, 'sampling-stop-snapshot.bin'))
                result['stop_snapshot'] = 'sampling-stop-snapshot.bin; live snapshot, not an exit receipt'
            except Exception as error:
                result['stop_snapshot_error'] = type(error).__name__ + ': ' + str(error)
        result['phase'] = 'sampling_stopped_evidence_sealed'
        write_new(os.path.join(output, 'sampling-stop.json'), json.dumps(result, indent=2).encode('utf-8'))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session_json', help='current capturing status saved by operator')
    parser.add_argument('output', help='new evidence directory')
    args = parser.parse_args()
    root = os.path.dirname(os.path.realpath(__file__))
    with open(args.session_json) as stream:
        session = json.load(stream)
    mapping = os.path.join(session['run_dir'], 'calls.shm')
    def health():
        if session['phase'] != 'capturing':
            raise ValueError('session not capturing')
        for name in ['worker_pid', 'collector_pid']:
            os.kill(session[name], 0)
        with open('/proc/%d/maps' % session['worker_pid']) as stream:
            maps = stream.read()
        for path, digest in session['capture_library_sha256'].items():
            if path not in maps or hashlib.sha256(open(path, 'rb').read()).hexdigest() != digest:
                raise ValueError('loaded library identity mismatch')
        with open(mapping, 'rb') as stream:
            if analyze.parse_header(stream.read(64))[6] != session['worker_pid']:
                raise ValueError('producer pid mismatch')
    result = capture(args.output, request_state, lambda target: snapshot(mapping, target),
                     health, verify=lambda: verify_package(root))
    print(json.dumps(result, sort_keys=True))
    return 0 if result['validated'] == 10 else 2


if __name__ == '__main__':
    raise SystemExit(main())
