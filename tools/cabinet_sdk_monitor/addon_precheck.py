#!/usr/bin/env python
from __future__ import print_function
import glob
import hashlib
import json
import os
import sys


def digest(path):
    value = hashlib.sha256()
    with open(path, 'rb') as stream:
        while True:
            part = stream.read(1048576)
            if not part:
                break
            value.update(part)
    return value.hexdigest()


def collect(app_dir, expected):
    result = {'phase': 'precheck_only', 'sdk_loaded_by_tool': False,
              'sdk_calls_by_tool': 0, 'processes_started': [],
              'signals_sent': [], 'files_written_by_tool': [],
              'uid': os.geteuid(), 'app_dir': app_dir,
              'files': {}, 'executors': [], 'errors': []}
    with open('/proc/self/maps') as stream:
        if 'libjakaAPI.so' in stream.read():
            result['errors'].append('SDK unexpectedly loaded into precheck process')
            result['sdk_loaded_by_tool'] = True
    for name, value in sorted(expected.items()):
        try:
            actual = digest(os.path.join(app_dir, name))
            result['files'][name] = {'sha256': actual, 'matched': actual == value}
            if actual != value:
                result['errors'].append('file identity mismatch: ' + name)
        except (IOError, OSError) as error:
            result['errors'].append('file unavailable: ' + name + ': ' + str(error))
    target = os.path.realpath(os.path.join(app_dir, 'jaka_cabinet_executor'))
    for link in glob.glob('/proc/[0-9]*/exe'):
        try:
            prefix = os.path.dirname(link)
            if os.stat(prefix).st_uid != os.geteuid():
                continue
            with open(prefix + '/comm') as stream:
                name = stream.read().strip()
            if not os.path.basename(target).startswith(name):
                continue
            if os.path.realpath(link) != target:
                continue
            pid = int(link.split('/')[2])
            prefix = '/proc/' + str(pid)
            row = {'pid': pid, 'running_exe_sha256': digest(link),
                   'cwd': os.readlink(prefix + '/cwd')}
            with open(prefix + '/cmdline', 'rb') as stream:
                row['argv'] = [part.decode('utf-8', 'replace')
                               for part in stream.read().split(b'\0') if part]
            with open(prefix + '/environ', 'rb') as stream:
                env = dict(part.split(b'=', 1) for part in stream.read().split(b'\0')
                           if b'=' in part)
            row['loader_environment'] = {name: env.get(name.encode('ascii'), b'').decode('utf-8', 'replace')
                                         for name in ['LD_LIBRARY_PATH', 'LD_PRELOAD']}
            row['loaded_library_paths'] = []
            with open(prefix + '/maps') as stream:
                for line in stream:
                    if any(name in line for name in ['libjakaAPI.so', 'libstdc++.so.6',
                                                     'libgcc_s.so.1', 'libjsoncpp.so.25',
                                                     'libjaka_monitor.so']):
                        fields = line.split(None, 5)
                        if len(fields) == 6:
                            path = fields[5].strip()
                            if path not in row['loaded_library_paths']:
                                row['loaded_library_paths'].append(path)
            if not any('libjakaAPI.so' in path for path in row['loaded_library_paths']):
                result['errors'].append('executor SDK mapping not established')
            result['executors'].append(row)
        except (IOError, OSError, ValueError) as error:
            if getattr(error, 'errno', None) == 2:
                continue
            result['errors'].append('target process inspection unavailable: ' + str(error))
    if len(result['executors']) != 1:
        result['errors'].append('expected exactly one existing executor')
    result['ok'] = not result['errors']
    return result


if __name__ == '__main__':
    own_dir = os.path.dirname(os.path.realpath(__file__))
    app_dir = os.path.join(os.path.dirname(own_dir), 'JakaMassageExecutor')
    with open(os.path.join(own_dir, 'expected.json')) as stream:
        expected = json.load(stream)
    try:
        result = collect(app_dir, expected)
    except Exception as error:
        result = {'phase': 'precheck_only', 'ok': False, 'error': str(error),
                  'sdk_calls_by_tool': 0, 'processes_started': [], 'signals_sent': []}
    print('JAKA_TIMING_PRECHECK ' + json.dumps(result, sort_keys=True))
    sys.stdout.flush()
    sys.exit(0 if result.get('ok') else 2)
