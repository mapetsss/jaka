#!/usr/bin/env python
"""Fixed read-only proc inventory. No SDK, subprocess, network, signals or configuration writes."""
from __future__ import print_function
import glob
import hashlib
import json
import os
import sys
import time
sys.dont_write_bytecode = True


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read(path):
    with open(path, 'rb') as stream:
        return stream.read()


def error_row(path, error):
    return dict(path=path, errno=getattr(error, 'errno', None), error=str(error))


def collect(proc_root='/proc'):
    result = dict(format_version=1, sdk_calls=0, sdk_imported=False,
                  processes_started=[], signals_sent=[], files_written=[],
                  host_wall_start_s=time.time(), reader_uid=os.geteuid(), reader_pid=os.getpid(),
                  processes=[], errors=[], networks={}, SDK_mapped_processes=[])
    before = sorted(glob.glob(os.path.join(proc_root, '[0-9]*')))
    for prefix in before:
        row = dict(pid=int(os.path.basename(prefix)), errors=[], sdk_library_paths=[], socket_inodes=[])
        try:
            stat_before = read(prefix + '/stat')
            row['uid'] = os.stat(prefix).st_uid
            row['comm'] = read(prefix + '/comm').decode('utf-8', 'replace').strip()
            row['exe'] = os.readlink(prefix + '/exe')
            cmdline = read(prefix + '/cmdline')
            row['cmdline_sha256'] = digest(cmdline)
            row['argv0'] = cmdline.split(b'\0')[0].decode('utf-8', 'replace')
            # Preserve the known executor argv only; do not export unrelated credentials.
            if os.path.basename(row['exe']) == 'jaka_cabinet_executor':
                row['argv'] = [v.decode('utf-8', 'replace') for v in cmdline.split(b'\0') if v]
                row['cwd'] = os.readlink(prefix + '/cwd')
        except (IOError, OSError, ValueError) as error:
            row['errors'].append(error_row(prefix + '/identity', error))
            stat_before = None
        try:
            maps = read(prefix + '/maps')
            row['maps_sha256'] = digest(maps)
            paths = []
            for line in maps.decode('utf-8', 'replace').splitlines():
                fields = line.split(None, 5)
                if len(fields) == 6 and any(v in fields[5].lower() for v in
                                           ['jakaapi', 'jakasdk', 'pyjaka', 'jakazu']):
                    paths.append(fields[5])
            row['sdk_library_paths'] = sorted(set(paths))
            if paths:
                row['maps_raw'] = maps.decode('utf-8', 'replace')
                result['SDK_mapped_processes'].append(row['pid'])
        except (IOError, OSError) as error:
            row['errors'].append(error_row(prefix + '/maps', error))
        try:
            fd_root = prefix + '/fd'
            for name in os.listdir(fd_root):
                target = os.readlink(os.path.join(fd_root, name))
                if target.startswith('socket:['):
                    row['socket_inodes'].append(target[8:-1])
        except (IOError, OSError) as error:
            row['errors'].append(error_row(prefix + '/fd', error))
        try:
            stat_after = read(prefix + '/stat')
            # starttime is field22, following the final ')' of comm.
            row['starttime_ticks'] = stat_after.rsplit(b')', 1)[1].split()[19].decode('ascii')
            if stat_before is not None and stat_before.rsplit(b')', 1)[1].split()[19] != stat_after.rsplit(b')', 1)[1].split()[19]:
                row['errors'].append(dict(path=prefix, error='PID identity changed'))
        except (IOError, OSError, IndexError, ValueError) as error:
            row['errors'].append(error_row(prefix + '/stat', error))
        result['processes'].append(row)
    for name in ['tcp', 'tcp6']:
        path = os.path.join(proc_root, 'net', name)
        try:
            raw = read(path)
            result['networks'][name] = dict(raw=raw.decode('ascii', 'replace'), sha256=digest(raw))
        except (IOError, OSError) as error:
            result['errors'].append(error_row(path, error))
    after = sorted(glob.glob(os.path.join(proc_root, '[0-9]*')))
    result['pid_paths_before'] = [os.path.basename(p) for p in before]
    result['pid_paths_after'] = [os.path.basename(p) for p in after]
    result['process_set_changed'] = before != after
    result['host_wall_end_s'] = time.time()
    result['SDK_loaded_in_reader'] = os.getpid() in result['SDK_mapped_processes']
    if result['SDK_loaded_in_reader']:
        result['errors'].append(dict(error='unexpected SDK mapping in read-only probe'))
    result['read_complete'] = not (result['errors'] or result['process_set_changed'] or
                                   any(p['errors'] for p in result['processes']))
    result['unique_SDK_session_confirmed'] = False
    result['limits'] = ('Known dynamic SDK library names and socket inode observations only. '
                        'Permission errors, missing data and PID races are unknown, never zero. '
                        'No atomic system snapshot, static SDK detection, external-client identity, '
                        'SDK login or state semantics proven. No automatic permission escalation.')
    return result


def main():
    if len(sys.argv) != 1:
        raise ValueError('no commands or paths accepted')
    root = os.path.dirname(os.path.realpath(__file__))
    manifest = json.loads(read(os.path.join(root, 'manifest.json')).decode('utf-8'))
    files = set(name for name in os.listdir(root) if os.path.isfile(os.path.join(root, name)))
    if files != set(manifest['files']) | {'manifest.json'}:
        raise ValueError('unexpected payload membership')
    for name in os.listdir(root):
        path = os.path.join(root, name)
        if os.path.islink(path):
            raise ValueError('package symlink refused')
        if os.path.isdir(path):
            entries = os.listdir(path)
            if name == 'customprograms' and not entries:
                continue
            if name == 'log' and not (set(entries) - {'AddOnlog.log', 'AddOnerrlog.log'}):
                if all(os.path.isfile(os.path.join(path, v)) and not os.path.islink(os.path.join(path, v)) for v in entries):
                    continue
            raise ValueError('unexpected platform directory content')
    for name, expected in manifest['files'].items():
        if os.path.islink(os.path.join(root, name)) or digest(read(os.path.join(root, name))) != expected:
            raise ValueError('payload identity mismatch: ' + name)
    result = collect()
    result['source_sha256'] = digest(read(os.path.realpath(__file__)))
    result['manifest_sha256'] = digest(read(os.path.join(root, 'manifest.json')))
    encoded = json.dumps(result, sort_keys=True)
    if len(encoded.encode('utf-8')) > 1048576:
        encoded = json.dumps(dict(read_complete=False, sdk_calls=0, unique_SDK_session_confirmed=False,
                                  error='evidence exceeds 1MiB log bound; full inventory not exported',
                                  source_sha256=result['source_sha256']))
    print('JAKA_SESSION_AUDIT ' + encoded)
    sys.stdout.flush()


if __name__ == '__main__':
    main()
