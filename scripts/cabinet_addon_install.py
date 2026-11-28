#!/usr/bin/env python3
"""Inspect AddOn state; --install uploads and installs once, without starting it."""
import argparse
import configparser
from datetime import datetime
import hashlib
import http.client
import json
import math
from pathlib import Path
import socket
import sys
import tarfile
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
NAME = 'JakaMassageExecutor'


def checked(response):
    if not isinstance(response, dict) or response.get('code') not in (0, '0'):
        raise RuntimeError('HTTP application error: ' + json.dumps(response, ensure_ascii=False))
    for value in (response, response.get('data'), response.get('data', {}).get('errinfo')
                  if isinstance(response.get('data'), dict) else None):
        if isinstance(value, dict) and value.get('errcode') not in (None, '', 0, '0', '0x0'):
            raise RuntimeError('Controller rejected request: ' + json.dumps(value, ensure_ascii=False))
    return response.get('data')


def passive_state(host):
    # Receive the existing feedback stream; no SDK login or command is sent.
    with socket.create_connection((host, 10000), timeout=4) as stream:
        stream.settimeout(3)
        data = b''
        while len(data) < 1024 * 1024:
            part = stream.recv(65536)
            if not part:
                break
            data += part
            try:
                value, _ = json.JSONDecoder().raw_decode(data.decode('utf-8').lstrip())
                return {key: value.get(key) for key in ('enabled', 'errcode', 'errmsg')}
            except (ValueError, UnicodeDecodeError):
                continue
    raise RuntimeError('No complete passive controller feedback')


def validate_archive(archive, name=NAME):
    archive = archive.resolve()
    if not archive.is_relative_to(ROOT):
        raise ValueError('archive must be inside this project')
    with tarfile.open(archive, 'r:gz') as package:
        config = configparser.ConfigParser()
        config.read_string(package.extractfile(name + '/' + name + '_config.ini').read().decode())
        section = config['AddOnInfo']
        if (section.get('name') != name or section.get('convention') != '2.0' or
                section.get('languagetype') != 'python' or section.get('type') != '2' or
                section.get('serviceenabled') != '0'):
            raise ValueError('expected convention=2.0, languageType=python, type=2, serviceenabled=0')
        # This controller reads the original option while writing its assigned port.
        if not section.get('portal', '').isdigit() or not 1 <= int(section['portal']) <= 65535:
            raise ValueError('portal must be present as a valid port; the AddOn manager assigns the final value')
        package.getmember(name + '/' + section['service'])
    return archive


def run(args, evidence):
    name = getattr(args, 'name', NAME)
    archive = validate_archive(args.archive, name) if args.install else None
    evidence['application_name'] = name

    def post(path, payload=None, filename=None):
        connection = http.client.HTTPConnection(args.host, 80, timeout=30)
        headers = {'robotIp': '127.0.0.1'}  # Existing cabinet-local frontend route.
        if filename is None:
            body = json.dumps(payload or {}).encode()
            headers['Content-Type'] = 'application/json'
        else:
            boundary = 'JakaAddOn' + uuid.uuid4().hex
            headers['Content-Type'] = 'multipart/form-data; boundary=' + boundary
            body = (f'--{boundary}\r\nContent-Disposition: form-data; name="file"; '
                    f'filename="{filename}"\r\nContent-Type: application/gzip\r\n\r\n').encode()
            body += archive.read_bytes() + f'\r\n--{boundary}--\r\n'.encode()
        try:
            connection.request('POST', '/webapp/api' + path, body, headers)
            response = connection.getresponse()
            text = response.read().decode('utf-8', errors='replace')
            try:
                value = json.loads(text)
            except ValueError:
                value = {'non_json_response': text[:4000]}
            evidence['requests'].append({'path': path, 'request': payload,
                                         'filename': filename, 'http_status': response.status,
                                         'response': value})
            if response.status != 200:
                raise RuntimeError(f'HTTP {response.status}: {text[:4000]}')
            return checked(value)
        finally:
            connection.close()

    info = post('/robot/getRobotInfo')
    version = info['controlVersion']

    def rpc(kind, **fields):
        return post('/grpcRequest/', {'reqtype': kind, 'controlVersion': version, **fields})

    def applications():
        return rpc('MSGID_GETADDONLIST')['addonlist']['addOnInfoList']

    initial = applications()
    services = rpc('MSGID_GETADDONSERVICESTATUS')['addonServiceStatus']['infos']
    state = passive_state(args.host)
    evidence.update(initial_applications=initial, initial_services=services, passive_state=state)
    print(json.dumps({'applications': [row['name'] for row in initial],
                      'target_service': services.get(name), 'feedback': state}, ensure_ascii=False), flush=True)
    if not args.install:
        return
    if any(row['name'] == name for row in initial):
        raise RuntimeError('Application already registered; no automatic overwrite or restart')
    if state['enabled'] is not False:
        raise RuntimeError('Disable the robot in App before installing; nothing uploaded')
    evidence.update(archive=str(archive), archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest())
    extracted = post('/ftp/addon/extract', filename=archive.name)
    if extracted.get('name') != name or extracted.get('isContainsAddon'):
        raise RuntimeError('Unexpected application identity or an existing application; no install submitted')
    post('/ftp/uploadFile', filename=name + '.tar.gz')
    if passive_state(args.host)['enabled'] is not False:
        raise RuntimeError('Robot enable state changed; no install submitted')
    # Exactly one installation request. A timeout remains an unknown result.
    evidence['install_request_attempted'] = True
    receipt = rpc('MSGID_INSTALLADDONASYNC', str=name + '.tar.gz')
    print('Installation receipt: ' + json.dumps(receipt, ensure_ascii=False), flush=True)
    deadline = time.monotonic() + args.wait_seconds
    while True:
        rows = applications()
        target = next((row for row in rows if row['name'] == name), None)
        if target:
            evidence['registered_application'] = target
            # Register in the same existing group as the browser, after actual installation.
            post('/setting/set-cate-addon', {'addonName': name, 'cateId': 3})
            services = rpc('MSGID_GETADDONSERVICESTATUS')['addonServiceStatus']['infos']
            evidence['final_service_state'] = services.get(name)
            if services.get(name):
                raise RuntimeError('Application registered but service is running unexpectedly; no stop or motion sent')
            print('Application registered; service has not been started.', flush=True)
            return
        state = passive_state(args.host)
        evidence['last_feedback'] = state
        print(json.dumps({'registered': False, 'feedback': state}, ensure_ascii=False), flush=True)
        if time.monotonic() >= deadline:
            raise RuntimeError('Installation not confirmed; preserve receipt/logs. Do not automatically retry or reboot.')
        time.sleep(min(2.0, max(0.0, deadline - time.monotonic())))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.0.2.10')
    parser.add_argument('--name', choices=(NAME, 'JakaMassageEnvironment'), default=NAME,
                        help='application identity; environment probe is separate from the executor')
    parser.add_argument('--archive', type=Path, default=ROOT / 'build-cabinet-evidence/package/JakaMassageExecutor.tar.gz')
    parser.add_argument('--install', action='store_true', help='upload and request installation once; never ON')
    parser.add_argument('--wait-seconds', type=float, default=60.0)
    args = parser.parse_args()
    if not math.isfinite(args.wait_seconds) or args.wait_seconds <= 0:
        parser.error('wait-seconds must be positive and finite')
    evidence = {'requests': [], 'install_request_attempted': False, 'service_start_requested': False}
    output = ROOT / 'build-cabinet-evidence/upload-diagnosis' / ('cli-' + datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '.json')
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        run(args, evidence)
        return 0
    except KeyboardInterrupt:
        evidence['interrupted'] = True
        evidence['error'] = 'Local monitoring interrupted; controller installation was not cancelled'
        print(evidence['error'], file=sys.stderr)
        return 130
    except Exception as error:
        evidence['error'] = str(error)
        print(str(error), file=sys.stderr)
        return 1
    finally:
        output.write_text(json.dumps(evidence, ensure_ascii=False, indent=2) + '\n')
        print('Evidence: ' + str(output), flush=True)


if __name__ == '__main__':
    raise SystemExit(main())
