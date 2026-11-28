#!/usr/bin/env python3
"""Offline controller fault injection. Synthetic SDK records; no robot connection."""
import json
import os
from pathlib import Path
import shutil
import socket
import struct
import tempfile
import unittest
from unittest.mock import patch
import analyze
import bounded_state as gate
import motion_layout

OUT = Path(os.environ['JAKA_MONITOR_BUILD']) / 'bounded-tests'
OUT.mkdir()


def fixture(count, fault=None):
    records = []
    for batch in range(count):
        for api in range(13):
            call = batch * 13 + api + 1
            start = call * 1000000
            values = [0] * 16
            if api == 0:
                values[:7] = [0, 1, 0, 0, 0, 0, 0]
                if fault == 'state-change' and batch:
                    values[1] = 0
            if api == 1:
                motion = [0, 0, 1, 0, 0, 0, 0, 32689 if fault == 'BOOL' else 0, 0, 0, 0]
                values[:7] = [0, 0, 0, motion[7], 1, 0, 0]
                values[7] = motion_layout.layout_id() + (1 if fault == 'layout' else 0)
                values[8:14] = struct.unpack('<6q', struct.pack('<11i', *motion) + bytes(4))
                values[14:16] = [44, 1]
            if api == 12:
                values[:2] = [1, 0]
            for kind in (1, 2):
                seq = len(records) + 1
                records.append(analyze.RECORD.pack(seq, seq, call, 11, 22, start,
                              start + 10000 if kind == 2 else 0, api, kind,
                              -77 if fault == 'SDK' and api == 1 and kind == 2 else 0,
                              int(kind == 2 and not (fault == 'SDK' and api == 1)),
                              *values, *([0.] * 6), 1 if fault == 'version' else 2))
    if fault == 'loss':
        records.pop(2)
    return analyze.HEADER.pack(b'JKMON002', 2, 1024, count * 26, 0, count * 13, 999, 1) + b''.join(records)


class Tests(unittest.TestCase):
    def run_case(self, name, fault=None):
        count = [0]
        def request():
            count[0] += 1
            if fault == 'timeout':
                raise socket.timeout('injected request timeout')
            return dict(busy=False, recovery_required=False, actual=dict(valid=True,idle=True,mode_valid=True))
        def collect(target):
            Path(target).write_bytes(fixture(count[0], fault))
        def health():
            if fault == 'collector-exit':
                raise RuntimeError('collector exited')
        def verify():
            if fault == 'identity':
                raise ValueError('package identity mismatch')
        with patch.object(gate.time, 'sleep'):
            result = gate.capture(str(OUT / name), request, collect, health, verify=verify)
        self.assertFalse(result['sdk_exit_confirmed'])
        self.assertTrue((OUT / name / 'sampling-stop.json').exists())
        return result, count[0]

    def test_normal_ten(self):
        result, count = self.run_case('normal')
        self.assertEqual((count, result['validated']), (10, 10))
        short = json.loads((OUT / 'normal/10.short.json').read_text())
        self.assertEqual(len(bytes.fromhex(short['motion']['raw_hex'])), 44)
        self.assertEqual(short['paused_hex'], '00000000')

    def test_first_anomaly_zero_followups(self):
        for fault in ['BOOL', 'timeout', 'loss', 'version', 'layout', 'SDK']:
            result, count = self.run_case(fault, fault)
            self.assertEqual((count, result['validated']), (1, 0))
        report = json.loads((OUT / 'BOOL/01.json').read_text())
        self.assertEqual(report['output_contract_warnings'][0]['raw'], 32689)
        short = json.loads((OUT / 'BOOL/01.short.json').read_text())
        self.assertEqual(short['paused_hex'], 'b17f0000')

    def test_identity_collector_exit_zero_requests(self):
        for fault in ['identity', 'collector-exit']:
            result, count = self.run_case(fault, fault)
            self.assertEqual(count, 0)

    def test_state_change_stops(self):
        result, count = self.run_case('state-change', 'state-change')
        self.assertEqual((count, result['validated']), (2, 1))

    def test_limit(self):
        for limit in [0, 11, 1000]:
            with self.assertRaises(ValueError):
                gate.capture(str(OUT / ('limit%d' % limit)), None, None, None, limit=limit)

    def test_package_actual_files(self):
        root = OUT / 'package';root.mkdir()
        (root/'entry').write_bytes(b'abc')
        import hashlib
        (root/'package-manifest.json').write_text(json.dumps(dict(files={'entry':hashlib.sha256(b'abc').hexdigest()})))
        gate.verify_package(str(root))
        (root/'extra').write_bytes(b'x')
        with self.assertRaises(ValueError):gate.verify_package(str(root))
        (root/'extra').unlink();(root/'entry').write_bytes(b'changed')
        with self.assertRaises(ValueError):gate.verify_package(str(root))

    def test_declared_manager_directories_remain_strict(self):
        import hashlib
        root=OUT/'manager-metadata';root.mkdir()
        (root/'entry').write_bytes(b'abc')
        manifest=dict(files={'entry':hashlib.sha256(b'abc').hexdigest()},
                      platform_directories={'customprograms':'empty','log':['AddOnerrlog.log','AddOnlog.log']})
        (root/'package-manifest.json').write_text(json.dumps(manifest))
        (root/'customprograms').mkdir();(root/'log').mkdir()
        (root/'log/AddOnerrlog.log').write_bytes(b'preserved diagnostics')
        audit=gate.verify_package(str(root))
        self.assertEqual(audit['platform_directory_audit']['customprograms'],[])
        (root/'customprograms/extra.py').write_bytes(b'x')
        with self.assertRaises(ValueError):gate.verify_package(str(root))
        (root/'customprograms/extra.py').unlink()
        (root/'log/extra.py').write_bytes(b'x')
        with self.assertRaises(ValueError):gate.verify_package(str(root))
        (root/'log/extra.py').unlink()
        (root/'log/alias').symlink_to(root/'entry')
        with self.assertRaises(ValueError):gate.verify_package(str(root))
        (root/'log/alias').unlink();(root/'entry').write_bytes(b'changed')
        with self.assertRaises(ValueError):gate.verify_package(str(root))

    def test_existing_length_framed_protocol(self):
        from unittest.mock import Mock
        response = json.dumps(dict(busy=False,recovery_required=False,actual=dict(valid=True,idle=True,mode_valid=True))).encode()
        wire = struct.pack('!I',len(response)) + response
        connection = Mock()
        connection.recv.side_effect = [wire[:2],wire[2:4],wire[4:9],wire[9:]]
        with patch.object(gate.socket,'create_connection',return_value=connection):
            self.assertFalse(gate.request_state()['busy'])
        payload = b'{"command":"state"}'
        connection.sendall.assert_called_once_with(struct.pack('!I',len(payload))+payload)
        connection.close.assert_called_once()

    def test_supervisor_sample_once_and_separate_exit(self):
        from unittest.mock import Mock
        import addon_capture as lifecycle
        session=lifecycle.Session.__new__(lifecycle.Session)
        session.public={'phase':'capturing','capture_library_sha256':{}}
        session.sampled=False;session.started=gate.time.time();session.seconds=120
        session.root=str(OUT/'package');session.run_dir=str(OUT/'integration');Path(session.run_dir).mkdir()
        session.worker=Mock();session.worker.poll.return_value=None;session.worker.pid=1
        session.collector=Mock();session.collector.poll.return_value=None;session.collector.pid=2
        count=[0]
        def request():
            count[0]+=1
            return dict(busy=False,recovery_required=False,actual=dict(valid=True,idle=True,mode_valid=True))
        def snapshot(mapping,target):
            Path(target).write_bytes(fixture(count[0],'BOOL'))
        with patch.object(gate,'verify_package'),patch.object(gate,'request_state',side_effect=request),patch.object(gate,'snapshot',side_effect=snapshot):
            status=session.sample()
        self.assertEqual(status['sampling']['requests'],1)
        self.assertEqual(status['phase'],'capturing')
        session.worker.terminate.assert_not_called()
        session.collector.terminate.assert_not_called()
        with self.assertRaises(RuntimeError):session.sample()

    def test_unconfirmed_exit_forbids_restart(self):
        import addon_capture as lifecycle
        session = lifecycle.Session.__new__(lifecycle.Session)
        session.public = {'phase':'capturing'}
        from unittest.mock import Mock
        session.worker = Mock();session.worker.poll.return_value = None;session.worker.pid=123
        session.collector = Mock();session.collector.poll.return_value=None;session.collector.pid=124
        session.output_files=[]
        with patch.object(lifecycle.time,'time',side_effect=[0,21]), patch.object(lifecycle,'emit'):
            status=session.finish('injected stuck producer')
        self.assertEqual(status['phase'],'stop_unconfirmed')
        session.collector.terminate.assert_not_called()
        with self.assertRaises(RuntimeError):session.start()
        session.worker.kill.assert_not_called()


if __name__ == '__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Tests))
    (OUT/'results.json').write_text(json.dumps(dict(tests=result.testsRun,failures=len(result.failures),errors=len(result.errors),fake_only=True),indent=2))
    raise SystemExit(not result.wasSuccessful())
