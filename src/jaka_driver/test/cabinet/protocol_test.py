"""Loopback protocol tests. The server links a fake device and no vendor SDK."""
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import threading
import unittest

SERVER = Path(sys.argv.pop()).resolve()
for binary in (SERVER,):
    metadata = subprocess.check_output(['readelf', '-d', str(binary)], text=True)
    if 'libjakaAPI' in metadata or 'libjaka_api' in metadata:
        raise RuntimeError('test refuses any server linked to the manufacturer SDK')


class ProtocolTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(dir=Path.cwd())
        self.root = Path(self.tmp.name)
        profile = dict(maximum_wrench=[5, 5, 13, 1, 1, 1], maximum_sensor_wrench=[5, 5, 13, 1, 1, 1], maximum_displacement_mm=20,
                       maximum_reference_lead_mm=1, feedback_timeout_s=.15, endpoint_timeout_s=.2,
                       target_force_n=1, native_force_sign=-1, damping=50, compliance_speed_mm_s=1, approach_speed_mm_s=1)
        config = self.root / 'profiles.json'
        config.write_text(json.dumps({key: profile for key in ('press', 'push', 'knead', 'preparation')}))
        probe = socket.socket(); probe.bind(('127.0.0.1', 0))
        self.port = probe.getsockname()[1]; probe.close()
        self.process = subprocess.Popen([str(SERVER), str(config), 'mock', str(self.port), str(self.root)],
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        until = time.monotonic() + 5
        while True:
            try:
                self.sock = socket.create_connection(('127.0.0.1', self.port), timeout=2)
                break
            except OSError:
                if self.process.poll() is not None or time.monotonic() > until:
                    self.fail(self.process.communicate(timeout=2))
                time.sleep(.01)

    def tearDown(self):
        self.sock.close()
        self.process.terminate()
        self.process.communicate(timeout=5)
        self.tmp.cleanup()

    def call(self, command, **kwargs):
        data = json.dumps(dict(command=command, **kwargs)).encode()
        self.sock.sendall(struct.pack('!I', len(data)) + data)
        length = struct.unpack('!I', self.read(4))[0]
        return json.loads(self.read(length))

    def read(self, size):
        data = b''
        while len(data) < size:
            block = self.sock.recv(size-len(data))
            if not block:
                raise EOFError()
            data += block
        return data

    def table(self, identity='task-a', count=6):
        return dict(task_id=identity, technique='press', tool_id=1, tool=[0]*6,
                    translation_tolerance_mm=.1, rotation_tolerance_rad=.01,
                    points=[dict(pose=[0]*6, stage='PRESS_RETURN', cycle=1,
                                 stage_end=i == count-1, cycle_end=i == count-1) for i in range(count)])

    def finish(self):
        until = time.monotonic() + 3
        while True:
            result = self.call('state')
            if not result['busy']:
                return result
            self.assertLess(time.monotonic(), until)
            time.sleep(.005)

    def test_complete_load_start_result_and_no_duplicate_start(self):
        self.assertTrue(self.call('load', table=self.table())['ok'])
        self.assertTrue(self.call('start', task_id='task-a', technique='press')['ok'])
        result = self.finish()
        self.assertTrue(result['success'], result)
        self.assertEqual(result['completed_cycles'], 1)
        self.assertTrue(result['control_released'])
        self.assertFalse(self.call('start', task_id='task-a', technique='press')['ok'])
        until = time.monotonic() + 2
        while not (self.root/'last-execution.jsonl').exists():
            self.assertLess(time.monotonic(), until)
            time.sleep(.005)
        rows = [json.loads(line) for line in (self.root/'last-execution.jsonl').read_text().splitlines()]
        self.assertEqual(len(rows), 6)
        self.assertTrue(all(row['feedback']['source'] == 'mock-cabinet' for row in rows))

    def test_wrong_identity_cannot_start_or_cancel_other_task(self):
        self.assertTrue(self.call('load', table=self.table(count=100))['ok'])
        self.assertFalse(self.call('start', task_id='other', technique='press')['ok'])
        self.assertTrue(self.call('start', task_id='task-a', technique='press')['ok'])
        self.assertFalse(self.call('cancel', task_id='other')['ok'])
        self.assertTrue(self.call('cancel', task_id='task-a')['ok'])
        result = self.finish()
        self.assertFalse(result['success'])
        self.assertTrue(result['stop_confirmed'])

    def test_disconnect_stops_and_never_resumes_after_reconnect(self):
        self.assertTrue(self.call('load', table=self.table(count=100))['ok'])
        self.assertTrue(self.call('start', task_id='task-a', technique='press')['ok'])
        self.sock.close()
        time.sleep(.1)
        self.sock = socket.create_connection(('127.0.0.1', self.port), timeout=2)
        result = self.finish()
        self.assertFalse(result['success'])
        self.assertTrue(result['stop_confirmed'])
        self.assertFalse(self.call('start', task_id='task-a', technique='press')['ok'])

    def test_off_exits_even_while_host_continues_status_requests(self):
        done = threading.Event()
        def poll():
            while not done.is_set():
                try:
                    self.call('state')
                except (OSError, EOFError):
                    return
                time.sleep(.005)
        thread = threading.Thread(target=poll)
        thread.start()
        try:
            self.process.terminate()
            self.assertEqual(self.process.wait(timeout=5), 0)
        finally:
            done.set()
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            thread.join(timeout=2)

    def test_partial_upload_cannot_be_started_after_reconnect(self):
        self.sock.sendall(struct.pack('!I', 100) + b'{"command":"load"')
        self.sock.close()
        time.sleep(.03)
        self.sock = socket.create_connection(('127.0.0.1', self.port), timeout=2)
        self.assertFalse(self.call('start', task_id='task-a', technique='press')['ok'])


if __name__ == '__main__':
    unittest.main()
