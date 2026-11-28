import importlib.util
import io
import tarfile
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import json
import unittest

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('cabinet_install', ROOT/'scripts/cabinet_addon_install.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Reply:
    status = 200
    def __init__(self, body):
        self.body = body
    def read(self):
        return json.dumps(self.body).encode()


class InstallTest(unittest.TestCase):
    def run_flow(self, install=False, enabled=False, registered=False, reject=False, name=module.NAME):
        calls = []
        list_calls = 0
        class Connection:
            def __init__(self, *args, **kwargs):
                pass
            def request(self, method, path, body, headers):
                nonlocal list_calls
                payload = json.loads(body) if headers['Content-Type'] == 'application/json' else None
                calls.append((path, payload))
                data = {}
                if path.endswith('/robot/getRobotInfo'):
                    data = {'controlVersion': '1.7.2_40_X64'}
                elif path.endswith('/grpcRequest/'):
                    kind = payload['reqtype']
                    data = {'errcode': 0}
                    if kind == 'MSGID_GETADDONLIST':
                        list_calls += 1
                        rows = [{'name': name}] if registered and list_calls > 1 else []
                        data['addonlist'] = {'addOnInfoList': rows}
                    elif kind == 'MSGID_GETADDONSERVICESTATUS':
                        data['addonServiceStatus'] = {'infos': {name: False}}
                    elif kind == 'MSGID_INSTALLADDONASYNC' and reject:
                        data = {'errcode': 1107, 'errormsg': 'addon installer is busy'}
                elif path.endswith('/ftp/addon/extract'):
                    data = {'name': name, 'isContainsAddon': False}
                self.reply = Reply({'code': 0, 'data': data})
            def getresponse(self):
                return self.reply
            def close(self):
                pass
        archive = (ROOT/'build-cabinet-evidence/package/JakaMassageExecutor.tar.gz' if name == module.NAME else
                   ROOT/'build-cabinet-evidence/environment-probe/JakaMassageEnvironment.tar.gz')
        args = SimpleNamespace(install=install, host='127.0.0.1', wait_seconds=1, name=name, archive=archive)
        evidence = {'requests': [], 'install_request_attempted': False}
        with patch.object(module.http.client, 'HTTPConnection', Connection), \
                patch.object(module, 'passive_state', return_value={'enabled': enabled, 'errcode': '0x0', 'errmsg': ''}), \
                patch.object(module.time, 'monotonic', side_effect=[1, 2]), \
                patch('builtins.print'):
            try:
                module.run(args, evidence)
                error = None
            except RuntimeError as exc:
                error = str(exc)
        return calls, evidence, error

    def test_default_is_query_only(self):
        calls, evidence, error = self.run_flow()
        self.assertIsNone(error)
        self.assertFalse(evidence['install_request_attempted'])
        self.assertFalse(any('/ftp/' in path or path.endswith('/setting/set-cate-addon') for path, _ in calls))
        self.assertFalse(any(payload and payload.get('reqtype') == 'MSGID_INSTALLADDONASYNC' for _, payload in calls))

    def test_enabled_robot_prevents_upload(self):
        calls, evidence, error = self.run_flow(install=True, enabled=True)
        self.assertIn('Disable the robot', error)
        self.assertFalse(any('/ftp/' in path for path, _ in calls))
        self.assertFalse(evidence['install_request_attempted'])

    def test_nested_controller_error_is_not_success_or_retried(self):
        calls, evidence, error = self.run_flow(install=True, reject=True)
        self.assertIn('addon installer is busy', error)
        self.assertEqual(sum(payload and payload.get('reqtype') == 'MSGID_INSTALLADDONASYNC' or False for _, payload in calls), 1)
        self.assertTrue(evidence['install_request_attempted'])

    def test_receipt_without_registration_stays_unconfirmed(self):
        _, evidence, error = self.run_flow(install=True)
        self.assertIn('Installation not confirmed', error)
        self.assertNotIn('registered_application', evidence)

    def test_registration_is_checked_without_service_start(self):
        calls, evidence, error = self.run_flow(install=True, registered=True)
        self.assertIsNone(error)
        self.assertEqual(evidence['registered_application']['name'], module.NAME)
        self.assertFalse(evidence['final_service_state'])
        self.assertEqual(sum(payload and payload.get('reqtype') == 'MSGID_INSTALLADDONASYNC' or False for _, payload in calls), 1)
        self.assertFalse(any(payload and payload.get('reqtype') == 'MSGID_SETADDONSTAUS' for _, payload in calls))



    def test_missing_portal_is_rejected_before_network_access(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'build-cabinet-evidence') as directory:
            archive = Path(directory)/'missing-portal.tar.gz'
            config = (ROOT/'src/jaka_driver/cabinet/config.ini').read_text()
            config = '\n'.join(line for line in config.splitlines() if not line.startswith('portal ='))
            content = config.encode()
            with tarfile.open(archive, 'w:gz') as stream:
                entry = tarfile.TarInfo(module.NAME+'/'+module.NAME+'_config.ini')
                entry.size = len(content)
                stream.addfile(entry, io.BytesIO(content))
            with patch.object(module.http.client, 'HTTPConnection') as connection:
                with self.assertRaisesRegex(ValueError, 'portal must be present'):
                    module.run(SimpleNamespace(archive=archive, install=True), {'requests': []})
                connection.assert_not_called()

    def test_probe_identity_must_be_selected_explicitly(self):
        archive = ROOT/'build-cabinet-evidence/environment-probe/JakaMassageEnvironment.tar.gz'
        self.assertEqual(module.validate_archive(archive, 'JakaMassageEnvironment'), archive)
        with self.assertRaises(KeyError):
            module.validate_archive(archive)

    def test_probe_install_does_not_target_or_start_executor(self):
        name = 'JakaMassageEnvironment'
        calls, evidence, error = self.run_flow(install=True, registered=True, name=name)
        self.assertIsNone(error)
        self.assertEqual(evidence['registered_application']['name'], name)
        installs = [body for _, body in calls if body and body.get('reqtype') == 'MSGID_INSTALLADDONASYNC']
        self.assertEqual(len(installs), 1)
        self.assertEqual(installs[0]['str'], name+'.tar.gz')
        self.assertFalse(any(body and body.get('reqtype') == 'MSGID_SETADDONSTAUS' for _, body in calls))

    def test_interrupt_preserves_unknown_install_outcome_without_traceback(self):
        def interrupted(args, evidence):
            evidence['install_request_attempted'] = True
            raise KeyboardInterrupt()
        args = SimpleNamespace(wait_seconds=60)
        with patch.object(module.argparse.ArgumentParser, 'parse_args', return_value=args), \
                patch.object(module, 'run', side_effect=interrupted), \
                patch.object(Path, 'write_text') as write, patch('builtins.print'):
            self.assertEqual(module.main(), 130)
        evidence = json.loads(write.call_args.args[0])
        self.assertTrue(evidence['install_request_attempted'])
        self.assertTrue(evidence['interrupted'])
        self.assertFalse(evidence['service_start_requested'])
        self.assertNotIn('registered_application', evidence)


if __name__ == '__main__':
    unittest.main()
