import importlib.util
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[2]
class RealTestAuditTest(unittest.TestCase):
    def test_sdk_free_test_is_allowed_and_production_driver_is_rejected(self):
        path=ROOT/'scripts/real-test-audit.py'
        self.assertTrue(path.is_file(),'ELF audit is not implemented')
        spec=importlib.util.spec_from_file_location('real_audit',path);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        module.audit_binary(ROOT/'build-real/jaka_driver/native_cartesian_server_test')
        with self.assertRaises(RuntimeError):module.audit_binary(ROOT/'build-real/jaka_driver/jaka_driver')
if __name__=='__main__':unittest.main()
