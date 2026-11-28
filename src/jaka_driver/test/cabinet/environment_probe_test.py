import importlib.util
import os
from pathlib import Path
import re
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('environment_probe', ROOT/'scripts/cabinet_environment_probe.py')
probe = importlib.util.module_from_spec(spec)
spec.loader.exec_module(probe)


class EnvironmentProbeTest(unittest.TestCase):
    def test_glibc_and_version_definitions_match_system_tools(self):
        report = probe.collect()
        self.assertFalse(report['sdk_loaded'])
        self.assertFalse(report['network_used'])
        self.assertEqual(report['glibc'], subprocess.check_output(
            ['getconf', 'GNU_LIBC_VERSION'], text=True).strip().split()[-1])
        self.assertTrue(report['libraries'])
        for path, library in report['libraries'].items():
            output = subprocess.check_output(['readelf', '--version-info', path], text=True,
                                             env=dict(os.environ, LC_ALL='C'))
            definitions = output.split('Version definition section', 1)[1].split('Version needs section', 1)[0]
            self.assertEqual(set(library['version_definitions']), set(re.findall(r'Name: (\S+)', definitions)))


if __name__ == '__main__':
    unittest.main()
