"""Changed TCP boundary and asset fingerprints, with no ROS initialization/SDK calls."""
import copy
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_runtime_manifest import PACKAGES, runtime_hashes, source_hashes
from tool_assembly import SOURCE_DESCRIPTION, load_tool_assembly, validate_tcp_configuration


class ToolAssemblyBoundary(unittest.TestCase):
    def test_cabinet_mm_rad_boundary_accepts_current_and_rejects_old_or_invalid(self):
        assembly = load_tool_assembly()
        good = dict(tcp_mm=[0, 0, 60], tcp_rpy_rad=[0, 0, 0])
        validate_tcp_configuration(good, assembly)
        for field, value in [('tcp_mm', [0, 0, 50]), ('tcp_mm', [0, 0, .060]),
                             ('tcp_mm', [0, 0, float('nan')]), ('tcp_mm', [0, 0]),
                             ('tcp_rpy_rad', [0, 0, .001])]:
            actual = copy.deepcopy(good); actual[field] = value
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                validate_tcp_configuration(actual, assembly)

    def test_actual_mesh_and_config_bytes_affect_source_and_installed_fingerprints(self):
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary)
            source = workspace / 'src/massage_description'
            installed = workspace / '.native/free-space-demo-install/massage_description/share/massage_description'
            source.parent.mkdir(parents=True)
            shutil.copytree(SOURCE_DESCRIPTION, source)
            shutil.copytree(SOURCE_DESCRIPTION, installed)
            (workspace / 'scripts').mkdir()
            sdk = workspace / 'stub-sdk'; sdk.write_bytes(b'not executed')
            def prefix(package):
                return str(workspace / '.native/free-space-demo-install' / package)
            # Resolve only fixture prefixes; ldd is replaced, no executable is run.
            with patch('ament_index_python.packages.get_package_prefix', side_effect=prefix), \
                 patch('demo_runtime_manifest.subprocess.check_output', return_value=f'libjakaAPI.so => {sdk} (0x0)\n'):
                for relative in ('meshes/massage_tool/massage_spacer.stl', 'config/tool_assembly.yaml'):
                    before_source, before_runtime = source_hashes(workspace), runtime_hashes(workspace)
                    for base in (source, installed):
                        with (base / relative).open('ab') as stream:
                            stream.write(b'\nchanged fixture byte')
                    after_source, after_runtime = source_hashes(workspace), runtime_hashes(workspace)
                    self.assertNotEqual(before_source[f'src/massage_description/{relative}'],
                                        after_source[f'src/massage_description/{relative}'])
                    self.assertNotEqual(before_runtime[str(installed / relative)],
                                        after_runtime[str(installed / relative)])


if __name__ == '__main__':
    unittest.main()
