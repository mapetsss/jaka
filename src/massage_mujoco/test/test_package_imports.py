"""Check the public import boundary in fresh Python processes."""

from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).parents[1]


def run_script(script):
    result = subprocess.run([sys.executable, "-c", script, str(ROOT)],
                            capture_output=True, text=True, timeout=5, check=False)
    assert result.returncode == 0, result.stdout + result.stderr


def test_independent_helpers_import_without_physics_or_ros():
    run_script('''
import sys
sys.path.insert(0, sys.argv[1])
class BlockRuntime:
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'mujoco', 'numpy', 'rclpy'}:
            raise AssertionError('Independent helper imported ' + fullname)
sys.meta_path.insert(0, BlockRuntime())
from massage_mujoco.node_lifecycle import run_ros_node
from massage_mujoco.test_isolation import occupied_domains
assert callable(run_ros_node) and callable(occupied_domains)
''')


def test_existing_public_exports_are_resolved_and_keep_identity():
    run_script('''
import sys
import types
sys.path.insert(0, sys.argv[1])
import massage_mujoco
assert 'massage_mujoco.runtime' not in sys.modules
assert 'massage_mujoco.model' not in sys.modules
expected = {
    'model': ['JOINT_NAMES', 'build_model'],
    'runtime': ['ControlMode', 'MujocoRuntime', 'SimulationState', 'TrajectoryPoint'],
}
for module_name, names in expected.items():
    module = types.ModuleType('massage_mujoco.' + module_name)
    for name in names:
        setattr(module, name, object())
    sys.modules[module.__name__] = module
    for name in names:
        assert name in massage_mujoco.__all__ and name in dir(massage_mujoco)
        assert getattr(massage_mujoco, name) is getattr(module, name)
        assert getattr(massage_mujoco, name) is getattr(module, name)
try:
    massage_mujoco.unrecognized_export
except AttributeError:
    pass
else:
    raise AssertionError('Unknown export did not raise AttributeError')
''')
