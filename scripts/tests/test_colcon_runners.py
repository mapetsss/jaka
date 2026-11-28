"""Exercise test-runner failures with fake tools; never start Docker or ROS."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
FAKE_TOOL = r'''
import json
import os
from pathlib import Path
import subprocess
import sys

name = Path(sys.argv[0]).name
args = sys.argv[1:]
state = Path(os.environ['HARNESS_STATE'])
with (state / 'calls').open('a') as stream:
    stream.write(json.dumps([name, args, os.environ.get('ROS_DOMAIN_ID'),
                             os.environ.get('ROS_LOCALHOST_ONLY')]) + '\n')
if name == 'python3':
    if args and Path(args[0]).name == 'colcon':
        # Native colcon now runs under the activated Python interpreter.
        sys.exit(subprocess.run([sys.executable, *args], check=False).returncode)
    print('83')
    sys.exit(int(os.environ.get('PREFLIGHT_STATUS', '0')))
if name == 'colcon':
    if args[0] == 'list':
        print('massage_bringup\nmassage_mujoco\nmassage_task')
    key = 'COLCON_' + args[0].upper().replace('-', '_') + '_STATUS'
    sys.exit(int(os.environ.get(key, '0')))
if args[0] == 'run':
    cidfile = Path(args[args.index('--cidfile') + 1])
    cidfile.write_text('harness-container')
    (state / 'test_state').write_text(str(cidfile.parent))
    if 'DOCKER_RUN_STATUS' in os.environ:
        sys.exit(int(os.environ['DOCKER_RUN_STATUS']))
    # Run the actual inner shell, substituting only environment loading/tools.
    source_stub = """
source() {
    printf '%s\\n' "$1" >> "$HARNESS_STATE/sources"
    if [[ "$1" == "$FAIL_SOURCE" ]]; then return 2; fi
    return 0
}
"""
    sys.exit(subprocess.run(['bash', '-c', source_stub + args[-1]], check=False).returncode)
if args[0] == 'inspect':
    countfile = state / 'inspect_count'
    count = int(countfile.read_text()) if countfile.exists() else 0
    countfile.write_text(str(count + 1))
    if os.environ.get('INSPECT_GONE_AFTER_FIRST') == '1' and count:
        sys.exit(1)
    sys.exit(0 if os.environ.get('CONTAINER_REMAINS') == '1' else 1)
if args[0] == 'stop':
    sys.exit(int(os.environ.get('STOP_STATUS', '0')))
sys.exit(0)
'''


class ColconRunnerTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='jaka-runner-harness-')
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        scripts = self.root / 'scripts'
        scripts.mkdir()
        for name in ('native-colcon-test.sh', 'docker-colcon-test.sh'):
            source = ROOT / 'scripts' / name
            if name == 'native-colcon-test.sh' or source.is_file():
                shutil.copy2(source, scripts / name)
        (scripts / 'native-env.bash').write_text('# Deliberately no ROS environment.\n')
        tools = self.root / 'bin'
        tools.mkdir()
        for name in ('python3', 'colcon', 'docker'):
            tool = tools / name
            tool.write_text('#!' + sys.executable + '\n' + FAKE_TOOL)
            tool.chmod(0o755)
        self.env = dict(os.environ, PATH=str(tools) + os.pathsep + os.environ['PATH'],
                        HARNESS_STATE=str(self.root), ROS_DOMAIN_ID='66', ROS_LOCALHOST_ONLY='0')

    def run_script(self, name, **environment):
        script = self.root / 'scripts' / (name + '-colcon-test.sh')
        if not script.is_file():
            self.skipTest('Docker runner was retired upstream; native runner remains supported')
        result = subprocess.run(
            ['bash', str(script)],
            env={**self.env, **environment}, text=True, capture_output=True, timeout=15)
        calls = self.root / 'calls'
        self.calls = [json.loads(line) for line in calls.read_text().splitlines()]
        test_state = self.root / 'test_state'
        if test_state.exists():
            self.assertFalse(Path(test_state.read_text()).exists(), result.stderr)
        return result

    def test_native_domain_check_failure_never_runs_colcon(self):
        result = self.run_script('native', PREFLIGHT_STATUS='42')
        self.assertEqual(result.returncode, 42)
        self.assertFalse(any(name == 'colcon' for name, *_ in self.calls))

    def test_docker_domain_check_failure_never_starts_container(self):
        result = self.run_script('docker', PREFLIGHT_STATUS='42')
        self.assertEqual(result.returncode, 42)
        self.assertFalse(any(name == 'docker' and args[0] == 'run'
                             for name, args, *_ in self.calls))

    def test_native_preserves_test_failure_and_scopes_results(self):
        result = self.run_script('native', COLCON_TEST_STATUS='7')
        self.assertEqual(result.returncode, 7)
        colcon = [call for call in self.calls if call[0] == 'colcon']
        wrappers = [call for call in self.calls if call[0] == 'python3' and
                    call[1] and Path(call[1][0]).name == 'colcon']
        self.assertEqual(len(wrappers), 3)
        self.assertEqual({tuple(call[2:]) for call in colcon}, {('83', '1')})
        self.assertEqual([call[1] for call in colcon[1:]], [
            ['test-result', '--verbose', '--test-result-base', 'build/massage_mujoco'],
            ['test-result', '--verbose', '--test-result-base', 'build/massage_bringup']])

    def test_native_result_failure_is_not_success(self):
        self.assertEqual(self.run_script('native', COLCON_TEST_RESULT_STATUS='8').returncode, 8)

    def test_docker_environment_failure_never_runs_colcon(self):
        result = self.run_script('docker', FAIL_SOURCE='/opt/ros/humble/setup.bash')
        self.assertEqual(result.returncode, 2)
        self.assertFalse(any(name == 'colcon' for name, *_ in self.calls))

    def test_docker_loads_overlay_and_scopes_results_to_selected_packages(self):
        result = self.run_script('docker')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.root / 'sources').read_text().splitlines(), [
            '/opt/ros/humble/setup.bash', '/opt/moveit_shutdown_overlay/local_setup.bash',
            'install/local_setup.bash'])
        results = [args[-1] for name, args, *_ in self.calls
                   if name == 'colcon' and args[0] == 'test-result']
        self.assertEqual(results, ['build/massage_bringup', 'build/massage_mujoco',
                                   'build/massage_task'])
        run = next(args for name, args, *_ in self.calls if name == 'docker' and args[0] == 'run')
        for option, value in (('--network', 'none'), ('--ipc', 'private')):
            self.assertEqual(run[run.index(option) + 1], value)
        self.assertIn('--init', run)
        self.assertIn('ROS_DOMAIN_ID=83', run)
        self.assertIn('ROS_LOCALHOST_ONLY=1', run)

    def test_docker_package_selection_failure_stops_before_tests(self):
        result = self.run_script('docker', COLCON_LIST_STATUS='9')
        self.assertEqual(result.returncode, 9)
        self.assertFalse(any(name == 'colcon' and args[0] == 'test'
                             for name, args, *_ in self.calls))

    def test_docker_cleanup_failure_cannot_report_success(self):
        result = self.run_script('docker', CONTAINER_REMAINS='1', STOP_STATUS='1')
        self.assertEqual(result.returncode, 1)
        self.assertIn('harness-container', result.stderr)

    def test_docker_cleanup_preserves_original_failure(self):
        result = self.run_script('docker', DOCKER_RUN_STATUS='17',
                                 CONTAINER_REMAINS='1', STOP_STATUS='1')
        self.assertEqual(result.returncode, 17)

    def test_docker_already_removed_race_is_successful_cleanup(self):
        result = self.run_script('docker', CONTAINER_REMAINS='1', STOP_STATUS='1',
                                 INSPECT_GONE_AFTER_FIRST='1')
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == '__main__':
    unittest.main()
