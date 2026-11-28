"""Pure B0 tooling checks. No ROS discovery, nodes, SDK or hardware calls."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def tool(name):
    path = ROOT / 'scripts' / 'refactor' / (name + '.py')
    assert path.is_file(), f'{name} tool is not implemented'
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_failed_child_is_not_pass(tmp_path):
    runner = tool('run_checks')
    result = runner.run_child([sys.executable, '-c', 'raise SystemExit(7)'], tmp_path, os.environ.copy())
    assert result['returncode'] == 7
    assert result['pid'] > 0 and result['start_ticks'] > 0
    assert result['owned_process_alive_after'] is False
    assert runner.exit_status([result]) == 1


def test_existing_domain_rejected(tmp_path, monkeypatch):
    runner = tool('run_checks')
    marker = tmp_path / 'started'
    monkeypatch.setenv('JAKA_TEST_DOMAIN_ID', '66')
    result = runner.run_child([sys.executable, '-c', f'open({str(marker)!r}, "w").close()'], tmp_path, os.environ.copy(), ros=True)
    assert result['returncode'] is None
    assert result['status'] == 'inconclusive'
    assert not marker.exists()
    assert runner.exit_status([result]) == 2


def test_noise_is_inconclusive():
    bench = tool('compare_hotspots')
    # Deterministic paired ratios straddle the 5% threshold.
    result = bench.assess([100] * 30, [90, 120] * 15)
    assert result['status'] == 'inconclusive'
    assert result['exit_code'] == 2
    assert result['median_ratio_ci95'][0] < 1.05 < result['median_ratio_ci95'][1]


def test_stable_and_regressed_samples():
    bench = tool('compare_hotspots')
    assert bench.assess([100] * 30, [100] * 30)['exit_code'] == 0
    assert bench.assess([100] * 30, [106] * 30)['exit_code'] == 1
    assert bench.assess([100] * 30, [100] * 29)['exit_code'] == 2
    assert bench.assess([100] * 30, [100] * 30, abnormal_load=True)['exit_code'] == 2


def test_vendor_excluded_conversion_included(tmp_path):
    inventory = tool('inventory')
    for path in ['src/jaka_driver/include/Eigen/Core', 'src/jaka_driver/include/jaka_driver/JAKAZuRobot.h',
                 'src/jaka_driver/include/jaka_driver/conversion.h', 'src/massage_bringup/config/press.yaml',
                 'scripts/run.py']:
        target = tmp_path / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text('fixture\n')
    rows = {row['path']: row for row in inventory.collect(tmp_path)}
    assert rows['src/jaka_driver/include/Eigen/Core']['disposition'] == 'excluded'
    assert rows['src/jaka_driver/include/jaka_driver/JAKAZuRobot.h']['disposition'] == 'excluded'
    for path in ['src/jaka_driver/include/jaka_driver/conversion.h', 'src/massage_bringup/config/press.yaml', 'scripts/run.py']:
        assert rows[path]['disposition'] == 'unreviewed'
        assert len(rows[path]['sha256']) == 64
        assert rows[path]['reason'] and rows[path]['task'] == 'B1'


def test_inventory_ignores_artifacts_and_external_symlinks(tmp_path):
    inventory = tool('inventory')
    (tmp_path / 'build').mkdir()
    (tmp_path / 'build/a').write_text('ignored')
    (tmp_path / 'scripts').mkdir()
    (tmp_path / 'scripts/link').symlink_to('/etc/passwd')
    rows = inventory.collect(tmp_path)
    assert not any(row['path'] == 'build/a' for row in rows)
    assert rows[0]['sha256'] is None
    assert rows[0]['disposition'] == 'excluded'


def test_empty_ctest_is_inconclusive():
    runner = tool('run_checks')
    assert runner.select_tests({'tests': []}, 'anything', {}) == []


def test_unreviewed_ctest_is_rejected():
    import pytest
    runner = tool('run_checks')
    with pytest.raises(ValueError):
        runner.select_tests({'tests': [{'name': 'sdk_login_demo'}]}, '.*', {})
    chosen = runner.select_tests({'tests': [{'name': 'safe_test'}]}, '^safe_test$', {'safe_test': 'external'})
    assert chosen == [('safe_test', 'external')]


def test_serial_isolated_build_command(tmp_path):
    runner = tool('run_checks')
    argv = runner.build_command('/python3.10', '/colcon', tmp_path, ['massage_task'])
    assert argv[:3] == ['/python3.10', '/colcon', '--log-base']
    assert argv[argv.index('--executor') + 1] == 'sequential'
    assert argv[argv.index('--parallel-workers') + 1] == '1'
    assert '-DCMAKE_BUILD_TYPE=Release' in argv and '-DBUILD_TESTING=ON' in argv
    assert argv[argv.index('--build-base') + 1] == str(tmp_path / 'build')
    assert argv[argv.index('--install-base') + 1] == str(tmp_path / 'install')


def test_missing_benchmark_is_not_pass(tmp_path):
    tool('compare_hotspots')
    output = tmp_path / 'result.json'
    result = subprocess.run([sys.executable, str(ROOT / 'scripts/refactor/compare_hotspots.py'), '--baseline', str(tmp_path / 'base'), '--candidate', str(tmp_path / 'candidate'), '--case', 'servo_cleanup', '--warmup', '3', '--samples', '30', '--output', str(output)], capture_output=True, text=True)
    assert result.returncode == 2
    assert json.loads(output.read_text())['status'] == 'inconclusive'


def bench_fixture(tmp_path, candidate_counter=0, candidate_trace='ok', fail=False):
    for side in ['base', 'candidate']:
        directory = tmp_path / side
        directory.mkdir()
        (directory / 'input.json').write_text('{"events": [1, 2]}')
        (directory / 'compiler').write_text('fixture compiler receipt')
        (directory / 'build_receipt.json').write_text(json.dumps({'compiler': 'compiler', 'compiler_version': 'fixture-1', 'flags': ['-O3'], 'test_only': True}))
        count = candidate_counter if side == 'candidate' else 0
        trace = candidate_trace if side == 'candidate' else 'ok'
        (directory / 'bench.py').write_text('import argparse,json\np=argparse.ArgumentParser()\np.add_argument("--case");p.add_argument("--input");p.add_argument("--output")\na=p.parse_args()\n' + ('raise SystemExit(9)\n' if fail else '') + f'json.dump({{"elapsed_ns":100,"allocations":{count},"sdk_calls":0,"threads":1,"locks":0,"send_intervals_ns":[],"trace":{trace!r},"not_applicable":{{"send_intervals_ns":"no sends"}}}},open(a.output,"w"))\n')
    manifest = tmp_path / 'hotspots.json'
    manifest.write_text(json.dumps({'cases': {'fixture': {'entry': ['{python}', 'bench.py'], 'input': 'input.json', 'build_receipt': 'build_receipt.json', 'isolation': 'pure'}}}))
    return prepare_fixture_contracts(tmp_path, manifest)


def test_benchmark_preserves_failures_and_raw_pairs(tmp_path):
    bench = tool('compare_hotspots')
    manifest = bench_fixture(tmp_path, fail=True)
    result = bench.compare(tmp_path / 'base', tmp_path / 'candidate', 'fixture', manifest, tmp_path / 'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 1
    assert result['runs'][0]['returncode'] == 9
    assert len(result['runs']) == 1  # Never retry until pass.


def test_benchmark_counts_and_trace_gate(tmp_path):
    bench = tool('compare_hotspots')
    manifest = bench_fixture(tmp_path, candidate_counter=1)
    result = bench.compare(tmp_path / 'base', tmp_path / 'candidate', 'fixture', manifest, tmp_path / 'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 1
    assert 'allocations' in result['reason']
    assert len(result['runs']) == 66
    assert [r['side'] for r in result['runs'][:4]] == ['baseline', 'candidate', 'baseline', 'candidate']
    assert len(result['input_sha256']) == 64
    assert result['runs'][0]['started_ns'] > 0
    assert result['runs'][0]['load_per_cpu'] == 0


def test_benchmark_trace_difference_fails(tmp_path):
    bench = tool('compare_hotspots')
    manifest = bench_fixture(tmp_path, candidate_trace='reordered')
    result = bench.compare(tmp_path / 'base', tmp_path / 'candidate', 'fixture', manifest, tmp_path / 'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 1
    assert result['reason'] == 'Behavior trace differs'


def test_null_metrics_need_applicability_reason():
    import pytest
    bench = tool('compare_hotspots')
    sample = {'elapsed_ns': 100, 'allocations': None, 'sdk_calls': 0, 'threads': 1, 'locks': 0, 'send_intervals_ns': [], 'trace': []}
    with pytest.raises(ValueError, match='not_applicable'):
        bench.validate_sample(sample)
    sample['not_applicable'] = {'allocations': 'Python allocation counter unavailable'}
    bench.validate_sample(sample)


def test_self_isolation_never_inherits_outer_domain(monkeypatch):
    runner = tool('run_checks')
    env = dict(os.environ, ROS_DOMAIN_ID='66', JAKA_TEST_DOMAIN_ID='0')
    import pytest
    with pytest.raises(RuntimeError):
        runner.isolated_environment(env, 'self')
    env.pop('JAKA_TEST_DOMAIN_ID')
    prepared = runner.isolated_environment(env, 'self')
    assert 'ROS_DOMAIN_ID' not in prepared
    assert prepared['ROS_LOCALHOST_ONLY'] == '1'


def test_check_report_is_never_overwritten(tmp_path):
    runner = tool('run_checks')
    existing = tmp_path / 'checks.json'
    existing.write_text('{"status":"fail","returncode":7}\n')
    result = subprocess.run([sys.executable, runner.__file__, '--evidence', str(tmp_path), '--packages', 'massage_task', '--ctest', 'safe_test'], capture_output=True, text=True)
    assert result.returncode == 2
    assert json.loads(existing.read_text()) == {'status': 'fail', 'returncode': 7}


def test_child_descendants_are_reported_and_cleaned(tmp_path):
    import signal
    runner = tool('run_checks')
    code = 'import subprocess,sys; p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(30)"]);print(p.pid,flush=True)'
    result = runner.run_child([sys.executable, '-c', code], tmp_path, os.environ.copy())
    descendant = int((tmp_path / 'stdout.log').read_text().strip())
    try:
        stat = Path(f'/proc/{descendant}/stat')
        assert not stat.exists() or stat.read_text().rsplit(')', 1)[1].split()[0] == 'Z'
        assert result['status'] == 'fail'  # A child leaking its worker is not pass.
        assert result['descendants_cleanup'][0]['pid'] == descendant
        assert result['descendants_cleanup'][0]['start_ticks'] > 0
    finally:
        if Path(f'/proc/{descendant}').exists():
            os.kill(descendant, signal.SIGKILL)


def test_ros_benchmark_occupied_domain_never_starts_child(tmp_path, monkeypatch):
    bench = tool('compare_hotspots')
    manifest = bench_fixture(tmp_path)
    content = json.loads(manifest.read_text())
    content['cases']['fixture']['isolation'] = 'external'
    manifest.write_text(json.dumps(content))
    monkeypatch.setenv('JAKA_TEST_DOMAIN_ID', '66')
    result = bench.compare(tmp_path / 'base', tmp_path / 'candidate', 'fixture', manifest, tmp_path / 'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 2
    assert len(result['runs']) == 1
    assert result['runs'][0]['process_receipt']['pid'] is None
    assert not (tmp_path / 'raw/00-baseline.json').exists()


def test_environment_receipt_does_not_log_unrelated_secrets(tmp_path, monkeypatch):
    import hashlib
    runner = tool('run_checks')
    setup = tmp_path / 'setup.bash'
    setup.write_text('export AMENT_PREFIX_PATH=/fixture\n')
    config = {'python': sys.executable, 'pytest_python': sys.executable, 'colcon': '/bin/true',
              'setup_files': [str(setup)], 'prefixes': {},
              'file_sha256': {path: hashlib.sha256(Path(path).read_bytes()).hexdigest() for path in [sys.executable, '/bin/true', str(setup)]}}
    receipt = tmp_path / 'environment.json'
    receipt.write_text(json.dumps(config))
    monkeypatch.setenv('B0_TEST_PRIVATE_VALUE', 'must-never-be-logged')
    _, prepared = runner.environment(receipt, tmp_path / 'evidence')
    assert prepared['AMENT_PREFIX_PATH'] == '/fixture'
    assert 'must-never-be-logged' not in (tmp_path / 'evidence/environment/stdout.log').read_text()


def prepare_fixture_contracts(tmp_path, manifest):
    """Independent fixture contract; never supplied by the benchmark's output."""
    import hashlib
    data = json.loads(manifest.read_text())
    contract = {'review': {'status': 'approved', 'reviewer': 'test-fixture-independent-contract'},
                'metrics': {name: {'applicable': True, 'reason': 'Fixture counts this operation'} for name in ['allocations', 'sdk_calls', 'threads', 'locks']}}
    data['cases']['fixture']['metric_contract'] = contract
    manifest.write_text(json.dumps(data))
    setup = tmp_path / 'deps.bash'
    setup.write_text('export PATH=/usr/bin:/bin\n')
    env = {'python': sys.executable, 'pytest_python': sys.executable, 'colcon': '/bin/true',
           'setup_files': [str(setup)], 'prefixes': {},
           'file_sha256': {p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in [sys.executable, '/bin/true', str(setup)]}}
    env_path = tmp_path / 'external-environment.json'
    env_path.write_text(json.dumps(env))
    for name in ['base', 'candidate']:
        side = tmp_path / name
        (side / 'implementation.py').write_text('VALUE="snapshot"\n')
        runtime = {'environment_receipt': str(env_path), 'environment_sha256': hashlib.sha256(env_path.read_bytes()).hexdigest(),
                   'application_prefixes': {'PYTHONPATH': ['.']},
                   'application_artifacts': {'implementation.py': hashlib.sha256((side / 'implementation.py').read_bytes()).hexdigest()}}
        (side / 'runtime.json').write_text(json.dumps(runtime))
    data['cases']['fixture']['runtime_receipt'] = 'runtime.json'
    manifest.write_text(json.dumps(data))
    return manifest


def reviewed_fixture(tmp_path):
    return bench_fixture(tmp_path)


def null_benchmark_metrics(tmp_path, metrics):
    for name in ['base', 'candidate']:
        entry = tmp_path / name / 'bench.py'
        s = entry.read_text()
        for metric in metrics:
            s = s.replace(f'"{metric}":0', f'"{metric}":None').replace(f'"{metric}": 0', f'"{metric}": None')
        s = s.replace('"send_intervals_ns":"no sends"', '"send_intervals_ns":"no sends", "allocations":"counter unavailable", "sdk_calls":"not instrumented"')
        s = s.replace("'send_intervals_ns': 'no sends'", "'send_intervals_ns': 'no sends', 'allocations':'counter unavailable','sdk_calls':'not instrumented'")
        entry.write_text(s)


def test_i1_required_null_is_inconclusive(tmp_path):
    bench = tool('compare_hotspots')
    manifest = reviewed_fixture(tmp_path)
    null_benchmark_metrics(tmp_path, ['allocations', 'sdk_calls'])
    result = bench.compare(tmp_path/'base', tmp_path/'candidate', 'fixture', manifest, tmp_path/'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 2
    assert 'required' in result['reason'].lower()


def test_i1_reviewed_inapplicable_null_is_allowed(tmp_path):
    bench = tool('compare_hotspots')
    manifest = reviewed_fixture(tmp_path)
    data = json.loads(manifest.read_text())
    data['cases']['fixture']['metric_contract']['metrics']['sdk_calls'] = {'applicable': False, 'reason': 'Pure integer arithmetic has no SDK boundary'}
    manifest.write_text(json.dumps(data))
    null_benchmark_metrics(tmp_path, ['sdk_calls'])
    result = bench.compare(tmp_path/'base', tmp_path/'candidate', 'fixture', manifest, tmp_path/'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 0


import pytest


@pytest.mark.parametrize('times_out', [False, True])
def test_i2_new_session_descendant_is_owned_and_cleaned(tmp_path, times_out):
    import signal
    runner = tool('run_checks')
    worker = 'import time;time.sleep(30)'
    code = f'import subprocess,sys,time; p=subprocess.Popen([sys.executable,"-c",{worker!r}],start_new_session=True); print(p.pid,flush=True);' + ('time.sleep(30)' if times_out else '')
    result = runner.run_child([sys.executable, '-c', code], tmp_path, os.environ.copy(), timeout=.2 if times_out else 5)
    pid = int((tmp_path/'stdout.log').read_text())
    identity = runner.start_ticks(pid)
    try:
        stat = Path(f'/proc/{pid}/stat')
        assert not stat.exists() or stat.read_text().rsplit(')', 1)[1].split()[0] == 'Z'
        assert result['status'] != 'pass'
        assert any(item['pid'] == pid and item['start_ticks'] > 0 for item in result['descendants_cleanup'])
        assert result['owned_process_alive_after'] is False
    finally:
        if identity is not None and runner.start_ticks(pid) == identity:
            os.kill(pid, signal.SIGKILL)


def test_i3_caller_overlay_cannot_replace_snapshot_import(tmp_path, monkeypatch):
    bench = tool('compare_hotspots')
    manifest = reviewed_fixture(tmp_path)
    overlay = tmp_path/'unrelated-overlay'
    overlay.mkdir()
    (overlay/'implementation.py').write_text('raise RuntimeError("caller overlay leaked")\n')
    monkeypatch.setenv('PYTHONPATH', str(overlay))
    monkeypatch.setenv('LD_LIBRARY_PATH', str(overlay))
    data = json.loads(manifest.read_text())
    data['cases']['fixture']['entry'] = ['{python}', 'bin/bench.py']
    manifest.write_text(json.dumps(data))
    import hashlib
    for name in ['base', 'candidate']:
        side = tmp_path/name
        (side/'bin').mkdir()
        (side/'app').mkdir()
        entry = side/'bench.py'
        entry.write_text(entry.read_text().replace('import argparse,json', 'import argparse,json,os; from implementation import VALUE; assert VALUE=="snapshot"; assert "unrelated-overlay" not in os.environ.get("LD_LIBRARY_PATH", "")'))
        entry.rename(side/'bin/bench.py')
        (side/'implementation.py').rename(side/'app/implementation.py')
        receipt = json.loads((side/'runtime.json').read_text())
        receipt['application_prefixes'] = {'PYTHONPATH': ['app']}
        receipt['application_artifacts'] = {'app/implementation.py': hashlib.sha256((side/'app/implementation.py').read_bytes()).hexdigest()}
        (side/'runtime.json').write_text(json.dumps(receipt))
    result = bench.compare(tmp_path/'base', tmp_path/'candidate', 'fixture', manifest, tmp_path/'raw', 3, 30, load_reader=lambda: 0)
    assert result['exit_code'] == 0
    assert result['runtime_receipts']['baseline']['environment_sha256'] == result['runtime_receipts']['candidate']['environment_sha256']


def test_i4_both_cmake_python_discoveries_are_pinned(tmp_path):
    runner = tool('run_checks')
    command = runner.build_command('/recorded/python3.10', '/colcon', tmp_path, ['massage_task'])
    assert '-DPython3_EXECUTABLE=/recorded/python3.10' in command
    assert '-DPYTHON_EXECUTABLE=/recorded/python3.10' in command


def test_i5_skipped_ctest_is_inconclusive(tmp_path):
    runner = tool('run_checks')
    (tmp_path/'CTestTestfile.cmake').write_text('add_test(safe_test "/usr/bin/true")\nset_tests_properties(safe_test PROPERTIES SKIP_RETURN_CODE 0)\n')
    result = runner.run_ctest(tmp_path, 'safe_test', 'pure', tmp_path/'evidence', os.environ.copy(), 10)
    assert result['returncode'] == 0
    assert result['status'] == 'inconclusive'
    assert result['executed_cases'] == 0


def test_i5_zero_gtest_cases_is_inconclusive(tmp_path):
    runner = tool('run_checks')
    xml = tmp_path/'result.xml'
    (tmp_path/'test.py').write_text(f'from pathlib import Path; Path({str(xml)!r}).write_text(\'<testsuites tests="0" failures="0" errors="0"/>\')\n')
    (tmp_path/'CTestTestfile.cmake').write_text(f'add_test(safe_test "{sys.executable}" "{tmp_path / "test.py"}")\n')
    result = runner.run_ctest(tmp_path, 'safe_test', 'pure', tmp_path/'evidence', os.environ.copy(), 10, framework_xml=xml)
    assert result['returncode'] == 0
    assert result['status'] == 'inconclusive'
    assert result['executed_cases'] == 0


def test_i6_two_runs_reuse_build_and_preserve_failure(tmp_path, monkeypatch):
    runner = tool('run_checks')
    (tmp_path/'environment.json').write_text('{}')
    (tmp_path/'check_adapters.json').write_text('{"ctest":{}}')
    commands=[]
    monkeypatch.setattr(runner, 'environment', lambda *args: ({'python':'/python3.10','colcon':'/colcon'}, {}))
    def fail_build(command, evidence, env, **kwargs):
        commands.append(command)
        return {'status':'fail','returncode':7}
    monkeypatch.setattr(runner, 'run_child', fail_build)
    monkeypatch.setattr(sys, 'argv', ['run_checks.py','--evidence',str(tmp_path),'--packages','massage_task','--ctest','safe_test'])
    assert runner.main() == 1
    first = next((tmp_path/'runs').glob('*/checks.json'))
    original = first.read_bytes()
    assert runner.main() == 1
    runs = list((tmp_path/'runs').glob('*/checks.json'))
    assert len(runs) == 2
    assert first.read_bytes() == original
    assert commands[0][commands[0].index('--build-base')+1] == str(tmp_path/'build')
    assert commands[0][commands[0].index('--install-base')+1] == str(tmp_path/'install')
    assert commands[0][commands[0].index('--build-base')+1] == commands[1][commands[1].index('--build-base')+1]


def test_i2_supervisor_does_not_signal_unrelated_process(tmp_path):
    runner = tool('run_checks')
    unrelated = subprocess.Popen([sys.executable, '-c', 'import time;time.sleep(30)'], start_new_session=True)
    identity = runner.start_ticks(unrelated.pid)
    try:
        result = runner.run_child([sys.executable, '-c', 'pass'], tmp_path, os.environ.copy())
        assert result['status'] == 'pass'
        assert unrelated.poll() is None
        assert runner.start_ticks(unrelated.pid) == identity
        assert all(item['pid'] != unrelated.pid for item in result['tracked_identities'])
    finally:
        if identity is not None and runner.start_ticks(unrelated.pid) == identity:
            unrelated.terminate()
            unrelated.wait(timeout=3)


def test_i5_real_executed_case_is_accepted(tmp_path):
    runner = tool('run_checks')
    (tmp_path/'CTestTestfile.cmake').write_text('add_test(safe_test "/usr/bin/true")\n')
    result = runner.run_ctest(tmp_path, 'safe_test', 'pure', tmp_path/'evidence', os.environ.copy(), 10)
    assert result['returncode'] == 0
    assert result['status'] == 'pass'
    assert result['executed_cases'] == 1


@pytest.mark.parametrize('foreign_logging', [False, True])
def test_i7_child_gets_own_writable_ros_log_directory(tmp_path, foreign_logging):
    runner = tool('run_checks')
    foreign = tmp_path / 'caller-owned'
    foreign.mkdir()
    caller_home = tmp_path / 'caller-home'
    caller_home.mkdir()
    env = {'PATH': '/usr/bin:/bin', 'HOME': str(caller_home)}
    if foreign_logging:
        env['ROS_LOG_DIR'] = str(foreign)
    code = ('import json,os;from pathlib import Path;'
            'p=Path(os.environ["ROS_LOG_DIR"]);'
            'assert p.is_absolute() and p.is_dir();'
            'assert "HOME" not in os.environ;'
            '(p/"fixture.log").write_text("owned child log\\n");'
            'print(json.dumps({"ros_log_dir":str(p)}))')
    receipt = runner.run_child([sys.executable, '-c', code], tmp_path / 'child', env)
    assert receipt['status'] == 'pass'
    log_dir = Path(receipt['ros_log_dir'])
    assert log_dir.is_relative_to((tmp_path / 'child').resolve())
    assert (log_dir / 'fixture.log').read_text() == 'owned child log\n'
    assert not list(foreign.iterdir())
    assert not list(caller_home.iterdir())
    assert json.loads((tmp_path / 'child/stdout.log').read_text())['ros_log_dir'] == str(log_dir)


def test_i7_independent_children_have_distinct_logging_directories(tmp_path):
    runner = tool('run_checks')
    code = 'import os;from pathlib import Path;p=Path(os.environ["ROS_LOG_DIR"]);(p/"child.log").write_text("owned")'
    first = runner.run_child([sys.executable, '-c', code], tmp_path / 'first', {})
    second = runner.run_child([sys.executable, '-c', code], tmp_path / 'second', {})
    assert first['status'] == second['status'] == 'pass'
    assert first['ros_log_dir'] != second['ros_log_dir']
    assert Path(first['ros_log_dir']).parent == (tmp_path / 'first').resolve()
    assert Path(second['ros_log_dir']).parent == (tmp_path / 'second').resolve()


def test_i8_ament_pytest_junit_alias_is_parsed(tmp_path):
    runner = tool('run_checks')
    xml = tmp_path / 'model.xunit.xml'
    registration = {'command': ['/usr/bin/python3', '-u', '/opt/ros/humble/share/ament_cmake_test/cmake/run_test.py',
                                str(xml), '--command', '/usr/bin/python3', '-m', 'pytest', 'test_model.py',
                                '--junit-xml=' + str(xml), '--junit-prefix=massage_description']}
    assert runner.framework_result(registration) == xml


@pytest.mark.parametrize('inner_skipped', [False, True])
def test_i8_ament_alias_uses_inner_execution_counts(tmp_path, inner_skipped):
    runner = tool('run_checks')
    xml = tmp_path / 'model.xunit.xml'
    skipped = '<skipped/>' if inner_skipped else ''
    contents = ('<testsuites><testsuite tests="2" failures="0" errors="0">'
                '<testcase name="one">' + skipped + '</testcase>'
                '<testcase name="two">' + skipped + '</testcase>'
                '</testsuite></testsuites>')
    writer = tmp_path / 'framework.py'
    writer.write_text('import sys\nfrom pathlib import Path\n'
                      'xml=Path(sys.argv[1].split("=",1)[1])\n'
                      f'xml.write_text({contents!r})\n')
    registration = {'command': [sys.executable, str(writer), '--junit-xml=' + str(xml)]}
    (tmp_path / 'CTestTestfile.cmake').write_text(
        f'add_test(safe_test "{sys.executable}" "{writer}" "--junit-xml={xml}")\n')
    result = runner.run_ctest(tmp_path, 'safe_test', 'pure', tmp_path / 'evidence', os.environ.copy(), 10,
                              framework_xml=runner.framework_result(registration))
    assert result['returncode'] == 0
    if inner_skipped:
        assert result['status'] == 'inconclusive'
        assert result['executed_cases'] == 0
        assert runner.exit_status([result]) == 2
    else:
        assert result['status'] == 'pass'
        assert result['executed_cases'] == 2
        assert runner.exit_status([result]) == 0
    assert (tmp_path / 'evidence/framework.xml').read_text() == contents


def test_linked_missing_mode_cannot_be_an_aggregate(tmp_path):
    bench = tool('compare_hotspots')
    with pytest.raises(ValueError, match='three modes'):
        bench.linked_contract.assemble_linked_sample([], {}, {}, tmp_path, {}, set(), bench.validate_sample)


# R2 linked apparatus tests below use files and fake supervised children only.
# No genuine application module is imported or executed by these fixtures.
def linked_fixture(tmp_path, monkeypatch, stage='formal', alter=None, process_alter=None):
    import copy
    from types import SimpleNamespace
    bench = tool('compare_hotspots')
    raw = tmp_path/'raw'
    context_path = tmp_path/'context.json'
    compiler = tmp_path/'compiler'; compiler.write_text('mock compiler, never executed')
    interpreter = tmp_path/'python3.10'; interpreter.write_text('mock interpreter, never executed')
    binaries = {}
    for package in ('numpy','mujoco','memray'):
        path = tmp_path/(package+'.so'); path.write_text('mock '+package)
        binaries[package] = {str(path):bench.sha(path)}
    env_path = tmp_path/'environment.json'
    env_data = {'python':str(interpreter),'prefixes':{},
                'file_sha256':{str(interpreter):bench.sha(interpreter),**{p:h for group in binaries.values() for p,h in group.items()}}}
    env_path.write_text(json.dumps(env_data))
    contract = {'review':{'status':'approved','reviewer':'mock fixture only'},
        'metrics':{name:{'applicable':name!='sdk_calls','reason':'mock pure SDK N/A' if name=='sdk_calls' else 'mock applicable'} for name in bench.METRICS}}
    case = {'entry':['{python}','bench.py'],'input':'input.json','build_receipt':'build.json',
            'runtime_receipt':'runtime.json','isolation':'pure','metric_contract':contract,
            'measurement_modes':list(bench.linked_contract.MODES),'mode_schema_version':2,'apparatus_version':bench.linked_contract.APPARATUS_VERSION,
            'region':bench.linked_contract.REGION,'gc_policy':bench.linked_contract.GC_POLICY,
            'shared_contract':'scripts/refactor/linked_contract.py',
            'metric_modes':{'elapsed_ns':bench.linked_contract.MODES[0],'allocations':bench.linked_contract.MODES[1],
                'threads':bench.linked_contract.MODES[2],'locks':bench.linked_contract.MODES[2],'send_intervals_ns':bench.linked_contract.MODES[2]}}
    manifest = tmp_path/'manifest.json'; manifest.write_text(json.dumps({'cases':{'fixture':case}}))
    app_sources = {
        'massage_mujoco.ros_node':('src/massage_mujoco/massage_mujoco/ros_node.py',
            'class Node:\n    def _advance(self): return None\n'),
        'massage_mujoco.runtime':('src/massage_mujoco/massage_mujoco/runtime.py',
            'class Runtime:\n    def step(self): return None\n    def state(self): return None\n'
            '    def set_trajectory_target(self): return None\n    def set_target(self): return None\n'
            '    def hold_current_position(self): return None\n')}
    for side in ('baseline','candidate'):
        root=tmp_path/side; root.mkdir()
        def put(relative, text):
            path=root/relative;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(text);return path
        put('bench.py','# mock adapter never executed\n')
        for file in ('linked_contract.py','compare_hotspots.py'):
            put('scripts/refactor/'+file,(ROOT/'scripts/refactor'/file).read_text())
        put('input.json',(ROOT/'scripts/refactor/inputs/mujoco_session.json').read_text())
        put('build.json',json.dumps({'compiler':str(compiler),'compiler_version':'mock-1','flags':['-O3'],'test_only':True}))
        for name,(relative,source) in app_sources.items():
            put(relative,source+('# candidate reviewed R2 delta\n' if side=='candidate' else ''))
        if side=='candidate':
            for relative in bench.linked_contract.R2_PRODUCTION_FILES[2:]:put(relative,'# mock R2 helper\n')
        put('src/massage_mujoco/config/mujoco.yaml','mockconfig')
        shares={name:'install/share/'+name for name in bench.linked_contract.MODEL_PACKAGES}
        for name,relative in shares.items():
            put(relative+'/package.xml','<package/>')
        for relative in ('install/share/massage_description/jaka_s5_controller.urdf',
                         'install/share/massage_description/body.stl','install/share/massage_description/robot.xacro',
                         'install/share/massage_description/generator.py','install/share/massage_description/initial_positions.yaml',
                         'install/share/massage_mujoco/mujoco.yaml','install/share/jaka_s5_moveit_config/jaka_s5_massage.srdf'):
            put(relative,'same mock asset')
        assets={str(path.relative_to(root)):bench.sha(path) for path in root.rglob('*') if path.is_file() and (path.is_relative_to(root/'install') or path.suffix=='.yaml')}
        roots={name:str(root/relative) for name,relative in shares.items()}
        xml='<robot mesh="'+roots['massage_description']+'/body.stl"/>'
        model={'files':assets,'shares':shares,'closure_digest':bench.linked_contract.digest(assets),
               'generated_controller_urdf':'install/share/massage_description/jaka_s5_controller.urdf',
               'generator_sources':['install/share/massage_description/generator.py'],
               'expanded_xml':{'raw_sha256':__import__('hashlib').sha256(xml.encode()).hexdigest(),
                   'canonical_sha256':__import__('hashlib').sha256(bench.linked_contract.canonical_model_xml(xml,roots).encode()).hexdigest()}}
        put('model.json',json.dumps(model))
        sources={str(path.relative_to(root)):bench.sha(path) for path in (root/'src').rglob('*.py')}
        put('source.json',json.dumps({'files':sources,'effective_source_digest':bench.linked_contract.digest(sources),'checkpoint':'mock-'+side}))
        installed_modules={}
        for name,(relative,_) in app_sources.items():
            installed='install/lib/python3.10/site-packages/'+name.replace('.','/')+'.py'
            put(installed,(root/relative).read_text());installed_modules[name]=installed
        artifacts={str(path.relative_to(root)):bench.sha(path) for parent in (root/'src',root/'install/lib') for path in parent.rglob('*.py')}
        receipt={'environment_receipt':str(env_path),'environment_sha256':bench.sha(env_path),
                 'application_artifacts':artifacts,'application_prefixes':{},
                 'application_modules':installed_modules,
                 'application_module_sources':{name:{'kind':'source','source_path':relative,'source_sha256':sources[relative]} for name,(relative,_) in app_sources.items()},
                 'source_manifest':{'path':'source.json','sha256':bench.sha(root/'source.json')},
                 'model_assets':{'path':'model.json','sha256':bench.sha(root/'model.json')},
                 'dependency_binaries':binaries,'run_context':{'path':str(context_path),'invocation_id':'mock-unique-invocation'}}
        put('runtime.json',json.dumps(receipt))
    original_pair=tmp_path/'source-pair-original.json';original_pair.write_text('{"mock":"immutable original source pair"}')
    pair=tmp_path/'source-pair.json'
    pair.write_text(json.dumps({'schema_version':1,'origin':{'path':str(original_pair),'sha256':bench.sha(original_pair)},'sides':{side:{
        'source_checkpoint':json.loads((tmp_path/side/'source.json').read_text())['checkpoint'],
        'effective_source_digest':json.loads((tmp_path/side/'source.json').read_text())['effective_source_digest'],
        'source_manifest_sha256':bench.sha(tmp_path/side/'source.json')} for side in ('baseline','candidate')}}))
    calls=[]
    class FakeRunner:
        @staticmethod
        def environment(path,evidence):
            assert path==env_path
            return env_data,{}
        @staticmethod
        def run_child(command,evidence,env,**kwargs):
            assert kwargs=={'mode':'pure','cwd':str(tmp_path/command[command.index('--side')+1]),'timeout':60}
            args={command[i]:command[i+1] for i in range(2,len(command),2)}
            side=args['--side'];pair_number=int(args['--pair']);mode=args['--mode']
            calls.append((pair_number,side,mode))
            output=Path(args['--output']);evidence.mkdir(parents=True)
            current_context=dict(context,data=json.loads(context_path.read_text()),sha256=bench.sha(context_path),
                                 source_pair_sha256=bench.sha(pair))
            current_runtime=bench.runtime(tmp_path/side,case,runner,tmp_path/'unused')[0]
            current_snapshot=bench.snapshot(tmp_path/side,case,str(interpreter))
            expected=bench.linked_contract.expected_mode(current_context,side,pair_number,mode,current_snapshot,current_runtime)
            artifact=fake_mode_artifact(bench,expected,output)
            if alter:alter(artifact,pair_number,side,mode)
            output.write_text(json.dumps(artifact))
            process={'status':'pass','returncode':0,'owned_process_alive_after':False,'remaining_descendants':[]}
            if process_alter:process_alter(process,pair_number,side,mode)
            (evidence/'receipt.json').write_text(json.dumps(process))
            return process
    runner=FakeRunner()
    monkeypatch.setattr(bench,'_load_runner',lambda:runner)
    runtimes={side:bench.runtime(tmp_path/side,case,runner,tmp_path/'unused')[0] for side in ('baseline','candidate')}
    snapshots={side:bench.snapshot(tmp_path/side,case,str(interpreter)) for side in runtimes}
    dependencies={'environment_sha256':bench.sha(env_path),'python_sha256':bench.sha(interpreter),
                  'compiler_sha256':bench.sha(compiler),'compiler_version':'mock-1','flags':['-O3'],'binary_hashes':binaries}
    data={'schema_version':2,'stage':stage,'invocation_id':'mock-unique-invocation','case':'fixture',
          'raw_directory':str(raw),'execution_authorized':True,'region':bench.linked_contract.REGION,'gc_policy':bench.linked_contract.GC_POLICY,
          'budget':{'mode_children':6,'observers':2,'pairs':1,'warmup_pairs':0,'formal_pairs':0} if stage=='calibration' else
                   {'mode_children':198,'observers':66,'pairs':33,'warmup_pairs':3,'formal_pairs':30},
          'apparatus':{'apparatus_version':bench.linked_contract.APPARATUS_VERSION,'schema_sha256':bench.linked_contract.digest(bench.linked_contract.MODE_SCHEMA),
                       'filter_sha256':bench.linked_contract.digest(bench.linked_contract.FILTER_SPEC),'comparator_sha256':bench.sha(Path(bench.__file__)),
                       'adapter_sha256':bench.sha(tmp_path/'baseline/bench.py'),
                       'contract_sha256':bench.sha(ROOT/'scripts/refactor/linked_contract.py'),
                       'manifest':{'path':str(manifest),'sha256':bench.sha(manifest)}},
          'adapter_relative_path':'bench.py','contract_relative_path':'scripts/refactor/linked_contract.py','input_sha256':snapshots['baseline']['input_sha256'],
          'source_pair':{'path':str(pair),'sha256':bench.sha(pair)},
          'sides':{side:bench.linked_contract.side_context(snapshots[side],runtimes[side]) for side in runtimes},
          'dependencies':dependencies,'sdk_reason':contract['metrics']['sdk_calls']['reason']}
    context_path.write_bytes(bench.linked_contract.canonical_json(data))
    context=bench.linked_contract.read_context(context_path,dict(case,_name='fixture'),snapshots,runtimes,raw,manifest,stage)
    def execute(load_reader=lambda:0):
        if stage=='calibration':return bench.preflight_linked(tmp_path/'baseline',tmp_path/'candidate','fixture',manifest,raw,context_path,load_reader)
        return bench.compare(tmp_path/'baseline',tmp_path/'candidate','fixture',manifest,raw,3,30,load_reader,context_path)
    return SimpleNamespace(bench=bench,execute=execute,calls=calls,context=context,data=data,context_path=context_path,
                           manifest=manifest,case=case,runtimes=runtimes,snapshots=snapshots,raw=raw,runner=runner)


def fake_mode_artifact(bench, expected, output):
    import copy
    root=Path(expected['root']);mode=expected['link']['mode'] if 'mode' in expected['link'] else expected['link']['mode_id'].split('/')[-1]
    shares=expected['linked']['model_shares']
    xml=output.with_suffix('.expanded.xml');xml.write_text('<robot mesh="'+shares['massage_description']+'/body.stl"/>')
    functions={'advance':('massage_mujoco.ros_node','_advance'),
               'runtime_step':('massage_mujoco.runtime','step'),'runtime_state':('massage_mujoco.runtime','state'),
               'runtime_target':('massage_mujoco.runtime','set_trajectory_target'),
               'runtime_set_target':('massage_mujoco.runtime','set_target'),'runtime_hold':('massage_mujoco.runtime','hold_current_position')}
    methods={}
    for key,(module,function) in functions.items():
        source=expected['linked']['application_modules'][module]
        methods[key]={'module':module,'function':function,'source_path':source['path'],'source_sha256':source['sha256'],
                      'code_sha256':bench.linked_contract.function_code_in_source(source['path'],function)}
    booleans={k:True for k in ('builtin_rlock','same_lock_object','original_target_method','original_thread_start','no_profile_hook','no_trace_hook')}
    gc_state={'enabled':True,'thresholds':[700,10,10]}
    trace=[]
    relations={k:True for k in ('admitted_request_matches_handle','active_matches_admitted_when_present','same_precreated_worker','worker_joined','no_action_owner_after_join')}
    for name,ticks in bench.linked_contract.SCENARIO_TICKS:
        state={'time':0.,'position':[0.]*6,'target':[0.]*6,'velocity':[0.]*6,'feedforward':[0.]*6}
        after={'target':[0.]*6,'velocity':[0.]*6} if ticks==0 else state
        trace.append({'name':name,'before':copy.deepcopy(state),'after_loop':copy.deepcopy(after),'after_join':copy.deepcopy(after),
                      'status':'aborted' if ticks==0 else 'succeeded','error_code':0,'reason':'mock result','relations':dict(relations)})
    identities=[{'scenario':name,'before':dict(booleans),'after':dict(booleans),'gc_before':copy.deepcopy(gc_state),'gc_after':copy.deepcopy(gc_state),
                 'gc_collections':int(ticks>0),'methods_before':copy.deepcopy(methods),'methods_after':copy.deepcopy(methods)} for name,ticks in bench.linked_contract.SCENARIO_TICKS]
    workers=[{'scenario':name,'start_outside_region':True,'same_worker':True,'joined':True,'ident':123,'native_id':456} for name,ticks in bench.linked_contract.SCENARIO_TICKS if ticks]
    config=root/'src/massage_mujoco/config/mujoco.yaml'
    provenance={'hashes':dict(expected['hashes']),'loaded_modules':copy.deepcopy(expected['linked']['application_modules']),
                'model_shares':dict(shares),'runtime_config':{'path':str(config),'sha256':bench.sha(config)},
                'binary_hashes':copy.deepcopy(expected['hashes']['binary_hashes']),
                'expanded_xml':{'path':str(xml),'sha256':bench.sha(xml),'canonical_sha256':expected['linked']['model']['expanded_xml']['canonical_sha256']},
                'identities':identities,'workers':workers}
    if mode==bench.linked_contract.MODES[0]:payload={'elapsed_ns':100}
    elif mode==bench.linked_contract.MODES[1]:
        payload={'allocations':0,'allocation_records':[],'allocation_positive_records':[],
                 'allocation_types':{},'allocation_sources':{},'allocation_thread_roles':{},'allocation_partitions':{},'all_allocation_events_in_region':0}
        for name,ticks in bench.linked_contract.SCENARIO_TICKS:
            if not ticks:continue
            raw=output.with_suffix('.'+name+'.memray');raw.write_bytes(b'mock raw, never opened by Memray')
            events=output.with_suffix('.'+name+'.positive.json');events.write_text('[]')
            payload['allocation_records'].append({'path':str(raw),'sha256':bench.sha(raw)})
            payload['allocation_positive_records'].append({'path':str(events),'sha256':bench.sha(events)})
    else:
        payload={'threads':0,'locks':34,'all_thread_lock_acquisitions':34,'worker_lock_acquisitions':0,
                 'send_intervals_ns':[10,10,10],'send_timestamps_ns':{name:[10,20] for name,ticks in bench.linked_contract.SCENARIO_TICKS if ticks},
                 'target_sequence':[{'positions':[0.]*6,'velocities':[0.]*6,'accelerations':None,'scenario':name,'sequence':i}
                                     for name,ticks in bench.linked_contract.SCENARIO_TICKS if ticks for i in range(2)]}
    return {'schema_version':2,'apparatus_version':bench.linked_contract.APPARATUS_VERSION,'mode':mode,'link':dict(expected['link']),
            'provenance':provenance,'payload':payload,'trace':trace,'sdk_calls':None,'not_applicable':{'sdk_calls':expected['sdk_reason']}}


def test_linked_mocked_198_children_order_and_immutable_links(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    result=fixture.execute()
    assert result['status']=='pass',result.get('reason')
    assert fixture.calls==[(pair,side,mode) for pair in range(33) for side in ('baseline','candidate') for mode in fixture.bench.linked_contract.MODES]
    assert len(result['mode_runs'])==198 and len(result['runs'])==66
    assert sum(not r['warmup'] for r in result['runs'])==60
    assert len({r['sample']['linked_modes'][m]['mode_id'] for r in result['runs'] for m in fixture.bench.linked_contract.MODES})==198
    assert result['bootstrap_samples']==4000 and result['bootstrap_seed']==20261020 and result['threshold']==1.05


def test_linked_calibration_is_six_children_without_assess(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    monkeypatch.setattr(fixture.bench,'assess',lambda *a,**k:pytest.fail('calibration must not assess'))
    result=fixture.execute()
    assert result['status']=='calibration_complete_not_performance_acceptance',result.get('reason')
    assert result['exit_code']==2 and len(fixture.calls)==6 and 'median_ratio' not in result


@pytest.mark.parametrize('fault',['mode','pair','side','stage','warmup','schema','source','runtime','model','input','context','gc','builtin','target','start','raw_sha','missing_metric','extra_metric','cross_mode_trace','missing_state','relation'])
def test_linked_artifact_mismatch_stops_without_retry(tmp_path,monkeypatch,fault):
    def alter(a,pair,side,mode):
        if fault in ('mode','schema'):a['mode' if fault=='mode' else 'schema_version']='wrong'
        elif fault in ('pair','side','stage','warmup'):a['link'][fault]='wrong'
        elif fault in ('source','runtime','model','input','context'):
            key={'source':'effective_source_digest','runtime':'runtime_receipt_sha256','model':'model_closure_digest','input':'input_sha256','context':'context_sha256'}[fault]
            a['provenance']['hashes'][key]='wrong'
        elif fault=='gc':a['provenance']['identities'][0]['gc_collections']=1
        elif fault in ('builtin','target','start'):
            a['provenance']['identities'][0]['after'][{'builtin':'builtin_rlock','target':'original_target_method','start':'original_thread_start'}[fault]]=False
        elif fault=='raw_sha' and mode=='allocations_unwrapped':a['payload']['allocation_records'][0]['sha256']='wrong'
        elif fault=='missing_metric':a['payload'].pop(next(iter(a['payload'])))
        elif fault=='extra_metric':a['payload']['unowned_metric']=0
        elif fault=='cross_mode_trace' and mode=='allocations_unwrapped':a['trace'][1]['reason']='different'
        elif fault=='missing_state':a['trace'][1]['after_loop'].pop('target')
        elif fault=='relation':a['trace'][0]['relations'].pop('worker_joined')
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='inconclusive',result.get('reason')
    assert len(fixture.calls)==3 and not result['runs']


@pytest.mark.parametrize('status,exit_code',[('fail',1),('timeout',2),('remaining',2)])
def test_linked_child_failure_consumes_attempt_and_stops(tmp_path,monkeypatch,status,exit_code):
    def process(p,*args):
        if status=='remaining':p['remaining_descendants']=[{'pid':123}]
        else:p.update(status=status,returncode=9 if status=='fail' else None)
    fixture=linked_fixture(tmp_path,monkeypatch,process_alter=process)
    result=fixture.execute()
    assert result['exit_code']==exit_code and len(fixture.calls)==1
    assert 'no retry' in result['reason']


@pytest.mark.parametrize('metric',['allocations','threads','locks','trace','commands'])
def test_linked_formal_candidate_regression_fails_at_first_pair(tmp_path,monkeypatch,metric):
    def alter(a,pair,side,mode):
        if side!='candidate' or pair<3:return
        if metric=='allocations' and mode=='allocations_unwrapped':
            reference=a['payload']['allocation_positive_records'][0]
            event={'allocator':'PYMALLOC_MALLOC','n_allocations':1,'size':64,'tid':1,'thread_role':'control',
                   'strict_origin':True,'apparatus_path':'/mock/bench.py',
                   'python_stack':[['_advance','/mock/src/massage_mujoco/massage_mujoco/ros_node.py',1]]}
            Path(reference['path']).write_text(json.dumps([event]));reference['sha256']=__import__('hashlib').sha256(Path(reference['path']).read_bytes()).hexdigest()
            a['payload'].update(allocations=1,all_allocation_events_in_region=1,allocation_types={'PYMALLOC_MALLOC':1},
                allocation_sources={'ros_node.py:_advance':1},allocation_thread_roles={'control':1},
                allocation_partitions={'1/control/PYMALLOC_MALLOC/ros_node.py:_advance':1})
        elif metric in ('threads','locks') and mode=='observer_diagnostic':
            a['payload'][metric]+=1
            if metric=='locks':a['payload']['all_thread_lock_acquisitions']+=1
        elif metric=='trace':a['trace'][1]['reason']='different baseline/candidate behavior'
        elif metric=='commands' and mode=='observer_diagnostic':a['payload']['target_sequence'][0]['positions'][0]=1.
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='fail',result.get('reason')
    assert len(fixture.calls)==24  # 3 complete warmups, then first formal pair; never retry.
    assert ('allocations' if metric=='allocations' else metric.split('s')[0]) in result['reason'].lower() or metric in ('trace','commands')


def test_linked_warmup_excluded_from_all_acceptance_metrics(tmp_path,monkeypatch):
    def alter(a,pair,side,mode):
        if pair>=3:return
        if side=='candidate':
            a['trace'][1]['reason']='warmup-only difference'
            if mode=='timing_unwrapped':a['payload']['elapsed_ns']=100000
            if mode=='observer_diagnostic':
                a['payload'].update(threads=999,locks=999,all_thread_lock_acquisitions=999)
                a['payload']['target_sequence'][0]['positions'][0]=999.
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    reads=iter([99.]*36+[0.]*(198*2-36))
    result=fixture.execute(lambda:next(reads))
    assert result['status']=='pass',result.get('reason')
    assert result['candidate']['median_ns']==100


def test_linked_context_requires_controller_release_and_immutable_bytes(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    fixture.data['execution_authorized']=False
    fixture.context_path.write_bytes(fixture.bench.linked_contract.canonical_json(fixture.data))
    result=fixture.execute()
    assert result['exit_code']==2 and not fixture.calls and 'release' in result['reason']


def test_linked_child_independently_rehashes_context_and_input(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    output=fixture.raw/'00-baseline.timing_unwrapped.json'
    helper_path=tmp_path/'baseline/scripts/refactor/linked_contract.py'
    spec=importlib.util.spec_from_file_location('mock_child_contract',helper_path)
    child_contract=importlib.util.module_from_spec(spec);spec.loader.exec_module(child_contract)
    expected=child_contract.child_expected_context(fixture.context_path,'baseline',0,'timing_unwrapped',
        tmp_path/'baseline/input.json',output,tmp_path/'baseline/bench.py')
    assert expected['link']['comparison_id']==fixture.context['sha256']
    (tmp_path/'baseline/input.json').write_text('changed')
    with pytest.raises(ValueError,match='input'):
        child_contract.child_expected_context(fixture.context_path,'baseline',0,'timing_unwrapped',
            tmp_path/'baseline/input.json',output,tmp_path/'baseline/bench.py')


def test_linked_external_application_prefix_rejected(tmp_path):
    bench=tool('compare_hotspots');(tmp_path/'massage_mujoco').mkdir()
    with pytest.raises(ValueError,match='External dependency'):
        bench.linked_contract.reject_application_dependencies({'prefixes':{'PYTHONPATH':[str(tmp_path)]}},{})


def test_linked_model_normalization_only_replaces_verified_roots():
    bench=tool('compare_hotspots')
    raw='<robot v="0.123456789012345" path="/verified/model/a.stl" other="/foreign/model/a.stl"/>'
    assert bench.linked_contract.canonical_model_xml(raw,{'massage_description':'/verified/model'})=='<robot v="0.123456789012345" path="package://massage_description/a.stl" other="/foreign/model/a.stl"/>'


def test_linked_default_single_mode_fixture_uses_original_66_path(tmp_path,monkeypatch):
    from types import SimpleNamespace
    bench=tool('compare_hotspots')
    manifest=bench_fixture(tmp_path)
    calls=[]
    def environment(path,evidence):return json.loads(path.read_text()),{}
    def child(command,evidence,env,**kwargs):
        assert '--mode' not in command and kwargs['timeout']==60
        calls.append(command)
        output=Path(command[command.index('--output')+1])
        output.write_text(json.dumps({'elapsed_ns':100,'allocations':0,'sdk_calls':0,'threads':1,'locks':0,
                                     'send_intervals_ns':[],'trace':'ok'}))
        return {'status':'pass','returncode':0}
    monkeypatch.setattr(bench,'_load_runner',lambda:SimpleNamespace(environment=environment,run_child=child))
    result=bench.compare(tmp_path/'base',tmp_path/'candidate','fixture',manifest,tmp_path/'raw',3,30,lambda:0)
    assert result['status']=='pass',result.get('reason')
    assert len(calls)==66 and 'mode_runs' not in result
    assert bench.compare(tmp_path/'base',tmp_path/'candidate','fixture',manifest,tmp_path/'wrong',0,1)['exit_code']==2


@pytest.mark.parametrize('field',['budget','adapter_relative_path','sdk_reason','manifest_sha','comparator_sha','source_pair_sha','contract_sha','contract_relative_path','invocation_id','canonical_bytes'])
def test_linked_controller_context_mismatch_prevents_any_child(tmp_path,monkeypatch,field):
    fixture=linked_fixture(tmp_path,monkeypatch)
    data=fixture.data
    if field=='budget':data['budget']['mode_children']=6
    elif field in ('adapter_relative_path','contract_relative_path','sdk_reason','invocation_id'):data[field]='wrong'
    elif field in ('manifest_sha','comparator_sha'):
        if field=='manifest_sha':data['apparatus']['manifest']['sha256']='wrong'
        else:data['apparatus']['comparator_sha256']='wrong'
    elif field=='contract_sha':data['apparatus']['contract_sha256']='wrong'
    elif field=='source_pair_sha':data['source_pair']['sha256']='wrong'
    fixture.context_path.write_bytes(fixture.bench.linked_contract.canonical_json(data)+(b'\n' if field=='canonical_bytes' else b''))
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls


@pytest.mark.parametrize('closure',['source','model','application','external','runtime'])
def test_linked_changed_closure_rejected_before_first_child(tmp_path,monkeypatch,closure):
    fixture=linked_fixture(tmp_path,monkeypatch)
    path={'source':tmp_path/'baseline/src/massage_mujoco/massage_mujoco/ros_node.py',
          'model':tmp_path/'baseline/install/share/massage_description/body.stl',
          'application':tmp_path/'baseline/src/massage_mujoco/massage_mujoco/runtime.py',
          'external':tmp_path/'numpy.so','runtime':tmp_path/'baseline/runtime.json'}[closure]
    path.write_text(path.read_text()+'changed')
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls


def test_linked_reused_mode_id_and_duplicate_paths_rejected(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    result=fixture.execute()
    assert result['status']=='calibration_complete_not_performance_acceptance'
    runs=result['mode_runs'][:3]
    expected={mode:fixture.bench.linked_contract.expected_mode(fixture.context,'baseline',0,mode,fixture.snapshots['baseline'],fixture.runtimes['baseline']) for mode in fixture.bench.linked_contract.MODES}
    seen=set()
    fixture.bench.linked_contract.assemble_linked_sample(runs,fixture.context,expected,fixture.raw,fixture.case['metric_contract'],seen,fixture.bench.validate_sample)
    with pytest.raises(ValueError,match='reused'):
        fixture.bench.linked_contract.assemble_linked_sample(runs,fixture.context,expected,fixture.raw,fixture.case['metric_contract'],seen,fixture.bench.validate_sample)
    with pytest.raises(ValueError,match='three modes'):
        fixture.bench.linked_contract.assemble_linked_sample([runs[0],runs[0],runs[2]],fixture.context,expected,fixture.raw,fixture.case['metric_contract'],set(),fixture.bench.validate_sample)


def test_linked_allocation_partition_tampering_rejected(tmp_path,monkeypatch):
    def alter(a,pair,side,mode):
        if mode=='allocations_unwrapped':a['payload']['allocation_sources']={'forged':1}
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='inconclusive' and 'partitions' in result['reason'] and len(fixture.calls)==3


def test_linked_cross_scenario_timestamp_interval_rejected(tmp_path,monkeypatch):
    def alter(a,pair,side,mode):
        if mode=='observer_diagnostic':a['payload']['send_intervals_ns'].append(1000)
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='inconclusive' and 'intervals' in result['reason'] and len(fixture.calls)==3


def test_linked_external_standard_venv_package_is_rejected(tmp_path):
    bench=tool('compare_hotspots')
    (tmp_path/'lib/python3.10/site-packages/massage_mujoco').mkdir(parents=True)
    with pytest.raises(ValueError,match='External dependency'):
        bench.linked_contract.reject_application_dependencies({'prefixes':{'venv':[str(tmp_path)]}},{})


def test_linked_model_root_prefix_collision_is_not_normalized():
    bench=tool('compare_hotspots')
    raw='<robot a="/verified/model/a.stl" b="/verified/model_other/a.stl"/>'
    assert bench.linked_contract.canonical_model_xml(raw,{'massage_description':'/verified/model'})=='<robot a="package://massage_description/a.stl" b="/verified/model_other/a.stl"/>'


def test_linked_child_loaded_helper_path_must_be_snapshot_local(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    with pytest.raises(ValueError,match='adapter/input'):
        fixture.bench.linked_contract.child_expected_context(fixture.context_path,'baseline',0,'timing_unwrapped',
            tmp_path/'baseline/input.json',fixture.raw/'00-baseline.timing_unwrapped.json',tmp_path/'baseline/bench.py')


def test_linked_snapshot_comparator_copy_must_match_pinned_apparatus(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    (tmp_path/'baseline/scripts/refactor/compare_hotspots.py').write_text('# wrong comparator copy')
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls


def test_linked_numeric_schema_versions_are_exact_integers(tmp_path,monkeypatch):
    def alter(a,*args):a['schema_version']=2.0
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='inconclusive' and len(fixture.calls)==3


def test_linked_budget_types_cannot_alias_integer_counts(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    fixture.data['budget']['mode_children']=198.0
    fixture.context_path.write_bytes(fixture.bench.linked_contract.canonical_json(fixture.data))
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls


@pytest.mark.parametrize('wrong_field',['source_checkpoint','effective_source_digest','source_manifest_sha256'])
def test_linked_fix3_hash_valid_wrong_source_pair_rejected_before_child(tmp_path,monkeypatch,wrong_field):
    fixture=linked_fixture(tmp_path,monkeypatch)
    pair_path=Path(fixture.data['source_pair']['path'])
    pair=json.loads(pair_path.read_text());pair['sides']['baseline'][wrong_field]='other approved pair'
    pair_path.write_text(json.dumps(pair))
    fixture.data['source_pair']['sha256']=fixture.bench.sha(pair_path)
    fixture.context_path.write_bytes(fixture.bench.linked_contract.canonical_json(fixture.data))
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls
    assert 'source pair' in result['reason'].lower()


def test_linked_fix3_hash_valid_stale_install_rejected_before_child(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch)
    root=tmp_path/'baseline';receipt_path=root/'runtime.json';receipt=json.loads(receipt_path.read_text())
    relative=receipt['application_modules']['massage_mujoco.runtime']
    path=root/relative;path.write_text(path.read_text()+'# hash-valid stale install\n')
    receipt['application_artifacts'][relative]=fixture.bench.sha(path)
    receipt_path.write_text(json.dumps(receipt))
    fixture.data['sides']['baseline']['runtime_receipt_sha256']=fixture.bench.sha(receipt_path)
    fixture.context_path.write_bytes(fixture.bench.linked_contract.canonical_json(fixture.data))
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls
    assert 'source' in result['reason'].lower()


@pytest.mark.parametrize('scope',['scenario','mode','side','later_pair'])
def test_linked_fix3_actual_gc_state_mismatch_inconclusive(tmp_path,monkeypatch,scope):
    def alter(a,pair,side,mode):
        if scope=='scenario':selected=side=='baseline' and pair==0 and mode=='timing_unwrapped'
        elif scope=='mode':selected=side=='baseline' and pair==0 and mode=='allocations_unwrapped'
        elif scope=='side':selected=side=='candidate'
        else:selected=pair>0
        if not selected:return
        items=a['provenance']['identities'][1:2] if scope=='scenario' else a['provenance']['identities']
        for item in items:
            for boundary in ('gc_before','gc_after'):
                if scope in ('scenario','mode'):item[boundary]['enabled']=False
                else:item[boundary]['thresholds'][0]+=1
    fixture=linked_fixture(tmp_path,monkeypatch,alter=alter)
    result=fixture.execute()
    assert result['status']=='inconclusive' and 'gc' in result['reason'].lower()
    assert len(fixture.calls)=={'scenario':3,'mode':3,'side':6,'later_pair':9}[scope]


def test_linked_fix3_abnormal_load_calibration_never_complete(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    monkeypatch.setattr(fixture.bench,'assess',lambda *a,**k:pytest.fail('calibration must not assess'))
    result=fixture.execute(lambda:2.0)
    assert result['status']=='inconclusive' and result['exit_code']==2
    assert result['abnormal_load'] is True and 'load' in result['reason'].lower()
    assert len(fixture.calls)==6 and len(result['mode_runs'])==6
    assert all(r['load_per_cpu']==r['load_after_per_cpu']==2.0 for r in result['mode_runs'])


def configure_generated_fixture(fixture,tmp_path,wrong_input=False):
    """Inert ROSIDL-style output/input receipts; never generate/import ROS code."""
    bench=fixture.bench;source_input='src/massage_msgs/msg/Mock.msg'
    output='install/lib/python3.10/site-packages/massage_msgs/msg/_mock.py'
    for side in ('baseline','candidate'):
        root=tmp_path/side
        source_path=root/source_input;source_path.parent.mkdir(parents=True,exist_ok=True);source_path.write_text('float64 value\n')
        output_path=root/output;output_path.parent.mkdir(parents=True,exist_ok=True);output_path.write_text('# mock generated output, different bytes from IDL\n')
        source_file=root/'source.json';source=json.loads(source_file.read_text())
        source['files'][source_input]=bench.sha(source_path)
        source['effective_source_digest']=bench.linked_contract.digest(source['files']);source_file.write_text(json.dumps(source))
        inputs={source_input:'incorrect claimed input SHA' if wrong_input else bench.sha(source_path)}
        build_path=root/'build.json';build=json.loads(build_path.read_text())
        build['generated_artifacts']={output:{'sha256':bench.sha(output_path),'inputs':inputs}}
        build_path.write_text(json.dumps(build))
        receipt_path=root/'runtime.json';receipt=json.loads(receipt_path.read_text())
        receipt['source_manifest']['sha256']=bench.sha(source_file)
        receipt['application_artifacts'][output]=bench.sha(output_path)
        receipt['application_modules']['massage_msgs.msg._mock']=output
        receipt['application_module_sources']['massage_msgs.msg._mock']={
            'kind':'generated','build_receipt_sha256':bench.sha(build_path),'inputs':inputs}
        receipt_path.write_text(json.dumps(receipt))
        fixture.data['sides'][side].update(source_manifest_sha256=bench.sha(source_file),
            effective_source_digest=source['effective_source_digest'],runtime_receipt_sha256=bench.sha(receipt_path),
            build_receipt_sha256=bench.sha(build_path))
    pair_path=Path(fixture.data['source_pair']['path']);pair=json.loads(pair_path.read_text())
    pair['sides']={side:{k:fixture.data['sides'][side][k] for k in (
        'source_checkpoint','effective_source_digest','source_manifest_sha256')} for side in ('baseline','candidate')}
    pair_path.write_text(json.dumps(pair));fixture.data['source_pair']['sha256']=bench.sha(pair_path)
    fixture.context_path.write_bytes(bench.linked_contract.canonical_json(fixture.data))


def test_linked_fix3_generated_input_claim_must_match_frozen_source(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    configure_generated_fixture(fixture,tmp_path,wrong_input=True)
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls
    assert 'generated' in result['reason'].lower()


def test_linked_fix3_generated_output_uses_build_receipt_not_idl_byte_equality(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    configure_generated_fixture(fixture,tmp_path)
    result=fixture.execute()
    assert result['status']=='calibration_complete_not_performance_acceptance',result.get('reason')
    assert len(fixture.calls)==6


def test_linked_fix3_original_pair_provenance_is_rehashed(tmp_path,monkeypatch):
    fixture=linked_fixture(tmp_path,monkeypatch,'calibration')
    pair=json.loads(Path(fixture.data['source_pair']['path']).read_text())
    Path(pair['origin']['path']).write_text('{"mock":"mutated original receipt"}')
    result=fixture.execute()
    assert result['status']=='inconclusive' and not fixture.calls


def a2_application_prefix_fixture(tmp_path):
    """Real receipt/artifact files; the fixed environment never runs a shell.

    The .py entry and .so marker are inert bytes, never imported or loaded.
    """
    bench = tool('compare_hotspots')
    root = tmp_path / 'own'
    root.mkdir()
    for name in ['app', 'app-second', 'lib', 'lib-second', 'ament',
                 'ament-second', 'cmake', 'cmake-second', 'a', 'p']:
        (root / name).mkdir()
    # a/p directories make implicit iteration of scalar 'app' observable;
    # it must be a schema rejection, not an unrelated missing-path failure.
    (root / 'entry.py').write_text('# inert entry membership fixture\n')
    (root / 'app/implementation.py').write_text('# inert receipted module\n')
    (root / 'lib/libfixture.so').write_bytes(b'inert artifact, not an ELF\n')
    external = {key: '/approved/external/first' + os.pathsep + '/approved/external/last'
                for key in ['PYTHONPATH', 'LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH']}
    config = {'python': sys.executable, 'file_sha256': {sys.executable: bench.sha(sys.executable)}}
    dependency = tmp_path / 'external-environment.json'
    dependency.write_text(json.dumps(config))
    receipt = {'environment_receipt': str(dependency), 'environment_sha256': bench.sha(dependency),
               'application_artifacts': {name: bench.sha(root / name)
                                         for name in ['app/implementation.py', 'lib/libfixture.so']}}

    class FixedEnvironmentRunner:
        @staticmethod
        def environment(path, evidence):
            assert path == dependency
            return dict(config), dict(external)

    return {'bench': bench, 'root': root, 'runner': FixedEnvironmentRunner,
            'case': {'entry': ['{python}', 'entry.py'], 'runtime_receipt': 'runtime.json'},
            'receipt': receipt, 'external': external, 'dependency': dependency}


def a2_application_prefix_runtime(fixture, prefixes):
    receipt = dict(fixture['receipt'], application_prefixes=prefixes)
    (fixture['root'] / 'runtime.json').write_text(json.dumps(receipt))
    return fixture['bench'].runtime(fixture['root'], fixture['case'], fixture['runner'],
                                    fixture['root'] / 'unused-environment-evidence')


def test_a2_application_prefix_group_order_and_external_tail(tmp_path):
    fixture = a2_application_prefix_fixture(tmp_path)
    prefixes = {'PYTHONPATH': ['app-second', 'app', 'app-second'], 'LD_LIBRARY_PATH': ['lib-second', 'lib'],
                'AMENT_PREFIX_PATH': ['ament-second', 'ament'], 'CMAKE_PREFIX_PATH': ['cmake-second', 'cmake']}
    info, env = a2_application_prefix_runtime(fixture, prefixes)
    expected = {key: [str((fixture['root'] / path).resolve()) for path in paths]
                for key, paths in prefixes.items()}
    assert info['application_prefixes'] == expected
    for key, paths in expected.items():
        assert env[key].split(os.pathsep) == paths + fixture['external'][key].split(os.pathsep)
    assert info['receipt_sha256'] == fixture['bench'].sha(fixture['root'] / 'runtime.json')
    assert info['environment_sha256'] == fixture['bench'].sha(fixture['dependency'])
    assert info['application_artifacts'] == {
        str((fixture['root'] / name).resolve()): digest
        for name, digest in fixture['receipt']['application_artifacts'].items()}


@pytest.mark.parametrize('prefixes', [{}, {'PYTHONPATH': [], 'LD_LIBRARY_PATH': [],
                                         'AMENT_PREFIX_PATH': [], 'CMAKE_PREFIX_PATH': []}])
def test_a2_application_prefix_empty_object_and_lists_accepted(tmp_path, prefixes):
    fixture = a2_application_prefix_fixture(tmp_path)
    info, env = a2_application_prefix_runtime(fixture, prefixes)
    assert info['application_prefixes'] == prefixes
    for key, value in fixture['external'].items():
        assert env[key] == value


@pytest.mark.parametrize('spelling', ['dot', 'absolute'])
def test_a2_application_prefix_root_dot_and_own_absolute_accepted(tmp_path, spelling):
    fixture = a2_application_prefix_fixture(tmp_path)
    path = '.' if spelling == 'dot' else str(fixture['root'].resolve())
    info, env = a2_application_prefix_runtime(fixture, {'PYTHONPATH': [path]})
    canonical = str(fixture['root'].resolve())
    assert info['application_prefixes'] == {'PYTHONPATH': [canonical]}
    assert env['PYTHONPATH'] == canonical + os.pathsep + fixture['external']['PYTHONPATH']
    # The entry is real, allowed by entry membership, and not an artifact-map alias.
    assert str((fixture['root'] / 'entry.py').resolve()) not in info['application_artifacts']


@pytest.mark.parametrize('prefixes', [None, [], ['app'], 'app', 0, 1.5, True])
def test_a2_application_prefix_nonobject_rejected(tmp_path, prefixes):
    fixture = a2_application_prefix_fixture(tmp_path)
    with pytest.raises(ValueError, match='application_prefixes'):
        a2_application_prefix_runtime(fixture, prefixes)


@pytest.mark.parametrize('key', ['PATH', 'pythonpath'])
def test_a2_application_prefix_unknown_key_rejected(tmp_path, key):
    fixture = a2_application_prefix_fixture(tmp_path)
    with pytest.raises(ValueError, match='application_prefixes'):
        a2_application_prefix_runtime(fixture, {key: ['app']})


@pytest.mark.parametrize('paths', ['app', None, {}, {'app': None}, 0, 1.5, True])
def test_a2_application_prefix_group_value_must_be_list(tmp_path, paths):
    fixture = a2_application_prefix_fixture(tmp_path)
    with pytest.raises(ValueError, match='application_prefixes'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': paths})


@pytest.mark.parametrize('path', [None, 0, 1.5, True, {}, [], ''])
def test_a2_application_prefix_elements_must_be_nonempty_strings(tmp_path, path):
    fixture = a2_application_prefix_fixture(tmp_path)
    with pytest.raises(ValueError, match='application_prefixes'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': [path]})


@pytest.mark.parametrize('kind', ['parent', 'foreign_absolute', 'symlink_escape', 'missing', 'file'])
def test_a2_application_prefix_paths_are_real_own_directories(tmp_path, kind):
    fixture = a2_application_prefix_fixture(tmp_path)
    foreign = tmp_path / 'foreign'
    foreign.mkdir()
    (fixture['root'] / 'escape').symlink_to(foreign, target_is_directory=True)
    (fixture['root'] / 'not-a-directory').write_text('inert plain file\n')
    paths = {'parent': '../foreign', 'foreign_absolute': str(foreign.resolve()),
             'symlink_escape': 'escape', 'missing': 'missing', 'file': 'not-a-directory'}
    with pytest.raises(ValueError, match='inside their snapshot'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': [paths[kind]]})


@pytest.mark.parametrize('name', ['unlisted.py', 'libunlisted.so.1'])
def test_a2_application_prefix_unreceipted_files_rejected(tmp_path, name):
    fixture = a2_application_prefix_fixture(tmp_path)
    (fixture['root'] / 'app' / name).write_text('# inert unreceipted artifact\n')
    with pytest.raises(ValueError, match='Unreceipted application runtime artifact'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': ['app']})


def test_a2_application_prefix_changed_artifact_rejected(tmp_path):
    fixture = a2_application_prefix_fixture(tmp_path)
    (fixture['root'] / 'app/implementation.py').write_text('# altered artifact bytes\n')
    with pytest.raises(ValueError, match='Invalid snapshot application artifact'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': ['app']})


def test_a2_application_prefix_external_receipt_sha_checked(tmp_path):
    fixture = a2_application_prefix_fixture(tmp_path)
    fixture['dependency'].write_text('{"changed": true}\n')
    with pytest.raises(ValueError, match='External dependency environment receipt SHA differs'):
        a2_application_prefix_runtime(fixture, {'PYTHONPATH': ['app']})


# Strict JSON work-trace regression: exercise the existing compare()/sample
# entry points so old Python equality produces a behavior RED, not a missing API.
def strict_trace_compare_fixture(tmp_path, monkeypatch, baseline_trace, candidate_trace):
    bench = tool('compare_hotspots')
    manifest = bench_fixture(tmp_path)

    class TraceOutputRunner:
        @staticmethod
        def environment(path, evidence):
            # Keep real receipt/artifact SHA checks; never source a shell here.
            return json.loads(Path(path).read_text()), {}

        @staticmethod
        def run_child(command, evidence, env, **kwargs):
            # Only the benchmark output boundary is simulated. No child/app runs.
            evidence.mkdir(parents=True)
            trace = baseline_trace if Path(kwargs['cwd']).name == 'base' else candidate_trace
            sample = {'elapsed_ns': 100, 'allocations': 0, 'sdk_calls': 0, 'threads': 1,
                      'locks': 0, 'send_intervals_ns': [], 'trace': trace,
                      'not_applicable': {'send_intervals_ns': 'fixture has no sends'}}
            Path(command[command.index('--output') + 1]).write_text(json.dumps(sample))
            receipt = {'status': 'pass', 'returncode': 0,
                       'owned_process_alive_after': False, 'remaining_descendants': []}
            (evidence / 'receipt.json').write_text(json.dumps(receipt))
            return receipt

    monkeypatch.setattr(bench, '_load_runner', lambda: TraceOutputRunner())
    return bench.compare(tmp_path / 'base', tmp_path / 'candidate', 'fixture', manifest,
                         tmp_path / 'raw', 3, 30, load_reader=lambda: 0)


@pytest.mark.parametrize('baseline,candidate', [(True, 1), (False, 0), (1, 1.0),
                                               (9007199254740992, 9007199254740992.0)],
                         ids=['bool-int', 'false-zero', 'int-float', 'wide-int-float'])
def test_strict_trace_rejects_nested_scalar_type_aliases(tmp_path, monkeypatch, baseline, candidate):
    result = strict_trace_compare_fixture(tmp_path, monkeypatch,
        {'stages': [{'payload': [baseline]}]}, {'stages': [{'payload': [candidate]}]})
    assert result['status'] == 'fail' and result['exit_code'] == 1
    assert result['reason'] == 'Behavior trace differs'
    assert len(result['runs']) == 66  # Original 3 warmup/30-pair protocol is retained.


@pytest.mark.parametrize('baseline,candidate,equal', [
    ({'enabled': True, 'limit': 1.0}, {'limit': 1.0, 'enabled': True}, True),
    ({'events': [None, False, 0, 0.0, 'NaN', 'positive_infinity', 'negative_infinity',
                 18446744073709551615, -9223372036854775808]},
     {'events': [None, False, 0, 0.0, 'NaN', 'positive_infinity', 'negative_infinity',
                 18446744073709551615, -9223372036854775808]}, True),
    ({'events': [1, 2]}, {'events': [2, 1]}, False),
    ({'observed': None}, {}, False),
], ids=['object-order', 'same-types-wide-integers-and-explicit-NaN-strings', 'list-order', 'missing-not-null'])
def test_strict_trace_preserves_json_structure_semantics(tmp_path, monkeypatch, baseline, candidate, equal):
    result = strict_trace_compare_fixture(tmp_path, monkeypatch, baseline, candidate)
    assert result['exit_code'] == (0 if equal else 1)
    assert result['status'] == ('pass' if equal else 'fail')
    if not equal:
        assert result['reason'] == 'Behavior trace differs'


@pytest.mark.parametrize('trace', [
    float('nan'), float('inf'), -float('inf'), {'events': [float('nan')]},
    {'payload': (1, 2)}, {'payload': {1, 2}}, {'payload': b'bytes'}, {'payload': object()},
    {1: 'integer key'}, {None: 'null key'}, {False: 'boolean key'},
], ids=['NaN', 'positive-infinity', 'negative-infinity', 'nested-NaN', 'tuple', 'set',
        'bytes', 'object', 'integer-key', 'null-key', 'boolean-key'])
def test_strict_trace_sample_rejects_non_json_values(trace):
    bench = tool('compare_hotspots')
    sample = {'elapsed_ns': 100, 'allocations': 0, 'sdk_calls': 0, 'threads': 1,
              'locks': 0, 'send_intervals_ns': [], 'trace': trace,
              'not_applicable': {'send_intervals_ns': 'fixture has no sends'}}
    with pytest.raises(ValueError, match='trace'):
        bench.validate_sample(sample)


def test_strict_trace_sample_rejects_cycles_without_hiding_an_unmeasured_counter():
    bench = tool('compare_hotspots')
    cycle = []
    cycle.append(cycle)
    sample = {'elapsed_ns': 100, 'allocations': 0, 'sdk_calls': 0, 'threads': 1,
              'locks': 0, 'send_intervals_ns': [], 'trace': {'events': cycle},
              'not_applicable': {'send_intervals_ns': 'fixture has no sends'}}
    with pytest.raises(ValueError, match='trace'):
        bench.validate_sample(sample)
