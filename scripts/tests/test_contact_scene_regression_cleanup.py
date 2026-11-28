"""Fault injection for the scene runner; no ROS, launch or simulation is started."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import subprocess
import sys

import pytest


def runner():
    path = Path(__file__).with_name('run_contact_scene_regression.py')
    spec = importlib.util.spec_from_file_location('scene_runner_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fixture(module, tmp_path, monkeypatch):
    node = SimpleNamespace(
        get_node_names_and_namespaces=Mock(return_value=[('refactor_scene_monitor', '/')]),
        destroy_node=Mock())
    ros = SimpleNamespace(try_shutdown=Mock())
    launch = SimpleNamespace(pid=12345, poll=Mock(return_value=None),
                             wait=Mock(return_value=0), returncode=0)
    monkeypatch.setattr(module, 'launch_identity', lambda pid: (pid, 'owned-start'))
    monkeypatch.setattr(module.os, 'killpg', Mock())
    helper = {'snapshot': Mock(return_value=[]),
              'write': lambda path, value: path.write_text(json.dumps(value))}
    spin = Mock()
    result = {'probe_exit': 0}
    return node, ros, launch, helper, spin, result


@pytest.mark.parametrize('failure', ['sigint', 'two_timeouts', 'spin', 'graph', 'destroy',
                                     'shutdown', 'snapshot', 'writer', 'print', 'foreign_identity'])
def test_cleanup_failures_do_not_skip_other_cleanup_or_summary(failure, tmp_path, monkeypatch):
    module = runner()
    node, ros, launch, helper, spin, result = fixture(module, tmp_path, monkeypatch)
    if failure == 'sigint':
        module.os.killpg.side_effect = OSError('signal failed')
    elif failure == 'two_timeouts':
        launch.returncode = None
        launch.wait.side_effect = [subprocess.TimeoutExpired('launch', 25),
                                   subprocess.TimeoutExpired('launch', 10)]
    elif failure == 'foreign_identity':
        monkeypatch.setattr(module, 'launch_identity', lambda pid: (pid, 'different-start'))
    elif failure == 'print':
        monkeypatch.setattr(module, 'print', Mock(side_effect=BrokenPipeError('print failed')), raising=False)
    elif failure == 'writer':
        helper['write'] = Mock(side_effect=OSError('write failed'))
    else:
        operation = {'spin': spin, 'graph': node.get_node_names_and_namespaces,
                     'destroy': node.destroy_node, 'shutdown': ros.try_shutdown,
                     'snapshot': helper['snapshot']}[failure]
        operation.side_effect = RuntimeError(failure)
    result['error'] = 'original probe error'
    module.cleanup_scene_run(tmp_path, helper, [], 80, ros, node, launch,
                             (launch.pid, 'owned-start'), spin, result)
    assert node.destroy_node.call_count == 1
    assert ros.try_shutdown.call_count == 1
    assert helper['snapshot'].call_count == 1
    assert node.get_node_names_and_namespaces.call_count == 1
    saved = json.loads((tmp_path / 'summary.json').read_text())
    assert saved['error'] == 'original probe error'
    assert saved['cleanup_errors']
    assert saved['pass'] is False
    if failure == 'two_timeouts':
        assert launch.wait.call_count == 2
        assert saved['forced_shutdown'] is True
    if failure == 'foreign_identity':
        module.os.killpg.assert_not_called()


def test_successful_cleanup_has_no_errors(tmp_path, monkeypatch):
    module = runner()
    node, ros, launch, helper, spin, result = fixture(module, tmp_path, monkeypatch)
    module.cleanup_scene_run(tmp_path, helper, [], 80, ros, node, launch,
                             (launch.pid, 'owned-start'), spin, result)
    assert result['pass'] is True
    assert result['cleanup_errors'] == []


@pytest.mark.parametrize('phase', ['init', 'create_node'])
def test_early_ros_failure_still_shuts_down_and_saves_original_error(phase, tmp_path, monkeypatch):
    module = runner()
    monkeypatch.setattr(sys, 'argv', ['scene-test', '--output', '.agents/mock-only'])
    # Redirect output allocation only; never create a real ROS context.
    original_resolve = Path.resolve
    def resolve(path, *args, **kwargs):
        if path.name == 'mock-only':
            return tmp_path / '.agents' / 'mock-only'
        return original_resolve(path, *args, **kwargs)
    monkeypatch.setattr(module.Path, 'resolve', resolve)
    monkeypatch.setattr(module.Path, 'is_relative_to', lambda *args: True)
    helper = {'require_shutdown_overlay': Mock(), 'snapshot': Mock(return_value=[]),
              'write': lambda path, value: path.write_text(json.dumps(value))}
    isolation = {'prepare_test_domain': lambda: 80}
    monkeypatch.setattr(module.runpy, 'run_path', lambda path:
                        isolation if path.endswith('test_isolation.py') else helper)
    ros = SimpleNamespace(init=Mock(), create_node=Mock(), try_shutdown=Mock())
    getattr(ros, phase).side_effect = RuntimeError(phase + ' failed')
    monkeypatch.setitem(sys.modules, 'rclpy', ros)
    monkeypatch.setattr(module.subprocess, 'Popen', Mock(side_effect=AssertionError('must not launch')))
    with pytest.raises(RuntimeError, match=phase + ' failed'):
        module.main()
    ros.try_shutdown.assert_called_once()
    module.subprocess.Popen.assert_not_called()
    saved = json.loads((tmp_path / '.agents/mock-only/summary.json').read_text())
    assert phase + ' failed' in saved['error']
    assert saved['pass'] is False
