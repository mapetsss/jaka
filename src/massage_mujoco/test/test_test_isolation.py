"""Safety gates must reject occupied domains and ambiguous control endpoints."""
import importlib.util
from pathlib import Path
from unittest.mock import Mock

import pytest

# Domain preflight is independent of the simulator. Importing package __init__
# would unnecessarily load MuJoCo before these non-simulation checks can run.
spec = importlib.util.spec_from_file_location(
    "test_isolation", Path(__file__).parents[1] / "massage_mujoco/test_isolation.py")
isolation = importlib.util.module_from_spec(spec)
spec.loader.exec_module(isolation)


def test_selects_unused_domain(monkeypatch):
    monkeypatch.delenv('JAKA_TEST_DOMAIN_ID', raising=False)
    monkeypatch.setattr(isolation, 'occupied_domains', lambda: {0, 66, 80, 81})
    assert isolation.prepare_test_domain() == 82
    assert isolation.os.environ['ROS_LOCALHOST_ONLY'] == '1'


@pytest.mark.parametrize('domain', ['0', '66', '80', '102', '-1'])
def test_rejects_invalid_or_occupied_explicit_domain(monkeypatch, domain):
    monkeypatch.setenv('JAKA_TEST_DOMAIN_ID', domain)
    monkeypatch.setattr(isolation, 'occupied_domains', lambda: {0, 66, 80})
    with pytest.raises(RuntimeError, match='unused ROS test domain'):
        isolation.prepare_test_domain()


def test_rejects_unknown_driver():
    node = Mock()
    node.get_node_names_and_namespaces.return_value = [('jaka_driver', '/')]
    with pytest.raises(RuntimeError, match='Unexpected driver'):
        isolation.assert_mujoco_endpoints(node)


@pytest.mark.parametrize('duplicate_action,foreign_feedback', [(True, False), (False, True)])
def test_rejects_ambiguous_endpoints(monkeypatch, duplicate_action, foreign_feedback):
    import rclpy.action
    node = Mock()
    node.get_node_names_and_namespaces.return_value = [
        ('massage_mujoco', '/'), ('unexpected', '/')]
    action = [('/jaka_s5_controller/follow_joint_trajectory', [])]
    monkeypatch.setattr(rclpy.action, 'get_action_server_names_and_types_by_node',
                        lambda _, name, namespace: action if name == 'massage_mujoco'
                        or duplicate_action else [])
    node.get_publishers_info_by_topic.return_value = [
        Mock(node_name='unknown' if foreign_feedback else 'massage_mujoco', node_namespace='/')]
    with pytest.raises(RuntimeError, match='Unexpected'):
        isolation.assert_mujoco_endpoints(node)


def test_occupancy_includes_process_environment_and_dds_sockets(tmp_path):
    process = tmp_path / '99999999'
    process.mkdir()
    (process / 'environ').write_bytes(b'ROS_DOMAIN_ID=83\0')
    (tmp_path / 'net').mkdir()
    # UDP may belong to a participant outside this PID namespace.
    (tmp_path / 'net' / 'udp').write_text(
        'header\n0: 00000000:%04X 00000000:0000\n' % (7400 + 84 * 250))
    (tmp_path / 'net' / 'udp6').write_text('header\n')
    assert {0, 66, 83, 84} <= isolation.occupied_domains(tmp_path)
