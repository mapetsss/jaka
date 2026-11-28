"""Reject unpatched or mismatched native MoveIt before a simulation starts."""
import hashlib
from pathlib import Path
import runpy
from unittest.mock import patch

import pytest


@pytest.fixture
def helper(tmp_path, monkeypatch):
    namespace = runpy.run_path(str(Path(__file__).with_name('run_planning_performance_ab.py')))
    check = namespace['require_shutdown_overlay']
    check.__globals__['ROOT'] = tmp_path
    monkeypatch.setenv('ROS_DISTRO', 'humble')
    native = tmp_path / '.native/moveit_shutdown_overlay'
    native.mkdir(parents=True)
    source_patch = tmp_path / 'patches/moveit2-2.5.9-clean-shutdown.patch'
    source_patch.parent.mkdir()
    source_patch.write_bytes(b'fixed shutdown patch')
    marker = native / 'JAKA_BUILD_BASELINE'
    marker.write_text('moveit2_commit=85dd2cf47bc97613b3e7196eb618ba6a243e8d72\n'
                      f'patch_sha256={hashlib.sha256(source_patch.read_bytes()).hexdigest()}\n')
    return check, native, marker, source_patch


def test_system_moveit_is_rejected(helper):
    check, *_ = helper
    with patch('subprocess.check_output', return_value='/opt/ros/humble\n'):
        with pytest.raises(RuntimeError, match='Load the MoveIt shutdown overlay'):
            check()


def test_pinned_native_install_is_accepted(helper):
    check, native, *_ = helper
    with patch('subprocess.check_output', return_value=str(native) + '\n'):
        assert check() == native


def test_changed_patch_requires_rebuild(helper):
    check, native, _, source_patch = helper
    source_patch.write_bytes(b'updated shutdown patch')
    with patch('subprocess.check_output', return_value=str(native)):
        with pytest.raises(RuntimeError, match='identity changed'):
            check()


def test_documented_container_install_still_works(helper):
    check, *_ = helper
    with patch('subprocess.check_output', return_value='/opt/moveit_shutdown_overlay\n'):
        assert check() == Path('/opt/moveit_shutdown_overlay')
