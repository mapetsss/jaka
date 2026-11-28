"""示教和 TCP 观测的纯软件测试。"""

import numpy as np
import pytest

from massage_mujoco.features import (
    TeachingTrajectory,
    TcpDiagnosticTracker,
)
from massage_mujoco.model import JOINT_NAMES


def test_teaching_points_are_timed_by_largest_joint_change(tmp_path):
    teaching = TeachingTrajectory(6)
    teaching.record([0.0, 0.2, 0.0, 0.0, 0.0, 0.0])
    teaching.record([0.0, 0.6, 0.0, 0.0, 0.0, 0.0])

    points = teaching.timed_points(np.zeros(6), 0.4, 0.2)

    assert [point.time_from_start for point in points] == pytest.approx([0.5, 1.5])
    destination = tmp_path / "teach.yaml"
    teaching.save(destination, JOINT_NAMES)
    loaded = TeachingTrajectory(6)
    assert loaded.load(destination, JOINT_NAMES) == 2
    np.testing.assert_allclose(loaded.waypoints, teaching.waypoints)


def test_teaching_rejects_duplicate_and_wrong_joint_order(tmp_path):
    teaching = TeachingTrajectory(6)
    teaching.record(np.zeros(6))
    with pytest.raises(ValueError, match="same as"):
        teaching.record(np.zeros(6))
    destination = tmp_path / "teach.yaml"
    teaching.save(destination, JOINT_NAMES)
    with pytest.raises(ValueError, match="joint order"):
        TeachingTrajectory(6).load(destination, tuple(reversed(JOINT_NAMES)))


def test_tcp_diagnostic_velocity_uses_simulation_time():
    tracker = TcpDiagnosticTracker()
    first = tracker.update(1.0, [0.0, 0.0, 0.0], [0.1, 0.0, 0.0])
    second = tracker.update(1.02, [0.002, 0.0, 0.0], [0.1, 0.0, 0.0])

    np.testing.assert_array_equal(first.actual_velocity, 0.0)
    assert second.actual_speed == pytest.approx(0.1)
    assert second.target_error == pytest.approx(0.098)
