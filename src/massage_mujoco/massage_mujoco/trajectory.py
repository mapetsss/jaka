"""ROS trajectory validation and interpolation without node side effects."""

from typing import List, Sequence

import numpy as np

from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.runtime import TrajectoryPoint


def duration_seconds(duration) -> float:
    """Convert a builtin_interfaces Duration-like value to seconds."""
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def prepare_trajectory(trajectory) -> List[TrajectoryPoint]:
    """Validate and reorder a ROS JointTrajectory into canonical joint order."""
    if len(trajectory.joint_names) != len(JOINT_NAMES):
        raise ValueError("trajectory must name all six joints")
    if len(set(trajectory.joint_names)) != len(trajectory.joint_names):
        raise ValueError("trajectory joint names must be unique")
    if set(trajectory.joint_names) != set(JOINT_NAMES):
        raise ValueError("trajectory joint names do not match the JAKA S5")
    if not trajectory.points:
        raise ValueError("trajectory must contain at least one point")

    source_indices = [trajectory.joint_names.index(name) for name in JOINT_NAMES]
    prepared = []
    previous_time = -1.0
    for point in trajectory.points:
        if len(point.positions) != len(JOINT_NAMES):
            raise ValueError("each trajectory point must contain six positions")
        time_from_start = duration_seconds(point.time_from_start)
        if not np.isfinite(time_from_start) or time_from_start < 0.0:
            raise ValueError("trajectory times must be finite and nonnegative")
        positions = [float(point.positions[index]) for index in source_indices]
        if not np.all(np.isfinite(positions)):
            raise ValueError("trajectory positions must be finite")
        velocities = None
        if point.velocities:
            if len(point.velocities) != len(JOINT_NAMES):
                raise ValueError("trajectory velocities must contain six values")
            velocities = [float(point.velocities[index]) for index in source_indices]
            if not np.all(np.isfinite(velocities)):
                raise ValueError("trajectory velocities must be finite")
        if time_from_start < previous_time:
            raise ValueError("trajectory times must be nondecreasing")
        if time_from_start == previous_time:
            if positions != prepared[-1].positions:
                raise ValueError(
                    "equal trajectory times must have identical positions"
                )
            continue
        prepared.append(TrajectoryPoint(time_from_start, positions, velocities))
        previous_time = time_from_start
    return prepared


def sample_trajectory(
    start_positions: Sequence[float],
    points: Sequence[TrajectoryPoint],
    elapsed: float,
) -> np.ndarray:
    """Linearly interpolate a prepared trajectory at an absolute elapsed time."""
    start = np.asarray(start_positions, dtype=float)
    if elapsed <= points[0].time_from_start:
        if points[0].time_from_start == 0.0:
            return np.asarray(points[0].positions, dtype=float)
        alpha = max(0.0, elapsed) / points[0].time_from_start
        return start + alpha * (np.asarray(points[0].positions) - start)

    for previous, current in zip(points, points[1:]):
        if elapsed <= current.time_from_start:
            segment_time = current.time_from_start - previous.time_from_start
            alpha = (elapsed - previous.time_from_start) / segment_time
            previous_positions = np.asarray(previous.positions, dtype=float)
            if previous.velocities is not None and current.velocities is not None:
                current_positions = np.asarray(current.positions, dtype=float)
                v0 = np.asarray(previous.velocities, dtype=float) * segment_time
                v1 = np.asarray(current.velocities, dtype=float) * segment_time
                return ((2 * alpha**3 - 3 * alpha**2 + 1) * previous_positions +
                        (alpha**3 - 2 * alpha**2 + alpha) * v0 +
                        (-2 * alpha**3 + 3 * alpha**2) * current_positions +
                        (alpha**3 - alpha**2) * v1)
            return previous_positions + alpha * (
                np.asarray(current.positions, dtype=float) - previous_positions
            )
    return np.asarray(points[-1].positions, dtype=float)


def sample_trajectory_velocity(start_positions, points, elapsed):
    """Derivative of the same piecewise-linear position reference; zero at hold."""
    if elapsed < 0 or elapsed >= points[-1].time_from_start:
        return np.zeros(len(JOINT_NAMES))
    previous_time = 0.0
    previous_position = np.asarray(start_positions, dtype=float)
    previous_velocities = None
    for point in points:
        if elapsed < point.time_from_start:
            if previous_velocities is not None and point.velocities is not None:
                duration = point.time_from_start - previous_time
                alpha = (elapsed - previous_time) / duration
                current_position = np.asarray(point.positions, dtype=float)
                v0 = np.asarray(previous_velocities, dtype=float) * duration
                v1 = np.asarray(point.velocities, dtype=float) * duration
                return (((6 * alpha**2 - 6 * alpha) * previous_position +
                         (3 * alpha**2 - 4 * alpha + 1) * v0 +
                         (-6 * alpha**2 + 6 * alpha) * current_position +
                         (3 * alpha**2 - 2 * alpha) * v1) / duration)
            return (np.asarray(point.positions) - previous_position) / (
                point.time_from_start - previous_time)
        previous_time = point.time_from_start
        previous_position = np.asarray(point.positions)
        previous_velocities = point.velocities
    return np.zeros(len(JOINT_NAMES))
