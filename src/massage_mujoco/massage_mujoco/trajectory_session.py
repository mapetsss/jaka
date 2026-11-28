"""One admitted trajectory, independent of actuator ownership and ROS entities."""

from __future__ import annotations
from dataclasses import dataclass, field
from enum import Enum, auto
import threading
from typing import TYPE_CHECKING, Optional, Sequence

if TYPE_CHECKING:
    import numpy as np
    from massage_mujoco.runtime import TrajectoryPoint


@dataclass
class _ActiveTrajectory:
    goal_handle: object
    points: Sequence[TrajectoryPoint]
    start_positions: np.ndarray
    start_time: float
    done: threading.Event
    # FollowJointTrajectory.Result.SUCCESSFUL; keep this value object ROS-free.
    error_code: int = 0
    error_string: str = ""


class TrajectoryPhase(Enum):
    RESERVED = auto()
    INTERRUPTED_BEFORE_EXECUTION = auto()
    RUNNING = auto()
    COMPLETED = auto()


_RESERVED = TrajectoryPhase.RESERVED
_INTERRUPTED = TrajectoryPhase.INTERRUPTED_BEFORE_EXECUTION
_RUNNING = TrajectoryPhase.RUNNING
_COMPLETED = TrajectoryPhase.COMPLETED

@dataclass
class TrajectorySession:
    """Mutated only under the adapter's existing lock; Event only wakes waiters."""

    goal_request: object
    points: Sequence[TrajectoryPoint]
    done: threading.Event = field(default_factory=threading.Event)
    phase: TrajectoryPhase = TrajectoryPhase.RESERVED
    reason: str = ""
    active: Optional[_ActiveTrajectory] = None

    def interrupt(self, reason: str) -> None:
        if self.phase is _RESERVED:
            self.reason = reason
            self.phase = _INTERRUPTED
            self.done.set()
        elif self.phase is _RUNNING:
            self.finish(reason)

    def begin(self) -> bool:
        if self.phase is not _RESERVED:
            return False
        self.phase = _RUNNING
        return True

    def finish(self, reason: str) -> None:
        if self.phase is _COMPLETED:
            return
        if self.phase is not _INTERRUPTED:
            self.reason = reason
        self.phase = _COMPLETED
        if not self.done.is_set():
            self.done.set()
