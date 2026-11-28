"""Session phase truth is separate from synchronization and actuator ownership."""

from massage_mujoco.trajectory_session import TrajectoryPhase, TrajectorySession


def test_reserved_interrupt_cannot_finish_new_session():
    old = TrajectorySession(object(), ())
    old.interrupt('mode switch')
    new = TrajectorySession(object(), ())
    assert not old.begin()
    assert new.begin()
    old.finish('late execute')
    assert old.reason == 'mode switch'
    assert old.phase is TrajectoryPhase.COMPLETED
    assert new.phase is TrajectoryPhase.RUNNING
    assert not new.done.is_set()


def test_event_is_not_phase_truth():
    session = TrajectorySession(object(), ())
    session.done.set()
    assert session.phase is TrajectoryPhase.RESERVED
    assert session.begin()
    session.finish('reached')
    assert session.phase is TrajectoryPhase.COMPLETED
    assert session.reason == 'reached'
    assert not session.begin()


def test_running_interrupt_preserves_first_completion_reason():
    session = TrajectorySession(object(), ())
    assert session.begin()
    session.interrupt('native control')
    session.finish('late completion')
    session.interrupt('late interruption')
    assert session.phase is TrajectoryPhase.COMPLETED
    assert session.reason == 'native control'
    assert session.done.is_set()
