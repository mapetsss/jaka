"""Six robot joints, imported massage head, and actual pad contact forces."""
from dataclasses import replace

import numpy as np
import pytest

from massage_mujoco.contact_task import ContactTask, load_task_config, prepare_pad_fixture
from massage_mujoco.runtime import MujocoRuntime


def task_fixture(technique='press', **overrides):
    runtime = MujocoRuntime()
    point = prepare_pad_fixture(runtime)
    config = replace(load_task_config(technique, point, (0, 1, 0), (1, 0, 0)), **overrides)
    return runtime, ContactTask(runtime, config)


def run(runtime, task, perturb=None):
    for _ in range(25000):
        runtime.step()
        if perturb is not None:
            perturb(runtime, task)
        task.update()
        if task.finished:
            break
    assert task.finished, task.events
    # Let residual joint/elastic velocity settle after a captured hold target.
    runtime.step(500)
    return sum(c.normal_force for c in runtime.contacts() if c.massage_pair)


@pytest.mark.parametrize('technique', ['press', 'push', 'knead'])
def test_three_techniques_complete_and_physically_unload(technique):
    runtime, task = task_fixture(technique)
    assert run(runtime, task) < 0.05
    assert task.state == 'COMPLETE', (task.fault, task.events)
    assert task.recovery_confirmed
    assert [phase for _, phase in task.events] == [
        'SEARCH', 'ESTABLISH', 'TECHNIQUE', 'UNLOAD', 'RETREAT', 'SETTLE', 'COMPLETE']
    times = dict((phase, stamp) for stamp, phase in task.events)
    assert times['UNLOAD'] - times['TECHNIQUE'] >= 3.0
    assert task.peak_force < 5.0 and task.peak_lateral < 0.002
    assert np.max(np.abs(runtime.state().velocity)) < 0.001
    if technique == 'push':
        assert task.peak_lateral > 0.0008
    if technique == 'knead':
        path = np.array([row[3:] for row in task.trace if row[1] == 'TECHNIQUE'])
        assert np.ptp(path[:, 0]) > 0.0007
        assert np.ptp(path[:, 2]) > 0.0007


@pytest.mark.parametrize('phase', ['SEARCH', 'TECHNIQUE'])
def test_cancel_stops_tangent_then_unloads_and_releases(phase):
    runtime, task = task_fixture('push')
    def cancel(_, task):
        if task.state == phase:
            task.cancel()
    assert run(runtime, task, cancel) < 0.05
    assert task.state == 'CANCELED'
    assert task.recovery_confirmed


@pytest.mark.parametrize('failure', ['missing_contact', 'contact_loss', 'over_force'])
def test_physical_surface_failures_are_bounded_and_unloaded(failure):
    runtime, task = task_fixture()
    fired = False
    def perturb(runtime, task):
        nonlocal fired
        if fired or (failure != 'missing_contact' and task.state != 'TECHNIQUE'):
            return
        # Move the actual elastic pad. Do not fabricate a force sample.
        index = runtime.model.body('contact_pad').id
        runtime.model.body_pos[index, 1] += 0.003 if failure == 'over_force' else -0.03
        fired = True
    assert run(runtime, task, perturb) < 0.05
    assert task.state == 'FAULT'
    assert any(text in task.fault for text in ('timed out', 'contact lost', 'force', 'tolerance'))
    assert 'UNLOAD' in [phase for _, phase in task.events]
    if failure == 'over_force':
        assert task.peak_force > task.config.maximum_force


def test_stale_physics_stops_without_claiming_safe_retreat():
    runtime, task = task_fixture()
    runtime.step(201)
    task.update()
    assert task.state == 'FAULT'
    assert 'sample interval' in task.fault
    assert 'RETREAT' not in [phase for _, phase in task.events]
    assert not task.recovery_confirmed


def test_missing_point_rejected_without_command():
    runtime, task = task_fixture()
    before = runtime.target_positions()
    with pytest.raises(ValueError, match='finite surface'):
        ContactTask(runtime, replace(task.config, surface_point=(np.nan,) * 3))
    np.testing.assert_array_equal(before, runtime.target_positions())


@pytest.mark.parametrize('failure', ['establish_timeout', 'retreat_timeout', 'joint_limit'])
def test_unsatisfied_stage_exits_never_report_completion(failure):
    options = {
        'establish_timeout': {'establish_timeout': 0.1},
        'retreat_timeout': {'retreat_timeout': 0.1},
        'joint_limit': {'maximum_joint_displacement': 0.001},
    }[failure]
    runtime, task = task_fixture(**options)
    if failure == 'retreat_timeout':
        task.cancel()
    run(runtime, task)
    assert task.state == 'FAULT'
    assert task.recovery_confirmed == (failure == 'establish_timeout')
    assert 'COMPLETE' not in [phase for _, phase in task.events]


@pytest.mark.parametrize('field', ['position', 'tool_wrench'])
def test_invalid_feedback_holds_last_finite_reference(monkeypatch, field):
    runtime, task = task_fixture()
    runtime.step()
    original = runtime.state()
    before = runtime.target_positions()
    monkeypatch.setattr(runtime, 'state', lambda: replace(
        original, **{field: np.full(6, np.nan)}))
    task.update()
    assert task.state == 'FAULT' and not task.recovery_confirmed
    assert 'nonfinite' in task.fault
    assert np.all(np.isfinite(runtime.target_positions()))
    if field == 'position':
        np.testing.assert_array_equal(before, runtime.target_positions())
