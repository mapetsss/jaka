"""Bounded six-axis MuJoCo contact task; never a cabinet controller.

The same runner can be advanced by the simulator timer or offline physics tests.
Forces come from MuJoCo solver contacts, not injected samples or ROS messages.
"""
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.runtime import ControlMode


@dataclass(frozen=True)
class ContactTaskConfig:
    technique: str
    surface_point: tuple
    surface_normal: tuple
    surface_tangent: tuple
    target_force: float = 1.0
    contact_threshold: float = 0.5
    force_tolerance: float = 0.3
    hold_duration: float = 3.0
    speed: float = 0.002
    force_gain: float = 0.002
    force_filter_time: float = 0.02
    maximum_force: float = 5.0
    maximum_torque: float = 1.0
    maximum_displacement: float = 0.012
    maximum_lateral: float = 0.002
    maximum_joint_displacement: float = 0.05
    maximum_reverse_displacement: float = 0.001
    maximum_sample_gap: float = 0.2
    search_timeout: float = 5.0
    establish_timeout: float = 5.0
    retreat_timeout: float = 8.0
    retreat_distance: float = 0.006
    push_distance: float = 0.001
    knead_radius: float = 0.0005


def load_task_config(technique, point, normal, tangent, path=None):
    path = Path(path) if path else Path(get_package_share_directory('massage_mujoco')) / 'config/contact_task.yaml'
    with path.open() as stream:
        parameters = yaml.safe_load(stream)['contact_task']
    return ContactTaskConfig(technique, point, normal, tangent, **parameters)


class ContactTask:
    """Search -> establish -> technique -> unload -> retreat -> terminal."""

    TERMINAL = {'COMPLETE', 'CANCELED', 'FAULT'}

    def __init__(self, runtime, config):
        self.runtime, self.config = runtime, config
        self.origin = np.asarray(config.surface_point, dtype=float)
        normal = np.asarray(config.surface_normal, dtype=float)
        tangent = np.asarray(config.surface_tangent, dtype=float)
        if any(v.shape != (3,) or not np.all(np.isfinite(v))
               for v in (self.origin, normal, tangent)):
            raise ValueError('explicit finite surface vectors are required')
        if np.linalg.norm(normal) < 1e-9:
            raise ValueError('surface normal must be nonzero')
        self.normal = normal / np.linalg.norm(normal)
        tangent = tangent - self.normal * (tangent @ self.normal)
        if np.linalg.norm(tangent) < 1e-9:
            raise ValueError('surface tangent must not be parallel to normal')
        self.tangent = tangent / np.linalg.norm(tangent)
        self.binormal = np.cross(self.normal, self.tangent)
        values = [v for v in vars(config).values() if isinstance(v, (int, float))]
        if not np.all(np.isfinite(values)) or min(values) <= 0:
            raise ValueError('task limits must be finite and positive')
        if config.technique not in ('press', 'push', 'knead'):
            raise ValueError('technique must be press, push or knead')
        if not config.contact_threshold < config.target_force < config.maximum_force:
            raise ValueError('force thresholds are inconsistent')
        if config.push_distance > config.maximum_lateral or 2 * config.knead_radius > config.maximum_lateral:
            raise ValueError('technique exceeds lateral displacement limit')
        if runtime.control_mode is not ControlMode.POSITION:
            raise ValueError('contact task requires position mode')
        state = runtime.state()
        self.start_position = state.tool_position.copy()
        self.start_joints = state.position.copy()
        self.rotation = state.tool_rotation.copy()
        clearance = float((self.start_position - self.origin) @ self.normal)
        if not 0.001 <= clearance <= 0.002:
            raise ValueError('simulation task requires a measured 1-2 mm initial TCP gap')
        offset = self.start_position - self.origin - clearance * self.normal
        if np.linalg.norm(offset) > 0.001:
            raise ValueError('surface point is not below the initial TCP')
        if self.rotation[:, 2] @ (-self.normal) < np.cos(np.deg2rad(3)):
            raise ValueError('tool axis does not face the surface')
        if runtime.contacts():
            raise ValueError('task must start without contact')
        self.state = 'SEARCH'
        self.fault = ''
        self.cancel_requested = False
        self.recovery_confirmed = False
        self.started_at = self.phase_at = self.previous_time = state.time
        self.samples = 0
        self.stable_since = None
        self.technique_start = None
        self.retreat_start = None
        self.retreat_at = None
        self.unloaded_since = None
        self.events = [(state.time, self.state)]
        self.trace = []
        self.force = 0.0
        self.filtered_force = 0.0
        self.lost_samples = 0
        self.peak_force = 0.0
        self.peak_lateral = 0.0
        self.qref = state.position.copy()
        self._scratch = mujoco.MjData(runtime.model)
        self._qaddr = np.array([runtime.model.joint(n).qposadr[0] for n in JOINT_NAMES])
        self._daddr = np.array([runtime.model.joint(n).dofadr[0] for n in JOINT_NAMES])
        self._site = runtime.model.site('massage_tool_tip').id

    @property
    def finished(self):
        return self.state in self.TERMINAL

    def cancel(self):
        self.cancel_requested = True

    def _transition(self, state, now):
        self.state, self.phase_at = state, now
        self.events.append((now, state))

    def _hold(self):
        self.runtime.clear_trajectory_feedforward()
        actual = self.runtime.state().position.copy()
        if np.all(np.isfinite(actual)):
            self.qref = actual
        self.runtime.set_target(self.qref)

    def _retreat(self, now, reason=''):
        if reason and not self.fault:
            self.fault = reason
        if self.state not in ('UNLOAD', 'RETREAT', 'SETTLE'):
            self._hold()
            self.retreat_start = self.runtime.state().tool_position.copy()
            self.retreat_at = now
            self._transition('UNLOAD', now)

    def _stop(self, reason, now):
        self.fault = self.fault or reason
        self._hold()
        self._transition('FAULT', now)

    def _command(self, velocity, dt):
        # Integrate a joint reference through the full six-axis site Jacobian.
        # Angular velocity is zero: retain orientation during small local paths.
        model, scratch = self.runtime.model, self._scratch
        scratch.qpos[:] = self.runtime.data.qpos
        scratch.qpos[self._qaddr] = self.qref
        mujoco.mj_forward(model, scratch)
        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, scratch, jp, jr, self._site)
        jac = np.vstack((jp[:, self._daddr], jr[:, self._daddr]))
        twist = np.r_[velocity, np.zeros(3)]
        qvel = jac.T @ np.linalg.solve(jac @ jac.T + 1e-8 * np.eye(6), twist)
        if np.max(np.abs(qvel)) > 0.05:
            raise ValueError('local Cartesian path exceeds joint speed gate')
        candidate = self.qref + dt * qvel
        if np.max(np.abs(candidate - self.start_joints)) > self.config.maximum_joint_displacement:
            raise ValueError('joint reference displacement exceeded')
        self.runtime.set_target(candidate)
        self.qref = candidate

    def update(self):
        """Read one fresh physical sample and set the next actuator reference."""
        if self.finished:
            return
        state, cfg = self.runtime.state(), self.config
        now = state.time
        dt = now - self.previous_time
        if dt == 0:
            return
        self.previous_time = now
        contacts = self.runtime.contacts()
        self.force = sum(c.normal_force for c in contacts if c.massage_pair)
        self.peak_force = max(self.peak_force, self.force)
        delta = state.tool_position - self.start_position
        lateral = np.linalg.norm(delta - self.normal * (delta @ self.normal))
        self.peak_lateral = max(self.peak_lateral, lateral)
        if dt < 0 or dt > cfg.maximum_sample_gap:
            self._stop('invalid physical sample interval', now)
            return
        # Mesh contact manifolds can disappear for a single solver sample at
        # tangential support transitions. Retain raw-force hard limits; use a
        # documented 20 ms sensor filter for regulation, and three fresh raw
        # samples for loss detection (the same debounce as contact acquisition).
        self.filtered_force += (1 - np.exp(-dt / cfg.force_filter_time)) * (self.force - self.filtered_force)
        self.trace.append([now, self.state, self.force, *state.tool_position.tolist(), self.filtered_force])
        if not np.all(np.isfinite(np.r_[state.position, state.tool_wrench, state.tool_position, self.force])):
            self._stop('nonfinite physical feedback', now)
            return
        if any(not c.massage_pair and c.normal_force > 0 for c in contacts):
            self._stop('unexpected collision; automatic retreat is not assumed safe', now)
            return
        if (np.linalg.norm(delta) > cfg.maximum_displacement or lateral > cfg.maximum_lateral
                or np.max(np.abs(state.position - self.start_joints)) > cfg.maximum_joint_displacement):
            self._stop('physical displacement exceeded', now)
            return
        if self.state not in ('UNLOAD', 'RETREAT', 'SETTLE') and delta @ self.normal > cfg.maximum_reverse_displacement:
            self._stop('reverse approach displacement exceeded', now)
            return
        if self.force > cfg.maximum_force or np.max(np.abs(state.tool_wrench[3:])) > cfg.maximum_torque:
            self._retreat(now, 'force or torque limit exceeded')
        if self.cancel_requested:
            self._retreat(now)

        velocity = np.zeros(3)
        if self.state == 'SEARCH':
            self.samples = self.samples + 1 if self.force >= cfg.contact_threshold else 0
            if self.samples >= 3:
                self._transition('ESTABLISH', now)
            elif now - self.phase_at >= cfg.search_timeout:
                self._retreat(now, 'contact search timed out')
            else:
                velocity = -self.normal * cfg.speed
        if self.state in ('ESTABLISH', 'TECHNIQUE'):
            velocity = -self.normal * np.clip(cfg.force_gain * (cfg.target_force - self.filtered_force), -cfg.speed, cfg.speed)
            in_band = abs(self.filtered_force - cfg.target_force) <= cfg.force_tolerance
            if self.state == 'ESTABLISH':
                self.stable_since = (self.stable_since if self.stable_since is not None else now) if in_band else None
                if self.stable_since is not None and now - self.stable_since >= 0.3:
                    self.technique_start = state.tool_position.copy()
                    self._transition('TECHNIQUE', now)
                elif now - self.phase_at >= cfg.establish_timeout:
                    self._retreat(now, 'target force did not stabilize')
            else:
                elapsed = now - self.phase_at
                self.lost_samples = self.lost_samples + 1 if self.force < cfg.contact_threshold else 0
                if self.lost_samples >= 3:
                    self._retreat(now, 'contact lost during technique')
                elif not in_band:
                    self._retreat(now, 'force left steady tolerance')
                elif elapsed >= cfg.hold_duration:
                    self._retreat(now)
                elif cfg.technique == 'push':
                    velocity += self.tangent * (cfg.push_distance / cfg.hold_duration)
                elif cfg.technique == 'knead':
                    omega = 2 * np.pi / cfg.hold_duration
                    velocity += cfg.knead_radius * omega * (
                        self.tangent * np.cos(omega * elapsed) + self.binormal * np.sin(omega * elapsed))
        if self.state in ('UNLOAD', 'RETREAT', 'SETTLE'):
            # Release means measured force disappears; holding a reference alone
            # can leave the elastic pad compressed.
            distance = float((state.tool_position - self.retreat_start) @ self.normal)
            if now - self.retreat_at > cfg.retreat_timeout:
                self._stop('retreat timed out; contact may remain', now)
                return
            if self.state == 'SETTLE':
                if self.force >= 0.05:
                    self.unloaded_since = None
                    self._transition('UNLOAD', now)
                elif now - self.phase_at >= 0.3 and np.max(np.abs(state.velocity)) < 0.001:
                    self.recovery_confirmed = True
                    terminal = 'FAULT' if self.fault else ('CANCELED' if self.cancel_requested else 'COMPLETE')
                    self._transition(terminal, now)
                    return
                else:
                    return
            velocity = self.normal * cfg.speed
            if self.force < 0.05:
                self.unloaded_since = self.unloaded_since if self.unloaded_since is not None else now
                if now - self.unloaded_since >= 0.2 and self.state == 'UNLOAD':
                    self._transition('RETREAT', now)
            else:
                self.unloaded_since = None
            if distance >= cfg.retreat_distance and self.force < 0.05 and self.state == 'RETREAT':
                self._hold()
                self._transition('SETTLE', now)
                return
        try:
            self._command(velocity, dt)
        except (ValueError, np.linalg.LinAlgError) as error:
            self._stop(str(error), now)


def prepare_pad_fixture(runtime):
    """Initialize the canonical non-human pad scene before any task starts.

    Simulation-only pose initialization, not a planned move from arm home.
    """
    q = np.array([-0.05528071336489735, 0.45352449355905444,
                  -0.695672355999869, 0.24214786244081016,
                  -0.055280713364897385, 4.453039108328889e-15])
    # The established fixture pose has a 5 mm gap. Solve a 3.5 mm local offset
    # before reset; the actual task then starts with a 1.5 mm measured gap.
    scratch = mujoco.MjData(runtime.model)
    qaddr = [runtime.model.joint(n).qposadr[0] for n in JOINT_NAMES]
    daddr = [runtime.model.joint(n).dofadr[0] for n in JOINT_NAMES]
    target, _ = runtime.tool_pose_for_positions(q)
    target[1] -= 0.0035
    for _ in range(20):
        scratch.qpos[qaddr] = q
        mujoco.mj_forward(runtime.model, scratch)
        jp, jr = np.zeros((3, runtime.model.nv)), np.zeros((3, runtime.model.nv))
        mujoco.mj_jacSite(runtime.model, scratch, jp, jr, runtime.model.site('massage_tool_tip').id)
        jac = np.vstack((jp[:, daddr], jr[:, daddr]))
        error = np.r_[target - scratch.site_xpos[runtime.model.site('massage_tool_tip').id], np.zeros(3)]
        q += np.linalg.lstsq(jac, error, rcond=1e-8)[0]
    runtime.reset(q)
    runtime.step(500)
    point = np.asarray(runtime.config.contact_pad.position).copy()
    point[1] += runtime.config.contact_pad.size[1] / 2
    return tuple(point)
