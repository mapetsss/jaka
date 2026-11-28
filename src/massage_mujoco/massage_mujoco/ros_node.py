"""MuJoCo 的 ROS 2 轨迹、反馈及可选 Viewer 适配入口。"""

from contextlib import ExitStack, nullcontext
from dataclasses import dataclass
import math
import json
from pathlib import Path
import threading
import time
from typing import Optional, Sequence

from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, PoseStamped, TwistStamped, WrenchStamped
import mujoco
import numpy as np
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from massage_mujoco.contact_task import ContactTask, load_task_config, prepare_pad_fixture
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from massage_msgs.msg import ContactPoint, ContactState
from massage_mujoco.contact import ContactMonitor
from massage_mujoco.features import (
    TeachingTrajectory,
    TcpDiagnosticTracker,
)
from massage_mujoco.model import JOINT_NAMES
from massage_mujoco.node_lifecycle import run_ros_node
from massage_mujoco.runtime import ControlMode, MujocoRuntime, TrajectoryPoint
from massage_mujoco.trajectory import sample_trajectory, sample_trajectory_velocity
from massage_mujoco.trajectory_session import _ActiveTrajectory, TrajectoryPhase, TrajectorySession
from massage_mujoco.control_ownership import _ControlOwner, ControlOwnership
from massage_mujoco.ros_trajectory_adapter import RosTrajectoryAdapter, _time_message
from massage_mujoco.ros_mode_services import RosModeServices


# Bind Enum members once: Python 3.10 Enum class lookup allocates on each tick.
_RUNNING_PHASE = TrajectoryPhase.RUNNING

@dataclass
class _TeachReplay:
    points: Sequence[TrajectoryPoint]
    start_positions: np.ndarray
    start_time: float



def _joint_mouse_perturbation_active(active: int) -> bool:
    """Return whether the Viewer is rotating or pulling a selected body."""
    joint_perturbations = (
        int(mujoco.mjtPertBit.mjPERT_ROTATE)
        | int(mujoco.mjtPertBit.mjPERT_TRANSLATE)
    )
    return bool(int(active) & joint_perturbations)


class MujocoNode(RosTrajectoryAdapter, RosModeServices, ControlOwnership, Node):
    """Expose MuJoCo state and position trajectories through ROS 2."""

    def __init__(self, **kwargs) -> None:
        context = kwargs.get("context") or rclpy.get_default_context()
        if context.get_domain_id() == 66:
            raise RuntimeError(
                "Refusing to create a simulator in hardware ROS domain 66; "
                "use ROS_DOMAIN_ID=71 or mujoco_sim.launch.py")
        super().__init__("massage_mujoco", **kwargs)
        self._lock = threading.RLock()
        self._viewer = None
        self._action_server = None
        # The entry-point owner cannot destroy a node whose constructor failed.
        # Cover partial initialization here, including viewer/Action resources.
        with ExitStack() as cleanup:
            cleanup.callback(super().destroy_node)
            cleanup.callback(self._destroy_action_server)
            cleanup.callback(self._close_viewer)
            self._initialize()
            cleanup.pop_all()

    def _initialize(self) -> None:
        self._declare_parameters()
        realtime_factor = self._configure_runtime()
        self._initialize_control_state()
        self._start_viewer()
        self._create_ros_interfaces(realtime_factor)

    def _declare_parameters(self) -> None:
        self.declare_parameter("config_path", "")
        self.declare_parameter("initial_positions_file", "")
        self.declare_parameter("use_prone_mannequin", False)
        self.declare_parameter("physics_steps_per_update", 10)
        self.declare_parameter("realtime_factor", 1.0)
        self.declare_parameter("goal_tolerance", 0.01)
        self.declare_parameter("goal_time_tolerance", 2.0)
        self.declare_parameter("wrench_frame_id", "massage_head_link")
        self.declare_parameter("use_mujoco_viewer", False)
        self.declare_parameter("contact_task_fixture", False)
        self.declare_parameter("contact_task_technique", "press")
        for axis in 'xyz':
            self.declare_parameter(f"contact_task_surface_{axis}", float('nan'))
        for axis, value in zip('xyz', (0.0, 1.0, 0.0)):
            self.declare_parameter(f"contact_task_normal_{axis}", value)
        for axis, value in zip('xyz', (1.0, 0.0, 0.0)):
            self.declare_parameter(f"contact_task_tangent_{axis}", value)
        self.declare_parameter("show_mujoco_left_ui", True)
        self.declare_parameter("show_mujoco_right_ui", True)
        # Viewer torque commands are added on top of bias-force compensation.
        # Keep the default range narrow enough for precise slider adjustment;
        # larger experiments can explicitly override the launch parameter.
        self.declare_parameter("joint_control_maximum_torque", 5.0)
        self.declare_parameter("joint_2_control_maximum_torque", 13.45)
        self.declare_parameter("joint_3_control_maximum_torque", 3.504)
        self.declare_parameter("joint_4_control_maximum_torque", 0.1105)
        self.declare_parameter("joint_5_control_maximum_torque", 0.01736)
        self.declare_parameter("joint_6_control_maximum_torque", 0.0002282)
        self.declare_parameter("joint_mouse_control_maximum_torque", 50.0)
        self.declare_parameter(
            "teach_trajectory_file", "log/mujoco/teach_trajectory.yaml"
        )
        self.declare_parameter("teach_replay_maximum_joint_speed", 0.4)
        self.declare_parameter("teach_replay_minimum_segment_duration", 0.2)
        self.declare_parameter("tcp_diagnostic_trace_length", 500)
        self.declare_parameter("tcp_diagnostic_publish_period", 0.05)
        for name in ("show_contact_points", "show_contact_forces",
                     "show_collision_proxies", "show_site_frames"):
            self.declare_parameter(name, False)

    def _configure_runtime(self) -> float:
        raw_config_path = self.get_parameter("config_path").value
        config_path = Path(raw_config_path) if raw_config_path else None
        raw_initial_positions_path = self.get_parameter(
            "initial_positions_file"
        ).value
        initial_positions_path = (
            Path(raw_initial_positions_path) if raw_initial_positions_path else None
        )
        self._runtime = MujocoRuntime(
            config_path,
            use_prone_mannequin=bool(
                self.get_parameter("use_prone_mannequin").value
            ),
            initial_positions_path=initial_positions_path,
        )
        self._contact_monitor = ContactMonitor(self._runtime.config.contact_monitor)
        self._steps_per_update = int(
            self.get_parameter("physics_steps_per_update").value
        )
        realtime_factor = float(self.get_parameter("realtime_factor").value)
        self._goal_tolerance = float(self.get_parameter("goal_tolerance").value)
        self._goal_time_tolerance = float(
            self.get_parameter("goal_time_tolerance").value
        )
        self._wrench_frame_id = str(
            self.get_parameter("wrench_frame_id").value
        )
        self._joint_control_maximum_torque = float(
            self.get_parameter("joint_control_maximum_torque").value
        )
        self._joint_control_maximum_torques = np.array(
            [self._joint_control_maximum_torque] + [
                float(self.get_parameter(
                    f"joint_{index}_control_maximum_torque"
                ).value)
                for index in range(2, len(JOINT_NAMES) + 1)
            ]
        )
        self._joint_mouse_control_maximum_torque = float(
            self.get_parameter("joint_mouse_control_maximum_torque").value
        )
        self._teach_file = Path(
            str(self.get_parameter("teach_trajectory_file").value)
        )
        self._teach_maximum_speed = float(
            self.get_parameter("teach_replay_maximum_joint_speed").value
        )
        self._teach_minimum_duration = float(
            self.get_parameter("teach_replay_minimum_segment_duration").value
        )
        self._tcp_trace_length = int(
            self.get_parameter("tcp_diagnostic_trace_length").value
        )
        self._tcp_diagnostic_period = float(
            self.get_parameter("tcp_diagnostic_publish_period").value
        )
        if self._steps_per_update < 1:
            raise ValueError("physics_steps_per_update must be positive")
        if realtime_factor <= 0.0:
            raise ValueError("realtime_factor must be positive")
        if self._goal_tolerance <= 0.0 or self._goal_time_tolerance < 0.0:
            raise ValueError("trajectory tolerances are invalid")
        if (
            not np.all(np.isfinite(self._joint_control_maximum_torques))
            or np.any(self._joint_control_maximum_torques <= 0.0)
        ):
            raise ValueError("joint control maximum torques must be positive")
        if (
            not np.isfinite(self._joint_mouse_control_maximum_torque)
            or self._joint_mouse_control_maximum_torque <= 0.0
        ):
            raise ValueError("joint mouse control maximum torque must be positive")
        if (
            not np.isfinite(self._teach_maximum_speed)
            or self._teach_maximum_speed <= 0.0
            or not np.isfinite(self._teach_minimum_duration)
            or self._teach_minimum_duration <= 0.0
        ):
            raise ValueError("teaching replay timing parameters must be positive")
        if self._tcp_trace_length < 2:
            raise ValueError("tcp_diagnostic_trace_length must be at least two")
        if (
            not np.isfinite(self._tcp_diagnostic_period)
            or self._tcp_diagnostic_period <= 0.0
        ):
            raise ValueError("tcp_diagnostic_publish_period must be positive")
        # Construct once here so bad force-control parameters fail at startup.
        self._runtime.set_native_torque_control_limits(
            self._joint_control_maximum_torques
        )

        return realtime_factor

    def _initialize_control_state(self) -> None:
        self._contact_task = None
        self._contact_task_point = None
        if self.get_parameter("contact_task_fixture").value:
            if self.get_parameter("use_prone_mannequin").value:
                raise ValueError('contact task fixture requires the non-human pad')
            self._contact_task_point = prepare_pad_fixture(self._runtime)
        self._session: Optional[TrajectorySession] = None
        self._control_owner = _ControlOwner.IDLE
        self._expected_joint_target = self._runtime.target_positions()
        self._expected_joint_torque = self._runtime.torque_controls()
        self._mouse_joint_index = None
        self._mouse_joint_body_id = None
        self._clock_offset = 0.0
        self._last_simulation_time = float(self._runtime.data.time)
        self._last_clock_time = self._last_simulation_time
        self._teaching = TeachingTrajectory(len(JOINT_NAMES))
        self._teach_replay: Optional[_TeachReplay] = None
        self._latest_contacts = []
        self._tcp_diagnostics = TcpDiagnosticTracker()
        self._tcp_actual_trace = []
        self._tcp_target_trace = []
        self._last_tcp_diagnostic_time = -math.inf

    def _start_viewer(self) -> None:
        use_mujoco_viewer = bool(
            self.get_parameter("use_mujoco_viewer").value
        )
        show_mujoco_left_ui = bool(
            self.get_parameter("show_mujoco_left_ui").value
        )
        show_mujoco_right_ui = bool(
            self.get_parameter("show_mujoco_right_ui").value
        )
        self._viewer = None
        if use_mujoco_viewer:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(
                self._runtime.model,
                self._runtime.data,
                show_left_ui=show_mujoco_left_ui,
                show_right_ui=show_mujoco_right_ui,
            )
            with self._viewer.lock():
                self._viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                self._viewer.cam.lookat[:] = [0.30, 0.0, 0.55]
                self._viewer.cam.distance = 1.75
                self._viewer.cam.azimuth = 135.0
                self._viewer.cam.elevation = -18.0
                self._viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = bool(
                    self.get_parameter("show_contact_points").value)
                self._viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTFORCE] = bool(
                    self.get_parameter("show_contact_forces").value)
                self._viewer.opt.geomgroup[3] = bool(
                    self.get_parameter("show_collision_proxies").value)
                self._viewer.opt.geomgroup[4] = False
                if self.get_parameter("show_site_frames").value:
                    self._viewer.opt.frame = mujoco.mjtFrame.mjFRAME_SITE
            self._viewer.sync()
            self._viewer.set_texts((
                mujoco.mjtFontScale.mjFONTSCALE_100,
                mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                "Joint mouse control",
                "Double-click link; Ctrl + left rotates, right pulls",
            ))
            self.get_logger().info("MuJoCo viewer started")

    def _create_ros_interfaces(self, realtime_factor: float) -> None:
        callback_group = ReentrantCallbackGroup()
        self._contact_publisher = self.create_publisher(
            ContactState, "/massage_mujoco/contact_state", 10)
        self._contact_event_publisher = self.create_publisher(
            ContactState, "/massage_mujoco/contact_events", 100)
        self._clock_publisher = self.create_publisher(Clock, "/clock", 1)
        self._joint_state_publisher = self.create_publisher(
            JointState, "/joint_states", 10
        )
        self._controller_state_publisher = self.create_publisher(
            JointTrajectoryControllerState,
            "/jaka_s5_controller/controller_state",
            10,
        )
        mode_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._control_mode_publisher = self.create_publisher(
            String,
            "/massage_mujoco/control_mode",
            mode_qos,
        )
        self._control_owner_publisher = self.create_publisher(
            String,
            "/massage_mujoco/control_owner",
            mode_qos,
        )
        self._wrench_publisher = self.create_publisher(
            WrenchStamped, "/massage_ft_broadcaster/wrench", 10
        )
        self._raw_wrench_publisher = self.create_publisher(
            WrenchStamped, "/massage/ft_sensor/wrench_raw", 10
        )
        self._teach_status_publisher = self.create_publisher(
            String, "/massage_mujoco/teach/status", mode_qos
        )
        self._tcp_actual_pose_publisher = self.create_publisher(
            PoseStamped, "/massage_mujoco/tcp/actual_pose", 10
        )
        self._tcp_target_pose_publisher = self.create_publisher(
            PoseStamped, "/massage_mujoco/tcp/target_pose", 10
        )
        self._tcp_actual_velocity_publisher = self.create_publisher(
            TwistStamped, "/massage_mujoco/tcp/actual_velocity", 10
        )
        self._tcp_diagnostic_publisher = self.create_publisher(
            DiagnosticArray, "/massage_mujoco/tcp/diagnostics", 10
        )
        self._tcp_trace_publisher = self.create_publisher(
            MarkerArray, "/massage_mujoco/tcp/traces", 10
        )
        self._mode_services = [
            self.create_service(
                Trigger,
                "/massage_mujoco/set_position_mode",
                lambda request, response: self._set_control_mode(
                    ControlMode.POSITION, request, response
                ),
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/set_hold_mode",
                lambda request, response: self._set_control_mode(
                    ControlMode.HOLD, request, response
                ),
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/set_gravity_mode",
                lambda request, response: self._set_control_mode(
                    ControlMode.GRAVITY, request, response
                ),
                callback_group=callback_group,
            ),
        ]
        self._teach_services = [
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/record_point",
                self._record_teaching_point,
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/clear",
                self._clear_teaching_points,
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/save",
                self._save_teaching_points,
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/load",
                self._load_teaching_points,
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/replay",
                self._start_teaching_replay,
                callback_group=callback_group,
            ),
            self.create_service(
                Trigger,
                "/massage_mujoco/teach/stop",
                self._stop_teaching_replay_service,
                callback_group=callback_group,
            ),
        ]
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            "/jaka_s5_controller/follow_joint_trajectory",
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=callback_group,
        )
        self._contact_task_publisher = self.create_publisher(
            String, '/massage_mujoco/contact_task/status', mode_qos)
        self._contact_task_start_service = self.create_service(
            Trigger, '/massage_mujoco/contact_task/start', self._start_contact_task,
            callback_group=callback_group)
        self._contact_task_cancel_service = self.create_service(
            Trigger, '/massage_mujoco/contact_task/cancel', self._cancel_contact_task,
            callback_group=callback_group)
        simulation_period = self._runtime.model.opt.timestep * self._steps_per_update
        self._timer = self.create_timer(
            simulation_period / realtime_factor,
            self._advance,
            callback_group=callback_group,
        )
        self._publish_state(
            stamp_seconds=self._update_clock_time(float(self._runtime.data.time))
        )
        self._publish_control_mode()
        self._publish_control_owner()
        self._publish_teaching_status("IDLE")
        self.get_logger().info(
            "MuJoCo ready: dt=%.6f s, %d steps/update, "
            "realtime_factor=%.3f, viewer=%s"
            % (
                self._runtime.model.opt.timestep,
                self._steps_per_update,
                realtime_factor,
                "on" if self._viewer is not None else "off",
            )
        )

    def _viewer_lock(self):
        if self._viewer is None:
            return nullcontext()
        return self._viewer.lock()


    def _update_clock_time(self, simulation_time: float) -> float:
        """Keep ROS time monotonic when native Reset rewinds MjData time."""
        if simulation_time < self._last_simulation_time:
            update_period = (
                self._runtime.model.opt.timestep * self._steps_per_update
            )
            self._clock_offset = (
                self._last_clock_time + update_period - simulation_time
            )
        clock_time = self._clock_offset + simulation_time
        self._last_simulation_time = simulation_time
        self._last_clock_time = clock_time
        return clock_time

    def _sync_viewer(self) -> None:
        if self._viewer is None:
            return
        if not self._viewer.is_running():
            self.get_logger().info(
                "MuJoCo viewer closed; simulation continues headless"
            )
            self._viewer = None
            with self._lock:
                self._runtime.stop_native_joint_control()
                self._expected_joint_target = self._runtime.target_positions()
                self._expected_joint_torque = self._runtime.torque_controls()
                self._mouse_joint_index = None
                self._mouse_joint_body_id = None
            if self._control_owner in (
                _ControlOwner.NATIVE_JOINT,
            ):
                self._set_control_owner(_ControlOwner.IDLE)
            return
        self._viewer.sync()

    def _close_viewer(self) -> None:
        if self._viewer is None:
            return
        viewer = self._viewer
        self._viewer = None
        viewer.close()
        deadline = time.monotonic() + 2.0
        while viewer.m is not None and time.monotonic() < deadline:
            time.sleep(0.01)

    def _publish_teaching_status(self, state: str, detail: str = "") -> None:
        message = f"state={state}; points={len(self._teaching.waypoints)}"
        if detail:
            message += f"; detail={detail}"
        self._teach_status_publisher.publish(String(data=message))

    def _record_teaching_point(self, _request, response):
        with self._lock:
            if self._teach_replay is not None:
                response.success = False
                response.message = "cannot record while an automatic motion is active"
                return response
            with self._viewer_lock():
                positions = self._runtime.state().position
            try:
                count = self._teaching.record(positions)
            except ValueError as error:
                response.success = False
                response.message = str(error)
                return response
            self._publish_teaching_status("READY", f"recorded point {count}")
        response.success = True
        response.message = f"recorded teaching point {count}"
        return response

    def _clear_teaching_points(self, _request, response):
        with self._lock:
            if self._teach_replay is not None:
                response.success = False
                response.message = "cannot clear while teaching replay is active"
                return response
            self._teaching.clear()
            self._publish_teaching_status("IDLE", "trajectory cleared")
        response.success = True
        response.message = "teaching trajectory cleared"
        return response

    def _save_teaching_points(self, _request, response):
        with self._lock:
            if not self._teaching.waypoints:
                response.success = False
                response.message = "teaching trajectory contains no points"
                return response
            try:
                self._teaching.save(self._teach_file, JOINT_NAMES)
            except (OSError, ValueError) as error:
                response.success = False
                response.message = f"failed to save teaching trajectory: {error}"
                return response
        response.success = True
        response.message = f"saved teaching trajectory to {self._teach_file}"
        return response

    def _load_teaching_points(self, _request, response):
        with self._lock:
            if self._teach_replay is not None:
                response.success = False
                response.message = "cannot load while teaching replay is active"
                return response
            try:
                count = self._teaching.load(self._teach_file, JOINT_NAMES)
                for point in self._teaching.waypoints:
                    self._runtime.validate_positions(point)
            except (OSError, ValueError) as error:
                response.success = False
                response.message = f"failed to load teaching trajectory: {error}"
                return response
            self._publish_teaching_status("READY", "trajectory loaded")
        response.success = True
        response.message = f"loaded {count} teaching points"
        return response

    def _start_teaching_replay(self, _request, response):
        with self._lock:
            if self._runtime.control_mode is not ControlMode.POSITION:
                response.success = False
                response.message = "teaching replay requires POSITION mode"
                return response
            # 旧 Servo 门禁退出后，仍拒绝与轨迹、示教或本地控制权竞争。
            if self._session is not None:
                response.success = False
                response.message = "trajectory controller is busy"
                return response
            if self._teach_replay is not None:
                response.success = False
                response.message = "teaching replay is already active"
                return response
            if self._control_owner is not _ControlOwner.IDLE:
                response.success = False
                response.message = "controller owner=" + self._control_owner.value + " required=IDLE"
                return response
            with self._viewer_lock():
                state = self._runtime.state()
                try:
                    points = self._teaching.timed_points(
                        state.position,
                        self._teach_maximum_speed,
                        self._teach_minimum_duration,
                    )
                    for point in points:
                        self._runtime.validate_positions(point.positions)
                except ValueError as error:
                    response.success = False
                    response.message = str(error)
                    return response
                self._runtime.set_target(state.position)
                self._expected_joint_target = state.position.copy()
            self._teach_replay = _TeachReplay(
                points=points,
                start_positions=state.position.copy(),
                start_time=state.time,
            )
            self._set_control_owner(_ControlOwner.TEACH_REPLAY)
            self._publish_teaching_status("REPLAYING")
        response.success = True
        response.message = f"replaying {len(points)} teaching points"
        return response

    def _stop_teaching_replay(
        self, detail: str, viewer_locked: bool = False
    ) -> bool:
        if self._teach_replay is None:
            return False
        context = nullcontext() if viewer_locked else self._viewer_lock()
        with context:
            actual = self._runtime.state().position
            self._runtime.set_target(actual)
            self._expected_joint_target = actual.copy()
        self._teach_replay = None
        self._set_control_owner(_ControlOwner.IDLE)
        self._publish_teaching_status("IDLE", detail)
        return True

    def _stop_teaching_replay_service(self, _request, response):
        with self._lock:
            stopped = self._stop_teaching_replay("stopped by service")
        response.success = stopped
        response.message = (
            "teaching replay stopped" if stopped else "teaching replay is not active"
        )
        return response


    def _contact_task_busy(self):
        return self._contact_task is not None and not self._contact_task.finished

    def _start_contact_task(self, _request, response):
        with self._lock:
            if (self._control_owner is not _ControlOwner.IDLE or self._session is not None
                    or self._contact_task_busy()):
                response.success, response.message = False, 'controller is busy'
                return response
            if self._viewer is not None:
                response.success, response.message = False, 'contact task currently requires headless mode'
                return response
            point = self._contact_task_point
            if point is None:
                point = tuple(self.get_parameter(f'contact_task_surface_{a}').value for a in 'xyz')
            try:
                config = load_task_config(
                    self.get_parameter('contact_task_technique').value, point,
                    tuple(self.get_parameter(f'contact_task_normal_{a}').value for a in 'xyz'),
                    tuple(self.get_parameter(f'contact_task_tangent_{a}').value for a in 'xyz'))
                self._contact_task = ContactTask(self._runtime, config)
            except ValueError as error:
                response.success, response.message = False, str(error)
                return response
            self._set_control_owner(_ControlOwner.CONTACT_TASK)
            self._publish_contact_task_status()
            response.success, response.message = True, 'six-axis physical contact task started'
            return response

    def _cancel_contact_task(self, _request, response):
        with self._lock:
            response.success = self._contact_task_busy()
            if response.success:
                self._contact_task.cancel()
            response.message = 'cancel requests measured unloading and bounded retreat'
            return response

    def _publish_contact_task_status(self):
        task = self._contact_task
        self._contact_task_publisher.publish(String(data=json.dumps(dict(
            state=task.state, fault=task.fault, force=task.force,
            recovery_confirmed=task.recovery_confirmed,
            filtered_force=task.filtered_force, peak_force=task.peak_force,
            peak_lateral=task.peak_lateral, events=task.events))))




    def _advance_teaching_replay(self, state):
        replay = self._teach_replay
        if replay is None:
            return None
        elapsed = state.time - replay.start_time
        next_time = elapsed + (
            self._runtime.model.opt.timestep * self._steps_per_update
        )
        desired = sample_trajectory(
            replay.start_positions, replay.points, next_time
        )
        self._runtime.set_target(desired)
        self._expected_joint_target = desired.copy()
        target = np.asarray(replay.points[-1].positions)
        final_time = replay.points[-1].time_from_start
        if elapsed >= final_time and np.max(np.abs(target - state.position)) <= (
            self._goal_tolerance
        ):
            self._stop_teaching_replay("trajectory completed", viewer_locked=True)
        elif elapsed > final_time + self._goal_time_tolerance:
            self._stop_teaching_replay(
                "goal tolerance was not reached", viewer_locked=True
            )
        return desired





    def _detect_native_joint_control(self) -> None:
        target = self._runtime.target_positions()
        changed = ~np.isclose(
            target,
            self._expected_joint_target,
            rtol=0.0,
            atol=1e-9,
        )
        if not np.any(changed):
            return
        if self._runtime.control_mode is not ControlMode.POSITION:
            self._runtime.set_control_mode(self._runtime.control_mode)
            self._expected_joint_target = self._runtime.target_positions()
            self._expected_joint_torque = self._runtime.torque_controls()
            return
        self._stop_teaching_replay(
            "interrupted by MuJoCo joint control", viewer_locked=True
        )
        self._interrupt_trajectory(
            "trajectory interrupted by MuJoCo joint control"
        )
        self._runtime.accept_native_position_targets(target, changed)
        self._expected_joint_target = self._runtime.target_positions()
        self._expected_joint_torque = self._runtime.torque_controls()
        self._set_control_owner(_ControlOwner.NATIVE_JOINT)

    def _detect_native_torque_control(self) -> None:
        torques = self._runtime.torque_controls()
        changed = ~np.isclose(
            torques,
            self._expected_joint_torque,
            rtol=0.0,
            atol=1e-9,
        )
        if not np.any(changed):
            return
        if self._runtime.control_mode is not ControlMode.POSITION:
            self._runtime.set_control_mode(self._runtime.control_mode)
            self._expected_joint_target = self._runtime.target_positions()
            self._expected_joint_torque = self._runtime.torque_controls()
            return
        self._stop_teaching_replay(
            "interrupted by MuJoCo joint torque control", viewer_locked=True
        )
        self._interrupt_trajectory(
            "trajectory interrupted by MuJoCo joint torque control"
        )
        self._runtime.accept_native_torque_controls(torques, changed)
        self._expected_joint_target = self._runtime.target_positions()
        self._expected_joint_torque = self._runtime.torque_controls()
        self._set_control_owner(_ControlOwner.NATIVE_JOINT)

    def _detect_mouse_joint_control(self) -> None:
        if self._viewer is None:
            if self._mouse_joint_index is not None:
                self._runtime.end_mouse_joint_control()
                self._mouse_joint_index = None
                self._mouse_joint_body_id = None
            return
        perturb = self._viewer.perturb
        selected_body = int(perturb.select)
        selected_joint = self._runtime.joint_index_for_body(selected_body)
        perturbing = _joint_mouse_perturbation_active(perturb.active)
        active = (
            perturbing
            and selected_joint is not None
            and self._runtime.control_mode is ControlMode.POSITION
        )
        if active:
            if self._mouse_joint_index != selected_joint:
                if self._mouse_joint_body_id is not None:
                    self._runtime.data.xfrc_applied[
                        self._mouse_joint_body_id
                    ] = 0.0
                self._runtime.end_mouse_joint_control()
                self._stop_teaching_replay(
                    "interrupted by MuJoCo mouse joint control",
                    viewer_locked=True,
                )
                self._interrupt_trajectory(
                    "trajectory interrupted by MuJoCo mouse joint control"
                )
                self._runtime.begin_mouse_joint_control(selected_joint)
                self._mouse_joint_index = selected_joint
                self._mouse_joint_body_id = selected_body
                self._set_control_owner(_ControlOwner.NATIVE_JOINT)
            self._runtime.update_mouse_joint_torque(
                selected_body,
                self._joint_mouse_control_maximum_torque,
            )
            self._expected_joint_target = self._runtime.target_positions()
            self._expected_joint_torque = self._runtime.torque_controls()
        elif self._mouse_joint_index is not None:
            if self._mouse_joint_body_id is not None:
                self._runtime.data.xfrc_applied[
                    self._mouse_joint_body_id
                ] = 0.0
            self._runtime.end_mouse_joint_control()
            self._mouse_joint_index = None
            self._mouse_joint_body_id = None
            self._expected_joint_target = self._runtime.target_positions()
            self._expected_joint_torque = self._runtime.torque_controls()
            if not np.any(self._runtime.torque_controlled):
                self._set_control_owner(_ControlOwner.IDLE)


    def _advance(self) -> None:
        with self._lock:
            with self._viewer_lock():
                session = self._session
                active = session.active if session is not None else None
                if active is not None and session.phase is not _RUNNING_PHASE:
                    active = None
                if self._runtime.recover_native_reset():
                    self._contact_monitor.reset()
                    self._tcp_diagnostics.reset()
                    self._tcp_actual_trace.clear()
                    self._tcp_target_trace.clear()
                    self.get_logger().info(
                        "MuJoCo restarted at the configured initial pose"
                    )
                    self._interrupt_trajectory(
                        "trajectory interrupted by MuJoCo restart")
                    active = None
                    self._stop_teaching_replay(
                        "interrupted by MuJoCo restart", viewer_locked=True
                    )
                    self._set_control_owner(_ControlOwner.IDLE)
                    self._expected_joint_target = self._runtime.target_positions()
                    self._expected_joint_torque = self._runtime.torque_controls()
                    self._mouse_joint_index = None
                    self._mouse_joint_body_id = None
                    self._publish_control_mode()
                self._detect_native_torque_control()
                self._detect_mouse_joint_control()
                self._detect_native_joint_control()
                pre_step_state = self._runtime.state()
                self._advance_teaching_replay(pre_step_state)
                if active is not None and session.phase is not _RUNNING_PHASE:
                    active = None
                if active is not None:
                    next_time = (
                        self._runtime.state().time
                        - active.start_time
                        + self._runtime.model.opt.timestep
                        * self._steps_per_update
                    )
                    desired = sample_trajectory(
                        active.start_positions, active.points, next_time
                    )
                    velocity = sample_trajectory_velocity(
                        active.start_positions, active.points, next_time
                    )
                    interval = self._runtime.model.opt.timestep * self._steps_per_update
                    previous_velocity = sample_trajectory_velocity(
                        active.start_positions, active.points, next_time - interval
                    )
                    self._runtime.set_trajectory_target(
                        desired, velocity, (velocity - previous_velocity) / interval
                    )
                    self._expected_joint_target = desired.copy()
                if self._contact_task_busy():
                    previous_phase = self._contact_task.state
                    for _ in range(self._steps_per_update):
                        state = self._runtime.step()
                        self._contact_task.update()
                    state = self._runtime.state()
                    if self._contact_task.state != previous_phase:
                        self._publish_contact_task_status()
                    if self._contact_task.finished:
                        if self._contact_task.recovery_confirmed:
                            self._set_control_owner(_ControlOwner.IDLE)
                else:
                    state = self._runtime.step(self._steps_per_update)
                self._expected_joint_target = state.target_position.copy()
                self._expected_joint_torque = state.commanded_torque.copy()
                contacts = self._runtime.contacts()
                self._latest_contacts = contacts
                stamp_seconds = self._update_clock_time(state.time)
                if (
                    self._control_owner is _ControlOwner.NATIVE_JOINT
                    and not np.any(state.torque_controlled)
                    and self._mouse_joint_index is None
                    and np.max(np.abs(
                        state.position - self._expected_joint_target
                    )) <= self._goal_tolerance
                ):
                    self._set_control_owner(_ControlOwner.IDLE)
            self._sync_viewer()
            try:
                self._publish_state(
                    state,
                    contacts,
                    stamp_seconds=stamp_seconds,
                )
            except RuntimeError:
                if rclpy.ok():
                    raise
                return
            if active is not None:
                self._update_active_trajectory(active, state, desired)


    @staticmethod
    def _tcp_pose_message(position, rotation, stamp) -> PoseStamped:
        message = PoseStamped()
        message.header.stamp = stamp
        message.header.frame_id = "world"
        message.pose.position.x = float(position[0])
        message.pose.position.y = float(position[1])
        message.pose.position.z = float(position[2])
        quaternion = np.zeros(4)
        mujoco.mju_mat2Quat(quaternion, np.asarray(rotation).reshape(9))
        message.pose.orientation.w = float(quaternion[0])
        message.pose.orientation.x = float(quaternion[1])
        message.pose.orientation.y = float(quaternion[2])
        message.pose.orientation.z = float(quaternion[3])
        return message

    @staticmethod
    def _append_trace(trace, position, limit) -> None:
        point = np.asarray(position, dtype=float).copy()
        if not trace or np.linalg.norm(point - trace[-1]) >= 0.0005:
            trace.append(point)
            if len(trace) > limit:
                del trace[:-limit]

    @staticmethod
    def _trace_marker(points, stamp, marker_id, name, color) -> Marker:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = "world"
        marker.ns = "massage_mujoco_tcp"
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.004
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.text = name
        marker.points = [
            Point(x=float(item[0]), y=float(item[1]), z=float(item[2]))
            for item in points
        ]
        return marker

    def _publish_tcp_diagnostics(self, state, stamp) -> None:
        if state.time < self._last_tcp_diagnostic_time:
            self._last_tcp_diagnostic_time = -math.inf
        if state.time - self._last_tcp_diagnostic_time < self._tcp_diagnostic_period:
            return
        self._last_tcp_diagnostic_time = state.time
        target_position, target_rotation = self._runtime.tool_pose_for_positions(
            state.target_position
        )
        sample = self._tcp_diagnostics.update(
            state.time, state.tool_position, target_position
        )
        actual_pose = self._tcp_pose_message(
            state.tool_position, state.tool_rotation, stamp
        )
        target_pose = self._tcp_pose_message(
            target_position, target_rotation, stamp
        )
        self._tcp_actual_pose_publisher.publish(actual_pose)
        self._tcp_target_pose_publisher.publish(target_pose)

        velocity = TwistStamped()
        velocity.header = actual_pose.header
        velocity.twist.linear.x = float(sample.actual_velocity[0])
        velocity.twist.linear.y = float(sample.actual_velocity[1])
        velocity.twist.linear.z = float(sample.actual_velocity[2])
        self._tcp_actual_velocity_publisher.publish(velocity)

        # 保留实际速度与轨迹目标误差；旧 Servo 命令速度比已随入口退役。
        status = DiagnosticStatus()
        status.name = "MuJoCo TCP tracking"
        status.hardware_id = "simulation"
        status.level = DiagnosticStatus.OK
        status.message = "TCP tracking telemetry is valid"
        status.values = [
            KeyValue(key="control_owner", value=self._control_owner.value),
            KeyValue(key="actual_speed_mps", value=f"{sample.actual_speed:.9f}"),
            KeyValue(key="position_error_m", value=f"{sample.target_error:.9f}"),
        ]
        diagnostic = DiagnosticArray()
        diagnostic.header.stamp = stamp
        diagnostic.status = [status]
        self._tcp_diagnostic_publisher.publish(diagnostic)

        self._append_trace(
            self._tcp_actual_trace, state.tool_position, self._tcp_trace_length
        )
        self._append_trace(
            self._tcp_target_trace, target_position, self._tcp_trace_length
        )
        traces = MarkerArray()
        traces.markers = [
            self._trace_marker(
                self._tcp_actual_trace,
                stamp,
                0,
                "actual TCP path",
                (0.1, 0.9, 0.2, 0.95),
            ),
            self._trace_marker(
                self._tcp_target_trace,
                stamp,
                1,
                "target TCP path",
                (1.0, 0.2, 0.1, 0.95),
            ),
        ]
        self._tcp_trace_publisher.publish(traces)

    def _publish_state(
        self,
        state=None,
        contacts=None,
        stamp_seconds=None,
    ) -> None:
        if state is None:
            state = self._runtime.state()
        if stamp_seconds is None:
            stamp_seconds = self._update_clock_time(state.time)
        stamp = _time_message(stamp_seconds)
        self._clock_publisher.publish(Clock(clock=stamp))
        joint_state = JointState()
        joint_state.header.stamp = stamp
        joint_state.name = list(JOINT_NAMES)
        joint_state.position = state.position.tolist()
        joint_state.velocity = state.velocity.tolist()
        joint_state.effort = state.actuator_effort.tolist()
        self._joint_state_publisher.publish(joint_state)
        reference = JointTrajectoryPoint(
            positions=state.target_position.tolist(),
            velocities=state.target_velocity.tolist(),
            effort=state.commanded_torque.tolist(),
        )
        feedback = JointTrajectoryPoint(
            positions=state.position.tolist(),
            velocities=state.velocity.tolist(),
            effort=state.actuator_effort.tolist(),
        )
        controller_state = JointTrajectoryControllerState()
        controller_state.header.stamp = stamp
        controller_state.joint_names = list(JOINT_NAMES)
        controller_state.reference = reference
        controller_state.feedback = feedback
        controller_state.error = JointTrajectoryPoint(
            positions=(state.target_position - state.position).tolist(),
        )
        controller_state.output = JointTrajectoryPoint(
            effort=state.actuator_effort.tolist(),
        )
        # Humble keeps these fields for consumers using the older message API.
        controller_state.desired = reference
        controller_state.actual = feedback
        self._controller_state_publisher.publish(controller_state)
        wrench = WrenchStamped()
        wrench.header.stamp = stamp
        wrench.header.frame_id = self._wrench_frame_id
        wrench.wrench.force.x = float(state.tool_wrench[0])
        wrench.wrench.force.y = float(state.tool_wrench[1])
        wrench.wrench.force.z = float(state.tool_wrench[2])
        wrench.wrench.torque.x = float(state.tool_wrench[3])
        wrench.wrench.torque.y = float(state.tool_wrench[4])
        wrench.wrench.torque.z = float(state.tool_wrench[5])
        self._wrench_publisher.publish(wrench)
        self._raw_wrench_publisher.publish(wrench)
        if contacts is None:
            contacts = self._runtime.contacts()
        snapshot = self._contact_monitor.update(state.time, contacts)
        contact = ContactState()
        contact.header.stamp = stamp
        contact.header.frame_id = "world"
        for field in ("in_contact", "over_force", "impact", "unexpected_contact",
                      "normal_force", "force_rate", "events"):
            setattr(contact, field, snapshot[field])
        for item in snapshot['contacts']:
            point = ContactPoint()
            for field in ("body_a", "body_b", "geom_a", "geom_b", "penetration",
                          "normal_force", "massage_pair"):
                setattr(point, field, item[field])
            point.position.x, point.position.y, point.position.z = item['position']
            point.normal.x, point.normal.y, point.normal.z = item['normal']
            contact.contacts.append(point)
        self._contact_publisher.publish(contact)
        if contact.events:
            self._contact_event_publisher.publish(contact)
        self._publish_tcp_diagnostics(state, stamp)

    def _destroy_action_server(self) -> None:
        server = self._action_server
        self._action_server = None
        if server is not None:
            server.destroy()

    def destroy_node(self):
        # Nested finally blocks attempt every cleanup and retain error context.
        try:
            with self._lock:
                try:
                    if getattr(self, "_session", None) is not None:
                        with self._viewer_lock():
                            self._interrupt_trajectory("trajectory interrupted by node shutdown")
                finally:
                    self._close_viewer()
        finally:
            try:
                self._destroy_action_server()
            finally:
                base_result = super().destroy_node()
        return base_result


def main(args=None) -> None:
    """Run the MuJoCo ROS adapter with callbacks on separate executor threads."""
    run_ros_node(
        ros=rclpy,
        node_factory=MujocoNode,
        executor_factory=lambda: MultiThreadedExecutor(num_threads=2),
        args=args,
    )


if __name__ == "__main__":
    main()
