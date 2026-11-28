"""用于正式按压任务回归的隔离物理接触被控对象。

三个平移滑块模拟柜端服务及保留的释放租约，接触力由物理求解器提供。
此模型不模拟 JAKA 固件或六轴 IK。
仅由本运行入口启动受保护的 C++ 测试夹具和正式请求核心。
"""
import argparse
import copy
import socket
import uuid
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import mujoco
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped, WrenchStamped
from sensor_msgs.msg import JointState
from massage_msgs.action import ExecuteCartesianMove
from massage_msgs.srv import NativeForceControl, GetRapidRate
from massage_mujoco.test_isolation import prepare_test_domain

XML = """<mujoco><option timestep="0.001" gravity="0 0 0"/>
<worldbody>
 <body name="pad" pos="0 0 -0.025"><geom type="box" size="0.2 0.2 0.025"/></body>
 <body><joint name="x" type="slide" axis="1 0 0" damping="2"/>
  <joint name="y" type="slide" axis="0 1 0" damping="2"/>
  <joint name="z" type="slide" axis="0 0 1" damping="2"/>
  <geom type="sphere" size="0.01" mass="0.2"/>
 </body>
</worldbody><actuator><position joint="x" kp="1000" kv="20"/>
 <position joint="y" kp="1000" kv="20"/><position joint="z" kp="1000" kv="20"/></actuator></mujoco>"""


class Plant(Node):
    def __init__(self):
        super().__init__('press_force_mujoco_bridge')
        self.model = mujoco.MjModel.from_xml_string(XML)
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:] = [0, 0, .022]
        self.data.ctrl[:] = self.data.qpos
        mujoco.mj_forward(self.model, self.data)
        self.lock = threading.RLock()
        self.session = ''
        self.enabled = self.release = self.active = False
        self.stop_requested = False
        self.settings = None
        self.force = 0.0
        self.sample_ns = 0
        self.snapshot = None
        self.batch_id = 0
        self.reader_id = "isolated-mujoco/" + str(uuid.uuid4())
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.separated_since = None
        self.stopped_since = None
        self.restored = True
        self.release_distance = 0.0
        self.events = []
        self.trace = []
        group = ReentrantCallbackGroup()
        self.create_service(NativeForceControl, '/fixture/force', self.force_service, callback_group=group)
        self.create_service(GetRapidRate, '/fixture/rapid', self.rapid_service, callback_group=group)
        self.wrench_pub = self.create_publisher(WrenchStamped, '/fixture/wrench', 10)
        self.joint_pub = self.create_publisher(JointState, '/fixture/joints', 10)
        self.tcp_pub = self.create_publisher(TwistStamped, '/fixture/tcp', 10)
        self.action = ActionServer(self, ExecuteCartesianMove, '/fixture/motion', execute_callback=self.execute,
                                   goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=group)
        self.create_timer(.005, self.tick, callback_group=group)

    def tcp(self):
        return self.data.qpos - np.asarray([0, 0, .01])

    def event(self, name):
        self.events.append(dict(event=name, wall=time.monotonic(), physics_s=float(self.data.time),
                                session=self.session, force_n=self.force, tcp=self.tcp().tolist()))

    def rapid_service(self, _, response):
        response.success = True
        response.rapid_rate = 1.0
        return response

    def stop_confirmed(self):
        return (not self.active and self.stopped_since is not None and
                time.monotonic() - self.stopped_since >= .05)

    def separated(self):
        return (self.separated_since is not None and self.settings is not None and
                time.monotonic() - self.separated_since >= self.settings.release_confirmation_duration)

    def force_service(self, request, response):
        with self.lock:
            response.success = True
            if request.command == request.START:
                if self.session or self.active or self.enabled or self.force > .1 or self.tcp()[2] < .005:
                    response.success = False
                else:
                    self.settings = request
                    self.session = request.session_id
                    self.enabled = True
                    self.release = self.restored = self.stop_requested = False
                    self.release_distance = 0.0
                    self.event('START')
            elif request.command == request.STOP:
                if self.session != request.session_id:
                    response.success = False
                else:
                    self.stop_requested = True
                    if self.enabled:
                        self.data.ctrl[:] = self.data.qpos
                        self.enabled = False
                        self.event('STOP_mode_off_retained')
                    self.release = False
                    response.success = self.stop_confirmed()
            elif request.command == request.BEGIN_RELEASE:
                if not self.session or request.session_id != self.session or self.active:
                    response.success = False
                else:
                    if self.enabled:
                        self.data.ctrl[:] = self.data.qpos
                    self.enabled = False
                    self.release = True
                    self.stop_requested = False
                    self.event('BEGIN_RELEASE')
            elif request.command == request.COMPLETE_RELEASE:
                if (request.session_id != self.session or not self.release or self.enabled or
                        not self.stop_confirmed() or not self.separated() or self.force > .1):
                    response.success = False
                else:
                    self.event('COMPLETE_RELEASE')
                    self.session = ''
                    self.release = False
                    self.restored = True
            elif request.command != request.STATE:
                response.success = False
            # Only command transitions create a replacement complete host read.
            # STATE reuses the immutable tick batch and never refreshes its ID.
            if request.command != request.STATE or self.snapshot is None:
                self.capture_snapshot()
            for field in self.snapshot.get_fields_and_field_types():
                if field not in ('success', 'error_code', 'message'):
                    setattr(response, field, copy.deepcopy(getattr(self.snapshot, field)))
            response.response_send_monotonic_ns = time.monotonic_ns()
            response.response_send_unix_ns = time.time_ns()
            response.error_code = 0 if response.success else -2
            response.message = 'isolated solver plant snapshot'
        return response

    def capture_snapshot(self):
        started, unix_ns = time.monotonic_ns(), time.time_ns()
        snapshot = NativeForceControl.Response()
        snapshot.mode_valid = True
        snapshot.force_control_enabled = self.enabled
        snapshot.session_id = self.session
        snapshot.motion_active = self.active
        snapshot.release_active = self.release
        snapshot.recovery_required = bool(self.session)
        snapshot.stop_confirmed = self.stop_confirmed()
        snapshot.force_disabled = not self.enabled
        snapshot.configuration_restored = self.restored
        snapshot.unloaded = self.force <= .1
        snapshot.separated = self.separated()
        snapshot.sampled_at_unix_ns = unix_ns
        snapshot.tcp_position_mm = (self.tcp() * 1000).tolist()
        snapshot.world_wrench = [0., 0., self.force, 0., 0., 0.]
        batch = snapshot.read_batch
        batch.host_id, batch.boot_id = socket.gethostname(), self.boot_id
        batch.reader_instance_id, batch.feedback_source = self.reader_id, 'state_sdk'
        batch.session_id = self.session
        self.batch_id += 1
        batch.batch_id = self.batch_id
        batch.valid = batch.mode_valid = batch.joints_valid = True
        batch.force_enabled = self.enabled
        batch.start_monotonic_ns, batch.start_unix_ns = started, unix_ns
        batch.force_frame, batch.torque_reference = 1, 1
        batch.compensated_wrench_raw = snapshot.world_wrench
        batch.tcp_raw_mm_rad = list(snapshot.tcp_position_mm) + [0., 0., 0.]
        batch.joint_position_rad = [0.] * 6  # Test mapping; no robot kinematics.
        batch.end_monotonic_ns, batch.end_unix_ns = time.monotonic_ns(), time.time_ns()
        batch.signal_names = ['isolated_solver_snapshot']
        batch.signal_start_monotonic_ns = [started]
        batch.signal_end_monotonic_ns = [batch.end_monotonic_ns]
        batch.signal_error_codes = [0]
        batch.sensor_clock_domain = 'unknown'
        self.snapshot = snapshot

    def goal(self, goal):
        with self.lock:
            valid = not self.active and goal.motion_type == goal.LINEAR
            if self.session:
                valid &= goal.force_session_id == self.session
                if goal.reference_purpose == goal.REFERENCE_RELEASE:
                    target = np.asarray(goal.target_pose[:3]) / 1000
                    distance = target[2] - self.tcp()[2]
                    valid &= (self.release and not self.enabled and distance >= 0 and
                              np.linalg.norm(target[:2] - self.tcp()[:2]) < .0001 and
                              self.release_distance + distance <= self.settings.maximum_release_distance_mm / 1000 and
                              goal.speed <= self.settings.release_speed_mm_s + 1e-6 and
                              goal.acceleration <= self.settings.release_acceleration_mm_s2 + 1e-6)
                    if valid:
                        self.release_distance += distance
                else:
                    valid &= self.enabled and not self.release
            else:
                valid &= not goal.force_session_id and goal.reference_purpose == goal.REFERENCE_NORMAL and not self.enabled
            if valid:
                self.active = True  # 在执行回调可能并发运行前，先预留执行权。
                self.stop_requested = False
            return GoalResponse.ACCEPT if valid else GoalResponse.REJECT

    def tick(self):
        with self.lock:
            self.sample_ns = time.time_ns()
            if self.enabled:
                speed = self.settings.compliance_speed_mm_s / 1000
                correction = float(np.clip(.006 * (abs(self.settings.target_wrench[2]) - self.force), -speed, speed))
                self.data.ctrl[2] -= correction * .005
            for _ in range(5):
                mujoco.mj_step(self.model, self.data)
            self.force = 0.0
            for i in range(self.data.ncon):
                wrench = np.zeros(6)
                mujoco.mj_contactForce(self.model, self.data, i, wrench)
                self.force += max(0., float(wrench[0]))
            now = time.monotonic()
            if not self.active and np.max(np.abs(self.data.qvel)) < .001:
                self.stopped_since = self.stopped_since or now
            else:
                self.stopped_since = None
            clearance = (self.settings.minimum_release_clearance_mm / 1000) if self.settings else .005
            if not self.enabled and self.force <= .1 and self.tcp()[2] >= clearance:
                self.separated_since = self.separated_since or now
            else:
                self.separated_since = None
            self.capture_snapshot()
            self.trace.append([now, float(self.data.time), self.force, *self.tcp().tolist(),
                               self.enabled, self.release, self.active, self.session])
            wrench = WrenchStamped()
            wrench.header.stamp = self.get_clock().now().to_msg()
            wrench.header.frame_id = 'world'
            wrench.wrench.force.z = self.force
            self.wrench_pub.publish(wrench)
            joints = JointState()
            joints.header = wrench.header
            joints.name = [f'joint_{i}' for i in range(1, 7)]
            joints.position = [0.] * 6  # 仅用于关节映射，不代表机械臂运动学。
            self.joint_pub.publish(joints)
            tcp = TwistStamped()
            tcp.header.stamp = wrench.header.stamp
            tcp.header.frame_id = 'jaka_user_frame_0'
            tcp.twist.linear.x, tcp.twist.linear.y, tcp.twist.linear.z = (self.tcp() * 1000).tolist()
            self.tcp_pub.publish(tcp)

    def execute(self, handle):
        goal = handle.request
        with self.lock:
            start = self.data.qpos.copy()
            self.event('RELEASE_LIN' if goal.reference_purpose == goal.REFERENCE_RELEASE else 'NORMAL_LIN')
        target = np.asarray(goal.target_pose[:3]) / 1000 + np.asarray([0, 0, .01])
        duration = max(.1, np.linalg.norm(target - start) / (goal.speed / 1000))
        began = time.monotonic()
        result = ExecuteCartesianMove.Result()
        canceled = False
        while rclpy.ok() and time.monotonic() - began < goal.timeout:
            elapsed = time.monotonic() - began
            with self.lock:
                if handle.is_cancel_requested or self.stop_requested:
                    self.data.ctrl[:2] = self.data.qpos[:2]
                    if not self.enabled:
                        self.data.ctrl[2] = self.data.qpos[2]
                    canceled = handle.is_cancel_requested
                    self.event('REFERENCE_STOP')
                    break
                reference = start + min(1., elapsed / duration) * (target - start)
                self.data.ctrl[:2] = reference[:2]
                if not self.enabled:
                    self.data.ctrl[2] = reference[2]
                if elapsed >= duration + .1 and np.max(np.abs(self.data.qvel)) < .001:
                    self.active = False
                    result.success = result.stop_confirmed = True
                    self.event('REFERENCE_COMPLETE')
                    handle.succeed()
                    return result
            time.sleep(.005)
        deadline = time.monotonic() + .5
        stable_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                axes = self.data.qvel[:2] if self.enabled else self.data.qvel
                if np.max(np.abs(axes)) < .001:
                    stable_since = stable_since or time.monotonic()
                    if time.monotonic() - stable_since >= .05:
                        self.active = False
                        result.stop_confirmed = True
                        break
                else:
                    stable_since = None
            time.sleep(.005)
        if canceled and result.stop_confirmed:
            handle.canceled()
        else:
            handle.abort()
        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--server', required=True)
    parser.add_argument('--client', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(exist_ok=False, parents=True)
    domain = prepare_test_domain()
    os.environ['JAKA_FIXTURE_DOMAIN_ID'] = str(domain)
    os.environ['JAKA_FIXTURE_RECORD_ROOT'] = str(output / 'records')
    rclpy.init(domain_id=domain)
    plant = Plant()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(plant)
    spinner = threading.Thread(target=executor.spin)
    spinner.start()
    server = None
    cleanup = {}
    try:
        time.sleep(.3)
        if plant.get_node_names_and_namespaces() != [('press_force_mujoco_bridge', '/')]:
            raise RuntimeError('foreign ROS graph; refusing to create task fixture')
        with (output / 'server.log').open('w') as log:
            server = subprocess.Popen([args.server], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            with (output / 'client.log').open('w') as client_log:
                result = subprocess.run([args.client, str(output / 'feedback.csv')], stdout=client_log,
                                        stderr=subprocess.STDOUT, timeout=110)
            with plant.lock:
                evidence = dict(domain=domain, client_returncode=result.returncode,
                                events=plant.events, trace=plant.trace, final_session=plant.session,
                                enabled=plant.enabled, active_motion=plant.active, final_force_n=plant.force)
            (output / 'plant.json').write_text(json.dumps(evidence, indent=2) + '\n')
            assert result.returncode == 0, 'formal C++ client failed; preserve evidence, never resend'
            assert not evidence['final_session'] and not evidence['enabled'] and not evidence['active_motion']
            assert evidence['final_force_n'] < .1
            assert [e['event'] for e in evidence['events']].count('START') == 4
            assert [e['event'] for e in evidence['events']].count('COMPLETE_RELEASE') == 4
    finally:
        if server is not None:
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
            try:
                cleanup['server_exit'] = server.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                cleanup['server_exit'] = server.wait(timeout=5)
                cleanup['forced_kill'] = True
        executor.shutdown()
        spinner.join()
        plant.action.destroy()
        plant.destroy_node()
        rclpy.shutdown()
        (output / 'cleanup.json').write_text(json.dumps(cleanup, indent=2) + '\n')
    assert cleanup.get('server_exit') == 0 and not cleanup.get('forced_kill')
    print(json.dumps({'domain': domain, 'accepted_business_tasks': 3, 'recovery_actions': 1, 'PASS': True}))


if __name__ == '__main__':
    main()
