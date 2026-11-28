"""用于正式 ROS 力控适配器与客户端执行器集成的简化 MuJoCo 被控对象。

这是仅用于测试的柜端 API 模拟器，不模拟 JAKA 动力学或固件。场景包含
三个滑块、一个球体和一个可移动平面块。所有 ROS 名称均位于 /fixture 下；
不加载 SDK、机器人网格、查看器、渲染或假人模型。
"""
import argparse
import json
import math
import os
from pathlib import Path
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
from geometry_msgs.msg import WrenchStamped
from sensor_msgs.msg import JointState
from massage_msgs.action import ExecuteCartesianMove
from massage_msgs.srv import NativeForceControl, GetRapidRate
from massage_mujoco.test_isolation import prepare_test_domain

XML = """<mujoco>
<option timestep="0.001" gravity="0 0 0"/>
<worldbody>
 <body name="surface" mocap="true" pos="0 0 -0.01">
  <geom type="box" size="0.2 0.2 0.01" friction="0.2 0.01 0.001"/>
 </body>
 <body><joint name="x" type="slide" axis="1 0 0" damping="2"/>
  <joint name="y" type="slide" axis="0 1 0" damping="2"/>
  <joint name="z" type="slide" axis="0 0 1" damping="2"/>
  <geom type="sphere" size="0.01" mass="0.2"/>
 </body>
</worldbody>
<actuator><position joint="x" kp="1000" kv="20"/>
 <position joint="y" kp="1000" kv="20"/>
 <position joint="z" kp="1000" kv="20"/></actuator>
</mujoco>"""


class Fixture(Node):
    def __init__(self, over_force):
        super().__init__('native_force_fixture')
        self.model = mujoco.MjModel.from_xml_string(XML)
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:] = [0, 0, .012]
        self.data.ctrl[:] = self.data.qpos
        mujoco.mj_forward(self.model, self.data)
        self.lock = threading.RLock()
        self.enabled = False
        self.activated = False
        self.active_motion = False
        self.stop_requested = False
        self.session = ''
        self.over_force = over_force
        self.perturbed = False
        self.force = 0.0
        self.events = []
        self.trace = []
        self.settings = None
        group = ReentrantCallbackGroup()
        self.create_service(NativeForceControl, '/fixture/force', self.force_service, callback_group=group)
        self.create_service(GetRapidRate, '/fixture/rapid', self.rapid_service, callback_group=group)
        self.wrench_pub = self.create_publisher(WrenchStamped, '/fixture/wrench', 10)
        self.joint_pub = self.create_publisher(JointState, '/fixture/joints', 10)
        self.action = ActionServer(self, ExecuteCartesianMove, '/fixture/motion',
                                   execute_callback=self.execute, goal_callback=self.goal,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
        self.create_timer(.005, self.tick, callback_group=group)

    def rapid_service(self, _, response):
        response.success = True
        response.rapid_rate = 1.0
        return response

    def force_service(self, request, response):
        with self.lock:
            response.success = True
            response.mode_valid = True
            if request.command == request.START:
                if self.enabled or self.active_motion:
                    response.success = False
                else:
                    self.enabled = True
                    self.session = request.session_id
                    self.settings = request
                    self.stop_requested = False
                    self.events.append('force_start')
            elif request.command == request.STOP:
                if self.active_motion:
                    self.stop_requested = True
                    response.success = False
                else:
                    self.enabled = False
                    self.activated = False
                    self.data.ctrl[:] = self.data.qpos
                    self.session = ''
                    self.events.append('force_stop')
            response.session_id = self.session
            response.force_control_enabled = self.enabled
            response.motion_active = self.active_motion
        return response

    def goal(self, goal):
        with self.lock:
            if self.active_motion:
                return GoalResponse.REJECT
            if goal.force_session_id:
                valid = self.enabled and goal.force_session_id == self.session
            else:
                valid = not self.enabled
            return GoalResponse.ACCEPT if valid else GoalResponse.REJECT

    def tick(self):
        with self.lock:
            if self.enabled and self.activated:
                target = abs(self.settings.target_wrench[2])
                speed = self.settings.compliance_speed_mm_s / 1000
                correction = float(np.clip(.004 * (target - self.force), -speed, speed))
                self.data.ctrl[2] -= correction * .005
            for _ in range(5):
                mujoco.mj_step(self.model, self.data)
            self.force = 0.0
            for i in range(self.data.ncon):
                wrench = np.zeros(6)
                mujoco.mj_contactForce(self.model, self.data, i, wrench)
                self.force += max(0., float(wrench[0]))
            self.trace.append([float(self.data.time), self.force, *map(float, self.data.qpos), self.enabled])
            wrench = WrenchStamped()
            wrench.header.stamp = self.get_clock().now().to_msg()
            wrench.header.frame_id = 'world'
            wrench.wrench.force.z = self.force
            self.wrench_pub.publish(wrench)
            # 这些带关节名称的零值用于满足 ROS 适配器的映射契约；
            # 此夹具按设计不验证六轴机械臂运动学。
            joints = JointState()
            joints.header = wrench.header
            joints.name = [f'joint_{i}' for i in range(1, 7)]
            joints.position = [0.] * 6
            self.joint_pub.publish(joints)

    def execute(self, handle):
        goal = handle.request
        with self.lock:
            self.active_motion = True
            self.activated |= bool(goal.force_session_id)
            self.events.append('CIRC' if goal.motion_type == goal.CIRCULAR else 'LIN')
            start = self.data.qpos.copy()
        end = np.asarray(goal.target_pose[:3], dtype=float) / 1000
        duration = max(.2, np.linalg.norm(end-start) / (goal.speed / 1000))
        if goal.motion_type == goal.CIRCULAR:
            mid = np.asarray(goal.midpoint_pose[:2], dtype=float) / 1000
            matrix = 2 * np.asarray([mid-start[:2], end[:2]-start[:2]])
            rhs = np.asarray([mid@mid-start[:2]@start[:2], end[:2]@end[:2]-start[:2]@start[:2]])
            center = np.linalg.solve(matrix, rhs)
            radius = np.linalg.norm(start[:2]-center)
            initial_angle = math.atan2(start[1]-center[1], start[0]-center[0])
            duration = 2*math.pi*radius*goal.circle_count / (goal.speed / 1000)
        begun = time.monotonic()
        result = ExecuteCartesianMove.Result()
        stopped_axes = slice(0, 2) if goal.force_session_id else slice(0, 3)
        canceling = False
        while rclpy.ok():
            elapsed = time.monotonic()-begun
            with self.lock:
                if handle.is_cancel_requested or self.stop_requested:
                    self.events.append('reference_cancel')
                    self.data.ctrl[stopped_axes] = self.data.qpos[stopped_axes]
                    canceling = handle.is_cancel_requested
                    break
                alpha = min(1., elapsed/duration)
                target = start + alpha*(end-start)
                if goal.motion_type == goal.CIRCULAR:
                    angle = initial_angle + alpha*2*math.pi*goal.circle_count
                    target[:2] = center + radius*np.asarray([math.cos(angle), math.sin(angle)])
                    if self.over_force and not self.perturbed and elapsed > .1:
                        self.data.mocap_pos[0, 2] += .01
                        self.perturbed = True
                        self.events.append('physical_surface_step')
                self.data.ctrl[:2] = target[:2]
                if not goal.force_session_id:
                    self.data.ctrl[2] = target[2]
                if elapsed >= duration + .1 and np.max(np.abs(self.data.qvel[stopped_axes])) < .001:
                    self.active_motion = False
                    self.events.append('reference_complete')
                    result.success = True
                    result.stop_confirmed = True
                    handle.succeed()
                    return result
            time.sleep(.005)
        # 参考运动停止独立于仍在运行的法向柔顺控制进行测量。
        # 不得仅凭取消请求推断停止已确认。
        deadline = time.monotonic() + .5
        stable_since = None
        while rclpy.ok() and time.monotonic() < deadline:
            with self.lock:
                speed = np.max(np.abs(self.data.qvel[stopped_axes]))
                if np.isfinite(speed) and speed < .001:
                    stable_since = stable_since or time.monotonic()
                    if time.monotonic() - stable_since >= .05:
                        result.stop_confirmed = True
                        self.active_motion = False
                        break
                else:
                    stable_since = None
            time.sleep(.005)
        if canceling and result.stop_confirmed:
            handle.canceled()
        else:
            handle.abort()
        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--client', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--over-force', action='store_true')
    args = parser.parse_args()
    destination = Path(args.output)
    if destination.exists():
        raise FileExistsError(destination)
    domain = prepare_test_domain()
    os.environ['JAKA_FIXTURE_DOMAIN_ID'] = str(domain)
    rclpy.init(domain_id=domain)
    fixture = Fixture(args.over_force)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        # 创建正式客户端之前，先拒绝非预期的通信节点。
        time.sleep(0.3)
        if fixture.get_node_names_and_namespaces() != [('native_force_fixture', '/')]:
            raise RuntimeError('unexpected ROS nodes in fixture domain')
        result = subprocess.run([args.client, 'over_force' if args.over_force else 'nominal'],
                                timeout=25, text=True, capture_output=True)
        print(result.stdout, end='')
        print(result.stderr, end='')
        with fixture.lock:
            evidence = dict(return_code=result.returncode, events=fixture.events,
                            peak_force_n=max(row[1] for row in fixture.trace),
                            final_force_n=fixture.force, enabled=fixture.enabled,
                            trace=fixture.trace)
        destination.parent.mkdir(parents=True, exist_ok=True)
        evidence['domain'] = domain
        with destination.open('x') as stream:
            json.dump(evidence, stream, indent=2)
        assert result.returncode == 0 and not evidence['enabled']
        assert evidence['final_force_n'] < .05
    finally:
        executor.shutdown()
        thread.join()
        fixture.action.destroy()
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
