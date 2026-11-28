"""Read-only ROS observations through the existing driver; no SDK session."""

import math
import time


class IdleNotReady(RuntimeError):
    """A bounded read-only probe found a condition that may become ready."""


class RobotObservation:
    def __init__(self, record):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import TwistStamped
        from massage_msgs.msg import RobotMsg
        from sensor_msgs.msg import JointState
        from action_msgs.msg import GoalStatusArray
        from massage_msgs.action._execute_joint_move import ExecuteJointMove_FeedbackMessage
        from massage_msgs.action._execute_cartesian_move import ExecuteCartesianMove_FeedbackMessage
        self.rclpy, self.record = rclpy, record
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('free_space_demo_observer')
        self.latest = {}
        self.joints = []
        self.received = 0
        self.subscriptions = []
        for key, topic, kind in (
                ('joints', '/jaka_driver/joint_position', JointState),
                ('robot', '/jaka_driver/robot_states', RobotMsg),
                ('tcp', '/jaka_driver/tool_position', TwistStamped),
                ('native_joint_feedback', '/jaka_driver/execute_joint_move/_action/feedback', ExecuteJointMove_FeedbackMessage),
                ('native_cartesian_feedback', '/jaka_driver/execute_cartesian_move/_action/feedback', ExecuteCartesianMove_FeedbackMessage),
                ('native_joint_status', '/jaka_driver/execute_joint_move/_action/status', GoalStatusArray),
                ('native_cartesian_status', '/jaka_driver/execute_cartesian_move/_action/status', GoalStatusArray)):
            self.subscriptions.append(self.node.create_subscription(
                kind, topic, lambda m, key=key: self.receive(key, m), 100))

    def receive(self, key, message):
        from rosidl_runtime_py.convert import message_to_yaml
        now = time.monotonic()
        self.received += 1
        self.latest[key] = (now, message)
        if key == 'joints':
            self.joints.append((now, message))
            self.joints = self.joints[-100:]
        self.record.event('robot_feedback', topic=key, ros_message_yaml=message_to_yaml(message))

    def spin(self, seconds=.02):
        self.rclpy.spin_once(self.node, timeout_sec=seconds)
        # Drain queued feedback during terminal waits without delaying Ctrl-C.
        deadline = time.monotonic() + .01
        for _ in range(32):
            if time.monotonic() >= deadline:
                break
            before = self.received
            self.rclpy.spin_once(self.node, timeout_sec=0)
            if self.received == before:
                break

    def call(self, service, kind, timeout=10):
        from rosidl_runtime_py.convert import message_to_yaml
        client = self.node.create_client(kind, service)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError(f'{service}: service unavailable')
            request = kind.Request()
            self.record.event('service_request', service=service, ros_message_yaml=message_to_yaml(request))
            future = client.call_async(request)
            deadline = time.monotonic() + timeout
            while not future.done() and time.monotonic() < deadline:
                self.spin()
            if not future.done():
                raise RuntimeError(f'{service}: response timeout; do not retry a write')
            response = future.result()
            if response is None:
                raise RuntimeError(f'{service}: empty response')
            self.record.event('service_response', service=service, ros_message_yaml=message_to_yaml(response))
            if not response.success:
                # These fields can contain local errors as well as SDK errors.
                self.record.fault(response.message, origin='service_unclassified',
                                  code=getattr(response, 'error_code', None), service=service)
                raise RuntimeError(f'{service}: {response.message}')
            return response
        finally:
            self.node.destroy_client(client)

    def wait_services(self, names, check, timeout=30):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            check()
            services = dict(self.node.get_service_names_and_types())
            if all(name in services for name in names):
                return
            self.spin(.05)
        raise RuntimeError(f'service readiness timeout: {names}')

    def parameters(self, node_name, check, *, directory=''):
        from rcl_interfaces.srv import ListParameters, GetParameters
        from rosidl_runtime_py.convert import message_to_yaml
        def request(kind, operation, message):
            service = '/' + node_name + '/' + operation
            client = self.node.create_client(kind, service)
            try:
                if not client.wait_for_service(timeout_sec=10):
                    raise RuntimeError(f'{node_name}: parameter services unavailable')
                self.record.event('parameter_request', service=service, ros_message_yaml=message_to_yaml(message))
                future = client.call_async(message)
                deadline = time.monotonic() + 10
                while not future.done() and time.monotonic() < deadline:
                    check()
                    self.spin()
                if not future.done():
                    raise RuntimeError(f'{node_name}: parameter snapshot timeout')
                response = future.result()
                if response is None:
                    raise RuntimeError(f'{node_name}: parameter snapshot empty')
                self.record.event('parameter_response', service=service, ros_message_yaml=message_to_yaml(response))
                return response
            finally:
                self.node.destroy_client(client)
        names = request(ListParameters, 'list_parameters', ListParameters.Request()).result.names
        message = GetParameters.Request()
        message.names = names
        response = request(GetParameters, 'get_parameters', message)
        self.record.save((directory + '/' if directory else '') + 'runtime-parameters-' + node_name + '.json',
                         dict(names=names, ros_message_yaml=message_to_yaml(response)))

    def unique_graph(self, *, task=False, require_move_group=True):
        nodes = self.node.get_node_names_and_namespaces()
        if len(nodes) != len(set(nodes)):
            raise RuntimeError(f'duplicate nodes: {nodes}')
        expected = {'jaka_driver', 'robot_state_publisher', 'massage_jaka_hardware_readiness',
                    'move_group', 'moveit_simple_controller_manager',
                    'free_space_demo_observer', 'manual_task_client'}
        if task:
            expected.add('technique_task_real_node')
        helpers = set()
        for name, namespace in nodes:
            if name.startswith(('transform_listener_impl_', 'move_group_private_', '_ros2cli_daemon_')):
                from rclpy.action import get_action_server_names_and_types_by_node
                services = self.node.get_service_names_and_types_by_node(name, namespace)
                pubs = self.node.get_publisher_names_and_types_by_node(name, namespace)
                private = name.startswith('move_group_private_')
                allowed_pubs = {'/rosout', '/parameter_events'} | ({'/monitored_planning_scene'} if private else set())
                if (get_action_server_names_and_types_by_node(self.node, name, namespace) or
                    any(topic not in allowed_pubs for topic, _ in pubs) or
                    any(not service.startswith('/' + name + '/') and not (private and service == '/get_planning_scene')
                        for service, _ in services)):
                    raise RuntimeError(f'TF helper has unexpected control endpoints: {name}')
                helpers.add(name)
        unexpected = [n for n, ns in nodes if ns != '/' or n not in expected | helpers]
        if unexpected:
            raise RuntimeError(f'unknown nodes in real domain: {unexpected}')
        for topic in ('/jaka_driver/joint_position', '/jaka_driver/robot_states',
                      '/jaka_driver/tool_position'):
            publishers = self.node.get_publishers_info_by_topic(topic)
            if len(publishers) != 1 or publishers[0].node_name != 'jaka_driver':
                raise RuntimeError(f'feedback source is not the unique driver: {topic}')
        required = ('jaka_driver',) + (('move_group',) if require_move_group else ())
        for name in required + (('technique_task_real_node',) if task else ()):
            if nodes.count((name, '/')) != 1:
                raise RuntimeError(f'missing or duplicate /{name}')
        self.record.event('graph_verified', nodes=nodes)

    def lifecycle_owner(self, check, timeout=15):
        deadline = time.monotonic() + timeout
        services = ('/jaka_driver/login', '/jaka_driver/power_on', '/jaka_driver/enable_robot')
        while time.monotonic() < deadline:
            check()
            self.spin()
            nodes = self.node.get_node_names_and_namespaces()
            owners = {service: [(name, ns) for name, ns in nodes if service in
                dict(self.node.get_service_names_and_types_by_node(name, ns))] for service in services}
            if all(owner == [('jaka_driver', '/')] for owner in owners.values()):
                self.unique_graph(require_move_group=False)
                self.record.event('lifecycle_owner_verified', owners=owners)
                return
            if any(len(owner) > 1 or any(name != 'jaka_driver' or ns != '/' for name, ns in owner)
                   for owner in owners.values()):
                raise RuntimeError(f'unexpected lifecycle service owners: {owners}')
        raise RuntimeError('unique driver lifecycle endpoints not confirmed')

    def idle(self, timeout=5, *, expected_joints=None, check=lambda: None):
        deadline = time.monotonic() + timeout
        started = time.monotonic()
        reason = '等待新鲜的机器人、关节和 TCP 反馈'
        while time.monotonic() < deadline:
            check()
            self.spin()
            now = time.monotonic()
            if 'robot' in self.latest and now-self.latest['robot'][0] <= 1:
                robot = self.latest['robot'][1]
                if robot.power_state != 1 or robot.servo_state != 1 or robot.collision_state != 0:
                    raise RuntimeError('abnormal power, enable or collision state')
                if robot.motion_state not in (0, 1, 3):
                    raise RuntimeError(f'abnormal motion state: {robot.motion_state}')
            if not all(key in self.latest and now-self.latest[key][0] <= 1 for key in ('robot', 'joints', 'tcp')):
                reason = '等待新鲜的机器人、关节和 TCP 反馈'
                continue
            robot = self.latest['robot'][1]
            if robot.motion_state != 0:
                reason = ('机器人仍处于暂停状态（motion=1）；请在控制柜退出拖动并停止旧程序'
                          if robot.motion_state == 1 else '机器人仍忙碌或处于拖动状态（motion=3）；请退出拖动并停稳')
                continue
            stamp_now = self.node.get_clock().now().nanoseconds
            def age(message):
                return (stamp_now - (message.header.stamp.sec*10**9 + message.header.stamp.nanosec))/1e9
            if any(not 0 <= age(self.latest[key][1]) <= 1 for key in ('joints', 'tcp')):
                reason = '等待时间戳不超过 1 秒的关节和 TCP 反馈'
                continue
            tcp = self.latest['tcp'][1].twist
            if not all(math.isfinite(v) for v in (tcp.linear.x, tcp.linear.y, tcp.linear.z,
                                                  tcp.angular.x, tcp.angular.y, tcp.angular.z)):
                raise RuntimeError('invalid TCP feedback: non-finite position or orientation')
            samples = [(t, m) for t, m in self.joints if t > started and now-t <= .5]
            if len(samples) < 2:
                reason = '等待至少 0.2 秒的稳定关节采样'
                continue
            names = [f'joint_{i}' for i in range(1, 7)]
            if any(list(m.name) != names or len(m.position) != 6 or
                   not all(math.isfinite(v) for v in m.position) for _, m in samples):
                raise RuntimeError('invalid joint feedback')
            samples = [(t, m) for t, m in samples if 0 <= age(m) <= 1]
            if len(samples) < 2 or age(samples[0][1])-age(samples[-1][1]) < .2:
                reason = '等待至少 0.2 秒的新鲜稳定关节采样'
                continue
            if any(max(m.position[i] for _, m in samples)-min(m.position[i] for _, m in samples) > .002 for i in range(6)):
                reason = '关节尚未停稳'
                continue
            current = samples[-1][1]
            if expected_joints is not None and any(abs(a-b) > .002 for a, b in zip(current.position, expected_joints)):
                raise RuntimeError('final real work joint position mismatch')
            self.record.event('idle_verified', position=list(current.position),
                              sample_count=len(samples), feedback_age=age(current))
            return current
        self.record.event('idle_not_ready', reason=reason, timeout_seconds=timeout)
        raise IdleNotReady(reason)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()
