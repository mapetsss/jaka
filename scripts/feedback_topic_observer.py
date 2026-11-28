"""One ROS node; six exclusive intake groups, seven bounded executor workers.

The seventh group services the existing client's futures. No ROS initialization,
SDK session, service request or publisher is created here. The caller must run
its reviewed domain/authorization guard BEFORE node creation.
"""
import threading
import time
import uuid
import socket
from pathlib import Path

from feedback_streams import FeedbackStreams, RunRecordFeedbackSink, TOPICS


class FeedbackTopicObserver:
    def __init__(self, node, record, *, capacity=1, queue_capacity=512, inspect=None,
                 source_identity=None, capture_qos_events=False):
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.convert import message_to_ordereddict
        from geometry_msgs.msg import TwistStamped, WrenchStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        from massage_msgs.msg import RobotMsg
        from rclpy.qos_event import SubscriptionEventCallbacks, UnsupportedEventTypeError

        if node.executor is not None:
            raise RuntimeError('observer requires a node not already assigned to an executor')
        self.node = node
        self.subscription_created_ns = {}
        self.qos_event_support = {}
        self.executor_start_ns = None
        self.started = threading.Event()
        session = uuid.uuid4().hex
        record.save('feedback-observer-contract.json', dict(observer_session_id=session,
            host_id=socket.gethostname(), boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            source_identity=source_identity, source_identity_kind='reviewed expected publisher; graph checked by caller',
            source_hardware_clock=None, source_hardware_sequence=None,
            cache_capacity=capacity, record_queue_capacity_per_topic=queue_capacity,
            DDS_history_depth=5, QoS='sensor_data: best_effort/volatile/keep_last',
            receive_time='capture_owned entry, after executor takes delivery; not DDS arrival',
            executor_workers=7, callback_groups=6, scheduler_yield_seconds=.0005,
            strict_batch_replacement=False))
        self.streams = FeedbackStreams(session, message_to_ordereddict,
            RunRecordFeedbackSink(record), capacity=capacity, queue_capacity=queue_capacity,
            inspect=inspect)
        self.groups, self.subscriptions = [], []
        self.executor = MultiThreadedExecutor(num_threads=7, context=node.context)
        self._spin_error = None
        self._stop_spin = threading.Event()
        self._closed = False
        kinds = (RobotMsg, TwistStamped, JointState, WrenchStamped, WrenchStamped, String)
        callbacks = (self.receive_robot, self.receive_tcp, self.receive_joints,
                     self.receive_native_wrench, self.receive_world_wrench, self.receive_diagnostics)
        try:
            for topic, kind, callback in zip(TOPICS, kinds, callbacks):
                group = MutuallyExclusiveCallbackGroup()
                self.groups.append(group)
                kwargs = dict(callback_group=group)
                if capture_qos_events:
                    def incompatible(event, topic=topic):
                        self.streams.note_fault(topic, 'qos_incompatible_event',
                            total_count=event.total_count, total_count_change=event.total_count_change,
                            last_policy_kind=int(event.last_policy_kind))
                    kwargs['event_callbacks'] = SubscriptionEventCallbacks(incompatible_qos=incompatible)
                try:
                    sub = node.create_subscription(kind, topic, callback, qos_profile_sensor_data, **kwargs)
                    self.qos_event_support[topic] = 'enabled' if capture_qos_events else 'default_logging'
                except UnsupportedEventTypeError:
                    kwargs['event_callbacks'] = SubscriptionEventCallbacks(use_default_callbacks=False)
                    sub = node.create_subscription(kind, topic, callback, qos_profile_sensor_data, **kwargs)
                    self.qos_event_support[topic] = 'unsupported_by_RMW'
                self.subscriptions.append(sub)
                self.subscription_created_ns[topic] = time.monotonic_ns()
            if not self.executor.add_node(node):
                raise RuntimeError('observer node already belongs to an executor')
            self.thread = threading.Thread(target=self._spin, name='feedback-observer-spin', daemon=True)
            self.thread.start()
        except Exception:
            self.streams.close()
            self.executor.shutdown(timeout_sec=1)
            self._join_pool(time.monotonic()+1)
            for sub in self.subscriptions:
                node.destroy_subscription(sub)
            raise

    def receive_robot(self, message):
        self.streams.capture_owned(TOPICS[0], message)

    def receive_tcp(self, message):
        self.streams.capture_owned(TOPICS[1], message)

    def receive_joints(self, message):
        self.streams.capture_owned(TOPICS[2], message)

    def receive_native_wrench(self, message):
        self.streams.capture_owned(TOPICS[3], message)

    def receive_world_wrench(self, message):
        self.streams.capture_owned(TOPICS[4], message)

    def receive_diagnostics(self, message):
        self.streams.capture_owned(TOPICS[5], message)

    def _spin(self):
        try:
            self.executor_start_ns = time.monotonic_ns()
            self.started.set()
            while not self._stop_spin.is_set() and self.node.context.ok():
                self.executor.spin_once(timeout_sec=.02)
                # Humble's readiness pump can repeatedly compete with its pool
                # for the GIL. Yield outside callbacks so submitted intake and
                # the caller/recorder can run. This is ordinary scheduling, not
                # a real-time or CPU-parallel guarantee (at most ~2000 takes/s).
                self._stop_spin.wait(.0005)
        except Exception as error:
            self._spin_error = str(error)

    def require_healthy(self):
        if self._spin_error:
            raise RuntimeError('feedback executor stopped: '+self._spin_error)
        self.streams.require_healthy()

    def statistics(self):
        return self.streams.statistics()

    def _join_pool(self, deadline):
        # Humble's public shutdown does not close its ThreadPoolExecutor. Do
        # not wait without a deadline, even if its work tracker returned True.
        pool = self.executor._executor
        pool.shutdown(wait=False, cancel_futures=True)
        workers = tuple(pool._threads)
        for worker in workers:
            worker.join(timeout=max(0, deadline-time.monotonic()))
        return all(not worker.is_alive() for worker in workers)

    def close(self, timeout=2.0):
        deadline = time.monotonic()+timeout
        self.streams.stop_intake()
        self._stop_spin.set()
        callbacks_joined = self.executor.shutdown(timeout_sec=max(0, deadline-time.monotonic()))
        self.thread.join(timeout=max(0, deadline-time.monotonic()))
        pool_joined = self._join_pool(deadline)
        if callbacks_joined and not self.thread.is_alive() and pool_joined:
            # rclpy Humble Executor.shutdown waits callbacks but leaves its Python
            # ThreadPoolExecutor open. Join its idle pool after callback completion.
            self.executor.remove_node(self.node)
            for sub in self.subscriptions:
                self.node.destroy_subscription(sub)
            self.subscriptions.clear()
            self.groups.clear()
            self._closed = True
        outcome = self.streams.close(max(0, deadline-time.monotonic()))
        outcome['metadata'] = self.streams.evidence_statistics()
        outcome.update(callbacks_joined=callbacks_joined and not self.thread.is_alive() and pool_joined,
                       executor_pool_joined=pool_joined,
                       executor_closed=self._closed, executor_error=self._spin_error)
        outcome['complete'] &= self._closed and self._spin_error is None
        return outcome
