"""Exact-snapshot control supervision shared by active approach orchestration.

Intake remains in FeedbackStreams; JSON and fault/identity latching run on its
existing record worker. Ordinary observations never form a running tick barrier.
"""
import json
import threading
import time
from feedback_policy import DEFAULT_POLICY
from feedback_discovery import assess_sample
from feedback_streams import TOPICS


class ControlFeedbackGuard:
    def __init__(self, policy=DEFAULT_POLICY):
        self.policy = policy
        self._lock = threading.Lock()
        self._identity = None
        self._faults = set()
        self._robot_sequence = 0

    def inspect(self, topic, raw, *, track_order=True):
        """Called for each delivery on the existing processing worker, no disk IO."""
        faults = set()
        identity = None
        if topic in (TOPICS[0], TOPICS[5]):
            try:
                row = json.loads(raw['data']) if topic == TOPICS[5] else raw
                identity = tuple(row.get(k) for k in
                    ('host_id', 'boot_id', 'reader_instance_id', 'session_epoch'))
                if not all(identity): faults.add('safety_identity_unavailable')
                if (row.get('controller_code') or row.get('sdk_read_error') or
                        row.get('collision_state') or row.get('power_state') != 1 or
                        row.get('servo_state') != 1 or row.get('motion_state') not in (0, 3)):
                    faults.add('explicit_controller_safety_fault')
                if topic == TOPICS[0] and not row.get('safety_valid'):
                    faults.add('invalid_serialized_safety_read')
            except (ValueError, KeyError, TypeError):
                faults.add('malformed_safety_evidence')
        with self._lock:
            if identity and all(identity):
                if self._identity is not None and identity != self._identity:
                    faults.add('safety_identity_changed')
                if self._identity is None: self._identity = identity
            if topic == TOPICS[0] and track_order:
                sequence = raw.get('feedback_sequence', 0)
                if sequence < self._robot_sequence: faults.add('safety_batch_regressed')
                self._robot_sequence = sequence
            self._faults.update(faults)
        return sorted(faults)

    def assess(self, streams, ros_now_ns, *, now_ns=None, preparing=False):
        # Freeze deliveries first. A callback can replace a one-item cache after
        # a pre-capture clock read; that new delivery is not a stale receipt.
        snapshots = {topic: streams.snapshot(topic,
            max_receive_age_ns=None if now_ns is None else self.policy.limit(topic),
            now_ns=now_ns) for topic in TOPICS}
        now = time.monotonic_ns() if now_ns is None else now_ns
        ros_now_ns = ros_now_ns() if callable(ros_now_ns) else ros_now_ns
        with self._lock:
            issues = list(self._faults)
        rows = {}
        for topic in TOPICS:
            limit = self.policy.limit(topic)
            # Retain the source's exact timestamps. Cache retrieval cannot rejuvenate it.
            item = snapshots[topic]
            required = preparing or topic not in (TOPICS[3], TOPICS[5])
            if item is None:
                rows[topic] = dict(role='observation' if not required else 'control',
                    effective_limit_ns=limit, reason='no_delivery_within_role_limit')
                if required: issues.append('receipt_stale:'+topic)
                continue
            a = assess_sample(topic, item.payload, ros_now_ns, now_ns=now, policy=self.policy)
            receipt_age = now-item.receive_ns
            rows[topic] = dict(sequence=item.sequence, receive_monotonic_ns=item.receive_ns,
                receive_age_ns=receipt_age, **a)
            if required and (not a['valid'] or a['fresh'] is not True or
                    not self.policy.accepts(receipt_age, limit)):
                issues.append('required_evidence_invalid_or_stale:'+topic)
            # Known faults and identities are checked even for an observation.
            # Do not promote ordinary coverage loss to a control-age failure.
            issues.extend(self.inspect(topic, item.payload, track_order=False))
            if topic in (TOPICS[0], TOPICS[5]) and a['identity'] is not None:
                if not a['valid'] and topic == TOPICS[0]: issues.append('invalid_robot_source')
            if topic == TOPICS[1] and item.payload.get('header', {}).get('frame_id') != 'jaka_user_frame_0':
                issues.append('tcp_frame_invalid')
            if topic == TOPICS[4] and item.payload.get('header', {}).get('frame_id') != 'massage_tool_tip_world_aligned':
                issues.append('world_wrench_frame_invalid')
        return dict(policy_version=self.policy.version, phase='preparation' if preparing else 'approach',
            decision_monotonic_ns=now, decision_ros_ns=ros_now_ns,
            assessments_of_exact_snapshots=rows, issues=sorted(set(issues)))
