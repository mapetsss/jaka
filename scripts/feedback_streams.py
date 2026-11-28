"""Bounded observation lanes, separate from control and durable command intent.

capture_owned transfers a ROS delivery to this object without serializing it.
Neither the callback nor callers may mutate that delivery afterwards. Readers
receive a recursively frozen conversion made outside the lane lock. There is
one cache per lane (capacity 1 OR 5), never a synchronized latest/history pair.
"""
from collections import Counter, deque
from collections.abc import Mapping
from dataclasses import dataclass
import math
import threading
import time
from types import MappingProxyType


TOPICS = (
    '/jaka_driver/robot_states', '/jaka_driver/tool_position', '/joint_states',
    '/jaka_driver/wrench', '/jaka_driver/wrench_world_tcp',
    '/jaka_driver/controller_diagnostics',
)
RECORDING_FAILURES = frozenset(('invalid_receive_clock', 'record_queue_overflow',
                               'record_or_processing_failure', 'drain_deadline'))


def freeze(value):
    if isinstance(value, dict):
        return MappingProxyType({k: freeze(v) for k, v in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(freeze(v) for v in value)
    return value


@dataclass(frozen=True)
class Delivery:
    sequence: int
    receive_ns: int
    receive_unix_ns: int
    enqueue_ns: int
    source_stamp_ns: object
    frame: object
    message: object  # Private to the lane/worker; never exposed by snapshot().


@dataclass(frozen=True)
class Snapshot:
    observer_session: str
    topic: str
    sequence: int
    receive_ns: int
    source_stamp_ns: object
    frame: object
    payload: object


class Lane:
    def __init__(self, topic, capacity, queue_capacity, event_capacity):
        self.topic = topic
        self.lock = threading.Lock()
        self.cache = deque(maxlen=capacity)
        self.pending = deque()
        self.queue_capacity = queue_capacity
        self.events = deque(maxlen=event_capacity)
        self.event_counts = Counter()
        self.events_attempted = 0
        self.events_persisted = 0
        self.event_record_error = None
        self.counts = Counter()
        self.first_ns = self.last_ns = None
        self.max_interval_ns = 0
        self.last_fsync_complete_ns = None
        self.in_flight = 0
        self.accepting = True

    def fault_locked(self, reason, **detail):
        self.event_counts[reason] += 1
        # Retain the first events; a later normal state never erases them.
        if len(self.events) < self.events.maxlen:
            self.events.append(dict(reason=reason, time_ns=time.monotonic_ns(), **detail))
        else:
            self.counts['events_not_retained'] += 1


class FeedbackStreams:
    """Six short-lock intake lanes and one existing-recorder adapter worker.

    The worker polls six independent queues: no global callback lock or shared
    single-slot data notification. A stalled sink can fill queues, but cannot
    hold an intake/cache lock. Overflow is sticky and makes healthy() false.
    The shared durable file is deliberately serialized OUTSIDE ROS callbacks.
    """
    def __init__(self, session, decode, sink, *, capacity=1, queue_capacity=512,
                 event_capacity=64, inspect=None):
        if (type(capacity) is not int or capacity not in (1, 5) or
                type(queue_capacity) is not int or queue_capacity < 1 or
                type(event_capacity) is not int or event_capacity < 1):
            raise ValueError('cache must be 1 or 5; record/event queues must be positive')
        self.session, self.decode, self.sink = session, decode, sink
        self.inspect = inspect
        self.lanes = {t: Lane(t, capacity, queue_capacity, event_capacity) for t in TOPICS}
        self.capacity = capacity
        # Low-rate graph/lifecycle evidence shares the existing recorder worker,
        # never a feedback callback or its intake lock. Ownership transfers here.
        self._evidence_lock = threading.Lock()
        self._evidence = deque()
        self._evidence_counts = Counter()
        self._evidence_error = None
        self._evidence_capacity = 128
        self._closing = threading.Event()
        self._deadline_ns = None
        self._thread = threading.Thread(target=self._work, name='feedback-record-worker', daemon=True)
        self._thread.start()

    def capture_owned(self, topic, message, *, receive_ns=None, receive_unix_ns=None):
        """Callback begins here. Times are callback entry, not middleware arrival."""
        received = time.monotonic_ns() if receive_ns is None else receive_ns
        unix = time.time_ns() if receive_unix_ns is None else receive_unix_ns
        header = getattr(message, 'header', None)
        stamp = getattr(header, 'stamp', None)
        source = stamp.sec * 1_000_000_000 + stamp.nanosec if stamp else None
        frame = getattr(header, 'frame_id', None)
        lane = self.lanes[topic]
        with lane.lock:
            lane.counts['received'] += 1
            sequence = lane.counts['received']
            if not lane.accepting:
                lane.counts['after_close'] += 1
                return
            if not isinstance(received, int) or isinstance(received, bool) or received <= 0:
                lane.fault_locked('invalid_receive_clock', sequence=sequence)
                lane.counts['record_dropped'] += 1
                return
            if lane.last_ns is not None:
                lane.max_interval_ns = max(lane.max_interval_ns, received-lane.last_ns)
            if lane.first_ns is None:
                lane.first_ns = received
            lane.last_ns = max(lane.last_ns or received, received)
            delivery = Delivery(sequence, received, unix, time.monotonic_ns(), source, frame, message)
            # Reentrant callers cannot overwrite a newer callback entry with an older one.
            if lane.cache and received < lane.cache[-1].receive_ns:
                lane.counts['out_of_order'] += 1
            else:
                if len(lane.cache) == lane.cache.maxlen:
                    lane.counts['cache_overwritten'] += 1
                lane.cache.append(delivery)
            # Record every delivery, including late ones; never record only the cache tail.
            if len(lane.pending) == lane.queue_capacity:
                lane.counts['record_dropped'] += 1
                lane.fault_locked('record_queue_overflow', sequence=sequence)
            else:
                lane.pending.append(delivery)
                lane.counts['enqueued'] += 1
                lane.counts['queue_high_water'] = max(lane.counts['queue_high_water'], len(lane.pending))

    def snapshot(self, topic, *, max_receive_age_ns=None, predicate=None, now_ns=None):
        """Newest eligible observation, NOT an aligned or control-safe batch.

        Source age/identity checks belong in predicate; local receipt freshness
        alone cannot establish sensor freshness. Returns an immutable conversion.
        """
        lane = self.lanes[topic]
        with lane.lock:
            candidates = tuple(reversed(lane.cache))
        now = time.monotonic_ns() if now_ns is None else now_ns
        for item in candidates:
            if now < item.receive_ns:
                continue
            if max_receive_age_ns is not None and now-item.receive_ns > max_receive_age_ns:
                continue
            result = Snapshot(self.session, topic, item.sequence, item.receive_ns,
                              item.source_stamp_ns, item.frame, freeze(self.decode(item.message)))
            if predicate is None or predicate(result):
                return result
        return None

    def healthy(self):
        with self._evidence_lock:
            if self._evidence_error:
                return False
        for lane in self.lanes.values():
            with lane.lock:
                if lane.event_record_error or any(lane.event_counts[reason] for reason in RECORDING_FAILURES):
                    return False
        return not self.sink.failed.is_set()

    def submit_evidence(self, event, **fields):
        """Non-waiting enqueue; caller must not mutate fields after transfer."""
        with self._evidence_lock:
            if self._closing.is_set() or len(self._evidence) >= self._evidence_capacity:
                self._evidence_counts['dropped'] += 1
                self._evidence_error = 'metadata_queue_closed_or_overflow'
                return False
            self._evidence.append((event, fields))
            self._evidence_counts['enqueued'] += 1
            self._evidence_counts['high_water'] = max(
                self._evidence_counts['high_water'], len(self._evidence))
            return True

    def evidence_statistics(self):
        with self._evidence_lock:
            return dict(self._evidence_counts, pending=len(self._evidence),
                        capacity=self._evidence_capacity, error=self._evidence_error)

    def note_fault(self, topic, reason, **detail):
        lane = self.lanes[topic]
        with lane.lock:
            lane.fault_locked(reason, **detail)

    def require_healthy(self):
        if self._closing.is_set() or not self.healthy():
            raise RuntimeError('feedback evidence incomplete/faulted; refuse new requests')

    def statistics(self):
        result = {}
        for topic, lane in self.lanes.items():
            with lane.lock:
                result[topic] = dict(lane.counts, received=lane.counts['received'],
                    persisted=lane.counts['persisted'], pending=len(lane.pending),
                    in_flight=lane.in_flight, first_ns=lane.first_ns, last_ns=lane.last_ns,
                    max_interval_ns=lane.max_interval_ns, cache_size=len(lane.cache),
                    cache_capacity=self.capacity, last_fsync_complete_ns=lane.last_fsync_complete_ns,
                    events=[dict(e) for e in lane.events], event_counts=dict(lane.event_counts),
                    events_persisted=lane.events_persisted, event_record_error=lane.event_record_error,
                    transport_dropped=None, hardware_samples=None, DDS_backlog=None)
        return result

    def stop_intake(self):
        for lane in self.lanes.values():
            with lane.lock:
                lane.accepting = False

    def close(self, timeout=2.0):
        self.stop_intake()
        self._deadline_ns = time.monotonic_ns() + int(timeout*1e9)
        self._closing.set()
        self._thread.join(timeout=max(0, timeout))
        alive = self._thread.is_alive()
        return dict(worker_joined=not alive, complete=not alive and self.healthy(),
                    streams=self.statistics(), in_progress_IO_not_cancellable=alive)

    def _work(self):
        while True:
            found = False
            for topic, lane in self.lanes.items():
                with lane.lock:
                    if self._closing.is_set() and time.monotonic_ns() >= self._deadline_ns:
                        if lane.pending:
                            lane.counts['record_dropped'] += len(lane.pending)
                            lane.pending.clear()
                            lane.fault_locked('drain_deadline')
                    item = lane.pending.popleft() if lane.pending else None
                    event = lane.events[lane.events_attempted] if lane.events_attempted < len(lane.events) else None
                    if event:
                        lane.events_attempted += 1
                    if item:
                        lane.in_flight = 1
                if event:
                    found = True
                    try:
                        self.sink.write_fault(topic, event, self.session)
                        if self.sink.failed.is_set():
                            raise OSError('existing RunRecord fault channel failed')
                        with lane.lock:
                            lane.events_persisted += 1
                    except Exception as error:
                        with lane.lock:
                            lane.event_record_error = str(error)
                if item is None:
                    continue
                found = True
                try:
                    raw = self.decode(item.message)
                    try:
                        problems = self.inspect(topic, raw) if self.inspect else ()
                    except Exception as error:
                        # Preserve the raw delivery even if diagnostic interpretation fails.
                        problems = ('record_or_processing_failure',)
                        with lane.lock:
                            lane.fault_locked('inspection_exception', error=str(error))
                    with lane.lock:
                        for problem in problems:
                            lane.fault_locked(problem, sequence=item.sequence)
                    self.sink.write(topic, item, raw, self.session)
                    if self.sink.failed.is_set():
                        raise OSError('existing RunRecord reported failure')
                    with lane.lock:
                        lane.counts['persisted'] += 1
                        lane.last_fsync_complete_ns = time.monotonic_ns()
                except Exception as error:
                    with lane.lock:
                        lane.counts['record_failed'] += 1
                        lane.fault_locked('record_or_processing_failure', sequence=item.sequence, error=str(error))
                finally:
                    with lane.lock:
                        lane.in_flight = 0
            with self._evidence_lock:
                if self._closing.is_set() and time.monotonic_ns() >= self._deadline_ns and self._evidence:
                    self._evidence_counts['dropped'] += len(self._evidence)
                    self._evidence.clear()
                    self._evidence_error = 'metadata_drain_deadline'
                evidence = self._evidence.popleft() if self._evidence else None
                self._evidence_counts['in_flight'] = int(evidence is not None)
            if evidence:
                found = True
                try:
                    self.sink.write_evidence(evidence[0], evidence[1])
                    if self.sink.failed.is_set():
                        raise OSError('RunRecord metadata channel failed')
                    with self._evidence_lock:
                        self._evidence_counts['persisted'] += 1
                except Exception as error:
                    with self._evidence_lock:
                        self._evidence_counts['failed'] += 1
                        self._evidence_error = str(error)
                finally:
                    with self._evidence_lock:
                        self._evidence_counts['in_flight'] = 0
            if self._closing.is_set() and not found:
                return
            if not found:
                self._closing.wait(.002)


class RunRecordFeedbackSink:
    """Reuse RunRecord encoding/fsync/failure semantics, not its command-intent path."""
    def __init__(self, record):
        self.record, self.failed = record, record.failed

    def write_evidence(self, event, fields):
        self.record.event(event, **fields)

    def write(self, topic, item, raw, session):
        self.record.event('robot_feedback', topic=topic, ros_message=raw,
            host_receive_monotonic_ns=item.receive_ns, host_receive_unix_ns=item.receive_unix_ns,
            observer_session_id=session, observer_sequence=item.sequence,
            record_enqueue_monotonic_ns=item.enqueue_ns,
            worker_write_start_monotonic_ns=time.monotonic_ns(),
            fsync_complete_monotonic_ns=None, hardware_timestamp=None)

    def write_fault(self, topic, event, session):
        self.record.event('fault', topic=topic, observer_session_id=session,
                          observer_event=event, hardware_timestamp=None)


def has_nonfinite(value):
    if isinstance(value, float):
        return not math.isfinite(value)
    if isinstance(value, Mapping):
        return any(has_nonfinite(v) for v in value.values())
    if isinstance(value, (tuple, list)):
        return any(has_nonfinite(v) for v in value)
    return False
