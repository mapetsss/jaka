"""Local cache/record separation checks, without importing ROS or SDK."""
from pathlib import Path
import json
import sys
import tempfile
import threading
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_run_record import RunRecord
from feedback_streams import FeedbackStreams, RunRecordFeedbackSink, TOPICS, has_nonfinite


class Sink:
    def __init__(self):
        self.failed = threading.Event()
        self.rows = []
        self.faults = []

    def write(self, topic, item, raw, session):
        self.rows.append((topic, item.sequence, raw, session))

    def write_fault(self, topic, event, session):
        self.faults.append((topic, event, session))


class GatedSink(Sink):
    def __init__(self, fail=False):
        super().__init__()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.fail = fail

    def write(self, *args):
        self.entered.set()
        if not self.release.wait(3):
            raise RuntimeError('test did not release sink')
        if self.fail:
            raise OSError('injected local disk failure')
        super().write(*args)


class StreamsTests(unittest.TestCase):
    def test_one_or_five_atomic_snapshot_eligible_history_and_late_delivery(self):
        for capacity in (1, 5):
            sink = Sink()
            streams = FeedbackStreams('local', lambda m: m, sink, capacity=capacity)
            try:
                for i in range(1, 8):
                    streams.capture_owned(TOPICS[3], {'six': [i]*6}, receive_ns=100+i)
                current = streams.snapshot(TOPICS[3], now_ns=107, max_receive_age_ns=0)
                self.assertEqual((7,)*6, current.payload['six'])
                with self.assertRaises(TypeError):
                    current.payload['six'] = (0,)*6
                selected = streams.snapshot(TOPICS[3], now_ns=107,
                    predicate=lambda s: s.payload['six'][0] == 3)
                self.assertEqual(selected is not None, capacity == 5)
                streams.capture_owned(TOPICS[3], {'six': [0]*6}, receive_ns=102)
                self.assertEqual((7,)*6, streams.snapshot(TOPICS[3], now_ns=107).payload['six'])
                if capacity == 5:
                    # A future newest item is skipped; an eligible older item is allowed.
                    self.assertEqual(6, streams.snapshot(TOPICS[3], now_ns=106).payload['six'][0])
                else:
                    self.assertIsNone(streams.snapshot(TOPICS[3], now_ns=106))
            finally:
                done = streams.close()
            self.assertTrue(done['worker_joined'])
            self.assertEqual(8, len(sink.rows))  # Cache overwrite/late delivery never truncates recording.
            st = done['streams'][TOPICS[3]]
            self.assertEqual(7-capacity, st['cache_overwritten'])
            self.assertEqual(1, st['out_of_order'])

    def test_slow_processing_or_disk_does_not_hold_other_intake_lanes(self):
        sink = GatedSink()
        streams = FeedbackStreams('slow', lambda m: m, sink, queue_capacity=2)
        try:
            streams.capture_owned(TOPICS[0], {'state': 1})
            self.assertTrue(sink.entered.wait(1))
            for topic in TOPICS[1:]:
                streams.capture_owned(topic, {'six': [1, 2, 3, 4, 5, 6]})
                self.assertEqual((1, 2, 3, 4, 5, 6), streams.snapshot(topic).payload['six'])
            for i in range(5):
                streams.capture_owned(TOPICS[3], {'six': [i]*6})
            stats = streams.statistics()[TOPICS[3]]
            self.assertEqual(4, stats['record_dropped'])
            self.assertEqual(6, streams.snapshot(TOPICS[3]).sequence)
            self.assertEqual((4,)*6, streams.snapshot(TOPICS[3]).payload['six'])
            self.assertFalse(streams.healthy())
            with self.assertRaises(RuntimeError):
                streams.require_healthy()
            timed = streams.close(timeout=.02)
            self.assertFalse(timed['worker_joined'])
            self.assertFalse(timed['complete'])
        finally:
            sink.release.set()
            # Join the already requested shutdown; no delivery/robot operation is retried.
            streams._thread.join(2)
        self.assertFalse(streams._thread.is_alive())

    def test_fault_history_survives_normal_latest_and_fault_queue_is_bounded(self):
        sink = Sink()
        streams = FeedbackStreams('faults', lambda m: m, sink, event_capacity=2,
            inspect=lambda topic, raw: ['sensor_fault_unknown_semantics'] if raw['fault'] else [])
        for value in (1, 1, 1, 0):
            streams.capture_owned(TOPICS[5], {'fault': value})
        done = streams.close()
        self.assertEqual(0, streams.snapshot(TOPICS[5]).payload['fault'])
        st = done['streams'][TOPICS[5]]
        self.assertEqual(3, st['event_counts']['sensor_fault_unknown_semantics'])
        self.assertEqual(2, len(st['events']))
        self.assertEqual(1, st['events_not_retained'])
        self.assertEqual(2, len(sink.faults))
        self.assertEqual(4, len(sink.rows))

    def test_disk_failure_and_decode_failure_cannot_be_accepted(self):
        sink = GatedSink(fail=True)
        sink.release.set()
        streams = FeedbackStreams('disk', lambda m: m, sink)
        streams.capture_owned(TOPICS[0], {'state': 0})
        done = streams.close()
        self.assertFalse(done['complete'])
        self.assertEqual(1, done['streams'][TOPICS[0]]['record_failed'])
        sink = Sink()
        streams = FeedbackStreams('decode', lambda m: (_ for _ in ()).throw(ValueError('decode')), sink)
        streams.capture_owned(TOPICS[0], {})
        done = streams.close()
        self.assertFalse(done['complete'])
        self.assertEqual(1, done['streams'][TOPICS[0]]['record_failed'])

    def test_slow_parser_and_unaligned_topics_do_not_create_strict_batch(self):
        gate = threading.Event()
        entered = threading.Event()

        def inspect(topic, raw):
            if topic == TOPICS[5]:
                entered.set()
                gate.wait(2)
            return []

        streams = FeedbackStreams('separate', lambda m: m, Sink(), inspect=inspect)
        try:
            streams.capture_owned(TOPICS[5], {'diagnostic': 0})
            self.assertTrue(entered.wait(1))
            for topic in TOPICS[:5]:
                streams.capture_owned(topic, {'complete': [0]*6})
                self.assertEqual('separate', streams.snapshot(topic).observer_session)
            self.assertFalse(hasattr(streams, 'strict_batch'))
        finally:
            gate.set()
            self.assertTrue(streams.close()['complete'])

    def test_existing_record_encoding_raw_nonfinite_and_reopen(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            streams = FeedbackStreams('durable', lambda m: m, RunRecordFeedbackSink(record),
                inspect=lambda topic, raw: ['nonfinite_observation'] if has_nonfinite(raw) else [])
            streams.capture_owned(TOPICS[3], {'six': [31., 2., float('nan'), .1, .2, .3]})
            done = streams.close()
            record.close()
            rows = [json.loads(x) for x in (record.path/'events.jsonl').read_text().splitlines()]
            raw = next(x for x in rows if x['event'] == 'robot_feedback')
            self.assertEqual(31., raw['ros_message']['six'][0])
            self.assertIn('$lkc_nonfinite_float64', raw['ros_message']['six'][2])
            self.assertIsNone(raw['fsync_complete_monotonic_ns'])
            self.assertGreaterEqual(done['streams'][TOPICS[3]]['last_fsync_complete_ns'],
                                    raw['worker_write_start_monotonic_ns'])
            self.assertTrue((record.path/'faults.jsonl').read_text())


if __name__ == '__main__':
    unittest.main()
