"""Offline regressions for the real F0 failed-response recording boundary."""
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from demo_run_record import RunRecord


def strict_json(raw):
    def reject(token):
        raise ValueError('non-standard JSON numeric token: ' + token)
    return json.loads(raw, parse_constant=reject)


class NonfiniteRecordTests(unittest.TestCase):
    def test_failed_state_response_preserves_invalid_bits_and_finite_units(self):
        # Synthetic reproduction; the real third F0 response was not saved and
        # cannot be reconstructed. Different NaN payloads/signs remain distinct.
        invalid_bits = ['7ff8000000000042', 'fff8000000000051',
                        '7ff0000000000000', 'fff0000000000000']
        invalid = [struct.unpack('>d', bytes.fromhex(bits))[0] for bits in invalid_bits]
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            try:
                record.save('state.json', dict(success=False, error_code=-3,
                            world_wrench=[31.0, *invalid, 0.04],
                            units=['N', 'N', 'N', 'N·m', 'N·m', 'N·m']))
                saved = strict_json((record.path/'state.json').read_text())
                self.assertFalse(record.failed.is_set())
                self.assertIs(saved['success'], False)
                self.assertEqual(-3, saved['error_code'])
                self.assertEqual(31.0, saved['world_wrench'][0])
                self.assertEqual(0.04, saved['world_wrench'][5])
                for item, bits in zip(saved['world_wrench'][1:5], invalid_bits):
                    tag = item['$lkc_nonfinite_float64']
                    self.assertFalse(tag['valid_numeric_observation'])
                    self.assertEqual(bits, tag['ieee754_binary64_be_hex'])
                    restored = struct.unpack('>d', bytes.fromhex(tag['ieee754_binary64_be_hex']))[0]
                    self.assertEqual(bits, struct.pack('>d', restored).hex())
            finally:
                record.close()

    def test_invalid_feedback_and_later_normal_frame_both_remain_readable(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            try:
                for value in (float('nan'), 1.2):
                    record.event('robot_feedback', topic='/synthetic/wrench',
                                 ros_message={'force': {'z': value}}, hardware_timestamp=None)
                rows = [strict_json(line) for line in (record.path/'events.jsonl').read_text().splitlines()]
                self.assertEqual(2, len(rows))
                self.assertEqual('robot_feedback', rows[0]['event'])
                self.assertEqual('nan', rows[0]['ros_message']['force']['z']['$lkc_nonfinite_float64']['classification'])
                self.assertEqual(1.2, rows[1]['ros_message']['force']['z'])
                self.assertIsNone(rows[0]['hardware_timestamp'])
                self.assertFalse(record.failed.is_set())
            finally:
                record.close()

    def test_disk_failure_still_marks_recording_failed(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            try:
                with patch('demo_run_record.os.write', side_effect=OSError('synthetic disk failure')):
                    record.event('robot_feedback', value=float('nan'))
                self.assertTrue(record.failed.is_set())
                self.assertIn('synthetic disk failure', record.failures[0])
            finally:
                record.close()

    def test_unsupported_value_does_not_leave_empty_response(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            try:
                with self.assertRaises(TypeError):
                    record.save('response.json', {'unsupported': object()})
                self.assertFalse((record.path/'response.json').exists())
                self.assertTrue(record.failed.is_set())
            finally:
                record.close()

    def test_finite_records_and_exclusive_files_keep_existing_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = RunRecord(tmp)
            try:
                row = dict(success=True, raw=[31.0, -0.0, 0.04], missing=None)
                record.save('finite.json', row)
                before = (record.path/'finite.json').read_bytes()
                self.assertEqual(row, strict_json(before))
                self.assertEqual('8000000000000000', struct.pack('>d', strict_json(before)['raw'][1]).hex())
                with self.assertRaises(FileExistsError):
                    record.save('finite.json', {'replacement': 1})
                self.assertEqual(before, (record.path/'finite.json').read_bytes())
                self.assertTrue(record.failed.is_set())
            finally:
                record.close()


if __name__ == '__main__':
    unittest.main()
