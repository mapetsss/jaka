"""Validate exports and failure handling against real recorder output from the isolated fixture."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import press_trial_quality as quality


class RecordedDataRevision(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = os.environ.get('JAKA_RECORDED_REVISION_FIXTURE')
        if not root:
            raise unittest.SkipTest('run the isolated recording fixture and pass JAKA_RECORDED_REVISION_FIXTURE')
        cls.trials = sorted(Path(root).glob('trial-*'))
        if len(cls.trials) != 4:
            raise ValueError('expected the existing normal/cancel/recovery/followup four recording packages')

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def test_all_original_packages_reopen_and_independent_stream_counts_match(self):
        for trial in self.trials:
            with self.subTest(trial=trial.name):
                summary, _ = quality.check(trial)
                self.assertTrue(summary['record_integrity_pass'], summary['errors'])
                self.assertGreater(summary['native_observations'], 0)
                self.assertIn('/fixture/wrench', summary['stream_quality'])
                self.assertEqual(summary['native_observations'], sum(s['written'] for s in summary['stream_quality'].values()))
                self.assertIsNone(summary['timeline']['physical_total_contact_time_s'])
                self.assertFalse(summary['institution_reviewed'])

    def test_exports_preserve_raw_six_axis_values_and_leave_original_unchanged(self):
        trial = self.trials[0]
        before = quality.digest(trial / 'observations.jsonl')
        summary = quality.export(trial, self.root / 'export')
        self.assertTrue(summary['record_integrity_pass'])
        self.assertEqual(before, quality.digest(trial / 'observations.jsonl'))
        import csv
        with (self.root / 'export/observations.csv').open() as source:
            row = next(csv.DictReader(source))
        raw = quality.read_lines(trial / 'observations.jsonl')[0]
        self.assertEqual(json.loads(row['values']), raw['values'])
        with (self.root / 'export/samples.csv').open() as source:
            row = next(csv.DictReader(source))
        self.assertTrue({'Fx_N', 'Fz_N', 'Tx_Nm', 'target_normal_force_N', 'tcp_position_m'} <= row.keys())

    def test_cancel_and_remaining_recovery_keep_outcomes_and_phase_events(self):
        summaries = [quality.check(t)[0] for t in self.trials]
        canceled = next(s for s in summaries if not s['physical_outcome']['physical_success'])
        self.assertTrue(canceled['trial_started'])
        self.assertFalse(canceled['recovery_only'])
        self.assertIn('7', canceled['timeline']['phase_duration_s'])
        recovery = next(s for s in summaries if s['recovery_only'])
        self.assertTrue(recovery['physical_outcome']['physical_success'])
        manifest = quality.read_json(next(t / 'manifest.json' for t in self.trials if quality.read_json(t / 'manifest.json')['recovery_only']))
        self.assertTrue(manifest['parent_trial'].endswith(canceled['trial_id']))

    def test_truncated_corrupt_copy_is_exportable_only_as_unverified_partial_data(self):
        copied = self.root / 'broken'
        shutil.copytree(self.trials[0], copied)
        with (copied / 'observations.jsonl').open('ab') as output:
            output.write(b'{"truncated":')
        before = quality.digest(copied / 'observations.jsonl')
        summary = quality.export(copied, self.root / 'partial')
        self.assertFalse(summary['record_integrity_pass'])
        self.assertEqual(summary['partial_recovery']['status'], 'unverified_partial_copy')
        self.assertTrue(summary['partial_recovery']['parse_errors'])
        self.assertFalse(summary['partial_recovery']['usable_for_acceptance'])
        self.assertTrue((self.root / 'partial/partial-observations.csv').is_file())
        self.assertEqual(before, quality.digest(self.root / 'partial/partial-observations.jsonl'))

    def test_missing_stream_is_not_certified_as_zero_hardware_loss(self):
        streams = quality.stream_quality([], {'not_published': {'received': 0, 'written': 0, 'recorder_dropped': 0}}, 150e6)
        self.assertEqual(streams['not_published']['availability'], 'not_observed')
        self.assertIsNone(streams['not_published']['transport_dropped'])
        self.assertIsNone(streams['not_published']['hardware_sample_count'])

    def test_session_keeps_failed_trial_and_does_not_require_evaluation_partitions(self):
        summary = quality.session_export(self.trials, self.root / 'session')
        self.assertTrue(summary['record_integrity_pass'])
        self.assertEqual(summary['known_started_trials'], 3)
        self.assertEqual(summary['recovery_packages'], 1)
        self.assertEqual(summary['independent_evaluation_partition'], 'deferred')
        self.assertEqual(summary['completed_cycles'], 3)
        self.assertIsNone(summary['physical_total_contact_time_s'])


if __name__ == '__main__':
    unittest.main()
