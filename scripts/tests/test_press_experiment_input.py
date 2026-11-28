import copy
import importlib.util
import json
import hashlib
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import press_experiment_input as entry


class ExperimentInput(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.profile = self.root / 'profile.yaml'
        self.profile.write_text('''technique_task_real_node:
  ros__parameters:
    press_force:
      id: offline_test
      revision: 1
      ready: false
      native_force_sign: -1.0
      minimum_force: 0.5
      maximum_target_force: 20.0
      maximum_cycles: 3
      surface: [0.0, 0.0, 0.0]
''')
        self.spec = dict(position=dict(mode='absolute', frame_id='world', unit='m', value=[0, 0, 0]),
                         force=dict(component='Fz', frame_id='world', target_N=-10), cycles=2, hold_s=1.5)

    def tearDown(self):
        self.temp.cleanup()

    def previous_trial(self, name, assembly):
        """Empty synthetic finalized package; use the real integrity reader, no mock."""
        trial = self.root / name
        trial.mkdir()
        manifest = dict(schema_version='t1_trial_1', recording_contract='t1_back_press_2',
            trial_id=name, session_id='synthetic-session', task_id='synthetic-task',
            environment='simulation', purpose='dev', recovery_only=False,
            sensor_time_available=False, sensor_sequence_available=False,
            context=dict(institutional_matters='externally_managed_not_collected_or_reviewed',
                         institutional_review_performed=False),
            requested_configuration=dict(tool_assembly=assembly),
            adopted_configuration=dict(position_m=[.1, .2, .3]))
        files = {'manifest.json': manifest,
            'quality.json': dict(schema_version='t1_quality_1', complete=True,
                                 truncation=False, source_completeness_unknown=True),
            'outcome.json': dict(schema_version='t1_record_1', record_id='synthetic-outcome',
                trial_id=name, session_id='synthetic-session', task_id='synthetic-task',
                trial_started=False, physical_success=False, recovery_succeeded=False,
                force_start_attempted=False)}
        for filename, value in files.items():
            (trial / filename).write_text(json.dumps(value))
        for filename in ('samples.jsonl', 'observations.jsonl', 'decisions.jsonl', 'events.jsonl', 'WRITER.lock'):
            (trial / filename).write_text('')
        indexed = [dict(path=p.name, sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                   for p in trial.iterdir() if p.name != 'WRITER.lock']
        (trial / 'evidence_index.json').write_text(json.dumps(
            dict(schema_version='t1_evidence_index_1', files=indexed)))
        (trial / 'FINALIZED').write_text(json.dumps(dict(evidence_index_sha256=
            hashlib.sha256((trial / 'evidence_index.json').read_bytes()).hexdigest())))
        return trial

    def hashes(self, directory):
        return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in directory.iterdir()}

    def test_prepares_exact_formal_cli_and_preserves_profile_protection(self):
        out = self.root / 'prepared'
        entry.prepare(self.spec, self.profile, out)
        request = json.loads((out / 'request.json').read_text())
        self.assertFalse(request['sends_commands'])
        self.assertIn('--dry-run', request['argv'])
        segment = request['argv'][request['argv'].index('--press-force-segment') + 1]
        self.assertEqual(segment.split(',')[4:], ['10.0', '2', '1.5'])
        context = json.loads((out / 'context.json').read_text())
        self.assertFalse(context['requested_configuration']['press_force']['ready'])
        self.assertNotIn('approval_id', context)
        self.assertNotIn('person_id', context)
        self.assertTrue(request['task_id'].startswith('task-'))
        self.assertTrue(request['session_id'].startswith('session-'))
        # The real recorder preserves requested_configuration intact. Exercise
        # that existing metadata input, not a parallel tool-specific log format.
        assembly = context['requested_configuration']['tool_assembly']
        self.assertAlmostEqual(assembly['total_mass_kg'], .077)
        self.assertAlmostEqual(assembly['nominal_tcp_flange_m'][2], .060)
        self.assertEqual(assembly['head_material_report']['head_hardness_scale'], 'Shore D')
        self.assertIsNone(assembly['controller_readback'])

    def test_delta_converts_units_without_rewriting_source_and_new_versions(self):
        spec = copy.deepcopy(self.spec)
        spec['position'] = dict(mode='delta', frame_id='world', unit='mm', value=[1, -2, 3], before_m=[.1, .2, .3])
        entry.prepare(spec, self.profile, self.root / 'a')
        entry.prepare(spec, self.profile, self.root / 'b')
        a = json.loads((self.root / 'a/context.json').read_text())
        b = json.loads((self.root / 'b/context.json').read_text())
        self.assertEqual(a['manual_correction']['before_position_m'], [.1, .2, .3])
        for actual, expected in zip(a['manual_correction']['adopted_position_m'], [.101, .198, .303]):
            self.assertAlmostEqual(actual, expected)
        self.assertTrue(a['manual_correction']['restarts_trial'])
        self.assertNotEqual(a['input_version'], b['input_version'])
        self.assertNotEqual(a['requested_configuration']['profile_revision'], b['requested_configuration']['profile_revision'])
        self.assertEqual(spec['position']['value'], [1, -2, 3])

    def test_rejects_wrong_axis_direction_range_and_unsupported_waveform(self):
        cases = [dict(force=dict(target_N=-31)), dict(force=dict(component='Fx', target_N=-1)),
                 dict(force=dict(target_N=1)), dict(waveform='sinusoid'), dict(hold_s=6),
                 dict(approval_file='/private'), dict(operator_name='private'),
                 dict(position=dict(mode='delta', value=[1, 2, 3]))]
        for i, update in enumerate(cases):
            with self.subTest(update=update):
                spec = copy.deepcopy(self.spec); spec.update(update)
                with self.assertRaises((ValueError, KeyError)):
                    entry.prepare(spec, self.profile, self.root / str(i))

    def test_marks_planned_budgets_unsupported_and_never_overwrites(self):
        spec = copy.deepcopy(self.spec); spec['planned_budgets'] = dict(total_contact_s=60, stopping_displacement_m=.001)
        out = self.root / 'prepared'; entry.prepare(spec, self.profile, out)
        context = json.loads((out / 'context.json').read_text())
        self.assertFalse(context['configuration_change']['planned_budgets_enforced'])
        self.assertEqual(context['requested_configuration']['planned_budgets']['total_contact_s'], 60)
        with self.assertRaises(FileExistsError):
            entry.prepare(spec, self.profile, out)

    def test_previous_tool_identity_controls_inheritance_without_changing_archive(self):
        current = entry.load_tool_assembly()
        changed = copy.deepcopy(current); changed['assembly_id'] = 'synthetic-old-tool'
        for label, assembly in [('same', current), ('changed', changed), ('unknown', None)]:
            with self.subTest(label=label):
                trial = self.previous_trial(label, assembly)
                before = self.hashes(trial)
                spec = copy.deepcopy(self.spec)
                spec['position'] = dict(mode='delta', frame_id='world', unit='mm', value=[1, 0, 0])
                out = self.root / ('prepared-' + label)
                if label == 'same':
                    entry.prepare(spec, self.profile, out, previous_trial=trial)
                    context = json.loads((out / 'context.json').read_text())
                    self.assertEqual(context['requested_configuration']['position_binding']['relation'], 'same_assembly')
                    self.assertAlmostEqual(context['requested_configuration']['position_m'][0], .101)
                else:
                    with self.assertRaisesRegex(ValueError, 'position.rebind'):
                        entry.prepare(spec, self.profile, out, previous_trial=trial)
                    self.assertFalse(out.exists())
                self.assertEqual(before, self.hashes(trial))

    def test_explicit_rebinding_preserves_semantics_and_current_archive_provenance(self):
        trial = self.previous_trial('unknown', None)
        before = self.hashes(trial)
        for semantics in ('confirmed_world_surface_point', 'explicit_current_world_point', 'recomputed_tool_workpoint'):
            with self.subTest(semantics=semantics):
                spec = copy.deepcopy(self.spec)
                spec['position']['rebind'] = dict(semantics=semantics, source='explicit synthetic coordinate example')
                if semantics == 'recomputed_tool_workpoint':
                    archive = self.root / 'synthetic-workpoint.json'
                    archive.write_text(json.dumps(dict(tool_assembly=entry.load_tool_assembly(),
                        work_point=dict(frame_id='world', position=dict(x=0, y=0, z=0)))))
                    spec['position']['rebind']['workpoint_archive'] = str(archive)
                out = self.root / semantics
                entry.prepare(spec, self.profile, out, previous_trial=trial)
                context = json.loads((out / 'context.json').read_text())
                binding = context['requested_configuration']['position_binding']
                self.assertEqual(binding['previous_position_m'], [.1, .2, .3])
                self.assertIsNone(binding['previous_tool'])
                self.assertEqual(binding['semantics'], semantics)
                self.assertGreater(binding['requested_unix_ns'], 0)
                self.assertEqual(context['manual_correction']['previous_trial_id'], 'unknown')
                self.assertEqual(context['requested_configuration']['position_m'], [0, 0, 0])
                if semantics == 'recomputed_tool_workpoint':
                    self.assertEqual(binding['workpoint_archive']['sha256'], hashlib.sha256(archive.read_bytes()).hexdigest())
                    bad = json.loads(archive.read_text()); bad['tool_assembly']['assembly_id'] = 'synthetic-old-tool'
                    archive.write_text(json.dumps(bad))
                    with self.assertRaisesRegex(ValueError, 'archive tool identity'):
                        entry.prepare(spec, self.profile, self.root / 'rejected-archive', previous_trial=trial)
                self.assertEqual(before, self.hashes(trial))

    def test_readback_tcp_comparison_is_file_only_and_preserves_unchecked_values(self):
        path = self.root / 'synthetic-readback.json'
        raw = dict(synthetic=True, tool_id=99, tcp_mm=[0, 0, 50], tcp_rpy_rad=[0, 0, 0],
                   mass_kg=.057, centroid_mm=[0, 0, 17])
        path.write_text(json.dumps(raw))
        with self.assertRaisesRegex(ValueError, 'actual TCP'):
            entry.prepare(self.spec, self.profile, self.root / 'rejected-tcp', tool_readback=path)
        self.assertFalse((self.root / 'rejected-tcp').exists())
        raw['tcp_mm'][2] = 60; path.write_text(json.dumps(raw))
        entry.prepare(self.spec, self.profile, self.root / 'readback', tool_readback=path)
        context = json.loads((self.root / 'readback/context.json').read_text())
        readback = context['requested_configuration']['tool_assembly']['controller_readback']
        self.assertEqual(readback['values'], raw)
        self.assertIsNone(readback['capture_time'])
        self.assertIn('mass_kg', readback['not_verified'])
        self.assertEqual(readback['tcp_comparison'], 'matches_nominal_in_supplied_file_only')
        request = json.loads((self.root / 'readback/request.json').read_text())
        self.assertFalse(request['physical_readiness_verified'])
        self.assertIsNone(request['candidate_identity']['client']['sha256'])


if __name__ == '__main__':
    unittest.main()
