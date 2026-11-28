import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from compliance_profile_client import DiagnosticHistory, guard
from compliance_recovery import inspect_operation, restore_code, sha, cabinet_restore_plan


class EvidenceTests(unittest.TestCase):
    def test_delayed_fault_cannot_be_erased_and_gap_is_retained(self):
        h = DiagnosticHistory()
        for i, code in enumerate((0, 983151, 0), 1):
            h.receive(dict(sequence=i, session_epoch=1, read_monotonic_ns=i*20_000_000,
                           valid=True, sdk_read_error=0, controller_code=code,
                           motion_state=4 if code else 0, power_state=1, servo_state=1,
                           collision_state=0))
        self.assertEqual([983151], [f['controller_code'] for f in h.faults])
        h.receive(dict(h.last, sequence=8, session_epoch=2, valid=False))
        self.assertGreaterEqual(len(h.coverage_errors), 3)

    def test_test_entry_refuses_missing_or_real_domain(self):
        for domain in (0, 66, 88):
            with patch.dict(os.environ, dict(ROS_DOMAIN_ID=str(domain)), clear=True):
                with self.assertRaises(RuntimeError):
                    guard(dict(mode='isolated_sdk_stub', domain=domain,
                               expected_node='compliance_sdk_stub'), None)

    def test_crash_boundaries_are_unknown_until_return_persists(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            (p/'intent-1-foo.json').write_text('{}')
            self.assertIn('possibly_executed', inspect_operation(p)['write_steps'][0]['classification'])
            (p/'return-1-foo.json').write_text('{')
            self.assertIn('possibly_executed', inspect_operation(p)['write_steps'][0]['classification'])
            (p/'return-1-foo.json').write_text('{"sdk_return_code":0}')
            self.assertEqual(0, inspect_operation(p)['write_steps'][0]['sdk_return_code'])

    def test_code_restore_refuses_conflict_and_restores_dirty_original_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            before = p/'before'
            before.write_text('original dirty data, not HEAD')
            current = p/'current'
            current.write_text('new')
            unrelated = p/'unrelated'
            unrelated.write_text('user changes')
            manifest = dict(files=[dict(source=str(current), after_sha256=sha(current),
                            before_snapshot=str(before), before_sha256=sha(before))])
            current.write_text('later user edit')
            self.assertTrue(restore_code(manifest, True, p/'deny')['conflicts'])
            self.assertEqual('later user edit', current.read_text())
            current.write_text('new')
            self.assertTrue(restore_code(manifest, True, p/'receipt')['applied'])
            self.assertEqual(before.read_text(), current.read_text())
            self.assertEqual('user changes', unrelated.read_text())

    def test_cabinet_restore_selects_fields_and_refuses_external_changes(self):
        reads = {'get_compliant_type': dict(valid=True, value=dict(sensor_compensation=1, compliance_type=0)),
                 'get_compliant_speed_limit': dict(valid=True, value=dict(compliance_linear_speed_limit_mm_s=2)),
                 'get_approach_speed_limit': dict(valid=True, value=dict(approach_linear_speed_limit_mm_s=3))}
        current = dict(identity=dict(assembly='synthetic'), reads=reads)
        original = json.loads(json.dumps(dict(operation_id='synthetic-old', original_context=current)))
        original['original_context']['reads']['get_compliant_type']['value']['sensor_compensation'] = 0
        plan = cabinet_restore_plan(original, current, current, ['set_compliant_type'], True)
        self.assertEqual(0, plan['request']['sensor_compensation'])
        self.assertFalse(plan['automatic_execution'])
        changed = json.loads(json.dumps(current))
        changed['reads']['get_approach_speed_limit']['value']['approach_linear_speed_limit_mm_s'] = 99
        with self.assertRaises(ValueError):
            cabinet_restore_plan(original, current, changed, ['set_compliant_type'], True)
        with self.assertRaises(ValueError):
            cabinet_restore_plan(original, current, current, ['set_compliant_type'], False)


if __name__ == '__main__':
    unittest.main()
