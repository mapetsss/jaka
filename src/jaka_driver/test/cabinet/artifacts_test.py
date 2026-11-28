import importlib.util
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location('cabinet_trace', ROOT/'scripts/analyze_cabinet_trace.py')
module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)


class TraceTest(unittest.TestCase):
    def test_delay_changes_only_comparison_and_excludes_precommand_feedback(self):
        rows = [dict(technique='press', call_start_ns=i*8000000+1000000000,
                     planned_ns=i*8000000+1000000000,
                     command_pose=[i,0,0,0,0,0], aligned_feedback_read_ns=i*8000000+1000000000,
                     feedback=dict(valid=True, read_start_ns=i*8000000+1000000000,
                                   pose=[max(0,i-1),0,0,0,0,0])) for i in range(3)]
        self.assertGreater(module.compare(rows)['xyz_rms_error_mm'], 0)
        self.assertEqual(module.compare(rows, 8)['xyz_rms_error_mm'], 0)
        self.assertEqual(module.compare(rows, 8)['compared_feedback'], 2)
        self.assertEqual(rows[1]['command_pose'][0], 1)

    def test_normal_force_correction_is_not_a_tangent_error(self):
        rows = [dict(technique='push', call_start_ns=1000000000, planned_ns=1000000000,
                     command_pose=[0]*6, aligned_feedback_read_ns=1000000000,
                     feedback=dict(valid=True, read_start_ns=1000000000, pose=[0,0,2,0,0,0]))]
        result = module.compare(rows)
        self.assertEqual(result['controlled_axes_rms_error_mm'], 0)
        self.assertEqual(result['xyz_rms_error_mm'], 2)


if __name__ == '__main__':
    unittest.main()
