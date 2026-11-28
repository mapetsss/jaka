import importlib.util
import pathlib
import subprocess
import sys
import unittest
import contextlib
import io
import json

ROOT=pathlib.Path(__file__).resolve().parents[1]
BASE=['--maximum-force-n','10','--duration-s','60','--frequency-per-min','30']

class RealTechniqueCliTest(unittest.TestCase):
    def test_public_parser_has_exact_required_inputs(self):
        path=ROOT/'scripts/real_technique_client.py'
        self.assertTrue(path.is_file(), 'new strict client is not implemented')
        spec=importlib.util.spec_from_file_location('real_technique_client',path)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        for name,extra,count in [('press',[],3),('push',['--stroke-mm','20','--direction-deg','0'],5),('knead',['--radius-mm','10'],4)]:
            args=BASE+extra
            self.assertEqual(len(module.payload(name,args)),count)
            for index in range(0,len(args),2):
                with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):module.payload(name,args[:index]+args[index+2:])
            for bad in [['--force-n','10'],['--radius-mm','10']] if name=='press' else [['--speed','100']]:
                with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):module.payload(name,args+bad)
    def test_plan_does_not_import_ros_or_discover_hardware(self):
        path=ROOT/'scripts/plan_push.py'
        self.assertTrue(path.is_file(),'new offline planner is not implemented')
        run=subprocess.run([sys.executable,'-I',str(path),*BASE,'--stroke-mm','20','--direction-deg','0'],capture_output=True,text=True)
        self.assertEqual(run.returncode,0,run.stderr)
        self.assertIn('PREPARATION_ONLY',run.stdout)
        self.assertIn('RESERVED_UNUSED',run.stdout)
        self.assertIn('requested_cycles',run.stdout)
    def test_press_plan_keeps_floor_count_and_distributes_remainder(self):
        run = subprocess.run([
            sys.executable, '-I', str(ROOT/'scripts/plan_press.py'),
            '--maximum-force-n', '10', '--duration-s', '5.5', '--frequency-per-min', '30',
        ], capture_output=True, text=True)
        self.assertEqual(run.returncode, 0, run.stderr)
        result = json.loads(run.stdout)
        self.assertEqual(result['requested_cycles'], 2)
        self.assertEqual(result['requested_period_s'], 2.75)
        self.assertEqual(result['remainder_s'], 0)

if __name__=='__main__':unittest.main()
