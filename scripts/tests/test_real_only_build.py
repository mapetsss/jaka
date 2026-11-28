import pathlib
import subprocess
import unittest

ROOT=pathlib.Path(__file__).resolve().parents[2]
class RealOnlyBuildTest(unittest.TestCase):
    def test_builder_uses_explicit_real_package_whitelist(self):
        script=ROOT/'scripts/real-colcon-build.sh'
        self.assertTrue(script.is_file(),'real-only builder is missing')
        result=subprocess.run(['bash',str(script),'--print-command'],cwd=ROOT,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertIn('--base-paths',result.stdout)
        self.assertIn('MASSAGE_REAL_ONLY=ON',result.stdout)
        self.assertNotIn('massage_mujoco',result.stdout)
        self.assertNotIn('native-',result.stdout)
    def test_real_only_task_cmake_excludes_legacy_simulation_library(self):
        text=(ROOT/'src/massage_task/CMakeLists.txt').read_text()
        self.assertIn('include(cmake/RealOnly.cmake)',text)
        minimal=ROOT/'src/massage_task/cmake/RealOnly.cmake'
        self.assertTrue(minimal.is_file(),'real-only task target list missing')
        self.assertNotIn('simulation_technique_profile_planner.cpp',minimal.read_text())

if __name__=='__main__':unittest.main()
