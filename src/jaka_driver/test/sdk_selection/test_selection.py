#!/usr/bin/env python3
"""Pure CMake selection tests; never execute or load vendor-linked binaries."""
import pathlib
import hashlib
import subprocess
import tempfile
import unittest

DRIVER = pathlib.Path(__file__).resolve().parents[2]
REPO = DRIVER.parents[1]
SDK = REPO / 'SDK V2.3.1_beta3'

class SelectionTest(unittest.TestCase):
    def configure(self, *options):
        with tempfile.TemporaryDirectory(prefix='jaka sdk selection ') as work:
            source = pathlib.Path(work) / 'source'
            source.mkdir()
            (source / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.16)\nproject(selection LANGUAGES CXX)\n'
                f'set(JAKA_DRIVER_SOURCE_DIR "{DRIVER}")\ninclude("{DRIVER}/cmake/JakaSdk.cmake" OPTIONAL)\n'
                'if(NOT COMMAND jaka_select_sdk)\nmessage(FATAL_ERROR "SDK selector missing")\nendif()\njaka_select_sdk()\n')
            return subprocess.run(['cmake', '-S', str(source), '-B', str(pathlib.Path(work)/'build'), *options], capture_output=True, text=True)

    def reject(self, message, *options):
        result = self.configure(*options)
        self.assertNotEqual(result.returncode, 0, result.stdout)
        self.assertIn(message, result.stdout + result.stderr)

    def test_matched_new_and_explicit_legacy(self):
        for version in ('2.3.1-beta3', '2.2.2-vendored'):
            with self.subTest(version=version):
                result = self.configure('-DJAKA_SDK_VERSION='+version)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_build_and_deployment_prefer_adjacent_matched_sdk(self):
        # Compile and inspect only. Never execute or load sdk_abi_link.
        for version in ('2.3.1-beta3', '2.2.2-vendored'):
            with self.subTest(version=version), tempfile.TemporaryDirectory(prefix='jaka rpath ') as work:
                build = pathlib.Path(work) / 'build'
                configured = subprocess.run(['cmake', '-S', str(DRIVER / 'test/sdk_selection'),
                    '-B', str(build), '-DJAKA_SDK_VERSION=' + version], capture_output=True, text=True)
                self.assertEqual(configured.returncode, 0, configured.stdout + configured.stderr)
                compiled = subprocess.run(['cmake', '--build', str(build), '--target', 'sdk_abi_link', '-j2'],
                    capture_output=True, text=True)
                self.assertEqual(compiled.returncode, 0, compiled.stdout + compiled.stderr)
                binary = build / 'sdk_abi_link'
                dynamic = subprocess.check_output(['readelf', '-d', str(binary)], text=True)
                runpath = next(line for line in dynamic.splitlines() if '(RUNPATH)' in line or '(RPATH)' in line)
                paths = runpath.split('[', 1)[1].split(']', 1)[0].split(':')
                # --symlink-install keeps the build ELF; prefer its adjacent matched library.
                self.assertEqual(paths[0], '$ORIGIN', dynamic)
                identity = dict(line.split('=', 1) for line in
                    (build / 'selected_sdk/identity.txt').read_text().splitlines())
                build_library = build / 'libjakaAPI.so'
                self.assertTrue(build_library.is_file(), 'build ELF needs an adjacent selected SDK')
                self.assertFalse(build_library.is_symlink(), 'build SDK identity must be a frozen copy')
                self.assertEqual(hashlib.sha256(build_library.read_bytes()).hexdigest(),
                    identity['library_sha256'])
                deployed = pathlib.Path(work) / 'deploy'
                installed = subprocess.run(['cmake', '--install', str(build), '--prefix', str(deployed)],
                    capture_output=True, text=True)
                self.assertEqual(installed.returncode, 0, installed.stdout + installed.stderr)
                adjacent = deployed / 'lib/jaka_driver/libjakaAPI.so'
                self.assertTrue(adjacent.exists())
                deployment_dynamic = subprocess.check_output(['readelf', '-d',
                    str(deployed / 'lib/jaka_driver/sdk_abi_link')], text=True)
                deployment_runpath = next(line for line in deployment_dynamic.splitlines()
                    if '(RUNPATH)' in line or '(RPATH)' in line)
                self.assertEqual(deployment_runpath.split('[', 1)[1].split(']', 1)[0], '$ORIGIN')
                self.assertNotIn(str(SDK), deployment_runpath)

    def test_relocated_build_binary_directory_is_explicitly_rejected(self):
        for output_property, extra in [('CMAKE_RUNTIME_OUTPUT_DIRECTORY', []),
                ('CMAKE_RUNTIME_OUTPUT_DIRECTORY_PROOF', ['-DCMAKE_BUILD_TYPE=Proof'])]:
            with self.subTest(property=output_property), tempfile.TemporaryDirectory(prefix='jaka output rejection ') as work:
                result = subprocess.run(['cmake', '-S', str(DRIVER / 'test/sdk_selection'),
                    '-B', str(pathlib.Path(work) / 'build'),
                    '-D' + output_property + '=' + str(pathlib.Path(work) / 'elsewhere'), *extra],
                    capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('SDK adjacent library requires', result.stdout + result.stderr)

    def test_wrong_root(self):
        self.reject('JAKA SDK missing header', '-DJAKA_SDK_ROOT=/not/a/sdk')

    def test_unknown_version(self):
        self.reject('Unsupported JAKA_SDK_VERSION', '-DJAKA_SDK_VERSION=unverified')

    def test_unknown_or_unavailable_capability(self):
        self.reject('Unsupported JAKA SDK capability', '-DJAKA_SDK_REQUIRE_CAPABILITIES=magic')
        self.reject('JAKA SDK capability unavailable', '-DJAKA_SDK_VERSION=2.2.2-vendored', '-DJAKA_SDK_REQUIRE_CAPABILITIES=edg')

    def fixture(self, library):
        temporary = tempfile.TemporaryDirectory(prefix='jaka fixture ')
        root = pathlib.Path(temporary.name)
        branch = root / 'Linux/x86_64-linux-gnu/Linux/c&c++'
        branch.mkdir(parents=True)
        (branch / 'inc_of_c++').symlink_to(SDK / 'Linux/x86_64-linux-gnu/Linux/c&c++/inc_of_c++', target_is_directory=True)
        if library:
            dest = branch / 'x86_64-linux-gnu/shared'
            dest.mkdir(parents=True)
            (dest/'libjakaAPI.so').symlink_to(library)
        return temporary, root

    def test_missing_library(self):
        temporary, root = self.fixture(None)
        with temporary:
            self.reject('JAKA SDK missing library', '-DJAKA_SDK_ROOT='+str(root))

    def test_wrong_architecture(self):
        arm = SDK / 'Linux/x86_64-aarch64-linux-gnu/Linux/c&c++/aarch64-linux-gnu/shared/libjakaAPI.so'
        temporary, root = self.fixture(arm)
        with temporary:
            self.reject('JAKA SDK ELF architecture mismatch', '-DJAKA_SDK_ROOT='+str(root))

    def test_mixed_header_library_identity(self):
        temporary, root = self.fixture(DRIVER/'lib/libjakaAPI.so')
        with temporary:
            self.reject('JAKA SDK identity mismatch', '-DJAKA_SDK_ROOT='+str(root))

if __name__ == '__main__':
    unittest.main(verbosity=2)
