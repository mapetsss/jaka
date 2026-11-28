#!/usr/bin/env python3
"""Read-only ELF audit: never uses ldd, dlopen, SDK login or executor startup."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
EXECUTOR = ROOT / 'build-cabinet-sdk222-217/jaka_cabinet_executor'
SDK = ROOT / 'src/jaka_driver/lib/libjakaAPI.so'
BUILD = Path(os.environ.get('JAKA_MONITOR_BUILD', str(BASE / 'build/v2')))
SYMBOLS = re.findall(r'"([^"]+)"', (BASE / 'symbols.inc').read_text())


def command(*args):
    return subprocess.check_output(list(args), text=True, env=dict(os.environ, LC_ALL='C'))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


assert digest(SDK) == '997f59139c9eff3c713825894e5e5ac171913fa7e3c72acd2457acbbf4342215'
identity = json.loads((BUILD / 'motion-build-identity.json').read_text())
assert identity['record_format'] == 2 and identity['byte_order'] == 'little'
for name, expected in identity['files'].items():
    assert digest(ROOT / name) == expected, 'stale build identity: ' + name
relocations = command('objdump', '-R', str(EXECUTOR))
exports = command('readelf', '-Ws', str(SDK))
monitor = command('readelf', '-Ws', str(BUILD / 'libjaka_monitor.so'))
for symbol in SYMBOLS:
    assert re.search(r'R_X86_64_JUMP_SLOT\s+' + re.escape(symbol) + r'\s', relocations)
    for table in [exports, monitor]:
        assert any(line.split() and symbol == line.split()[-1] and 'GLOBAL DEFAULT' in line and ' UND ' not in line for line in table.splitlines())
assert 'SYMBOLIC' not in command('readelf', '-d', str(SDK))
assert '[$ORIGIN]' in command('readelf', '-d', str(EXECUTOR))
# Freeze header pairing, do not silently substitute another include tree.
expected_headers = ['ea71bc33e103f466d30fbfe933ee3c349214932f69452cbe772f2dc40048d232', '17144623ee6d5c160a947825c067c62c5c27a2966401892cb4ba6df245cf7fce', 'f10711a365e28dd9f9fa37a5d905139f9f98e791c5d3288125db3a7acf1e844b']
for name, expected in zip(['JAKAZuRobot.h', 'jktypes.h', 'jkerr.h'], expected_headers):
    original = ROOT / 'src/jaka_driver/include/jaka_driver' / name
    assert digest(original) == expected
    forwarded = ROOT / 'build-cabinet-sdk222-217/selected_sdk/include/jaka_driver' / name
    assert forwarded.read_text() == '#pragma once\n#include "' + str(original) + '"\n'
paths = [EXECUTOR, SDK, BUILD / 'libjaka_monitor.so', BUILD / 'collector', BUILD / 'probe', BUILD / 'libfake.so', BUILD / 'layout_probe', ROOT / '.native/cabinet-runtime217/libstdc++.so.6', ROOT / '.native/cabinet-runtime217/libgcc_s.so.1', ROOT / '.native/cabinet-runtime217/libjsoncpp.so.25']
report = {'static_binding_checks': '14 JUMP_SLOT + global/default provider and interposer; header hashes paired; no DT_SYMBOLIC; executor $ORIGIN', 'runtime_binding_limit': 'Not a guarantee for changed ELF, LD_AUDIT, alternate preloads, secure-execution, dlmopen/DEEPBIND, or installed process. Only fake loader bindings tested this round.', 'files': {}}
for path in paths:
    header = command('readelf', '-h', str(path))
    assert 'X86-64' in header
    versions = command('readelf', '--version-info', str(path))
    # Only needed versions, not provider definitions.
    needed = versions.split('Version needs section')[-1] if 'Version needs section' in versions else ''
    requirements = sorted(set(re.findall(r'Name: ([A-Z][A-Z0-9_.]+)', needed)))
    for requirement in requirements:
        if requirement.startswith('GLIBC_'):
            assert tuple(map(int, requirement[6:].split('.'))) <= (2, 24)
    report['files'][str(path.relative_to(ROOT))] = {'sha256': digest(path), 'needed_versions': requirements, 'dynamic': command('readelf', '-d', str(path))}
providers = {
    'GLIBCXX_': ROOT / '.native/cabinet-runtime217/libstdc++.so.6',
    'CXXABI_': ROOT / '.native/cabinet-runtime217/libstdc++.so.6',
    'GCC_': ROOT / '.native/cabinet-runtime217/libgcc_s.so.1'}
for prefix, provider in providers.items():
    definitions = command('readelf', '--version-info', str(provider)).split('Version needs section')[0]
    supplied = set(re.findall(r'Name: ([A-Z][A-Z0-9_.]+)', definitions))
    for details in report['files'].values():
        assert {v for v in details['needed_versions'] if v.startswith(prefix)} <= supplied
report['bundled_cxx_runtime_requirements'] = 'all required GLIBCXX/CXXABI/GCC versions supplied by existing runtime217; Debian9 default libstdc++ alone is insufficient for executor'
(BUILD / 'elf-audit.json').write_text(json.dumps(report, indent=2))
print(report['static_binding_checks'])
