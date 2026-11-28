#!/usr/bin/env python3
"""Attach immutable vendor hashes to compiler-produced layout evidence; no vendor loading."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import motion_layout

BASE = Path(__file__).resolve().parent
ROOT = BASE.parents[1]
build = Path(sys.argv[1]).resolve()
identity = json.loads(subprocess.check_output([str(build / 'layout_probe')], text=True))
assert identity['layout_id'] == motion_layout.layout_id()
assert identity['sizeof'] == motion_layout.SIZE and identity['alignof'] == motion_layout.ALIGNMENT
assert [f['offset'] for f in identity['fields']] == motion_layout.OFFSETS
assert [f['name'] for f in identity['fields']] == motion_layout.NAMES
assert [f['type'] for f in identity['fields']] == ['BOOL:int32' if i in motion_layout.BOOL_FIELDS else 'int32' for i in range(11)]
paths = [ROOT / 'src/jaka_driver/include/jaka_driver' / name for name in ['JAKAZuRobot.h', 'jktypes.h', 'jkerr.h']]
paths += [ROOT / 'src/jaka_driver/lib/libjakaAPI.so', build / 'libjaka_monitor.so']
paths += [BASE / name for name in ['monitor.cpp', 'wrappers.inc', 'layout.hpp', 'motion_layout.hpp']]
compiler = ROOT / '.native/cabinet-gcc12/x-tools/x86_64-centos7-linux-gnu/bin/x86_64-centos7-linux-gnu-g++'
identity.update(record_format=2, payload_offset=136, payload_capacity=48,
                sdk_label='2.2.2-vendored', abi='x86_64 little endian Linux GCC SysV',
                compiler=dict(path=str(compiler.relative_to(ROOT)),
                              version=subprocess.check_output([str(compiler), '-dumpfullversion'], text=True).strip(),
                              target=subprocess.check_output([str(compiler), '-dumpmachine'], text=True).strip(),
                              standard='c++17', optimization='-O2'),
                projected_scalar_indices=list(range(7)),
                files={str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})
(build / 'motion-build-identity.json').write_text(json.dumps(identity, indent=2) + '\n')
print('MotionStatus layout verified:', identity['sizeof'], 'bytes, layout_id', identity['layout_id'])
