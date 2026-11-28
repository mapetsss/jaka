#!/usr/bin/env python3
"""Inspect ELF metadata before running tests. Never execute the production driver."""
from pathlib import Path
import subprocess
import sys


def audit_binary(path):
    path=Path(path)
    if not path.is_file():
        raise RuntimeError('Test binary missing: '+str(path))
    metadata=subprocess.check_output(['readelf','-d',str(path)],text=True)
    if any(name in metadata for name in ('libjakaAPI','libjaka_api')):
        raise RuntimeError('Refusing executable linked to vendor SDK: '+str(path))


if __name__=='__main__':
    root=Path(__file__).resolve().parents[1]
    paths=sorted((root/'build-real').glob('*/*_test'))
    if not paths:raise SystemExit('No built real-only tests found')
    for path in paths:audit_binary(path)
    print(f'ELF metadata audited: {len(paths)} test executables, no vendor SDK linkage')
