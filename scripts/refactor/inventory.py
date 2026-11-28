#!/usr/bin/env python3
"""Initial per-file inventory; classification never substitutes for B1 review."""
import argparse
import hashlib
import json
import os
from pathlib import Path

EXCLUDED_DIRS = {'.git', '.agents', '.superpowers', '.venv', '.native', '__pycache__', '.pytest_cache', 'build', 'install', 'log'}
VENDOR_HEADERS = {'JAKAZuRobot.h', 'jktypes.h', 'jkerr.h'}


def collect(root):
    root = Path(root).resolve()
    rows = []
    for directory, dirs, files in os.walk(root, followlinks=False):
        dirs[:] = sorted(d for d in dirs if d not in EXCLUDED_DIRS)
        for name in sorted(files):
            path = Path(directory) / name
            rel = path.relative_to(root)
            parts = rel.parts
            vendor = ('Eigen' in parts or (name in VENDOR_HEADERS and 'jaka_driver' in parts) or
                      rel.as_posix() == 'src/jaka_driver/lib/libjakaAPI.so')
            model = any(p in parts for p in ('meshes', 'urdf'))
            symlink = path.is_symlink()
            excluded = vendor or model or symlink
            reason = ('Symlink retained without following target' if symlink else
                      'Third-party implementation retained' if vendor else
                      'Model asset/numerical geometry retained' if model else
                      'Await explicit per-file responsibility and disposition review')
            rows.append({'path': rel.as_posix(), 'owner': parts[1] if parts[0] == 'src' and len(parts) > 1 else parts[0],
                         'sha256': None if symlink else hashlib.sha256(path.read_bytes()).hexdigest(),
                         'responsibility': None, 'disposition': 'excluded' if excluded else 'unreviewed',
                         'reason': reason, 'task': 'B1', 'verification': 'SHA recorded; semantic review pending',
                         'symlink_target': os.readlink(path) if symlink else None})
    return sorted(rows, key=lambda row: row['path'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if not args.root.is_dir():
        parser.error('root must be an existing directory')
    result = {'root': str(args.root.resolve()), 'status': 'initial_unreviewed', 'files': collect(args.root)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
