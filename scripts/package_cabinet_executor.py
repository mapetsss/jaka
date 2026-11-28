#!/usr/bin/env python3
"""Build an AddOn archive from project-local outputs; never upload or run it."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import tarfile
import yaml

ROOT = Path(__file__).resolve().parents[1]


def inside(value):
    path = Path(value).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError(f'path must remain inside this project: {path}')
    return path


def package(build, configuration, output, runtime_directory=None):
    build, configuration, output = map(inside, (build, configuration, output))
    profiles = yaml.safe_load(configuration.read_text())['profiles']
    output.mkdir(parents=True, exist_ok=True)
    app = output / 'JakaMassageExecutor'
    app.mkdir(exist_ok=True)
    for name in ('jaka_cabinet_executor', 'libjakaAPI.so'):
        shutil.copy2(build/name, app/name)
    if runtime_directory is None:
        dependencies = subprocess.check_output(['ldd', str(build/'jaka_cabinet_executor')], text=True)
        for line in dependencies.splitlines():
            if 'libjsoncpp.so' in line and '=>' in line:
                library = Path(line.split('=>', 1)[1].strip().split()[0])
                shutil.copy2(library.resolve(), app/library.name)
    else:
        # Cross-built candidates must not accidentally package the host JSON/C++ libraries.
        runtime_directory = inside(runtime_directory)
        for name in ('libjsoncpp.so.25', 'libstdc++.so.6', 'libgcc_s.so.1'):
            shutil.copy2(inside(runtime_directory/name), app/name)
    (app/'runtime-requirements.txt').write_text(subprocess.check_output(
        ['readelf', '--version-info', str(build/'jaka_cabinet_executor')], text=True))
    (app/'profiles.json').write_text(json.dumps(profiles, indent=2, allow_nan=False) + '\n')
    shutil.copy2(ROOT/'src/jaka_driver/cabinet/addon_start.py', app/'addon_start.py')
    shutil.copy2(ROOT/'src/jaka_driver/cabinet/config.ini', app/(app.name + '_config.ini'))
    # Remove the old output name when reusing an existing staging directory.
    (app/'config.ini').unlink(missing_ok=True)
    shutil.copy2(build/'selected_sdk/identity.txt', app/'sdk-identity.txt')
    shutil.copy2(ROOT/'src/jaka_driver/cabinet/README.md', app/'README.md')
    (app/'logs').mkdir(exist_ok=True)
    archive = output / 'JakaMassageExecutor.tar.gz'
    with tarfile.open(archive, 'w:gz') as stream:
        stream.add(app, arcname=app.name)
    return archive


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', default=str(ROOT/'build-cabinet-standalone'))
    parser.add_argument('--config', default=str(ROOT/'src/massage_bringup/config/cabinet_execution.yaml'))
    parser.add_argument('--output', default=str(ROOT/'build-cabinet-evidence/package'))
    parser.add_argument('--runtime-directory', help='project-local cross-built JSON/C++ runtime directory')
    args = parser.parse_args()
    print(package(args.build, args.config, args.output, args.runtime_directory))
