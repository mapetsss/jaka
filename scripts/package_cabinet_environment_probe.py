#!/usr/bin/env python3
"""Package a read-only environment probe; never upload or start it."""
from pathlib import Path
import tarfile
import shutil

ROOT = Path(__file__).resolve().parents[1]
NAME = 'JakaMassageEnvironment'


def package():
    output = ROOT / 'build-cabinet-evidence/environment-probe'
    app = output / NAME
    app.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ROOT / 'scripts/cabinet_environment_probe.py', app / 'probe.py')
    (app / (NAME + '_config.ini')).write_text(
        '[AddOnInfo]\nconvention = 2.0\nname = ' + NAME + '\n'
        'description = Read-only runtime information\nversion = 1.0.0\n'
        'languageType = python\nservice = probe.py\nserviceenabled = 0\n'
        'type = 2\nportal = 10008\n')
    archive = output / (NAME + '.tar.gz')
    with tarfile.open(archive, 'w:gz') as stream:
        stream.add(app, arcname=NAME)
    return archive


if __name__ == '__main__':
    print(package())
