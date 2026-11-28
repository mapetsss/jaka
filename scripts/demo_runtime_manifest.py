"""Bind the dedicated build to its source, configuration and SDK binary."""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

EXTENSIONS = {'.cpp', '.hpp', '.h', '.py', '.sh', '.bash', '.yaml', '.yml', '.xml',
              '.xacro', '.srdf', '.urdf', '.txt', '.action', '.msg', '.srv', '.stl', '.json'}


def source_hashes(workspace):
    return {str(p.relative_to(workspace)): hashlib.sha256(p.read_bytes()).hexdigest()
            for root in ('src', 'scripts') for p in sorted((workspace/root).rglob('*'))
            if p.is_file() and p.suffix in EXTENSIONS}


PACKAGES = ('massage_msgs', 'massage_motion', 'massage_jaka', 'massage_task',
            'massage_task_client', 'jaka_driver', 'massage_bringup',
            'massage_description', 'jaka_s5_moveit_config', 'massage_mujoco')


def runtime_hashes(workspace):
    from ament_index_python.packages import get_package_prefix
    paths = []
    install = workspace/'.native/free-space-demo-install'
    for package in PACKAGES:
        prefix = Path(get_package_prefix(package)).resolve()
        if prefix != (install/package).resolve():
            raise RuntimeError(f'{package} loaded from {prefix}, expected dedicated build {install/package}')
        # Hash actual executables, project libraries, generated type support,
        # Python consumers, and installed launch/config used at runtime.
        for root in (prefix/'lib', prefix/'share'/package):
            for path in sorted(root.rglob('*')):
                if path.is_file() and (path.read_bytes()[:4] == b'\x7fELF' or
                    path.suffix in ('.py', '.yaml', '.xacro', '.srdf', '.urdf', '.stl', '.json')):
                    paths.append(path)
    driver = install/'jaka_driver/lib/jaka_driver/jaka_driver'
    output = subprocess.check_output(['ldd', str(driver)], text=True)
    sdk = [line.split('=>', 1)[1].strip().split()[0] for line in output.splitlines()
           if 'libjakaAPI.so =>' in line]
    if len(sdk) != 1 or not Path(sdk[0]).is_file():
        raise RuntimeError('cannot resolve actual JAKA SDK binary')
    paths.append(Path(sdk[0]))
    # Project dynamic libraries may not resolve back into the old install.
    for exe in (driver, install/'massage_task/lib/massage_task/technique_task_real_node',
                install/'massage_task_client/lib/massage_task_client/manual_task_client'):
        linkage = subprocess.check_output(['ldd', str(exe)], text=True)
        for line in linkage.splitlines():
            if 'not found' in line:
                raise RuntimeError(f'unresolved runtime dependency of {exe}: {line}')
            if '=> /' in line and ('libmassage_' in line or 'libjaka_driver' in line):
                resolved = Path(line.split('=>', 1)[1].strip().split()[0]).resolve()
                if not resolved.is_relative_to(install.resolve()):
                    raise RuntimeError(f'old project library loaded: {resolved}')
                paths.append(resolved)
    return {str(p.resolve()): hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}


def verify(workspace):
    path = workspace/'.native/free-space-demo-manifest.json'
    stored = json.loads(path.read_text())
    if stored.get('schema') != 2 or stored.get('build', {}).get('returncode') != 0:
        raise RuntimeError('manifest lacks successful closure build receipt; rebuild')
    current = dict(sources=source_hashes(workspace), binaries=runtime_hashes(workspace))
    if any(stored.get(k) != v for k, v in current.items()):
        raise RuntimeError('source/installed runtime/SDK differs from successful build; run scripts/build-free-space-demo.sh')
    return stored


def build(workspace, incremental=False):
    import datetime
    import shutil
    path = workspace/'.native/free-space-demo-manifest.json'
    if incremental:
        # A follow-up still builds the complete closure. Retain CMake caches only
        # when every artifact from its previous successful receipt is intact.
        previous = json.loads(path.read_text())
        if (previous.get('schema') != 2 or previous.get('build', {}).get('returncode') != 0 or
                any(not Path(p).is_file() or hashlib.sha256(Path(p).read_bytes()).hexdigest() != sha
                    for p, sha in previous['binaries'].items())):
            raise RuntimeError('incremental closure requires intact prior successful build artifacts')
    if path.exists():
        path.replace(path.with_suffix('.previous.json'))
    before = source_hashes(workspace)
    command = [sys.executable, shutil.which('colcon'), '--log-base', '.native/free-space-demo-log',
               'build', '--build-base', '.native/free-space-demo-build',
               '--install-base', '.native/free-space-demo-install',
               '--executor', 'sequential', '--parallel-workers', '1',
               '--packages-up-to', 'massage_bringup', 'massage_task_client',
               '--event-handlers', 'console_cohesion+']
    if not incremental:
        command.append('--cmake-clean-cache')
    started = datetime.datetime.now(datetime.timezone.utc).isoformat()
    subprocess.run(command, cwd=workspace, check=True)
    if source_hashes(workspace) != before:
        raise RuntimeError('sources changed during build; no valid manifest written')
    # Resolve runtime paths in the newly built environment, not the parent's underlay.
    import shlex
    payload = workspace/'.native/free-space-demo-binaries.json'
    child_code = ('import sys,json; from pathlib import Path; '
                  'sys.path.insert(0,"scripts"); from demo_runtime_manifest import runtime_hashes; '
                  'Path(".native/free-space-demo-binaries.json").write_text(json.dumps(runtime_hashes(Path.cwd())))')
    subprocess.run(['bash', '-c', 'source .native/free-space-demo-install/setup.bash\n' +
                    shlex.quote(sys.executable) + ' -c ' + shlex.quote(child_code)], cwd=workspace, check=True)
    receipt = dict(schema=2, sources=before, binaries=json.loads(payload.read_text()),
                   build=dict(command=command, started_at=started, returncode=0,
                              completed_at=datetime.datetime.now(datetime.timezone.utc).isoformat()))
    temp = path.with_suffix('.tmp')
    with temp.open('w') as stream:
        json.dump(receipt, stream, indent=2)
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(path)


if __name__ == '__main__':
    workspace = Path(__file__).resolve().parents[1]
    if sys.argv[1:] in (['build'], ['build', '--incremental']):
        build(workspace, incremental='--incremental' in sys.argv[1:])
    elif sys.argv[1:] in ([], ['verify']):
        verify(workspace)
    else:
        raise SystemExit('manifest write is retired: only a successful closure build can create it')
