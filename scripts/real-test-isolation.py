#!/usr/bin/env python3
"""Reserve a local unused ROS domain for SDK-free tests; no simulation imports."""
import fcntl
import os
from pathlib import Path
import subprocess
import sys
import tempfile

_reservation = None


def prepare_test_domain():
    global _reservation
    used = {0, 66}
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():
            continue
        command=''
        try:
            command=(directory/'cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
            raw=(directory/'environ').read_bytes()
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError:
            if any(name in command for name in ('jaka_driver','move_group','component_container','rviz2','ros2 ')):
                raise RuntimeError('Cannot determine domain of ROS process '+directory.name)
            continue
        environment=dict(item.split(b'=',1) for item in raw.split(b'\0') if b'=' in item)
        if b'ROS_DOMAIN_ID' in environment:
            try: used.add(int(environment[b'ROS_DOMAIN_ID']))
            except ValueError: raise RuntimeError('ROS process has an unknown domain')
    ports=set()
    for file in ('/proc/net/udp','/proc/net/udp6'):
        for line in Path(file).read_text().splitlines()[1:]:
            ports.add(int(line.split()[1].rsplit(':',1)[1],16))
    for domain in range(1,102):
        if domain in used or any(7400+250*domain <= p < 7400+250*(domain+1) for p in ports):
            continue
        lock_path=Path(tempfile.gettempdir())/f'zomassage-real-test-{os.getuid()}-{domain}.lock'
        lock=open(lock_path,'a')
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            lock.close();continue
        _reservation=lock
        os.environ.update(ROS_DOMAIN_ID=str(domain),JAKA_TEST_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1')
        for name in ('CYCLONEDDS_URI','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE','ROS_DISCOVERY_SERVER'):
            os.environ.pop(name,None)
        return domain
    raise RuntimeError('No independently available local test domain')


if __name__=='__main__':
    if len(sys.argv)<2: raise SystemExit('test command required')
    print(f'Real-only test domain={prepare_test_domain()}, localhost_only=1',flush=True)
    raise SystemExit(subprocess.run(sys.argv[1:],check=False).returncode)
