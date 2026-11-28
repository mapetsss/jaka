"""OS-only, limited communication metadata. No ROS init, sockets or SDK calls."""
import hashlib
import os
from pathlib import Path
import re
import subprocess

from demo_run_record import process_identity

ENV_KEYS = ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION',
    'ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
    'CYCLONEDDS_URI', 'RMW_FASTRTPS_USE_QOS_FROM_XML', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
    'ROS_STATIC_PEERS', 'ROS_SECURITY_ENABLE', 'ROS_SECURITY_STRATEGY', 'ROS_SECURITY_ENCLAVE')
CONFIG_KEYS = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def process_evidence(pid):
    p=Path('/proc')/str(pid)
    identity=process_identity(pid)
    if identity is None:raise RuntimeError('process missing')
    raw=dict(v.split(b'=',1) for v in (p/'environ').read_bytes().split(b'\0') if b'=' in v)
    # Never persist the full environment or security credentials.
    env={k:raw.get(k.encode(),b'').decode(errors='replace') or None for k in ENV_KEYS}
    configs=[]
    for key in CONFIG_KEYS:
        value=env[key]
        if not value:continue
        if value.lstrip().startswith('<'):
            configs.append(dict(key=key,reference_kind='inline_XML',sha256=hashlib.sha256(value.encode()).hexdigest()))
            env[key]='<inline_XML_content_redacted>'
            continue
        path=Path(value[7:] if value.startswith('file://') else value)
        resolved=p/'root'/str(path).lstrip('/') if path.is_absolute() else p/'cwd'/path
        try:
            configs.append(dict(key=key,reference=value,resolved=str(resolved.resolve(strict=True)),sha256=sha(resolved)))
        except (OSError,ValueError) as error:
            configs.append(dict(key=key,reference=value,resolved=None,sha256=None,error=str(error)))
    for name in ('DEFAULT_FASTDDS_PROFILES.xml','DEFAULT_FASTRTPS_PROFILES.xml'):
        f=p/'cwd'/name
        if f.is_file():configs.append(dict(key='default_cwd_candidate_not_proof_loaded',reference=name,sha256=sha(f)))
    mappings={}
    for line in (p/'maps').read_text().splitlines():
        parts=line.split()
        if len(parts)<6:continue
        path=parts[-1]
        if not any(t in Path(path).name for t in ('librmw_', 'libjakaAPI', 'libfastrtps', 'libfastcdr', 'libddsc', 'rosidl_typesupport')):continue
        mapped=p/'root'/path.lstrip('/')
        try:mappings[path]=sha(mapped)
        except OSError:mappings[path]=None
    socket_inodes=set()
    for fd in (p/'fd').iterdir():
        try:
            target=os.readlink(fd)
            if target.startswith('socket:['):socket_inodes.add(target[8:-1])
        except OSError:continue
    sockets=[]
    for name in ('tcp','tcp6','udp','udp6'):
        try:
            for line in (p/'net'/name).read_text().splitlines()[1:]:
                fields=line.split()
                if len(fields)>9 and fields[9] in socket_inodes:
                    sockets.append(dict(table=name,local_hex=fields[1],remote_hex=fields[2],
                        kernel_state_hex=fields[3],inode=fields[9]))
        except OSError:pass
    same_ns=os.readlink(p/'ns/net')==os.readlink('/proc/self/ns/net')
    route=dict(status='unavailable',reason='different network namespace')
    if same_ns:
        r=subprocess.run(['ip','-json','route','get','192.0.2.10'],capture_output=True,text=True,timeout=2)
        import json
        try:
            routes=json.loads(r.stdout) if r.returncode==0 else []
            route=dict(status='available' if routes else 'unavailable',routes=routes,error=r.stderr)
            dev=routes[0].get('dev') if routes else None
            if dev:
                a=subprocess.run(['ip','-json','address','show','dev',dev],capture_output=True,text=True,timeout=2)
                route['selected_interface']=json.loads(a.stdout) if a.returncode==0 else None
        except ValueError:route=dict(status='unavailable',reason='ip JSON unavailable')
    shared=[]
    for f in sorted(Path('/dev/shm').iterdir()):
        if not re.match(r'(fastrtps|fastdds)',f.name):continue
        s=f.stat();shared.append(dict(name=f.name,size=s.st_size,mode=s.st_mode&0o777,mtime_ns=s.st_mtime_ns,
            attribution='DDS-style name only; not proof owned by this process'))
        if len(shared)>=32:break
    final=process_identity(pid)
    if not final or final['start_ticks']!=identity['start_ticks']:raise RuntimeError('process identity changed during read')
    return dict(identity=identity,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
        executable=os.readlink(p/'exe'),ELF_sha256=sha(p/'exe'),cwd=os.readlink(p/'cwd'),
        net_namespace=os.readlink(p/'ns/net'),mount_namespace=os.readlink(p/'ns/mnt'),
        environment=env,config_references=configs,mapped_libraries=mappings,
        actual_RMW_evidence=dict(kind='mapped_libraries_not_environment_default',
            libraries=[x for x in mappings if Path(x).name.startswith('librmw_')]),
        owned_socket_metadata=sockets,route=route,shared_memory_metadata=shared,
        ROS_or_SDK_calls=0,network_connections_created=0)


def verify_driver(expected):
    """Bind the actual process, executable, mapped SDK and relevant env, no writes."""
    current=process_evidence(expected['identity']['pid'])
    for key in ('boot_id','ELF_sha256','net_namespace','mount_namespace','environment','config_references'):
        if current[key]!=expected[key]:raise RuntimeError('driver identity/config changed: '+key)
    if current['identity']['start_ticks']!=expected['identity']['start_ticks']:
        raise RuntimeError('driver PID reused')
    sdk=lambda d:{k:v for k,v in d['mapped_libraries'].items() if 'libjakaAPI' in k}
    if sdk(current)!=sdk(expected) or not sdk(current):raise RuntimeError('driver SDK mapping changed')
    return current
