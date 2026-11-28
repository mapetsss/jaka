#!/usr/bin/env python3
"""Test-only linked-mode apparatus; importing this module imports no application.

Each invocation performs ONE four-scenario replay. Timing/allocation regions use
original builtin RLock and runtime methods. Observer hooks exist only in a third
fresh process and can never supply elapsed/allocation acceptance values.
"""
import _thread
import argparse
from contextlib import contextmanager, nullcontext
import gc
import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import threading
import time
from types import MethodType, SimpleNamespace

MODES = ('timing_unwrapped', 'allocations_unwrapped', 'observer_diagnostic')
_ORIGINAL_THREAD_START = threading.Thread.start
_TOOLS = None


def tools():
    global _TOOLS
    if _TOOLS is None:
        path = Path(__file__).resolve().parents[3]/'scripts/refactor/linked_contract.py'
        spec = importlib.util.spec_from_file_location('linked_apparatus_contract', path)
        _TOOLS = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(_TOOLS)
    return _TOOLS


def load_application():
    """Only the explicitly launched replay imports the frozen application."""
    global np, MujocoNode, ControlMode, MujocoRuntime, JOINT_NAMES
    global Duration, FollowJointTrajectory, JointTrajectoryPoint, model_module
    import numpy as np
    from massage_mujoco.ros_node import MujocoNode
    from massage_mujoco.runtime import ControlMode, MujocoRuntime
    from massage_mujoco.model import JOINT_NAMES
    from massage_mujoco import model as model_module
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint


class CountingLock:
    """Observer-only forwarding wrapper; retains the original native lock."""
    def __init__(self, lock):
        if type(lock) is not _thread.RLock:
            raise ValueError('Observer requires original builtin RLock')
        self.lock = lock
        self.acquisitions = 0
        self.all_thread_acquisitions = 0
        self.control_thread = threading.get_ident()
        self.by_thread = {}

    def __enter__(self):
        self.lock.acquire()
        ident = threading.get_ident()
        self.all_thread_acquisitions += 1
        self.by_thread[ident] = self.by_thread.get(ident, 0) + 1
        if ident == self.control_thread:
            self.acquisitions += 1
        return self

    def __exit__(self, *_):
        self.lock.release()


def values(value):
    return value.tolist() if hasattr(value, 'tolist') else list(value)


@contextmanager
def observe_region(node, runtime, collector):
    """Restore lock and native instance/start identities even when a tick fails."""
    lock = node._lock
    original_send = runtime.set_trajectory_target
    original_start = threading.Thread.start
    if 'set_trajectory_target' in vars(runtime):
        raise ValueError('Observer target identity has an instance override')
    counter = CountingLock(lock)
    collector.update(commands=[], stamps=[], starts=[], control_locks=0,
                     all_thread_locks=0, by_thread={})

    def record_send(positions, velocities, accelerations=None):
        collector['stamps'].append(time.monotonic_ns())
        collector['commands'].append({'positions': values(positions),
                                      'velocities': values(velocities),
                                      'accelerations': None if accelerations is None else values(accelerations)})
        return original_send(positions, velocities, accelerations)

    def counted_start(thread, *args, **kwargs):
        collector['starts'].append(id(thread))
        return original_start(thread, *args, **kwargs)

    node._lock = counter
    runtime.set_trajectory_target = record_send
    threading.Thread.start = counted_start
    try:
        yield
    finally:
        threading.Thread.start = original_start
        del runtime.set_trajectory_target
        node._lock = lock
        collector['control_locks'] = counter.acquisitions
        collector['all_thread_locks'] = counter.all_thread_acquisitions
        collector['by_thread'] = dict(counter.by_thread)


def identity_snapshot(node, runtime, runtime_class, original_start, lock=None):
    target = runtime.set_trajectory_target
    result = {
        'builtin_rlock': type(node._lock) is _thread.RLock,
        'same_lock_object': lock is None or node._lock is lock,
        'original_target_method': (getattr(target, '__self__', None) is runtime
                                   and getattr(target, '__func__', None) is runtime_class.set_trajectory_target
                                   and 'set_trajectory_target' not in vars(runtime)),
        'original_thread_start': threading.Thread.start is original_start is _ORIGINAL_THREAD_START,
        'no_profile_hook': sys.getprofile() is None,
        'no_trace_hook': sys.gettrace() is None,
    }
    if not all(result.values()):
        raise ValueError('Unwrapped identity assertion failed: '+repr(result))
    return result


def gc_state():
    return {'enabled': gc.isenabled(), 'thresholds': list(gc.get_threshold())}


def summarize_allocations(records, allocator_type, output, roles):
    """Keep all positive events/n_allocations; preserve the original origin scope."""
    names = tools().POSITIVE_ALLOCATORS
    positive = {getattr(allocator_type, name): name for name in names}
    summary = {'allocations': 0, 'all_allocation_events_in_region': 0,
               'allocation_types': {}, 'allocation_sources': {}, 'thread_roles': {},
               'thread_type_source_partitions': {}}
    saved = []
    for index, record in enumerate(records):
        if record.allocator not in positive:
            continue
        stack = record.stack_trace()
        role = next((name for name, tid in roles.items() if tid == record.tid), None)
        if role is None:
            role = 'worker' if any(f[0] in ('_execute_callback', 'execute') for f in stack) else 'other'
        kind = positive[record.allocator]
        strict = tools().production_origin(stack, __file__)
        count = record.n_allocations
        origin = (Path(stack[0][1]).name+':'+stack[0][0]) if stack else '<unresolved>'
        summary['all_allocation_events_in_region'] += count
        summary['thread_roles'][role] = summary['thread_roles'].get(role, 0)+count
        partition = str(record.tid)+'/'+role+'/'+kind+'/'+origin
        summary['thread_type_source_partitions'][partition] = summary['thread_type_source_partitions'].get(partition, 0)+count
        if strict:
            summary['allocations'] += count
            summary['allocation_types'][kind] = summary['allocation_types'].get(kind, 0)+count
            summary['allocation_sources'][origin] = summary['allocation_sources'].get(origin, 0)+count
        saved.append({'record_index': index, 'allocator': kind, 'size': record.size,
                      'n_allocations': count, 'tid': record.tid, 'thread_role': role,
                      'strict_origin': strict, 'python_stack': stack, 'apparatus_path': str(Path(__file__))})
    Path(output).write_text(json.dumps(saved, indent=2)+'\n')
    return summary


class Goal:
    def __init__(self, request):
        self.request = request
        self.is_cancel_requested = False
        self.status = None

    def publish_feedback(self, _): pass
    def abort(self): self.status = 'aborted'
    def succeed(self): self.status = 'succeeded'
    def canceled(self): self.status = 'canceled'


def proxy(runtime, mode):
    if mode not in MODES:
        raise ValueError('Unknown measurement mode')
    node = SimpleNamespace()
    for name in dir(MujocoNode):
        method = getattr(MujocoNode, name)
        if name.startswith('_') and not name.startswith('__') and callable(method):
            setattr(node, name, MethodType(method, node))
    node._runtime = runtime
    node._lock = threading.RLock()
    node._viewer = None
    node._viewer_lock = nullcontext
    node.get_parameter = lambda _: SimpleNamespace(value=False)
    node.get_logger = lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None)
    node._initialize_control_state()
    node._steps_per_update = 10
    node._goal_tolerance = 1e-12
    node._goal_time_tolerance = 0.1
    node._contact_monitor = SimpleNamespace(reset=lambda: None)
    node._sync_viewer = lambda: None
    node._publish_state = lambda *_, **__: None
    node._publish_control_mode = lambda: None
    node._publish_control_owner = lambda: None
    return node


def active(node):
    session = getattr(node, '_session', None)
    return session.active if session is not None else getattr(node, '_active', None)


def request(target, duration):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(JOINT_NAMES)
    sec = int(duration)
    goal.trajectory.points = [JointTrajectoryPoint(
        positions=list(map(float, target)),
        time_from_start=Duration(sec=sec, nanosec=round((duration-sec)*1e9)))]
    return goal


def state_boundary(runtime):
    state = runtime.state()
    return {'time': round(state.time, 12), 'position': state.position.round(12).tolist(),
            'target': state.target_position.round(12).tolist(),
            'velocity': state.target_velocity.round(12).tolist(),
            'feedforward': runtime.model.actuator_biasprm[runtime._actuator_ids,0].round(12).tolist()}


def relations(node, req, handle, worker=None, joined=False):
    current = active(node)
    return {'admitted_request_matches_handle': handle.request is req,
            'active_matches_admitted_when_present': (current is None or
                (current.goal_handle is handle and current.goal_handle.request is req)),
            'same_precreated_worker': worker is None or worker.ident is not None,
            'worker_joined': worker is None or (joined and not worker.is_alive()),
            'no_action_owner_after_join': (not joined or node._control_owner.value != 'FOLLOW_JOINT_TRAJECTORY')}


def method_identities(node, runtime):
    result = {}
    entries = {'advance': node._advance, 'runtime_step': runtime.step,
               'runtime_state': runtime.state, 'runtime_target': runtime.set_trajectory_target,
               'runtime_set_target': runtime.set_target}
    if hasattr(runtime, 'hold_current_position'):
        entries['runtime_hold'] = runtime.hold_current_position
    for name, method in entries.items():
        function = getattr(method, '__func__', method)
        module = sys.modules[function.__module__]
        path = Path(module.__file__).resolve()
        result[name] = {'module': function.__module__, 'function': function.__name__,
                        'source_path': str(path), 'source_sha256': tools().sha(path),
                        'code_sha256': tools().code_hash(function.__code__)}
    return result


def run(config, output, mode, expected):
    """One fixed replay. Branch selection and all observers stay outside loop."""
    memray = None
    if mode == 'allocations_unwrapped':
        import memray  # Missing applicable instrument fails closed before replay.
    runtime = MujocoRuntime(Path(__file__).parents[1]/'config/mujoco.yaml')
    provenance = tools().capture_loaded_provenance(expected, runtime, output, model_module)
    payload = ({'elapsed_ns': 0} if mode == 'timing_unwrapped' else
               {'allocations': 0, 'allocation_records': [], 'allocation_positive_records': [],
                'allocation_types': {}, 'allocation_sources': {}, 'allocation_thread_roles': {},
                'allocation_partitions': {}, 'all_allocation_events_in_region': 0}
               if mode == 'allocations_unwrapped' else
               {'threads': 0, 'locks': 0, 'all_thread_lock_acquisitions': 0,
                'worker_lock_acquisitions': 0, 'send_intervals_ns': [], 'send_timestamps_ns': {}, 'target_sequence': []})
    trace, identities, workers, session_metadata = [], [], [], []
    for case in config['scenarios']:
        runtime.reset(config['initial_positions'])
        node = proxy(runtime, mode)
        lock = node._lock
        identity_before = identity_snapshot(node, runtime, MujocoRuntime, _ORIGINAL_THREAD_START, lock)
        methods_before = method_identities(node, runtime)
        gc_before = gc_state()
        target = np.array(config['initial_positions'])+np.array(case['offset'])
        req = request(target, config['duration'])
        if node._goal_callback(req).name != 'ACCEPT':
            raise ValueError('Declared scenario admission failed')
        handle = Goal(req)
        before = state_boundary(runtime)
        if case['name'] == 'reserved_interrupt':
            node._set_control_mode(ControlMode.HOLD, None, SimpleNamespace())
            result = node._execute_callback(handle)
            after = {'target': runtime.target_positions().round(12).tolist(),
                     'velocity': runtime.state().target_velocity.tolist()}
            trace.append({'name':case['name'], 'before':before, 'after_loop':after,
                          'after_join':after, 'status':handle.status, 'error_code':result.error_code,
                          'reason':result.error_string,
                          'relations':relations(node, req, handle, joined=True)})
            identity_after = identity_snapshot(node, runtime, MujocoRuntime, _ORIGINAL_THREAD_START, lock)
            identities.append({'scenario':case['name'], 'before':identity_before, 'after':identity_after,
                               'gc_before':gc_before, 'gc_after':gc_state(), 'gc_collections':0,
                               'methods_before':methods_before, 'methods_after':method_identities(node,runtime)})
            continue
        results, failures = [], []
        def execute():
            try:
                results.append(node._execute_callback(handle))
            except BaseException as exc:
                failures.append(repr(exc))
        worker = threading.Thread(target=execute)
        worker.start()
        worker_identity = worker.ident
        try:
            deadline = time.monotonic()+2
            while active(node) is None:
                if failures or time.monotonic()>deadline:
                    raise RuntimeError('Execute did not begin: '+repr(failures))
                time.sleep(.001)
            if active(node).goal_handle is not handle:
                raise ValueError('Active Goal identity mismatch')
            gc.collect(2)
            before = state_boundary(runtime)
            raw = output.with_suffix('.'+case['name']+'.memray')
            collector = {}
            if mode == 'timing_unwrapped':
                started = time.monotonic_ns()
                for _ in range(case['ticks']):
                    node._advance()
                payload['elapsed_ns'] += time.monotonic_ns()-started
            elif mode == 'allocations_unwrapped':
                with memray.Tracker(str(raw), trace_python_allocators=True):
                    for _ in range(case['ticks']):
                        node._advance()
            else:
                with observe_region(node, runtime, collector):
                    for _ in range(case['ticks']):
                        node._advance()
            after_loop = state_boundary(runtime)
            # Scheduling-dependent cleanup observations are metadata, not an
            # equality assertion or permission to omit external state/result.
            session = getattr(node, '_session', None)
            session_metadata.append({'scenario':case['name'], 'active_after_loop':active(node) is not None,
                                     'phase':None if session is None else session.phase.name})
            identity_after = identity_snapshot(node, runtime, MujocoRuntime, _ORIGINAL_THREAD_START, lock)
            identities.append({'scenario':case['name'], 'before':identity_before, 'after':identity_after,
                               'gc_before':gc_before, 'gc_after':gc_state(), 'gc_collections':1,
                               'methods_before':methods_before, 'methods_after':method_identities(node,runtime)})
            if case['name'] == 'interrupt':
                node._set_control_mode(ControlMode.HOLD, None, SimpleNamespace())
            worker.join(2)
            if worker.is_alive() or worker.ident != worker_identity or failures or len(results)!=1:
                raise RuntimeError('Worker completion/identity unconfirmed: '+repr(failures))
            result = results[0]
            trace.append({'name':case['name'], 'before':before, 'after_loop':after_loop,
                          'after_join':state_boundary(runtime), 'status':handle.status,
                          'error_code':result.error_code,'reason':result.error_string,
                          'relations':relations(node,req,handle,worker,joined=True)})
            workers.append({'scenario':case['name'],'start_outside_region':True,
                            'same_worker':worker.ident == worker_identity,'joined':not worker.is_alive(),
                            'ident':worker_identity, 'native_id':worker.native_id})
            if mode == 'observer_diagnostic':
                payload['send_timestamps_ns'][case['name']] = collector['stamps']
                payload['threads'] += len(collector['starts'])
                payload['locks'] += collector['control_locks']
                payload['all_thread_lock_acquisitions'] += collector['all_thread_locks']
                payload['worker_lock_acquisitions'] += collector['by_thread'].get(worker_identity,0)
                payload['send_intervals_ns'].extend(b-a for a,b in zip(collector['stamps'],collector['stamps'][1:]))
                payload['target_sequence'].extend(dict(command,scenario=case['name'],sequence=i)
                                                  for i,command in enumerate(collector['commands']))
            elif mode == 'allocations_unwrapped':
                reader = memray.FileReader(str(raw))
                positive_path = output.with_suffix('.'+case['name']+'.positive.json')
                summary = summarize_allocations(reader.get_allocation_records(),memray.AllocatorType,
                                                positive_path,{'control':reader.metadata.main_thread_id})
                payload['allocations'] += summary['allocations']
                payload['all_allocation_events_in_region'] += summary['all_allocation_events_in_region']
                for dest, src in [('allocation_types','allocation_types'),('allocation_sources','allocation_sources'),
                                  ('allocation_thread_roles','thread_roles'),('allocation_partitions','thread_type_source_partitions')]:
                    for key,count in summary[src].items():
                        payload[dest][key]=payload[dest].get(key,0)+count
                payload['allocation_records'].append({'path':str(raw),'sha256':tools().sha(raw)})
                payload['allocation_positive_records'].append({'path':str(positive_path),'sha256':tools().sha(positive_path)})
        finally:
            if worker.is_alive():
                handle.is_cancel_requested = True
                worker.join(2)
            if worker.is_alive():
                raise RuntimeError('Failed replay retains its own worker; no retry')
    provenance.update(identities=identities, workers=workers)
    tools().validate_identity_evidence(provenance, expected)
    tools().verify_loaded_provenance(provenance, expected, output.parent)
    return {'payload':payload,'trace':trace,'provenance':provenance,
            'metadata':{'session_cleanup_observations':session_metadata}}


def run_mode(args):
    contract = tools()
    expected = contract.child_expected_context(args.context,args.side,args.pair,args.mode,
                                              args.input,args.output,Path(__file__))
    config = json.loads(args.input.read_text())
    if [(s['name'],s['ticks']) for s in config['scenarios']] != list(contract.SCENARIO_TICKS):
        raise ValueError('Fixed scenario/tick contract differs')
    load_application()
    result = run(config,args.output,args.mode,expected)
    result.update(schema_version=2,apparatus_version=contract.APPARATUS_VERSION,mode=args.mode,
                  link=expected['link'],sdk_calls=None,
                  not_applicable={'sdk_calls':expected['sdk_reason']})
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case',required=True,choices=['mujoco_session'])
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--mode',required=True,choices=MODES)
    parser.add_argument('--context',type=Path,required=True)
    parser.add_argument('--side',required=True,choices=['baseline','candidate'])
    parser.add_argument('--pair',type=int,required=True)
    args=parser.parse_args(argv)
    if args.output.exists():
        raise ValueError('Refusing to replace a mode artifact')
    result=run_mode(args)
    args.output.write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    main()
