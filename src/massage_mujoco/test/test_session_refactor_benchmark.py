"""Mocked apparatus units only: never import a project runtime or run physics."""
import importlib.util
import json
from pathlib import Path
import sys
import threading
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).resolve().parents[3]


def adapter(monkeypatch):
    # Also permits the pre-refactor adapter's top-level imports for RED without
    # importing any genuine runtime, ROS library or NumPy/MuJoCo dependency.
    stubs = {
        'numpy': {},
        'massage_mujoco': {'__path__': []},
        'massage_mujoco.ros_node': {'MujocoNode': type('FakeNode', (), {})},
        'massage_mujoco.runtime': {'ControlMode': object, 'MujocoRuntime': type('FakeRuntime', (), {})},
        'massage_mujoco.model': {'JOINT_NAMES': ['j'+str(i) for i in range(6)]},
        'builtin_interfaces': {'__path__': []}, 'builtin_interfaces.msg': {'Duration': object},
        'control_msgs': {'__path__': []}, 'control_msgs.action': {'FollowJointTrajectory': object},
        'trajectory_msgs': {'__path__': []}, 'trajectory_msgs.msg': {'JointTrajectoryPoint': object},
    }
    for name, attributes in stubs.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    path = ROOT/'src/massage_mujoco/test/session_refactor_benchmark.py'
    spec = importlib.util.spec_from_file_location('apparatus_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('mode', ['timing_unwrapped', 'allocations_unwrapped', 'observer_diagnostic'])
def test_linked_mode_main_executes_one_selected_replay(monkeypatch, tmp_path, mode):
    module = adapter(monkeypatch)
    calls = []
    def fake_run(args):
        calls.append(args.mode)
        return {'schema_version': 2, 'mode': args.mode, 'payload': {'fake': True}}
    monkeypatch.setattr(module, 'run_mode', fake_run, raising=False)
    output = tmp_path/'mode.json'
    module.main(['--case', 'mujoco_session', '--input', 'input.json', '--output', str(output),
                 '--mode', mode, '--context', 'context.json', '--side', 'baseline', '--pair', '0'])
    assert calls == [mode]
    assert json.loads(output.read_text())['mode'] == mode


def test_linked_unwrapped_identity_rejects_observer_and_overrides(monkeypatch):
    module = adapter(monkeypatch)
    class Runtime:
        def set_trajectory_target(self, *_): pass
    runtime = Runtime()
    node = SimpleNamespace(_lock=threading.RLock())
    snapshot = module.identity_snapshot(node, runtime, Runtime, threading.Thread.start)
    assert snapshot['builtin_rlock'] and snapshot['original_target_method']
    runtime.set_trajectory_target = lambda *_: None
    with pytest.raises(ValueError, match='identity'):
        module.identity_snapshot(node, runtime, Runtime, threading.Thread.start)
    del runtime.set_trajectory_target
    node._lock = module.CountingLock(threading.RLock())
    with pytest.raises(ValueError, match='identity'):
        module.identity_snapshot(node, runtime, Runtime, threading.Thread.start)


def test_linked_observer_restores_native_hooks_after_failure(monkeypatch):
    module = adapter(monkeypatch)
    class Runtime:
        def set_trajectory_target(self, *_): pass
    runtime = Runtime()
    node = SimpleNamespace(_lock=threading.RLock())
    lock = node._lock
    start = threading.Thread.start
    collector = {}
    with pytest.raises(RuntimeError, match='injected'):
        with module.observe_region(node, runtime, collector):
            assert node._lock.lock is lock
            assert threading.Thread.start is not start
            runtime.set_trajectory_target([1], [2], [3])
            raise RuntimeError('injected')
    assert node._lock is lock
    assert threading.Thread.start is start
    assert 'set_trajectory_target' not in runtime.__dict__
    assert collector['commands'][0]['positions'] == [1]


def test_linked_positive_allocator_counts_n_allocations_and_caller_events(monkeypatch, tmp_path):
    module = adapter(monkeypatch)
    names = ['PYMALLOC_MALLOC','PYMALLOC_CALLOC','PYMALLOC_REALLOC','MALLOC','REALLOC','CALLOC',
             'POSIX_MEMALIGN','ALIGNED_ALLOC','MEMALIGN','VALLOC','PVALLOC','MMAP',
             'FREE','PYMALLOC_FREE','MUNMAP']
    allocator = type('Allocator', (), {n: i for i,n in enumerate(names)})
    def event(kind, count, source, tid=1, size=408):
        return SimpleNamespace(allocator=getattr(allocator, kind), n_allocations=count,
                               size=size, tid=tid, stack_trace=lambda: source)
    production = [('callee','/snapshot/src/massage_mujoco/massage_mujoco/runtime.py',1),
                  ('_advance','/snapshot/src/massage_mujoco/massage_mujoco/ros_node.py',2)]
    caller = [('_advance','/snapshot/src/massage_mujoco/massage_mujoco/ros_node.py',2)]
    events = [event('PYMALLOC_MALLOC',3,production), event('MALLOC',2,caller),
              event('PYMALLOC_FREE',9,caller), event('FREE',9,caller), event('MUNMAP',9,caller),
              event('PYMALLOC_MALLOC',1,[('wait','/usr/lib/threading.py',1)],tid=2)]
    summary = module.summarize_allocations(events, allocator, tmp_path/'all.json',
                                         {'control':1,'worker':2})
    assert summary['allocations'] == 5
    assert summary['all_allocation_events_in_region'] == 6
    assert summary['thread_roles']['worker'] == 1
    assert len(json.loads((tmp_path/'all.json').read_text())) == 3
    assert any(e['size']==408 and e['n_allocations']==2 for e in json.loads((tmp_path/'all.json').read_text()))


@pytest.mark.parametrize('fault',['thread_start','profile','trace','same_lock'])
def test_linked_unwrapped_hook_and_lock_identity_fail_closed(monkeypatch,fault):
    module=adapter(monkeypatch)
    class Runtime:
        def set_trajectory_target(self,*_):pass
    runtime=Runtime();node=SimpleNamespace(_lock=threading.RLock());lock=node._lock
    original_start=threading.Thread.start
    if fault=='thread_start':monkeypatch.setattr(threading.Thread,'start',lambda *_:None)
    elif fault=='profile':monkeypatch.setattr(module.sys,'getprofile',lambda:object())
    elif fault=='trace':monkeypatch.setattr(module.sys,'gettrace',lambda:object())
    else:node._lock=threading.RLock()
    with pytest.raises(ValueError,match='identity'):
        module.identity_snapshot(node,runtime,Runtime,original_start,lock)


def test_linked_missing_memray_fails_before_runtime_creation(monkeypatch,tmp_path):
    module=adapter(monkeypatch)
    monkeypatch.setitem(sys.modules,'memray',None)
    constructor=Mock(side_effect=AssertionError('runtime must not start'))
    monkeypatch.setattr(module,'MujocoRuntime',constructor,raising=False)
    with pytest.raises(ModuleNotFoundError):
        module.run({},tmp_path/'mode.json','allocations_unwrapped',{})
    constructor.assert_not_called()


def test_linked_loop_source_has_only_native_tick_calls(monkeypatch):
    import ast
    module=adapter(monkeypatch)
    tree=ast.parse(Path(module.__file__).read_text())
    run=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='run')
    tick_loops=[n for n in ast.walk(run) if isinstance(n,ast.For) and isinstance(n.iter,ast.Call)
                and isinstance(n.iter.func,ast.Name) and n.iter.func.id=='range']
    assert len(tick_loops)==3
    for loop in tick_loops:
        assert len(loop.body)==1
        assert ast.unparse(loop.body[0])=='node._advance()'
    trackers=[n for n in ast.walk(run) if isinstance(n,ast.Call) and ast.unparse(n.func)=='memray.Tracker']
    assert len(trackers)==1 and {kw.arg:ast.literal_eval(kw.value) for kw in trackers[0].keywords}=={'trace_python_allocators':True}
    collections=[n for n in ast.walk(run) if isinstance(n,ast.Call) and ast.unparse(n.func)=='gc.collect']
    assert len(collections)==1 and ast.literal_eval(collections[0].args[0])==2
