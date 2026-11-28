"""Pure shared R2 linked-mode schema, closure and artifact contract.

No project/runtime import or child launch occurs here. compare_hotspots owns
supervision, formal acceptance gates and the unchanged aggregate validator.
"""
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import sys


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def resolve(root,path):
    path=Path(path)
    return path if path.is_absolute() else Path(root)/path


# Linked apparatus schema is deliberately pure: no application/runtime imports.
APPARATUS_VERSION = 'r2-linked-v2'
FIXED_INPUT_SHA256 = 'b014d9e2b3ff9d6b73f36447008a4b4680dd03faaa81827976ae3cfbf2525b1d'
MODES = ('timing_unwrapped', 'allocations_unwrapped', 'observer_diagnostic')
SCENARIO_TICKS = (('reserved_interrupt', 0), ('success', 10), ('interrupt', 4), ('timeout', 20))
REGION = {'method': 'MujocoNode._advance', 'scenario_ticks': [list(x) for x in SCENARIO_TICKS], 'total_ticks': 34}
GC_POLICY = {'generation': 2, 'collections_per_running_scenario': 1,
             'collections_reserved_scenario': 0, 'enabled_and_thresholds': 'unchanged'}
POSITIVE_ALLOCATORS = ('PYMALLOC_MALLOC', 'PYMALLOC_CALLOC', 'PYMALLOC_REALLOC',
    'MALLOC', 'REALLOC', 'CALLOC', 'POSIX_MEMALIGN', 'ALIGNED_ALLOC', 'MEMALIGN', 'VALLOC', 'PVALLOC', 'MMAP')
FILTER_SPEC = {'positive_allocators': list(POSITIVE_ALLOCATORS),
               'origin': 'actual _advance production call tree excluding apparatus-top origin; no size or NumPy exemption'}
PAYLOAD_FIELDS = {
    'timing_unwrapped': {'elapsed_ns'},
    'allocations_unwrapped': {'allocations', 'allocation_records', 'allocation_positive_records',
        'allocation_types', 'allocation_sources', 'allocation_thread_roles', 'allocation_partitions',
        'all_allocation_events_in_region'},
    'observer_diagnostic': {'threads', 'locks', 'send_intervals_ns', 'send_timestamps_ns',
        'all_thread_lock_acquisitions', 'worker_lock_acquisitions', 'target_sequence'},
}
MODE_SCHEMA = {'schema_version': 2, 'apparatus_version': APPARATUS_VERSION,
               'shared_contract': 'scripts/refactor/linked_contract.py', 'input_sha256': FIXED_INPUT_SHA256,
               'modes': list(MODES), 'payload_fields': {k: sorted(v) for k,v in PAYLOAD_FIELDS.items()},
               'region': REGION, 'gc_policy': GC_POLICY,
               'trace': 'four deterministic before/after_loop/after_join boundaries; session cleanup scheduling metadata separate'}
R2_PRODUCTION_FILES = tuple('src/massage_mujoco/massage_mujoco/'+name for name in (
    'ros_node.py', 'runtime.py', 'control_ownership.py', 'ros_mode_services.py',
    'ros_trajectory_adapter.py', 'trajectory_session.py'))
APPLICATION_PACKAGES = ('massage_mujoco', 'massage_msgs', 'massage_description', 'jaka_s5_moveit_config')
MODEL_PACKAGES = ('massage_mujoco', 'massage_description', 'jaka_s5_moveit_config')


def canonical_json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False, allow_nan=False).encode('utf-8')


def digest(value):
    return hashlib.sha256(canonical_json(value)).hexdigest()


def production_origin(stack, apparatus_path):
    return bool(stack and stack[0][1] != str(Path(apparatus_path)) and
                any(name == '_advance' and '/massage_mujoco/massage_mujoco/' in file
                    for name, file, _ in stack))


def code_hash(code):
    import types
    def constant(value):
        if isinstance(value, types.CodeType):
            return {'code': code_hash(value)}
        if isinstance(value, (tuple, frozenset)):
            values = [constant(v) for v in value]
            return {'sequence': sorted(values, key=lambda x: canonical_json(x)) if isinstance(value, frozenset) else values}
        if isinstance(value, bytes):
            return {'bytes': value.hex()}
        if value is None or isinstance(value, (bool, int, str)):
            return value
        return {'type': type(value).__name__, 'repr': repr(value)}
    return digest({'bytecode': code.co_code.hex(), 'constants': [constant(v) for v in code.co_consts],
                   'names': code.co_names, 'varnames': code.co_varnames, 'freevars': code.co_freevars,
                   'cellvars': code.co_cellvars, 'flags': code.co_flags, 'stacksize': code.co_stacksize,
                   'argcount': code.co_argcount, 'posonlyargcount': code.co_posonlyargcount,
                   'kwonlyargcount': code.co_kwonlyargcount, 'nlocals': code.co_nlocals})


def snapshot_file(root, path):
    root = Path(root).resolve()
    value = resolve(root, path).resolve()
    if not value.is_relative_to(root) or not value.is_file():
        raise ValueError('Closure file escapes or is missing: '+str(path))
    return value


def hashed_reference(root, reference, external=False):
    path = resolve(Path(root), reference['path']).resolve()
    if not external:
        path = snapshot_file(root, reference['path'])
    if sha(path) != reference['sha256']:
        raise ValueError('Referenced closure SHA differs: '+str(path))
    return path, json.loads(path.read_text())


def checked_files(root, files):
    if not isinstance(files, dict) or not files:
        raise ValueError('Empty source/model closure')
    for relative, expected in files.items():
        path = snapshot_file(root, relative)
        if sha(path) != expected:
            raise ValueError('Source/model closure changed: '+relative)
    return digest(files)


def reject_application_dependencies(config, env):
    paths = [p for values in config['prefixes'].values() for p in values]
    for key in ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH'):
        paths.extend(env.get(key, '').split(os.pathsep))
    for item in filter(None, paths):
        base = Path(item).resolve()
        # Environment receipts may name a venv/install root or its site-packages.
        # Inspect known Python3.10 layouts without executing hooks or walking
        # arbitrary dependency trees.
        roots = [base, *(base/p for p in (
            'lib/python3.10/site-packages', 'lib/python3.10/dist-packages',
            'lib64/python3.10/site-packages', 'local/lib/python3.10/dist-packages'))]
        for prefix in roots:
            for package in APPLICATION_PACKAGES:
                candidates = [prefix/package, prefix/'share'/package,
                              prefix/'share/ament_index/resource_index/packages'/package,
                              prefix/(package+'.egg-link')]
                if any(p.exists() for p in candidates) or (prefix.name == package and
                        any((prefix/n).exists() for n in ('__init__.py', 'package.xml', 'share'))):
                    raise ValueError('External dependency prefix contains application code/model share: '+str(prefix))


def validate_module_sources(root, receipt, source, modules, build_path):
    """Connect each executed module to frozen source or a declared build output."""
    bindings=receipt['application_module_sources']
    if set(bindings)!=set(modules):
        raise ValueError('Application source mapping must cover every loaded module')
    build=json.loads(build_path.read_text())
    for name,module in modules.items():
        binding=bindings[name]
        if not isinstance(binding,dict):
            raise ValueError('Application module source mapping is not an object: '+name)
        if binding.get('kind')=='source':
            relative=binding['source_path']
            if (set(binding)!={'kind','source_path','source_sha256'}
                    or not Path(relative).parts or Path(relative).parts[0]!='src'
                    or Path(relative).suffix!='.py' or Path(module['path']).suffix!='.py'
                    or source['files'].get(relative)!=binding['source_sha256']
                    or module['sha256']!=binding['source_sha256']):
                raise ValueError('Installed Python module differs from frozen source: '+name)
        elif binding.get('kind')=='generated':
            inputs=binding['inputs']
            # ROSIDL outputs are not byte-identical to their interface inputs.
            # Ordinary simulator Python cannot use this generated-output route.
            if (set(binding)!={'kind','build_receipt_sha256','inputs'}
                    or not (name=='massage_msgs' or name.startswith('massage_msgs.'))
                    or not isinstance(inputs,dict) or not inputs
                    or any(p not in source['files'] or source['files'][p]!=h for p,h in inputs.items())
                    or binding['build_receipt_sha256']!=sha(build_path)):
                raise ValueError('Generated module build/source-input binding differs: '+name)
            relative=str(Path(module['path']).relative_to(root))
            expected={'sha256':module['sha256'],'inputs':inputs}
            if build.get('generated_artifacts',{}).get(relative)!=expected:
                raise ValueError('Generated module absent from matching build output receipt: '+name)
        else:
            raise ValueError('Unknown application module source kind: '+name)
    return bindings


def linked_snapshot(root, case):
    root = Path(root).resolve()
    receipt_path = snapshot_file(root, case['runtime_receipt'])
    receipt = json.loads(receipt_path.read_text())
    source_path, source = hashed_reference(root, receipt['source_manifest'])
    source_digest = checked_files(root, source['files'])
    if source.get('effective_source_digest') != source_digest or not source.get('checkpoint'):
        raise ValueError('Effective source manifest digest/checkpoint differs')
    model_path, model = hashed_reference(root, receipt['model_assets'])
    model_digest = checked_files(root, model['files'])
    if model.get('closure_digest') != model_digest:
        raise ValueError('Model closure digest differs')
    if set(model['shares']) != set(MODEL_PACKAGES):
        raise ValueError('Missing actual model-share closure')
    shares = {}
    for package, relative in model['shares'].items():
        path = resolve(root, relative).resolve()
        if not path.is_relative_to(root) or not path.is_dir():
            raise ValueError('Model share escaped snapshot')
        for item in path.rglob('*'):
            if item.is_file() and '__pycache__' not in item.parts:
                relative_file = str(item.resolve().relative_to(root))
                if relative_file not in model['files']:
                    raise ValueError('Unreceipted model-share asset: '+str(item))
        shares[package] = str(path)
    required = ('mujoco.yaml', 'initial_positions.yaml', 'jaka_s5_massage.srdf')
    names = {Path(p).name for p in model['files']}
    generated = model['generated_controller_urdf']
    if (not set(required).issubset(names) or generated not in model['files']
            or Path(generated).name != 'jaka_s5_controller.urdf'
            or not any(p.endswith('.stl') for p in model['files'])
            or not any(p.endswith('.xacro') for p in model['files'])
            or not model.get('generator_sources')
            or not set(model['generator_sources']).issubset(model['files'])):
        raise ValueError('Incomplete model/config/mesh/generator closure')
    if not all(model['expanded_xml'].get(k) for k in ('raw_sha256', 'canonical_sha256')):
        raise ValueError('Missing expanded XML closure')
    artifacts = {str(snapshot_file(root,p)): h for p,h in receipt['application_artifacts'].items()}
    modules = {}
    for name, relative in receipt['application_modules'].items():
        path = snapshot_file(root,relative)
        if str(path) not in artifacts or sha(path) != artifacts[str(path)]:
            raise ValueError('Application module not covered by runtime artifact: '+name)
        modules[name] = {'path':str(path),'sha256':sha(path)}
    if not modules or not any(n.startswith('massage_mujoco.') for n in modules):
        raise ValueError('Application module closure is empty')
    module_sources=validate_module_sources(root,receipt,source,modules,snapshot_file(root,case['build_receipt']))
    dependency = Path(receipt['environment_receipt']).resolve()
    if sha(dependency) != receipt['environment_sha256']:
        raise ValueError('Dependency receipt differs')
    environment = json.loads(dependency.read_text())
    binaries = receipt['dependency_binaries']
    if set(binaries) != {'numpy', 'mujoco', 'memray'}:
        raise ValueError('Missing NumPy/MuJoCo/Memray binary closure')
    for group in binaries.values():
        if not group:
            raise ValueError('Empty dependency binary closure')
        for path, expected in group.items():
            if environment['file_sha256'].get(path) != expected or sha(Path(path)) != expected:
                raise ValueError('Dependency binary SHA differs: '+path)
    context_reference = receipt['run_context']
    if not context_reference.get('invocation_id') or 'sha256' in context_reference:
        raise ValueError('Run context needs noncyclic path/unique invocation binding')
    return {'source_manifest_sha256':sha(source_path),'source':source,
            'model_assets_sha256':sha(model_path),'model':model,'model_shares':shares,
            'application_modules':modules,'application_module_sources':module_sources,'dependency_binaries':binaries,
            'run_context':{'path':str(resolve(root,context_reference['path']).resolve()),
                           'invocation_id':context_reference['invocation_id']}}


def linked_case(case):
    modes = case.get('measurement_modes')
    if modes is None:
        return False
    if modes != list(MODES) or type(case.get('mode_schema_version')) is not int or case.get('mode_schema_version') != 2 or case.get('apparatus_version') != APPARATUS_VERSION:
        raise ValueError('Linked mode schema/cardinality/order differs')
    if (case.get('region') != REGION or case.get('gc_policy') != GC_POLICY
            or case.get('shared_contract') != MODE_SCHEMA['shared_contract']):
        raise ValueError('Linked region/GC policy differs')
    expected = {'elapsed_ns':'timing_unwrapped','allocations':'allocations_unwrapped',
                'threads':'observer_diagnostic','locks':'observer_diagnostic',
                'send_intervals_ns':'observer_diagnostic'}
    if case.get('metric_modes') != expected:
        raise ValueError('Linked metric-to-mode map differs')
    return True


def link_identity(context, comparison_id, side, pair, mode):
    stage = context['stage']
    limit = 1 if stage == 'calibration' else 33
    if side not in ('baseline','candidate') or mode not in MODES or type(pair) is not int or not 0 <= pair < limit:
        raise ValueError('Wrong pair/side/mode/stage')
    sample_id = comparison_id+'/'+stage+'/'+f'{pair:02d}'+'/'+side
    return {'comparison_id':comparison_id,'sample_id':sample_id,'mode_id':sample_id+'/'+mode,
            'side':side,'pair':pair,'stage':stage,'warmup':stage=='formal' and pair<3}


def side_context(info, runtime_info):
    linked = runtime_info['linked']
    return {'root':info['root'],'source_checkpoint':linked['source']['checkpoint'],
            'effective_source_digest':linked['source']['effective_source_digest'],
            'source_manifest_sha256':linked['source_manifest_sha256'],
            'model_assets_sha256':linked['model_assets_sha256'],
            'model_closure_digest':linked['model']['closure_digest'],
            'runtime_receipt_sha256':runtime_info['receipt_sha256'],
            'build_receipt_sha256':info['receipt_sha256']}


def validate_source_pair(pair_path, pair, runtimes):
    """The reviewed wrapper binds actual sides and retains original provenance."""
    if (type(pair.get('schema_version')) is not int or pair['schema_version']!=1
            or set(pair['sides'])!={'baseline','candidate'}):
        raise ValueError('Source pair semantic wrapper schema differs')
    origin_path,_=hashed_reference(pair_path.parent,pair['origin'],external=True)
    for side,runtime_info in runtimes.items():
        linked=runtime_info['linked']
        expected={'source_checkpoint':linked['source']['checkpoint'],
                  'effective_source_digest':linked['source']['effective_source_digest'],
                  'source_manifest_sha256':linked['source_manifest_sha256']}
        if pair['sides'][side]!=expected:
            raise ValueError('Source pair semantic binding differs: '+side)
    return {'source_pair_origin_path':str(origin_path),'source_pair_origin_sha256':sha(origin_path)}


def read_context(path, case, snapshots, runtimes, raw_dir, manifest, stage):
    path = Path(path).resolve()
    data = path.read_bytes()
    context = json.loads(data)
    if data != canonical_json(context):
        raise ValueError('Run context must use canonical immutable JSON bytes')
    comparison_id = hashlib.sha256(data).hexdigest()
    if type(context.get('schema_version')) is not int or context.get('schema_version')!=2 or context.get('stage')!=stage or not context.get('invocation_id'):
        raise ValueError('Wrong run context schema/stage/invocation')
    if context.get('case') != case.get('_name') or context.get('raw_directory') != str(Path(raw_dir).resolve()):
        raise ValueError('Run context case/raw directory differs')
    if context.get('execution_authorized') is not True:
        raise ValueError('Controller execution release is missing')
    budget = {'mode_children':6,'observers':2,'pairs':1,'warmup_pairs':0,'formal_pairs':0} if stage=='calibration' else {
        'mode_children':198,'observers':66,'pairs':33,'warmup_pairs':3,'formal_pairs':30}
    if canonical_json(context.get('budget')) != canonical_json(budget) or canonical_json(context.get('region')) != canonical_json(REGION) or canonical_json(context.get('gc_policy')) != canonical_json(GC_POLICY):
        raise ValueError('Finite budget/region/GC policy differs')
    apparatus = context['apparatus']
    if (apparatus.get('schema_sha256') != digest(MODE_SCHEMA)
            or apparatus.get('filter_sha256') != digest(FILTER_SPEC)
            or apparatus.get('comparator_sha256') != sha(Path(__file__).with_name('compare_hotspots.py'))
            or apparatus.get('contract_sha256') != sha(Path(__file__))
            or apparatus['manifest']['path'] != str(Path(manifest).resolve())
            or apparatus['manifest']['sha256'] != sha(Path(manifest))):
        raise ValueError('Apparatus/schema/filter/manifest SHA differs')
    if context.get('input_sha256') != FIXED_INPUT_SHA256 or context.get('input_sha256') != snapshots['baseline']['input_sha256']:
        raise ValueError('Context input SHA differs')
    pair_path, pair_receipt = hashed_reference(path.parent, context['source_pair'], external=True)
    if not isinstance(pair_receipt,dict):
        raise ValueError('Source pair manifest is not a JSON object')
    pair_origin=validate_source_pair(pair_path,pair_receipt,runtimes)
    for side in ('baseline','candidate'):
        info, runtime_info = snapshots[side], runtimes[side]
        if context['sides'][side] != side_context(info,runtime_info):
            raise ValueError('Side source/runtime/build/model context differs: '+side)
        reference = runtime_info['linked']['run_context']
        if reference != {'path':str(path),'invocation_id':context['invocation_id']}:
            raise ValueError('Noncyclic runtime context path/ID differs')
        entry = [p for p in case['entry'] if p!='{python}' and not p.startswith('-')]
        if (len(entry)!=1 or context.get('adapter_relative_path') != entry[0]
                or apparatus.get('apparatus_version') != APPARATUS_VERSION
                or sha(resolve(Path(info['root']),entry[0])) != apparatus['adapter_sha256']):
            raise ValueError('Adapter SHA differs')
    if context.get('contract_relative_path') != 'scripts/refactor/linked_contract.py':
        raise ValueError('Shared contract relative path differs')
    for info in snapshots.values():
        if sha(snapshot_file(info['root'],context['contract_relative_path'])) != apparatus['contract_sha256']:
            raise ValueError('Snapshot shared contract SHA differs')
        if sha(snapshot_file(info['root'],'scripts/refactor/compare_hotspots.py')) != apparatus['comparator_sha256']:
            raise ValueError('Snapshot comparator SHA differs')
    if context.get('sdk_reason') != case['metric_contract']['metrics']['sdk_calls']['reason']:
        raise ValueError('SDK reason differs from reviewed contract')
    old,new = runtimes['baseline']['linked'],runtimes['candidate']['linked']
    different = {p for p in old['source']['files'].keys()|new['source']['files'].keys()
                 if old['source']['files'].get(p)!=new['source']['files'].get(p)}
    if different != set(R2_PRODUCTION_FILES):
        raise ValueError('Source pair differs outside the six reviewed R2 paths')
    if (old['model']['closure_digest']!=new['model']['closure_digest'] or
            old['model']['expanded_xml']['canonical_sha256']!=new['model']['expanded_xml']['canonical_sha256']):
        raise ValueError('Two snapshots use different model closures')
    dependencies = {'environment_sha256':runtimes['baseline']['environment_sha256'],
                    'python_sha256':runtimes['baseline']['python_sha256'],
                    'compiler_sha256':snapshots['baseline']['compiler_sha256'],
                    'compiler_version':snapshots['baseline']['build_receipt']['compiler_version'],
                    'flags':snapshots['baseline']['build_receipt']['flags'],
                    'binary_hashes':old['dependency_binaries']}
    if context.get('dependencies')!=dependencies or old['dependency_binaries']!=new['dependency_binaries']:
        raise ValueError('External Python/compiler/binary context differs')
    return {'data':context,'path':str(path),'sha256':comparison_id,
            'source_pair_sha256':sha(pair_path),'source_pair_path':str(pair_path),**pair_origin}


def expected_mode(context, side, pair, mode, info, runtime_info):
    data = context['data']
    linked = runtime_info['linked']
    hashes = dict(data['sides'][side], apparatus_version=APPARATUS_VERSION,
                  schema_sha256=digest(MODE_SCHEMA), filter_sha256=digest(FILTER_SPEC),
                  context_sha256=context['sha256'],source_pair_sha256=context['source_pair_sha256'],
                  source_pair_origin_sha256=context['source_pair_origin_sha256'],
                  apparatus_adapter_sha256=data['apparatus']['adapter_sha256'],
                  apparatus_contract_sha256=data['apparatus']['contract_sha256'],
                  apparatus_comparator_sha256=data['apparatus']['comparator_sha256'],
                  manifest_sha256=data['apparatus']['manifest']['sha256'],
                  input_sha256=data['input_sha256'],region_sha256=digest(REGION),
                  gc_policy_sha256=digest(GC_POLICY), **data['dependencies'])
    return {'context':context,'link':link_identity(data,context['sha256'],side,pair,mode),
            'hashes':hashes,'root':info['root'],'linked':linked,
            'application_artifacts':runtime_info['application_artifacts'],
            'raw_dir':data['raw_directory'], 'contract_path':resolve(Path(info['root']),data['contract_relative_path']), 'adapter_path':resolve(Path(info['root']),data['adapter_relative_path']),
            'sdk_reason':data['sdk_reason']}


def canonical_model_xml(raw, shares):
    for package, root in sorted(shares.items(),key=lambda item:-len(item[1])):
        pattern = re.escape(root) + r"(?=/|['\"\s<>]|$)"
        raw = re.sub(pattern, lambda _: 'package://'+package, raw)
    return raw


def output_file(path, raw_dir, expected_sha=None):
    path = Path(path).resolve()
    if not path.is_relative_to(Path(raw_dir).resolve()) or not path.is_file():
        raise ValueError('Output path escaped or missing')
    actual = sha(path)
    if expected_sha is not None and actual!=expected_sha:
        raise ValueError('Raw output SHA differs')
    return path,actual


def verify_loaded_provenance(provenance, expected, raw_dir):
    if provenance['hashes'] != expected['hashes']:
        raise ValueError('Loaded provenance hash mismatch')
    linked = expected['linked']
    if provenance['loaded_modules'] != linked['application_modules']:
        raise ValueError('Actual loaded application modules differ')
    for module in provenance['loaded_modules'].values():
        if sha(Path(module['path']))!=module['sha256'] or expected['application_artifacts'].get(module['path'])!=module['sha256']:
            raise ValueError('Loaded application module changed/escaped')
    if provenance['model_shares']!=linked['model_shares']:
        raise ValueError('Actual resolved model shares differ')
    config = snapshot_file(expected['root'],'src/massage_mujoco/config/mujoco.yaml')
    if str(config.relative_to(Path(expected['root']))) not in linked['model']['files']:
        raise ValueError('Actual runtime config absent from model closure')
    if provenance['runtime_config'] != {'path':str(config),'sha256':sha(config)}:
        raise ValueError('Actual runtime config identity differs')
    if provenance['binary_hashes'] != expected['hashes']['binary_hashes']:
        raise ValueError('Loaded dependency binary closure differs')
    for group in provenance['binary_hashes'].values():
        for path,value in group.items():
            if sha(Path(path))!=value:
                raise ValueError('Dependency binary changed')
    xml = provenance['expanded_xml']
    path,_ = output_file(xml['path'],raw_dir,xml['sha256'])
    raw = path.read_text()
    canonical = canonical_model_xml(raw,linked['model_shares'])
    if xml['sha256']!=linked['model']['expanded_xml']['raw_sha256'] or hashlib.sha256(canonical.encode()).hexdigest()!=xml['canonical_sha256']:
        raise ValueError('Expanded XML raw/canonical identity differs')
    if xml['canonical_sha256']!=linked['model']['expanded_xml']['canonical_sha256']:
        raise ValueError('Expanded XML model closure differs')


def function_code_in_source(path, name):
    import types
    code = compile(Path(path).read_text(),str(path),'exec')
    found = []
    def visit(value):
        for item in value.co_consts:
            if isinstance(item,types.CodeType):
                if item.co_name==name:
                    found.append(item)
                visit(item)
    visit(code)
    if len(found)!=1:
        raise ValueError('Ambiguous/missing pinned production method: '+name)
    return code_hash(found[0])


def actual_gc_state(provenance):
    """Compare recorded values only; never choose or change GC settings."""
    evidence=provenance['identities']
    state=evidence[0]['gc_before']
    if any(canonical_json(item[k])!=canonical_json(state)
           for item in evidence for k in ('gc_before','gc_after')):
        raise ValueError('Actual GC state differs across scenarios')
    return state


def validate_identity_evidence(provenance, expected):
    evidence = provenance['identities']
    if [e['scenario'] for e in evidence] != [name for name,_ in SCENARIO_TICKS]:
        raise ValueError('Missing scenario identity/GC evidence')
    booleans = {'builtin_rlock','same_lock_object','original_target_method','original_thread_start','no_profile_hook','no_trace_hook'}
    for item,(_,ticks) in zip(evidence,SCENARIO_TICKS):
        if any(set(item[k])!=booleans or any(v is not True for v in item[k].values()) for k in ('before','after')):
            raise ValueError('Native lock/method/start/profile identity failed')
        if (item['gc_before']!=item['gc_after'] or type(item['gc_collections']) is not int
                or item['gc_collections']!=(1 if ticks else 0)):
            raise ValueError('Symmetric GC state/policy differs')
        if (set(item['gc_before'])!={'enabled','thresholds'} or type(item['gc_before']['enabled']) is not bool
                or not isinstance(item['gc_before']['thresholds'],list) or len(item['gc_before']['thresholds'])!=3
                or any(type(v) is not int or v<0 for v in item['gc_before']['thresholds'])):
            raise ValueError('GC identity evidence malformed')
        if item['methods_before']!=item['methods_after']:
            raise ValueError('Production methods changed across region')
        methods = item['methods_before']
        required = {'advance','runtime_step','runtime_state','runtime_target','runtime_set_target'}
        if not required.issubset(methods) or set(methods)-required-{'runtime_hold'}:
            raise ValueError('Missing pinned production method identities')
        for method in methods.values():
            module = expected['linked']['application_modules'].get(method['module'])
            if module != {'path':method['source_path'],'sha256':method['source_sha256']}:
                raise ValueError('Production method module provenance differs')
            if function_code_in_source(method['source_path'],method['function'])!=method['code_sha256']:
                raise ValueError('Production function code differs')
    actual_gc_state(provenance)
    workers = provenance['workers']
    if [w['scenario'] for w in workers] != [name for name,ticks in SCENARIO_TICKS if ticks]:
        raise ValueError('Missing action-worker lifecycle evidence')
    if any(any(w.get(k) is not True for k in ('start_outside_region','same_worker','joined')) for w in workers):
        raise ValueError('Worker start/identity/join unconfirmed')


def capture_loaded_provenance(expected, runtime_object, output, model_module):
    """Called only after explicit replay launch, outside all measured regions."""
    modules = {}
    for name,module in list(sys.modules.items()):
        if any(name==p or name.startswith(p+'.') for p in APPLICATION_PACKAGES):
            path = getattr(module,'__file__',None)
            if path is not None:
                path = Path(path).resolve()
                modules[name] = {'path':str(path),'sha256':sha(path)}
    shares = {name:str(Path(model_module.get_package_share_directory(name)).resolve()) for name in MODEL_PACKAGES}
    raw = model_module.expanded_urdf_xml()
    xml = output.with_suffix('.expanded.xml')
    with xml.open('x') as stream:
        stream.write(raw)
    binaries = expected['hashes']['binary_hashes']
    allowed_binary_paths = {p for group in binaries.values() for p in group}
    for name,module in list(sys.modules.items()):
        if name.split('.')[0] in binaries:
            path = getattr(module,'__file__',None)
            if path and '.so' in Path(path).name and str(Path(path).resolve()) not in allowed_binary_paths:
                raise ValueError('Loaded unreceipted dependency binary: '+str(path))
    if sha(Path(sys.executable))!=expected['hashes']['python_sha256']:
        raise ValueError('Actual Python interpreter differs')
    config = Path(expected['root'])/'src/massage_mujoco/config/mujoco.yaml'
    return {'hashes':dict(expected['hashes']),'loaded_modules':modules,'model_shares':shares,
            'runtime_config':{'path':str(config),'sha256':sha(config)},
            'binary_hashes':{g:{p:sha(Path(p)) for p in group} for g,group in binaries.items()},
            'expanded_xml':{'path':str(xml),'sha256':sha(xml),
                'canonical_sha256':hashlib.sha256(canonical_model_xml(raw,shares).encode()).hexdigest()}}


def child_expected_context(context_path, side, pair, mode, input_path, output, adapter_path):
    # The child re-hashes the same context/closures independently. It does not
    # source environments, create nested supervisors or trust a sibling mode.
    context_path = Path(context_path).resolve()
    data = json.loads(context_path.read_text())
    manifest = Path(data['apparatus']['manifest']['path'])
    case = dict(json.loads(manifest.read_text())['cases'][data['case']],_name=data['case'])
    linked_case(case)
    comparator_path=Path(__file__).with_name('compare_hotspots.py')
    if (sha(comparator_path)!=data['apparatus']['comparator_sha256']
            or sha(Path(__file__))!=data['apparatus']['contract_sha256']):
        raise ValueError('Child apparatus SHA differs before comparator load')
    spec=importlib.util.spec_from_file_location('linked_child_comparator',comparator_path)
    comparator=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(comparator)
    snapshots,runtimes = {},{}
    for key in ('baseline','candidate'):
        root = Path(data['sides'][key]['root'])
        receipt = json.loads(resolve(root,case['runtime_receipt']).read_text())
        env_path = Path(receipt['environment_receipt'])
        if sha(env_path)!=receipt['environment_sha256']:
            raise ValueError('Child environment receipt differs')
        environment = json.loads(env_path.read_text())
        for p,value in environment['file_sha256'].items():
            if sha(Path(p))!=value:
                raise ValueError('Child external dependency changed')
        reject_application_dependencies(environment,{})
        artifacts = {str(snapshot_file(root,p)):value for p,value in receipt['application_artifacts'].items()}
        if any(sha(Path(p))!=value for p,value in artifacts.items()):
            raise ValueError('Child application artifact changed')
        snapshots[key] = comparator.snapshot(root,case,environment['python'])
        runtimes[key] = {'receipt_sha256':sha(resolve(root,case['runtime_receipt'])),
            'environment_sha256':receipt['environment_sha256'],'python_sha256':sha(Path(environment['python'])),
            'application_artifacts':artifacts,'linked':linked_snapshot(root,case)}
    context = read_context(context_path,case,snapshots,runtimes,output.parent,manifest,data['stage'])
    expected = expected_mode(context,side,pair,mode,snapshots[side],runtimes[side])
    if (Path(input_path).resolve()!=Path(snapshots[side]['input']).resolve()
            or sha(Path(input_path))!=data['input_sha256']
            or Path(adapter_path).resolve()!=expected['adapter_path'].resolve()
            or Path(__file__).resolve()!=expected['contract_path'].resolve()):
        raise ValueError('Child actual adapter/input differs')
    expected_output = Path(data['raw_directory'])/f'{pair:02d}-{side}.{mode}.json'
    if Path(output).resolve()!=expected_output.resolve() or Path(output).exists():
        raise ValueError('Child mode output linkage differs/reused')
    return expected


def finite_vector(value):
    return (isinstance(value,list) and len(value)==6 and
            all(type(v) in (int,float) and math.isfinite(v) for v in value))


def validate_trace(trace):
    if not isinstance(trace,list) or [s.get('name') for s in trace]!=[name for name,_ in SCENARIO_TICKS]:
        raise ValueError('Incomplete deterministic boundary trace')
    relations = {'admitted_request_matches_handle','active_matches_admitted_when_present',
                 'same_precreated_worker','worker_joined','no_action_owner_after_join'}
    for item in trace:
        if set(item)!={'name','before','after_loop','after_join','status','error_code','reason','relations'}:
            raise ValueError('Missing external state/result trace')
        if (set(item['relations'])!=relations or any(v is not True for v in item['relations'].values())
                or item['status'] not in ('succeeded','aborted','canceled')
                or type(item['error_code']) is not int or not isinstance(item['reason'],str)):
            raise ValueError('Common admission/worker/owner/result relation failed')
        for boundary in ('before','after_loop','after_join'):
            state=item[boundary]
            reserved=item['name']=='reserved_interrupt' and boundary!='before'
            fields={'target','velocity'} if reserved else {'time','position','target','velocity','feedforward'}
            if set(state)!=fields or any(not finite_vector(state[k]) for k in fields-{'time'}):
                raise ValueError('Incomplete external boundary state')
            if not reserved and (type(state['time']) not in (int,float) or not math.isfinite(state['time'])):
                raise ValueError('Invalid simulation boundary time')


def validate_mode_payload(mode, payload, raw_dir):
    if set(payload)!=PAYLOAD_FIELDS[mode]:
        raise ValueError('Mode owns missing/extra metric payload')
    if mode=='timing_unwrapped':
        v=payload['elapsed_ns']
        if isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v) or v<=0:
            raise ValueError('Invalid timing mode duration')
    elif mode=='allocations_unwrapped':
        strict,total=0,0
        types,sources,roles,partitions={},{},{},{}
        for field in ('allocations','all_allocation_events_in_region'):
            if type(payload[field]) is not int or payload[field]<0:
                raise ValueError('Invalid allocation total')
        for field in ('allocation_records','allocation_positive_records'):
            if len(payload[field])!=3:
                raise ValueError('Missing per-scenario raw allocation files')
            for reference in payload[field]:
                output_file(reference['path'],raw_dir,reference['sha256'])
        for reference in payload['allocation_positive_records']:
            events=json.loads(Path(reference['path']).read_text())
            for event in events:
                if event['allocator'] not in POSITIVE_ALLOCATORS or type(event['n_allocations']) is not int or event['n_allocations']<=0:
                    raise ValueError('Invalid positive allocator event/count')
                count=event['n_allocations'];total+=count
                origin=production_origin(event['python_stack'],event['apparatus_path'])
                if event['strict_origin'] is not origin:
                    raise ValueError('Allocation origin classification differs')
                source=(Path(event['python_stack'][0][1]).name+':'+event['python_stack'][0][0]) if event['python_stack'] else '<unresolved>'
                role=event['thread_role'];kind=event['allocator']
                partition=str(event['tid'])+'/'+role+'/'+kind+'/'+source
                roles[role]=roles.get(role,0)+count
                partitions[partition]=partitions.get(partition,0)+count
                if origin:
                    strict+=count
                    types[kind]=types.get(kind,0)+count
                    sources[source]=sources.get(source,0)+count
        if payload['allocations']!=strict or payload['all_allocation_events_in_region']!=total:
            raise ValueError('Allocation payload cannot be recomputed from positive records')
        if any(payload[k]!=v for k,v in (('allocation_types',types),('allocation_sources',sources),
                ('allocation_thread_roles',roles),('allocation_partitions',partitions))):
            raise ValueError('Allocation partitions cannot be recomputed')
    else:
        for k in ('threads','locks','all_thread_lock_acquisitions','worker_lock_acquisitions'):
            if type(payload[k]) is not int or payload[k]<0:
                raise ValueError('Invalid observer count')
        if payload['all_thread_lock_acquisitions']<payload['locks']+payload['worker_lock_acquisitions']:
            raise ValueError('Observer thread scopes overlap/are inconsistent')
        if any(c.get('scenario') not in {name for name,ticks in SCENARIO_TICKS if ticks}
               or set(c)!={'positions','velocities','accelerations','scenario','sequence'}
               or not finite_vector(c['positions']) or not finite_vector(c['velocities'])
               or (c['accelerations'] is not None and not finite_vector(c['accelerations']))
               for c in payload['target_sequence']):
            raise ValueError('Invalid actual target command')
        stamps=payload['send_timestamps_ns']
        if set(stamps)!=set(name for name,ticks in SCENARIO_TICKS if ticks):
            raise ValueError('Missing per-scenario actual target timestamps')
        intervals=[]
        for name,ticks in SCENARIO_TICKS:
            if not ticks:continue
            seq=stamps[name]
            if not seq or any(type(v) is not int or v<0 for v in seq) or any(b<a for a,b in zip(seq,seq[1:])):
                raise ValueError('Invalid target timeline')
            intervals.extend(b-a for a,b in zip(seq,seq[1:]))
            commands=[c for c in payload['target_sequence'] if c['scenario']==name]
            if len(commands)!=len(seq) or [c['sequence'] for c in commands]!=list(range(len(seq))):
                raise ValueError('Command sequence/timestamp linkage differs')
        if payload['send_intervals_ns']!=intervals:
            raise ValueError('Send intervals cross scenario or differ from actual timestamps')


def assemble_linked_sample(mode_runs, context, expected, raw_dir, contract, seen, validate_sample):
    if len(mode_runs)!=3 or [r['mode'] for r in mode_runs]!=list(MODES):
        raise ValueError('Exactly three modes in fixed order are required')
    artifacts,links={},{}
    used=set()
    for run in mode_runs:
        mode=run['mode'];wanted=expected[mode]
        path,output_sha=output_file(run['output'],raw_dir)
        process_path,process_sha=output_file(run['process_receipt_path'],raw_dir)
        process=json.loads(process_path.read_text())
        if (process!=run['process_receipt'] or process.get('status')!='pass' or type(process.get('returncode')) is not int or process.get('returncode')!=0
                or process.get('owned_process_alive_after') is not False or process.get('remaining_descendants')):
            raise ValueError('Failed child/timeout/descendant receipt')
        artifact=json.loads(path.read_text())
        if type(artifact.get('schema_version')) is not int or artifact.get('schema_version')!=2 or artifact.get('apparatus_version')!=APPARATUS_VERSION or artifact.get('mode')!=mode:
            raise ValueError('Wrong mode artifact schema/version')
        if canonical_json(artifact['link'])!=canonical_json(wanted['link']) or artifact['link']['mode_id'] in seen:
            raise ValueError('Wrong/reused sample linkage')
        expected_path=Path(raw_dir)/f"{wanted['link']['pair']:02d}-{wanted['link']['side']}.{mode}.json"
        if (path!=expected_path.resolve() or process_path!=expected_path.with_suffix('.process').joinpath('receipt.json').resolve()
                or str(path) in seen or str(process_path) in seen):
            raise ValueError('Duplicate/reused/wrong raw artifact path')
        if artifact.get('sdk_calls','missing') is not None or artifact.get('not_applicable')!={'sdk_calls':wanted['sdk_reason']}:
            raise ValueError('SDK applicability differs across modes')
        verify_loaded_provenance(artifact['provenance'],wanted,raw_dir)
        validate_identity_evidence(artifact['provenance'],wanted)
        validate_trace(artifact['trace'])
        validate_mode_payload(mode,artifact['payload'],raw_dir)
        # Every referenced raw file is unique to this mode/sample, including
        # expanded XML and applicable allocation diagnostics.
        references=[artifact['provenance']['expanded_xml']['path']]
        if mode=='allocations_unwrapped':
            references += [ref['path'] for field in ('allocation_records','allocation_positive_records') for ref in artifact['payload'][field]]
        for value in references:
            absolute=str(output_file(value,raw_dir)[0])
            if absolute in seen or absolute in used:
                raise ValueError('Reused linked raw output')
            used.add(absolute)
        used.update((artifact['link']['mode_id'],str(path),str(process_path)))
        artifacts[mode]=artifact
        links[mode]={'mode_id':artifact['link']['mode_id'],'output_path':str(path),'output_sha256':output_sha,
                     'process_receipt_path':str(process_path),'process_receipt_sha256':process_sha,
                     'trace_sha256':digest(artifact['trace'])}
    gc_state=actual_gc_state(artifacts[MODES[0]]['provenance'])
    if any(canonical_json(actual_gc_state(a['provenance']))!=canonical_json(gc_state) for a in artifacts.values()):
        raise ValueError('Cross-mode actual GC state mismatch; inconclusive')
    trace=artifacts[MODES[0]]['trace']
    if any(a['trace']!=trace for a in artifacts.values()):
        raise ValueError('Cross-mode boundary trace mismatch; inconclusive')
    aggregate={'elapsed_ns':artifacts[MODES[0]]['payload']['elapsed_ns'],
               **artifacts[MODES[1]]['payload'],**artifacts[MODES[2]]['payload'],
               'sdk_calls':None,'not_applicable':{'sdk_calls':expected[MODES[0]]['sdk_reason']},
               'trace':trace,'gc_state':gc_state,'linked_modes':links,
               'mode_payloads':{mode:a['payload'] for mode,a in artifacts.items()}}
    validate_sample(aggregate,contract)
    seen.update(used)
    return aggregate
