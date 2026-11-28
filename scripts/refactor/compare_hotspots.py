#!/usr/bin/env python3
"""Alternate matched test benchmarks (pure or explicitly isolated ROS); 0 pass, 1 fail, 2 inconclusive.

Entry protocol: ENTRY --case NAME --input FILE --output FILE. JSON output must
contain elapsed_ns, allocations, sdk_calls, threads, locks, send_intervals_ns,
trace, and not_applicable reasons for null metrics. Each snapshot supplies the
same build receipt schema: compiler (path), compiler_version, flags (list),
test_only=true. The case manifest also requires metric_contract with an
approved independent reviewer and explicit per-counter applicable/reason fields.
A required counter that is null/unmeasured returns 2. An explained null is valid
only when that independent contract declares it genuinely inapplicable.
runtime_receipt names snapshot JSON containing environment_receipt + its SHA,
application_prefixes (snapshot-relative directories) and application_artifacts
(path -> SHA). Both sides must share the approved external environment receipt;
each side loads only its own receipted application artifacts. The external
receipt pins and checks Python 3.10. Caller overlays are never inherited.
No production instrumentation or implicit build is performed.
Cases explicitly opting into measurement_modes use the shared linked_contract
module and three separately supervised mode children per sample. --context is
required; --preflight-linked is a distinct six-child calibration path which
never calls assess() or reports performance acceptance.
"""
import argparse
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import random
import statistics
import subprocess
import sys
import time

_linked_spec = importlib.util.spec_from_file_location('r2_linked_contract', Path(__file__).with_name('linked_contract.py'))
linked_contract = importlib.util.module_from_spec(_linked_spec)
_linked_spec.loader.exec_module(linked_contract)

METRICS = ('allocations', 'sdk_calls', 'threads', 'locks')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()



def _strict_json_trace(value):
    """Canonical JSON preserving scalar types; reject non-JSON Python values."""
    active = set()

    def validate(item):
        kind = type(item)
        if item is None or kind in (bool, int, str):
            return
        if kind is float:
            if not math.isfinite(item):
                raise ValueError('trace contains a non-finite number')
            return
        if kind not in (list, dict):
            raise ValueError('trace contains a non-JSON value type: ' + kind.__name__)
        identity = id(item)
        if identity in active:
            raise ValueError('trace contains a cycle')
        active.add(identity)
        try:
            if kind is dict:
                if any(type(key) is not str for key in item):
                    raise ValueError('trace object keys must be strings')
                children = item.values()
            else:
                children = item
            for child in children:
                validate(child)
        finally:
            active.remove(identity)

    try:
        validate(value)
        return json.dumps(value, sort_keys=True, ensure_ascii=False,
                          allow_nan=False, separators=(',', ':'))
    except RecursionError as exc:
        raise ValueError('trace nesting is too deep') from exc


def percentile(values, fraction):
    values = sorted(values)
    return values[max(0, math.ceil(len(values) * fraction) - 1)]


def assess(baseline, candidate, abnormal_load=False):
    result = {'status': 'inconclusive', 'exit_code': 2, 'threshold': 1.05,
              'bootstrap_samples': 4000, 'bootstrap_seed': 20261020}
    if len(baseline) != 30 or len(candidate) != 30 or any(not isinstance(x, (float, int)) or not math.isfinite(x) or x <= 0 for x in [*baseline, *candidate]):
        return dict(result, reason='Need 30 finite, positive matched samples')
    result['baseline'] = {'median_ns': statistics.median(baseline), 'p95_ns': percentile(baseline, .95)}
    result['candidate'] = {'median_ns': statistics.median(candidate), 'p95_ns': percentile(candidate, .95)}
    result['median_ratio'] = statistics.median(candidate) / statistics.median(baseline)
    result['p95_ratio'] = percentile(candidate, .95) / percentile(baseline, .95)
    rng = random.Random(20261020)
    medians, tails = [], []
    for _ in range(4000):
        indices = [rng.randrange(30) for _ in range(30)]
        old, new = [baseline[i] for i in indices], [candidate[i] for i in indices]
        medians.append(statistics.median(new) / statistics.median(old))
        tails.append(percentile(new, .95) / percentile(old, .95))
    result['median_ratio_ci95'] = [percentile(medians, .025), percentile(medians, .975)]
    result['p95_ratio_ci95'] = [percentile(tails, .025), percentile(tails, .975)]
    intervals = [result['median_ratio_ci95'], result['p95_ratio_ci95']]
    if abnormal_load:
        return dict(result, reason='Abnormal host load prevents attribution')
    if any(lo <= 1.05 <= hi for lo, hi in intervals):
        return dict(result, reason='Bootstrap interval crosses the 1.05 threshold')
    if any(lo > 1.05 for lo, _ in intervals):
        return dict(result, status='fail', exit_code=1, reason='Median or P95 regression exceeds 5%')
    return dict(result, status='pass', exit_code=0, reason='Both median and P95 upper confidence bounds below 1.05')


def resolve(root, path):
    path = Path(path)
    return path if path.is_absolute() else root / path


def snapshot(root, case, python=None):
    root = Path(root).resolve()
    entry = [str(python) if part == '{python}' else part for part in case['entry']]
    if '{python}' in case['entry'] and python is None:
        raise ValueError('Python benchmark requires a recorded Python 3.10 runtime receipt')
    artifacts = [resolve(root, part) for part in entry if part != '{python}' and resolve(root, part).is_file()]
    if not artifacts or any(not resolve(root, part).is_file() for part in entry if not part.startswith('-')):
        raise ValueError(f'Missing benchmark entry under {root}')
    receipt_path = resolve(root, case['build_receipt'])
    receipt = json.loads(receipt_path.read_text())
    if receipt.get('test_only') is not True or not isinstance(receipt['flags'], list) or not receipt['compiler_version']:
        raise ValueError('Benchmark receipt must identify test-only build, compiler version and flags')
    compiler = resolve(root, receipt['compiler'])
    input_path = resolve(root, case['input'])
    info = {'root': str(root), 'entry': entry, 'input': str(input_path), 'input_sha256': sha(input_path),
            'build_receipt': receipt, 'receipt_sha256': sha(receipt_path), 'compiler_sha256': sha(compiler),
            'artifacts_sha256': {str(path): sha(path) for path in artifacts}}
    if case.get('measurement_modes') is not None:
        linked = linked_contract.linked_snapshot(root, case)
        info['source_manifest_sha256'] = linked['source_manifest_sha256']
        info['model_assets_sha256'] = linked['model_assets_sha256']
        info['run_context_reference'] = linked['run_context']
    return info


def metric_contract(case):
    contract = case.get('metric_contract', {})
    review = contract.get('review', {})
    if review.get('status') != 'approved' or not review.get('reviewer'):
        raise ValueError('Required independent metric applicability review is missing')
    for name in METRICS:
        entry = contract.get('metrics', {}).get(name, {})
        if not isinstance(entry.get('applicable'), bool) or not entry.get('reason'):
            raise ValueError(f'Required metric applicability missing for {name}')
    return contract


def runtime(root, case, runner, evidence):
    root = Path(root).resolve()
    receipt_path = resolve(root, case['runtime_receipt'])
    receipt = json.loads(receipt_path.read_text())
    dependency = Path(receipt['environment_receipt'])
    if sha(dependency) != receipt['environment_sha256']:
        raise ValueError('External dependency environment receipt SHA differs')
    config, env = runner.environment(dependency, evidence)
    env['PYTHONNOUSERSITE'] = '1'
    env['PYTHONDONTWRITEBYTECODE'] = '1'
    env_without_application = dict(env)
    entry_files = {resolve(root, part).resolve() for part in case['entry'] if part != '{python}' and not part.startswith('-')}
    artifacts = {}
    for relative, expected in receipt['application_artifacts'].items():
        path = resolve(root, relative).resolve()
        if not path.is_relative_to(root) or sha(path) != expected:
            raise ValueError(f'Invalid snapshot application artifact: {relative}')
        artifacts[str(path)] = expected
    if not artifacts:
        raise ValueError('Snapshot application artifact receipt is empty')
    application_prefixes = receipt.get('application_prefixes')
    if not isinstance(application_prefixes, dict):
        raise ValueError('application_prefixes must be an object')
    prefixes = {}
    for key, paths in application_prefixes.items():
        if key not in ('PYTHONPATH', 'LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH'):
            raise ValueError(f'application_prefixes has unsupported group: {key!r}')
        if not isinstance(paths, list):
            raise ValueError(f'application_prefixes[{key!r}] must be a list')
        resolved = []
        for index, path in enumerate(paths):
            location = f'application_prefixes[{key!r}][{index}]'
            if not isinstance(path, str) or not path:
                raise ValueError(f'{location} must be a nonempty string')
            path = resolve(root, path).resolve()
            if not path.is_relative_to(root) or not path.is_dir():
                raise ValueError(f'{location}: Application runtime prefixes must remain inside their snapshot as directories')
            for item in path.rglob('*'):
                if '__pycache__' in item.parts or not item.is_file():
                    continue
                if item.suffix == '.py' or '.so' in item.name:
                    if str(item.resolve()) not in artifacts and item.resolve() not in entry_files:
                        raise ValueError(f'Unreceipted application runtime artifact: {item}')
            resolved.append(str(path))
        prefixes[key] = resolved
        env[key] = os.pathsep.join([*resolved, *([env[key]] if env.get(key) else [])])
    info = {'receipt_sha256': sha(receipt_path), 'environment_receipt': str(dependency.resolve()),
            'environment_sha256': receipt['environment_sha256'], 'environment_files': config['file_sha256'],
            'python': config['python'], 'python_sha256': sha(config['python']),
            'application_artifacts': artifacts, 'application_prefixes': prefixes}
    if case.get('measurement_modes') is not None:
        linked_contract.reject_application_dependencies(config, env_without_application)
        info['linked'] = linked_contract.linked_snapshot(root, case)
    return info, env


def validate_sample(sample, contract=None):
    elapsed = sample['elapsed_ns']
    if isinstance(elapsed, bool) or not isinstance(elapsed, (int, float)) or not math.isfinite(elapsed) or elapsed <= 0:
        raise ValueError('elapsed_ns must be finite positive monotonic duration')
    for field in (*METRICS, 'send_intervals_ns'):
        value = sample[field]
        if contract is not None and field in METRICS:
            applicable = contract['metrics'][field]['applicable']
            if applicable and value is None:
                raise ValueError(f'Required applicable {field} counter unavailable/unmeasured')
            if not applicable and value is not None:
                raise ValueError(f'{field} conflicts with reviewed not-applicable contract')
        if value is None:
            if not sample.get('not_applicable', {}).get(field):
                raise ValueError(f'Null {field} needs not_applicable explanation')
        elif field == 'send_intervals_ns':
            if not isinstance(value, list) or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) or x < 0 for x in value):
                raise ValueError('send_intervals_ns must be nonnegative finite durations')
        elif isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f'{field} must be a nonnegative count or explained null')
    if 'trace' not in sample:
        raise ValueError('Missing behavior trace')
    _strict_json_trace(sample['trace'])



def _load_runner():
    spec=importlib.util.spec_from_file_location('refactor_child',Path(__file__).with_name('run_checks.py'))
    runner=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    return runner


def _launch_linked_triplet(runner, info, runtime_info, env, case, context, side, pair, raw_dir, result, read_load, contract, seen):
    runs,expected=[],{}
    for mode in linked_contract.MODES:
        wanted=linked_contract.expected_mode(context,side,pair,mode,info,runtime_info)
        expected[mode]=wanted
        output=raw_dir/f'{pair:02d}-{side}.{mode}.json'
        process_dir=raw_dir/f'{pair:02d}-{side}.{mode}.process'
        command=[*info['entry'],'--case',case['_name'],'--input',info['input'],'--output',str(output),
                 '--mode',mode,'--context',context['path'],'--side',side,'--pair',str(pair)]
        run={'side':side,'pair':pair,'mode':mode,'warmup':wanted['link']['warmup'],
             'argv':command,'started_ns':time.monotonic_ns(),'load_per_cpu':read_load(),'output':str(output)}
        result['mode_runs'].append(run)
        process=runner.run_child(command,process_dir,env,mode=case['isolation'],cwd=info['root'],timeout=60)
        run.update(returncode=process['returncode'],process_receipt=process,
                   process_receipt_path=str(process_dir/'receipt.json'),finished_ns=time.monotonic_ns(),
                   load_after_per_cpu=read_load())
        (raw_dir/f'{pair:02d}-{side}.{mode}.process.json').write_text(json.dumps(run,indent=2)+'\n')
        if (process['status']!='pass' or type(process.get('returncode')) is not int or process['returncode']!=0
                or process.get('owned_process_alive_after') is not False or process.get('remaining_descendants')):
            result.update(status='fail' if process['status']=='fail' else 'inconclusive',
                          exit_code=1 if process['status']=='fail' else 2,
                          reason=f"Benchmark mode child {process['status']}, code={process['returncode']}; no retry")
            return None
        runs.append(run)
    aggregate=linked_contract.assemble_linked_sample(runs,context,expected,raw_dir,contract,seen,validate_sample)
    (raw_dir/f'{pair:02d}-{side}.json').write_text(json.dumps(aggregate,indent=2)+'\n')
    result['runs'].append({'side':side,'pair':pair,'warmup':expected[linked_contract.MODES[0]]['link']['warmup'],
                           'sample':aggregate,'mode_ids':[expected[r['mode']]['link']['mode_id'] for r in runs]})
    return aggregate


def _compare(baseline, candidate, name, manifest, raw_dir, warmup, samples, load_reader=None, context_path=None, stage='formal'):
    result = {'status': 'inconclusive', 'exit_code': 2, 'case': name, 'runs': [],
              'clock': 'time.monotonic_ns', 'warmup': warmup, 'samples': samples,
              'host': {'uname': list(os.uname()), 'cpus': os.cpu_count()}, 'max_load_per_cpu': 1.0}
    try:
        if stage == 'formal' and (warmup, samples) != (3, 30):
            raise ValueError('Protocol requires --warmup 3 --samples 30')
        manifest = Path(manifest)
        result['manifest_sha256'] = sha(manifest)
        case = dict(json.loads(manifest.read_text())['cases'][name], _name=name)
        linked = linked_contract.linked_case(case)
        if stage == 'calibration' and (not linked or (warmup, samples) != (0, 1)):
            raise ValueError('Calibration requires the separate linked 6-child path')
        if case.get('isolation') not in ('pure', 'external', 'self'):
            raise ValueError('Benchmark requires a reviewed pure/external/self isolation mode')
        runner = _load_runner()
        contract = metric_contract(case)
        result['metric_contract'] = contract
        result['metric_contract_sha256'] = hashlib.sha256(json.dumps(contract, sort_keys=True).encode()).hexdigest()
        raw_dir = Path(raw_dir).resolve()
        raw_dir.mkdir(parents=True, exist_ok=False)
        base_runtime, base_env = runtime(Path(baseline), case, runner, raw_dir / 'baseline-runtime')
        candidate_runtime, candidate_env = runtime(Path(candidate), case, runner, raw_dir / 'candidate-runtime')
        if base_runtime['environment_sha256'] != candidate_runtime['environment_sha256']:
            raise ValueError('Snapshots require the same approved external dependency receipt')
        if base_runtime['python_sha256'] != candidate_runtime['python_sha256']:
            raise ValueError('Snapshot Python interpreters differ')
        # Domain selection is an explicit isolation control, never an import overlay.
        if 'JAKA_TEST_DOMAIN_ID' in os.environ:
            base_env['JAKA_TEST_DOMAIN_ID'] = os.environ['JAKA_TEST_DOMAIN_ID']
            candidate_env['JAKA_TEST_DOMAIN_ID'] = os.environ['JAKA_TEST_DOMAIN_ID']
        result['runtime_receipts'] = {'baseline': base_runtime, 'candidate': candidate_runtime}
        runtime_envs = {'baseline': base_env, 'candidate': candidate_env}
        result['snapshots'] = {'baseline': snapshot(Path(baseline), case, base_runtime['python']), 'candidate': snapshot(Path(candidate), case, candidate_runtime['python'])}
        old, new = result['snapshots']['baseline'], result['snapshots']['candidate']
        if old['input_sha256'] != new['input_sha256']:
            raise ValueError('Benchmark inputs differ')
        if old['compiler_sha256'] != new['compiler_sha256'] or any(old['build_receipt'][key] != new['build_receipt'][key] for key in ('flags', 'compiler_version')):
            raise ValueError('Compiler or build flags differ')
        result['input_sha256'] = old['input_sha256']
        context, seen = None, set()
        if linked:
            if context_path is None:
                raise ValueError('Linked comparison requires immutable controller context')
            context = linked_contract.read_context(context_path, case, result['snapshots'], result['runtime_receipts'], raw_dir, manifest, stage)
            result.update(stage=stage, context=context, mode_runs=[])
        read_load = load_reader or (lambda: os.getloadavg()[0] / max(1, os.cpu_count() or 1))
        abnormal_load = False
        # No caller overlay is inherited; each snapshot has its own receipted runtime.
        for index in range(warmup + samples):
            for side in ('baseline', 'candidate'):
                info = result['snapshots'][side]
                if linked:
                    sample = _launch_linked_triplet(runner, info, result['runtime_receipts'][side], runtime_envs[side],
                        case, context, side, index, raw_dir, result, read_load, contract, seen)
                    if sample is None:
                        return result
                    if ('gc_state' in result and linked_contract.canonical_json(sample['gc_state'])!=
                            linked_contract.canonical_json(result['gc_state'])):
                        raise ValueError('Actual GC state differs across samples/sides')
                    result.setdefault('gc_state',sample['gc_state'])
                    abnormal_load |= index >= warmup and any(r['load_per_cpu'] > result['max_load_per_cpu'] or
                        r['load_after_per_cpu'] > result['max_load_per_cpu']
                        for r in result['mode_runs'][-3:])
                    continue
                output = raw_dir / f'{index:02d}-{side}.json'
                command = [*info['entry'], '--case', name, '--input', info['input'], '--output', str(output)]
                run = {'side': side, 'pair': index, 'warmup': index < warmup, 'argv': command,
                       'started_ns': time.monotonic_ns(), 'load_per_cpu': read_load()}
                result['runs'].append(run)
                abnormal_load |= run['load_per_cpu'] > result['max_load_per_cpu']
                process_dir = raw_dir / f'{index:02d}-{side}.process'
                process = runner.run_child(command, process_dir, runtime_envs[side], mode=case['isolation'], cwd=info['root'], timeout=60)
                run.update(returncode=process['returncode'], process_receipt=process,
                           stdout=(process_dir / 'stdout.log').read_text() if (process_dir / 'stdout.log').exists() else '',
                           stderr=(process_dir / 'stderr.log').read_text() if (process_dir / 'stderr.log').exists() else '')
                run['finished_ns'] = time.monotonic_ns()
                run['load_after_per_cpu'] = read_load()
                abnormal_load |= run['load_after_per_cpu'] > result['max_load_per_cpu']
                (raw_dir / f'{index:02d}-{side}.process.json').write_text(json.dumps(run, indent=2) + '\n')
                if process['status'] != 'pass':
                    result.update(status=process['status'], exit_code=1 if process['status'] == 'fail' else 2,
                                  reason=f"Benchmark child {process['status']}, code={process['returncode']}; no retry")
                    return result
                sample = json.loads(output.read_text())
                run['sample'] = sample
                validate_sample(sample, contract)
            if linked and (stage == 'calibration' or index >= warmup):
                a, b = [r['sample'] for r in result['runs'][-2:]]
                if _strict_json_trace(a['trace']) != _strict_json_trace(b['trace']):
                    return dict(result, status='fail', exit_code=1, reason='Behavior trace differs')
                if a['target_sequence'] != b['target_sequence']:
                    return dict(result, status='fail', exit_code=1, reason='Observer command sequence differs')
                if stage == 'formal':
                    for metric in METRICS:
                        if a[metric] is not None and b[metric] > a[metric]:
                            return dict(result, status='fail', exit_code=1, reason=f'New {metric} detected')
        if linked:
            result['abnormal_load']=abnormal_load
            revalidate_linked(context, case, result, raw_dir, manifest)
        if stage == 'calibration':
            if abnormal_load:
                return dict(result,status='inconclusive',exit_code=2,
                    reason='Abnormal host load prevents calibration attribution; six-child attempt consumed; no retry')
            return dict(result, status='calibration_complete_not_performance_acceptance', exit_code=2,
                        reason='Six linked child artifacts validated; no performance assessment')
        measured = [r for r in result['runs'] if not r['warmup']]
        old_samples = [r['sample'] for r in measured if r['side'] == 'baseline']
        new_samples = [r['sample'] for r in measured if r['side'] == 'candidate']
        result.update(assess([s['elapsed_ns'] for s in old_samples], [s['elapsed_ns'] for s in new_samples], abnormal_load))
        for a, b in zip(old_samples, new_samples):
            if _strict_json_trace(a['trace']) != _strict_json_trace(b['trace']):
                return dict(result, status='fail', exit_code=1, reason='Behavior trace differs')
            for metric in METRICS:
                if (a[metric] is None) != (b[metric] is None):
                    return dict(result, status='inconclusive', exit_code=2, reason=f'{metric} applicability differs')
                if a[metric] is not None and b[metric] > a[metric]:
                    return dict(result, status='fail', exit_code=1, reason=f'New {metric} detected')
        # Verify inputs, executables and receipts did not mutate during sampling.
        for side, info in result['snapshots'].items():
            current = snapshot(Path(info['root']), case, result['runtime_receipts'][side]['python'])
            runtime_info = result['runtime_receipts'][side]
            if sha(Path(runtime_info['environment_receipt'])) != runtime_info['environment_sha256'] or any(sha(Path(path)) != expected for path, expected in runtime_info['environment_files'].items()):
                return dict(result, status='inconclusive', exit_code=2, reason=f'{side} external environment changed')
            if any(sha(Path(path)) != expected for path, expected in runtime_info['application_artifacts'].items()):
                return dict(result, status='inconclusive', exit_code=2, reason=f'{side} application artifacts changed')
            if sha(resolve(Path(info['root']), case['runtime_receipt'])) != runtime_info['receipt_sha256']:
                return dict(result, status='inconclusive', exit_code=2, reason=f'{side} runtime receipt changed')
            if current != info:
                return dict(result, status='inconclusive', exit_code=2, reason=f'{side} snapshot changed during benchmark')
        return result
    except (OSError, ValueError, KeyError, TypeError) as exc:
        return dict(result, status='inconclusive', exit_code=2, reason=str(exc))


def revalidate_linked(context, case, result, raw_dir, manifest):
    current_runtime = {}
    for side, info in result['snapshots'].items():
        runtime_info = result['runtime_receipts'][side]
        if sha(resolve(Path(info['root']), case['runtime_receipt'])) != runtime_info['receipt_sha256']:
            raise ValueError('Runtime receipt changed during linked replay')
        if sha(Path(runtime_info['environment_receipt'])) != runtime_info['environment_sha256']:
            raise ValueError('External environment receipt changed during linked replay')
        if any(sha(Path(path)) != value for path,value in runtime_info['environment_files'].items()):
            raise ValueError('External dependency changed during linked replay')
        if any(sha(Path(path)) != value for path,value in runtime_info['application_artifacts'].items()):
            raise ValueError('Application artifact changed during linked replay')
        linked = linked_contract.linked_snapshot(info['root'],case)
        if linked != runtime_info['linked'] or snapshot(Path(info['root']),case,runtime_info['python']) != info:
            raise ValueError('Source/model/snapshot closure changed during linked replay')
        current_runtime[side] = dict(runtime_info, linked=linked)
    current = linked_contract.read_context(context['path'],case,result['snapshots'],current_runtime,raw_dir,manifest,context['data']['stage'])
    if current != context:
        raise ValueError('Context/source-pair changed during linked replay')
    # Re-read every mode, receipt and referenced raw file rather than trusting
    # an earlier parsed child declaration or overwritable path.
    seen = set()
    for run in result['runs']:
        side,pair = run['side'],run['pair']
        modes = [r for r in result['mode_runs'] if r['side']==side and r['pair']==pair]
        for mode in linked_contract.MODES:
            link = run['sample']['linked_modes'][mode]
            linked_contract.output_file(link['output_path'],raw_dir,link['output_sha256'])
            linked_contract.output_file(link['process_receipt_path'],raw_dir,link['process_receipt_sha256'])
        expected = {mode:linked_contract.expected_mode(context,side,pair,mode,result['snapshots'][side],current_runtime[side]) for mode in linked_contract.MODES}
        assembled = linked_contract.assemble_linked_sample(modes,context,expected,raw_dir,result['metric_contract'],seen,validate_sample)
        if assembled != run['sample']:
            raise ValueError('Linked sample changed after assembly')


def compare(baseline, candidate, name, manifest, raw_dir, warmup, samples, load_reader=None, context_path=None):
    # Formal protocol remains exactly 3 warmups + 30 matched pairs.
    return _compare(baseline,candidate,name,manifest,raw_dir,warmup,samples,load_reader,context_path,'formal')


def preflight_linked(baseline, candidate, name, manifest, raw_dir, context_path, load_reader=None):
    # Separate finite calibration, deliberately never enters assess().
    return _compare(baseline,candidate,name,manifest,raw_dir,0,1,load_reader,context_path,'calibration')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--candidate', type=Path, required=True)
    parser.add_argument('--case', required=True)
    parser.add_argument('--warmup', type=int, default=3)
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, default=Path(__file__).with_name('hotspots.json'))
    parser.add_argument('--context', type=Path)
    parser.add_argument('--preflight-linked', action='store_true', help='Exactly six controller-released linked calibration children; never performance acceptance')
    args = parser.parse_args()
    if args.output.exists():
        print('Refusing to overwrite existing performance evidence', file=sys.stderr)
        return 2
    if args.preflight_linked:
        result = preflight_linked(args.baseline,args.candidate,args.case,args.manifest,args.output.with_suffix('.raw'),args.context)
    else:
        result = compare(args.baseline,args.candidate,args.case,args.manifest,args.output.with_suffix('.raw'),args.warmup,args.samples,context_path=args.context)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps({'status': result['status'], 'reason': result.get('reason'), 'report': str(args.output)}))
    return result['exit_code']


if __name__ == '__main__':
    raise SystemExit(main())
