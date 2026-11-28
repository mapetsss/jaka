"""A1 supplemental work gate; finite JSON fixtures, never lifecycle/ROS execution.

Public result: JSON-compatible dict with status PASS/INCONCLUSIVE and exit_code
0/2. Every artifact must remain byte-identical and identifiable in the proof.
"""
import copy
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
TOOL = ROOT / 'scripts/refactor/action_work_identity.py'


def gate():
    # Intentional requested-API-absence RED, without an import collection error.
    assert TOOL.is_file(), 'A1 action_work_identity.check_pairs is not implemented'
    spec = importlib.util.spec_from_file_location('action_work_identity', TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert callable(getattr(module, 'check_pairs', None)), 'check_pairs API is absent'
    return module


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_json(path, value):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(value, indent=2) + '\n')


def read_json(path):
    return json.loads(Path(path).read_text())


def scenario(name, side, route, polls, callbacks, regions):
    # Literal fixture shape read from execution_refactor_benchmark.cpp. These
    # are retained facts, not a second implementation of cancellation policy.
    local = {'success': False, 'error': 6, 'backend_error_code': 0,
             'status': 3, 'message': 'cancel requested before submission'}
    if side == 'legacy':
        local['stop_confirmed'] = True
    else:
        local['evidence'] = {'submission': 0, 'stop': 0}  # NotSubmitted/Unobserved
    signals = [{'event': 'cancel_request', 'uuid': 'a10001', 'code': 0}]
    return {
        'name': name, 'side': side, 'backend_route': route,
        'measurement_scope': 'actual lifecycle decisions; fixture transport excluded',
        'local': local, 'backend_at_local_return': None,
        'backend_after_delivery': None, 'cancel_receipt': None,
        'fences': ['allowed'], 'send_attempts': 0, 'cancel_attempts': 0,
        'interrupt_attempts': 0, 'polls': polls, 'callbacks': callbacks,
        'regions': regions, 'elapsed_ns': 100, 'fixture_wait_ns': 20,
        'allocations': None, 'locks': None, 'threads': None,
        'sdk_calls': None, 'sdk_reads': None,
        'sdk_reason': 'not applicable: no SDK link or call',
        'callback_kind_entries': {'goal_response_callback': 0,
                                  'result_callback': 0, 'cancel_response_callback': 0},
        'known_N_callback_kind_coverage': {'goal_response_callback': 0,
                                         'result_callback': 0, 'cancel_response_callback': 0},
        'callback_hook_pause_depth_max': {'goal_response_callback': 0,
                                         'result_callback': 0, 'cancel_response_callback': 0},
        'stable_signals': signals,
        'full_events': [dict(signals[0], steady_ns=12345, measured=False)],
    }


def sample_pair(directory, index=0):
    pair = {'index': index}
    for label, side, identity in [('baseline', 'legacy', 'a'), ('candidate', 'typed', 'b')]:
        raw_path = directory / label / f'{index}.json'
        observer_path = raw_path.with_suffix('.json.observer.json')
        rows = [scenario('canceled_before_send', side, 'native_wrapper', 0, 0, 2),
                scenario('common_explicit_cancel', side, 'common_with_native_decoder', 2, 3, 9)]
        linkage = {
            'input_sha256': '1' * 64,
            'region_contract': 'a1-actual-lifecycle-decisions-rpc-routes-v2',
            'measurement_source': '/frozen/measurement.hpp', 'measurement_sha256': '2' * 64,
            'observer_source': '/frozen/observer.cpp', 'observer_source_sha256': '3' * 64,
            'snapshot_root': f'/snapshots/{label}', 'executable_sha256': identity * 64,
            'source_overlay_sha256': identity * 64,
            'native_decoder_source_sha256': identity * 64,
            'native_decoder_fragment_sha256': identity * 64,
            'build_receipt_sha256': identity * 64, 'runtime_receipt_sha256': identity * 64,
            'isolation': 'external', 'measured_thread_model': 'single-thread actual decisions',
        }
        trace = [{'name': r['name'], 'backend_route': r['backend_route'],
                  'signals': r['stable_signals']} for r in rows]
        raw = {'side': side, 'instrumentation': 'raw', 'trace': trace,
               'side_specific_evidence': rows, 'linkage': linkage,
               'status': 'sample_collected_not_performance_acceptance', 'elapsed_ns': 200,
               'allocations': 4, 'locks': 5, 'threads': 0, 'sdk_calls': None, 'sdk_reads': None,
               'send_intervals_ns': None,
               'not_applicable': {'sdk_calls': 'no SDK', 'sdk_reads': 'no SDK',
                                  'send_intervals_ns': 'no periodic send cadence'}}
        observer = copy.deepcopy(raw)
        observer.update(instrumentation='observer', elapsed_ns=900)
        observer['linkage']['executable_sha256'] = ('c' if side == 'legacy' else 'd') * 64
        observer['calibration'] = {'failure_count': 0, 'status': 'PASS_measurement_calibration_only'}
        for row in observer['side_specific_evidence']:
            row.update(elapsed_ns=450, fixture_wait_ns=90, allocations=2, locks=3, threads=0)
            row['full_events'][0]['steady_ns'] = 99999
        write_json(observer_path, observer)
        raw['observer_artifact'] = str(observer_path)
        raw['observer_artifact_sha256'] = digest(observer_path)
        raw['observer_executable_sha256'] = observer['linkage']['executable_sha256']
        write_json(raw_path, raw)
        pair[label] = str(raw_path)
    return pair


def change_side(pair, label, transform, both=True):
    """Change fixture facts and rehash owned observer, never bypass its real file."""
    raw = read_json(pair[label])
    transform(raw)
    if both:
        observer = read_json(raw['observer_artifact'])
        transform(observer)
        write_json(raw['observer_artifact'], observer)
        raw['observer_artifact_sha256'] = digest(raw['observer_artifact'])
    write_json(pair[label], raw)


def assert_inconclusive(proof, *reason_terms):
    assert proof['status'] == 'INCONCLUSIVE'
    assert proof['exit_code'] == 2
    reason = json.dumps(proof).lower()
    for term in reason_terms:
        assert term.lower() in reason


def assert_retained(proof, pairs):
    serialized = json.dumps(proof)
    for pair in pairs:
        for label in ['baseline', 'candidate']:
            raw_path = Path(pair[label])
            assert str(raw_path) in serialized
            if raw_path.is_file():
                assert digest(raw_path) in serialized
                try:
                    raw = read_json(raw_path)
                except (ValueError, UnicodeError):
                    continue
                if isinstance(raw, dict) and isinstance(raw.get('observer_artifact'), str):
                    observer = Path(raw['observer_artifact'])
                    assert str(observer) in serialized
                    if observer.is_file():
                        assert digest(observer) in serialized


def test_equal_work_preserves_literal_legacy_true_and_typed_unobserved(tmp_path):
    tool = gate()
    pair = sample_pair(tmp_path)
    paths = [Path(pair[s]) for s in ['baseline', 'candidate']]
    paths += [Path(read_json(p)['observer_artifact']) for p in paths]
    before = {p: p.read_bytes() for p in paths}
    proof = tool.check_pairs([pair], 1)
    assert proof['status'] == 'PASS' and proof['exit_code'] == 0
    assert_retained(proof, [pair])
    assert {p: p.read_bytes() for p in paths} == before
    assert read_json(paths[0])['side_specific_evidence'][0]['local']['stop_confirmed'] is True
    assert read_json(paths[1])['side_specific_evidence'][0]['local']['evidence'] == {'submission': 0, 'stop': 0}
    assert 'performance PASS' not in json.dumps(proof)


@pytest.mark.parametrize('field,value', [('polls', 3), ('callbacks', 4), ('regions', 10)])
def test_stable_transport_cannot_hide_one_field_work_mismatch(tmp_path, field, value):
    tool = gate()
    pair = sample_pair(tmp_path)
    change_side(pair, 'candidate', lambda d: d['side_specific_evidence'][1].update({field: value}))
    assert read_json(pair['baseline'])['trace'] == read_json(pair['candidate'])['trace']
    proof = tool.check_pairs([pair], 1)
    assert_inconclusive(proof, '0', 'common_explicit_cancel', field)
    assert_retained(proof, [pair])


@pytest.mark.parametrize('field', ['polls', 'callbacks', 'regions'])
@pytest.mark.parametrize('invalid', [True, 1.0, '1', -1, None])
def test_invalid_count_is_not_coerced_or_accepted_by_equality(tmp_path, field, invalid):
    tool = gate()
    pair = sample_pair(tmp_path)
    for side in ['baseline', 'candidate']:
        change_side(pair, side, lambda d: d['side_specific_evidence'][0].update({field: invalid}))
    assert_inconclusive(tool.check_pairs([pair], 1), '0', 'canceled_before_send', field)


@pytest.mark.parametrize('field', ['polls', 'callbacks', 'regions'])
def test_missing_count_is_inconclusive(tmp_path, field):
    tool = gate()
    pair = sample_pair(tmp_path)
    change_side(pair, 'candidate', lambda d: d['side_specific_evidence'][0].pop(field))
    assert_inconclusive(tool.check_pairs([pair], 1), 'canceled_before_send', field)


@pytest.mark.parametrize('alteration', ['route', 'reorder', 'missing', 'duplicate'])
def test_route_or_ordered_unique_scenario_identity_must_match(tmp_path, alteration):
    tool = gate()
    pair = sample_pair(tmp_path)
    def alter(d):
        rows = d['side_specific_evidence']
        if alteration == 'route':
            rows[0]['backend_route'] = 'common_with_native_decoder'
        elif alteration == 'reorder':
            rows.reverse()
        elif alteration == 'missing':
            rows.pop()
        else:
            rows.append(copy.deepcopy(rows[0]))
    change_side(pair, 'candidate', alter)
    proof = tool.check_pairs([pair], 1)
    assert_inconclusive(proof, '0', 'scenario' if alteration != 'route' else 'backend_route')


@pytest.mark.parametrize('field', ['trace', 'local', 'fences', 'polls', 'stable_signals', 'callback_kind_entries'])
def test_same_side_observer_literal_facts_cannot_disagree(tmp_path, field):
    tool = gate()
    pair = sample_pair(tmp_path)
    def alter(d):
        if field == 'trace':
            d['trace'][0]['signals'][0]['code'] = 9
        else:
            row = d['side_specific_evidence'][0]
            if field == 'local':
                row['local']['stop_confirmed'] = False
            elif field == 'fences':
                row['fences'] = ['blocked']
            elif field == 'polls':
                row['polls'] = 1
            elif field == 'callback_kind_entries':
                row[field]['goal_response_callback'] = 1
            else:
                row[field][0]['code'] = 9
    change_side(pair, 'baseline', alter, both=False)
    assert_inconclusive(tool.check_pairs([pair], 1), '0', 'baseline', field)


@pytest.mark.parametrize('field', ['input_sha256', 'region_contract', 'measurement_sha256', 'observer_source_sha256'])
def test_cross_side_shared_linkage_must_match(tmp_path, field):
    tool = gate()
    pair = sample_pair(tmp_path)
    change_side(pair, 'candidate', lambda d: d['linkage'].update({field: 'e' * 64}))
    assert_inconclusive(tool.check_pairs([pair], 1), '0', field)


@pytest.mark.parametrize('problem', ['missing_file', 'changed_file', 'missing_hash', 'wrong_hash', 'malformed'])
def test_owned_observer_file_and_actual_hash_are_required(tmp_path, problem):
    tool = gate()
    pair = sample_pair(tmp_path)
    raw = read_json(pair['candidate'])
    observer = Path(raw['observer_artifact'])
    if problem == 'missing_file':
        observer.unlink()
    elif problem == 'changed_file':
        observer.write_text(observer.read_text() + ' ')
    elif problem == 'missing_hash':
        raw.pop('observer_artifact_sha256')
    elif problem == 'wrong_hash':
        raw['observer_artifact_sha256'] = '0' * 64
    else:
        observer.write_text('{malformed')
        raw['observer_artifact_sha256'] = digest(observer)
    write_json(pair['candidate'], raw)
    proof = tool.check_pairs([pair], 1)
    assert_inconclusive(proof, '0', 'candidate', 'observer')
    assert_retained(proof, [pair])


@pytest.mark.parametrize('problem', ['missing', 'duplicate', 'reordered', 'bool_index', 'float_index'])
def test_all_expected_indices_required_in_order_including_warmups(tmp_path, problem):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(3)]
    if problem == 'missing':
        pairs.pop(0)
    elif problem == 'duplicate':
        pairs[1]['index'] = 0
    elif problem == 'reordered':
        pairs.reverse()
    else:
        pairs[0]['index'] = False if problem == 'bool_index' else 0.0
    proof = tool.check_pairs(pairs, 3)
    assert_inconclusive(proof, 'index')
    assert_retained(proof, pairs)


@pytest.mark.parametrize('expected', [0, -1, True, 1.0, '1', None])
def test_expected_pairs_is_strict_finite_positive_integer(tmp_path, expected):
    tool = gate()
    pair = sample_pair(tmp_path)
    assert_inconclusive(tool.check_pairs([pair], expected), 'expected_pairs')


def test_complete_33_pair_proof_retains_every_raw_and_observer(tmp_path):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(33)]
    proof = tool.check_pairs(pairs, 33)
    assert proof['status'] == 'PASS' and proof['exit_code'] == 0
    assert_retained(proof, pairs)
    # Warmup is explicit sample index 0, and cannot be silently excluded.
    change_side(pairs[0], 'candidate', lambda d: d['side_specific_evidence'][0].update(polls=1))
    assert_inconclusive(tool.check_pairs(pairs, 33), '0', 'polls')


@pytest.mark.parametrize('problem', ['missing', 'malformed', 'nonobject'])
def test_bad_raw_still_retains_every_available_artifact_identity(tmp_path, problem):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    path = Path(pairs[0]['baseline'])
    if problem == 'missing':
        path.unlink()
    else:
        path.write_text('{bad' if problem == 'malformed' else '[]')
    proof = tool.check_pairs(pairs, 2)
    assert_inconclusive(proof, '0', 'baseline')
    assert_retained(proof, pairs)  # Pair 1 remains receipted after pair 0 failure.


@pytest.mark.parametrize('problem', ['ok', 'mismatch', 'bad_pairs_json'])
def test_cli_saves_proof_and_uses_only_work_identity_0_or_inconclusive_2(tmp_path, problem):
    gate()
    pair = sample_pair(tmp_path)
    pairs_path, output = tmp_path / 'pairs.json', tmp_path / 'proof.json'
    if problem == 'mismatch':
        change_side(pair, 'candidate', lambda d: d['side_specific_evidence'][1].update(callbacks=99))
    if problem == 'bad_pairs_json':
        pairs_path.write_text('{bad')
    else:
        write_json(pairs_path, [pair])
    result = subprocess.run([sys.executable, str(TOOL), '--pairs', str(pairs_path),
                             '--expected-pairs', '1', '--output', str(output)],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == (0 if problem == 'ok' else 2), result.stderr
    assert output.is_file(), 'INCONCLUSIVE must also save a reviewable proof'
    proof = read_json(output)
    assert proof['exit_code'] == result.returncode
    assert proof['status'] == ('PASS' if problem == 'ok' else 'INCONCLUSIVE')
    assert 'performance PASS' not in output.read_text() + result.stdout + result.stderr
    if problem != 'bad_pairs_json':
        assert_retained(proof, [pair])


@pytest.mark.parametrize('alias_kind', ['symlink', 'dotdot', 'hardlink'])
def test_fix1_raw_alias_cannot_count_as_an_independent_pair(tmp_path, alias_kind):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    original = Path(pairs[0]['baseline'])
    alias = tmp_path / ('raw-' + alias_kind + '.json')
    if alias_kind == 'symlink':
        alias.symlink_to(original)
    elif alias_kind == 'hardlink':
        alias.hardlink_to(original)
    else:
        traversal = original.parent / 'traversal'
        traversal.mkdir()
        alias = traversal / '..' / original.name
    pairs[1]['baseline'] = str(alias)
    proof = tool.check_pairs(pairs, 2)
    assert_inconclusive(proof, 'duplicate', 'baseline')
    assert any('duplicate' in entry['reason'].lower() and
               'raw' in (entry['field'] + ' ' + entry['reason']).lower()
               for entry in proof['issues']), 'Actual raw reuse needs its own diagnostic'
    assert_retained(proof, pairs)


@pytest.mark.parametrize('alias_kind', ['same_path', 'symlink', 'hardlink'])
def test_fix1_independent_raws_cannot_reuse_one_owned_observer(tmp_path, alias_kind):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    first = read_json(pairs[0]['baseline'])
    original = Path(first['observer_artifact'])
    alias = original
    if alias_kind != 'same_path':
        alias = tmp_path / ('observer-' + alias_kind + '.json')
        if alias_kind == 'symlink':
            alias.symlink_to(original)
        else:
            alias.hardlink_to(original)
    second = read_json(pairs[1]['baseline'])
    second['observer_artifact'] = str(alias)
    second['observer_artifact_sha256'] = digest(alias)
    write_json(pairs[1]['baseline'], second)
    proof = tool.check_pairs(pairs, 2)
    assert_inconclusive(proof, 'duplicate', 'observer')
    assert any('duplicate' in entry['reason'].lower() and
               'observer' in (entry['field'] + ' ' + entry['reason']).lower()
               for entry in proof['issues']), 'Owned observer reuse needs its own diagnostic'
    assert_retained(proof, pairs)


def test_fix1_distinct_samples_with_identical_observer_bytes_remain_eligible(tmp_path):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    first = Path(read_json(pairs[0]['baseline'])['observer_artifact'])
    second = Path(read_json(pairs[1]['baseline'])['observer_artifact'])
    assert first.read_bytes() == second.read_bytes()
    assert (first.stat().st_dev, first.stat().st_ino) != (second.stat().st_dev, second.stat().st_ino)
    proof = tool.check_pairs(pairs, 2)
    assert proof['status'] == 'PASS' and proof['exit_code'] == 0
    assert_retained(proof, pairs)


def assert_overflow_survivors(proof, pairs):
    # Baseline 0 is invalid; candidate 0 and both artifacts of pair 1 are real.
    serialized = json.dumps(proof, allow_nan=False)
    for path in [pairs[0]['candidate'], pairs[1]['baseline'], pairs[1]['candidate']]:
        assert path in serialized and digest(path) in serialized
        observer = read_json(path)['observer_artifact']
        assert observer in serialized and digest(observer) in serialized


def test_fix1_api_overflowing_path_returns_json_compatible_inconclusive_with_survivors(tmp_path):
    tool = gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    pairs[0]['baseline'] = float('inf')  # JSON number 1e999 decodes to this value.
    proof = tool.check_pairs(pairs, 2)
    assert_inconclusive(proof, 'baseline')
    assert_overflow_survivors(proof, pairs)


def test_fix1_cli_overflowing_json_path_saves_inconclusive_with_survivors(tmp_path):
    gate()
    pairs = [sample_pair(tmp_path, i) for i in range(2)]
    pairs[0]['baseline'] = 'OVERFLOW_NUMBER'
    pairs_path, output = tmp_path / 'overflow-pairs.json', tmp_path / 'overflow-proof.json'
    pairs_path.write_text(json.dumps(pairs).replace('"OVERFLOW_NUMBER"', '1e999'))
    result = subprocess.run([sys.executable, str(TOOL), '--pairs', str(pairs_path),
                             '--expected-pairs', '2', '--output', str(output)],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 2, result.stderr
    assert output.is_file(), 'Overflowing numeric path must still save its proof'
    proof = read_json(output)
    assert_inconclusive(proof, 'baseline')
    assert_overflow_survivors(proof, pairs)
