#!/usr/bin/env python3
"""Supplemental A1 work identity proof over explicit, already collected pairs.

This reads files only. PASS establishes work identity, never performance
acceptance. It does not execute, sample, exclude warmups, or assess latency.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path


COUNTS = ('polls', 'callbacks', 'regions')
ROW_COUNTS = COUNTS + ('send_attempts', 'cancel_attempts', 'interrupt_attempts')
LITERAL_ROW_FIELDS = ('side', 'measurement_scope', 'local', 'backend_at_local_return',
                      'backend_after_delivery', 'cancel_receipt', 'fences',
                      'full_events', 'stable_signals', 'callback_kind_entries',
                      'known_N_callback_kind_coverage', 'callback_hook_pause_depth_max')
SHARED_LINKAGE = ('input_sha256', 'region_contract', 'measurement_sha256',
                  'observer_source_sha256')
SAME_SIDE_LINKAGE = ('snapshot_root', 'input_sha256', 'source_overlay_sha256',
                     'measurement_sha256', 'native_decoder_source_sha256',
                     'native_decoder_fragment_sha256', 'observer_source_sha256',
                     'build_receipt_sha256', 'runtime_receipt_sha256',
                     'region_contract', 'isolation')
# These are the actual harness's non-comparable per-row measurements. Literal
# evidence, callback-kind facts, event identity/order and work counts remain.
ROW_METRICS = ('elapsed_ns', 'fixture_wait_ns', 'allocations', 'locks', 'threads')


def _literal(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _reject_constant(value):
    raise ValueError('non-finite JSON value: ' + value)


def _stable_row(row):
    stable = {k: v for k, v in row.items() if k not in ROW_METRICS}
    events = stable.get('full_events')
    if isinstance(events, list):
        stable['full_events'] = [
            {k: v for k, v in event.items() if k != 'steady_ns'}
            if isinstance(event, dict) else event for event in events]
    return stable


def check_pairs(pairs, expected_pairs):
    """Return a JSON-compatible dict; every invalid/mismatched proof exits 2."""
    proof = {'purpose': 'A1 work identity only; no performance acceptance',
             'status': 'INCONCLUSIVE', 'exit_code': 2,
             'expected_pairs': (expected_pairs if type(expected_pairs) in (int, str, bool, type(None))
                                else repr(expected_pairs)), 'pairs': [], 'issues': []}
    seen_artifacts = {}

    def issue(index, side, scenario, field, reason):
        proof['issues'].append({'pair': index, 'side': side, 'scenario': scenario,
                                'field': field, 'reason': reason})

    def read_artifact(path, index, side, kind):
        # An invalid JSON numeric path can decode to infinity (e.g. 1e999).
        # Keep its diagnostic representation without leaking a non-JSON value.
        receipt = {'path': path if isinstance(path, str) else repr(path), 'sha256': None}
        if not isinstance(path, str) or not path:
            issue(index, side, None, kind, 'missing or invalid artifact path')
            return receipt
        try:
            with Path(path).open('rb') as stream:
                data = stream.read()
                stat = os.fstat(stream.fileno())
            receipt['sha256'] = hashlib.sha256(data).hexdigest()
            resolved = str(Path(path).resolve())
            receipt['file_identity'] = {'resolved_path': resolved,
                                        'device': stat.st_dev, 'inode': stat.st_ino}
            identities = (('resolved', resolved), ('inode', stat.st_dev, stat.st_ino))
            previous = next((seen_artifacts[key] for key in identities
                             if key in seen_artifacts), None)
            if previous is not None:
                issue(index, side, None, kind + '.identity',
                      'duplicate actual ' + kind + ' artifact; first reference: ' + previous)
            for key in identities:
                seen_artifacts.setdefault(key, f'pair {index} {side} {kind} {path}')
        except (OSError, ValueError) as error:
            issue(index, side, None, kind, str(error))
            return receipt
        try:
            artifact = json.loads(data, parse_constant=_reject_constant)
            if not isinstance(artifact, dict):
                raise ValueError('artifact must be a JSON object')
            _literal(artifact)  # Also reject overflowing JSON exponents.
            # Preserve full literal old/new evidence and every available linkage
            # identity. SHA is of original bytes, never a normalized serialization.
            receipt['artifact'] = artifact
        except (ValueError, UnicodeError) as error:
            issue(index, side, None, kind, 'malformed artifact: ' + str(error))
        return receipt

    def validate_rows(artifact, index, side, kind):
        rows = artifact.get('side_specific_evidence')
        if not isinstance(rows, list) or not rows:
            issue(index, side, None, kind + '.side_specific_evidence',
                  'missing or empty scenario list')
            return None
        names = set()
        for position, row in enumerate(rows):
            if not isinstance(row, dict):
                issue(index, side, position, kind + '.scenario', 'scenario must be an object')
                continue
            name = row.get('name')
            if not isinstance(name, str) or not name or name in names:
                issue(index, side, position, kind + '.scenario.name',
                      'missing, invalid or duplicate scenario name')
            if isinstance(name, str):
                names.add(name)
            for field in LITERAL_ROW_FIELDS:
                if field not in row:
                    issue(index, side, name, kind + '.' + field, 'missing literal scenario fact')
            route = row.get('backend_route')
            if route not in ('native_wrapper', 'common_with_native_decoder'):
                issue(index, side, name, kind + '.backend_route', 'missing or invalid route')
            for field in ROW_COUNTS:
                if type(row.get(field)) is not int or row[field] < 0:
                    issue(index, side, name, kind + '.' + field,
                          'counter must be an integer >= 0, without coercion')
            for field in ('callback_kind_entries', 'known_N_callback_kind_coverage',
                          'callback_hook_pause_depth_max'):
                values = row.get(field)
                if not isinstance(values, dict) or not values or any(
                        type(value) is not int or value < 0 for value in values.values()):
                    issue(index, side, name, kind + '.' + field, 'invalid callback count facts')
        return rows

    def validate_linkage(artifact, index, side, kind):
        linkage = artifact.get('linkage')
        if not isinstance(linkage, dict):
            issue(index, side, None, kind + '.linkage', 'missing linkage object')
            return {}
        for field in SAME_SIDE_LINKAGE + ('executable_sha256', 'measurement_source', 'observer_source'):
            value = linkage.get(field)
            if not isinstance(value, str) or not value:
                issue(index, side, None, kind + '.linkage.' + field,
                      'missing or invalid linkage identity')
            elif field.endswith('sha256') and (
                    len(value) != 64 or any(c not in '0123456789abcdef' for c in value)):
                issue(index, side, None, kind + '.linkage.' + field, 'invalid SHA256')
        return linkage

    def inspect_side(path, index, side):
        raw_receipt = read_artifact(path, index, side, 'raw')
        raw = raw_receipt.get('artifact')
        if raw is None:
            return raw_receipt, None, {}
        raw_rows = validate_rows(raw, index, side, 'raw')
        linkage = validate_linkage(raw, index, side, 'raw')
        observer = read_artifact(raw.get('observer_artifact'), index, side, 'observer')
        observer['expected_sha256'] = raw.get('observer_artifact_sha256')
        raw_receipt['observer'] = observer
        if not isinstance(observer['expected_sha256'], str) or (
                observer['sha256'] != observer['expected_sha256']):
            issue(index, side, None, 'observer_artifact_sha256',
                  'owned observer actual SHA256 differs or expected hash is missing')
        observed = observer.get('artifact')
        if observed is None:
            return raw_receipt, raw_rows, linkage
        observed_rows = validate_rows(observed, index, side, 'observer')
        observed_linkage = validate_linkage(observed, index, side, 'observer')
        for artifact, kind in ((raw, 'raw'), (observed, 'observer')):
            if artifact.get('instrumentation') != kind:
                issue(index, side, None, 'instrumentation', 'wrong raw/owned observer mode')
        if not isinstance(raw.get('side'), str) or raw.get('side') != observed.get('side'):
            issue(index, side, None, 'side', 'raw/owned observer literal side differs or is missing')
        if (not isinstance(raw.get('trace'), list) or not isinstance(observed.get('trace'), list) or
                _literal(raw['trace']) != _literal(observed['trace'])):
            issue(index, side, None, 'trace', 'raw/owned observer stable trace differs or is missing')
        for field in SAME_SIDE_LINKAGE:
            if field not in linkage or field not in observed_linkage or linkage[field] != observed_linkage[field]:
                issue(index, side, None, 'linkage.' + field, 'raw/owned observer linkage differs')
        if raw.get('observer_executable_sha256') != observed_linkage.get('executable_sha256'):
            issue(index, side, None, 'observer_executable_sha256', 'owned observer executable identity differs')
        if raw_rows is not None and observed_rows is not None:
            if len(raw_rows) != len(observed_rows):
                issue(index, side, None, 'scenario', 'raw/owned observer scenario count differs')
            for position, (row, observed_row) in enumerate(zip(raw_rows, observed_rows)):
                if not isinstance(row, dict) or not isinstance(observed_row, dict):
                    continue
                stable, observed_stable = _stable_row(row), _stable_row(observed_row)
                for field in sorted(set(stable) | set(observed_stable)):
                    if (field not in stable or field not in observed_stable or
                            _literal(stable[field]) != _literal(observed_stable[field])):
                        issue(index, side, row.get('name', position), field,
                              'raw/owned observer literal stable scenario fact differs')
        return raw_receipt, raw_rows, linkage

    valid_expected = type(expected_pairs) is int and expected_pairs > 0
    if not valid_expected:
        issue(None, None, None, 'expected_pairs', 'expected_pairs must be a finite positive integer')
    if not isinstance(pairs, list):
        issue(None, None, None, 'pairs', 'pairs must be an ordered list')
        return proof
    if valid_expected and len(pairs) != expected_pairs:
        issue(None, None, None, 'index', 'pair count differs from expected complete index range')
    seen_indices = set()
    for position, pair in enumerate(pairs):
        if not isinstance(pair, dict):
            issue(position, None, None, 'pair', 'pair must be an object')
            continue
        index = pair.get('index')
        record = {'index': index if type(index) in (int, str, bool, type(None)) else repr(index)}
        proof['pairs'].append(record)
        if type(index) is not int or index != position or index in seen_indices:
            issue(position, None, None, 'index', 'missing, invalid, duplicate or reordered pair index')
        if type(index) is int:
            seen_indices.add(index)
        sides = {}
        for side in ('baseline', 'candidate'):
            path = pair.get(side)
            receipt, rows, linkage = inspect_side(path, position, side)
            record[side] = receipt
            sides[side] = (rows, linkage)
        old_rows, old_link = sides['baseline']
        new_rows, new_link = sides['candidate']
        for field in SHARED_LINKAGE:
            if field not in old_link or field not in new_link or old_link[field] != new_link[field]:
                issue(position, None, None, 'linkage.' + field, 'cross-side shared linkage differs or is missing')
        if old_rows is None or new_rows is None:
            continue
        if len(old_rows) != len(new_rows):
            issue(position, None, None, 'scenario', 'cross-side scenario count differs')
        for ordinal, (old, new) in enumerate(zip(old_rows, new_rows)):
            if not isinstance(old, dict) or not isinstance(new, dict):
                continue
            for field in ('name', 'backend_route') + COUNTS:
                if field not in old or field not in new or _literal(old[field]) != _literal(new[field]):
                    issue(position, None, old.get('name', ordinal), 'scenario.' + field,
                          'cross-side ordered scenario work identity differs')
    if not proof['issues']:
        proof.update(status='PASS', exit_code=0)
    return proof


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pairs', required=True)
    parser.add_argument('--expected-pairs', required=True)
    parser.add_argument('--output', required=True)
    args = parser.parse_args(argv)
    try:
        expected = int(args.expected_pairs)
    except ValueError:
        expected = args.expected_pairs
    try:
        pairs_bytes = Path(args.pairs).read_bytes()
        pairs = json.loads(pairs_bytes, parse_constant=_reject_constant)
        proof = check_pairs(pairs, expected)
    except (OSError, ValueError, UnicodeError) as error:
        proof = {'purpose': 'A1 work identity only; no performance acceptance',
                 'status': 'INCONCLUSIVE', 'exit_code': 2, 'pairs_path': args.pairs,
                 'issues': [{'field': 'pairs', 'reason': str(error)}]}
    proof['pairs_path'] = args.pairs
    if 'pairs_bytes' in locals():
        proof['pairs_sha256'] = hashlib.sha256(pairs_bytes).hexdigest()
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(proof, indent=2, allow_nan=False) + '\n')
    return proof['exit_code']


if __name__ == '__main__':
    raise SystemExit(main())
