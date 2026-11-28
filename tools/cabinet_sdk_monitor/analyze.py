#!/usr/bin/env python
# Python 2.7/3 standard library; application CLOCK_MONOTONIC ns, never source sampling time.
from __future__ import print_function
import csv
import hashlib
import json
import math
import os
import struct
import sys
import motion_layout
import sequence_analysis

HEADER = struct.Struct('<8s7Q')
RECORD = struct.Struct('<7Q2IiI16q6dQ')
APIS = json.load(open(os.path.join(os.path.dirname(__file__), 'apis.json')))
FORMATS = {1: b'JKMON001', 2: b'JKMON002'}


def parse_header(raw):
    if len(raw) < 64:
        raise ValueError('truncated header')
    header = HEADER.unpack(raw[:64])
    if (header[1] not in FORMATS or header[0] != FORMATS[header[1]] or
            not 0 < header[2] <= 1000000):
        raise ValueError('unsupported format/header')
    return header


def load(path):
    with open(path, 'rb') as stream:
        data = stream.read()
    header = parse_header(data)
    events, bad, seen = [], [], set()
    for offset in range(64, len(data) - 255, 256):
        raw = data[offset:offset + 256]
        r = RECORD.unpack(raw)
        if (r[0] != r[1] or not r[0] or r[0] in seen or r[7] >= 14 or
                r[8] not in (1, 2, 3) or r[0] > header[2] or
                r[10] not in (0, 1) or r[33] != header[1]):
            bad.append(offset)
            continue
        seen.add(r[0])
        record = dict(version=r[33], sequence=r[1], call=r[2], tid=r[3], object=r[4],
                      start_ns=r[5], end_ns=r[6], api=r[7], kind=r[8], ret=r[9], valid=r[10],
                      i=list(r[11:27]), d=list(r[27:33]), file_offset=offset)
        record['motion_raw'] = motion_layout.decode(record, raw)
        events.append(record)
    return header, sorted(events, key=lambda r: r['sequence']), bad, (len(data) - 64) % 256


def distribution(values):
    values = sorted(values)
    n = len(values)
    result = dict(N=n, ge_8ms=sum(v >= 8000000 for v in values),
                  gt_150ms=sum(v > 150000000 for v in values), denominator=n)
    if n:
        for label, q in [('p50', .5), ('p90', .9), ('p95', .95), ('p99', .99)]:
            result[label + '_ms'] = values[max(0, int(math.ceil(n * q)) - 1)] / 1e6
        result['max_ms'] = values[-1] / 1e6
    result['tail_note'] = ('N<1000: tail quantiles descriptive only' if n < 1000 else
                           'empirical, possibly correlated finite sample; no tail/worst-case guarantee')
    return result


def output_contract_warnings(record):
    if record['kind'] != 2 or not record['valid'] or record['ret'] != 0:
        return []
    raw = record.get('motion_raw')
    if raw and raw['available']:
        return [dict(call=record['call'], sequence=record['sequence'], api=APIS[1], field=name,
                     raw=raw['fields'][name], meaning='noncanonical BOOL; preserve raw, state unknown')
                for name in raw['noncanonical_BOOL']]
    fields = {}
    if record['api'] == 0:
        fields = {1: 'powered_on', 2: 'enabled', 3: 'protective_stop',
                  4: 'emergency_stop', 5: 'on_soft_limit', 6: 'drag_status'}
    elif record['api'] == 1:
        fields = {0: 'isOnLimit', 1: 'isInEstop', 2: 'isInCollision', 3: 'paused', 4: 'inpos'}
    elif record['api'] in (8, 9):
        fields = {0: 'raw_BOOL'}
    return [dict(call=record['call'], sequence=record['sequence'], api=APIS[record['api']],
                 field=name, raw=record['i'][index], meaning='noncanonical flag; preserve raw, state unknown')
            for index, name in fields.items() if record['i'][index] not in (0, 1)]


def percent_distribution(values):
    values = sorted(v for v in values if v is not None)
    result = dict(N=len(values), unit='percent', duration_thresholds='not applicable; see paired slowest duration')
    if values:
        for label, q in [('p50', .5), ('p90', .9), ('p95', .95), ('p99', .99)]:
            result[label] = 100 * values[int(math.ceil(len(values) * q)) - 1]
        result['max'] = 100 * values[-1]
    return result


def exclusive(path, binary=False):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    return os.fdopen(fd, 'wb' if binary else 'w')


def analyze(path, prefix):
    h, events, bad, trailing = load(path)
    audited = sequence_analysis.audit(events)
    decomposition = sequence_analysis.decompose(events, audited, bool(bad or trailing))
    entries, returns, pairs = audited['entries'], audited['returns'], audited['pairs']
    paired = [value[1] for value in pairs.values()]
    batches = decomposition['batches']
    for batch in batches:
        for scope in ['slowest_full', 'slowest_remaining12']:
            batch[scope]['api_name'] = APIS[batch[scope]['api']]
    report = dict(format_version=h[1], analysis_version=2, time_unit='ns; summaries ms',
                  input=dict(path=os.path.abspath(path), bytes=os.path.getsize(path),
                             sha256=hashlib.sha256(open(path, 'rb').read()).hexdigest()),
                  events=len(events), header_reserved=h[3], dropped=h[4], header_calls=h[5],
                  pid=h[6], ready=h[7], corrupt_offsets=bad, trailing_bytes=trailing,
                  pair_anomalies=audited['anomalies'],
                  missing_reserved_slots=max(0, min(h[3], h[2]) - len(events)),
                  unfinished_calls=audited['unfinished'], orphan_returns=audited['orphans'],
                  failures=[r for r in paired if r['kind'] == 2 and r['ret'] != 0],
                  exceptions=[r for r in paired if r['kind'] == 3])
    report['api_duration'] = {}
    for api, name in enumerate(APIS):
        values = [r['end_ns'] - r['start_ns'] for r in paired if r['api'] == api]
        row = distribution(values)
        row['entered_denominator'] = sum(r['api'] == api for r in events if r['kind'] == 1)
        row['unfinished_or_missing_return'] = sum(r['api'] == api for r in audited['unfinished'])
        row['invalid_pairs_excluded'] = sum(r['api'] == api and call in audited['invalid'] for call, r in entries.items())
        report['api_duration'][name] = row
    report['servo_return_codes'] = {}
    for r in paired:
        if r['api'] == 13:
            code = 'exception' if r['kind'] == 3 else str(r['ret'])
            report['servo_return_codes'][code] = report['servo_return_codes'].get(code, 0) + 1
    report['output_contract_warnings'] = [w for r in paired for w in output_contract_warnings(r)]
    report['motion_evidence'] = dict(
        raw_available=sum(bool(r.get('motion_raw') and r['motion_raw']['available']) for r in paired),
        legacy_no_structure_bytes=sum(r['api'] == 1 and r['version'] == 1 for r in paired),
        layout_id=motion_layout.layout_id() if h[1] == 2 else None,
        note='v1 raw bytes absent; no reconstruction from scalar projection')
    report['inferred_batches'] = batches
    report['inferred_13_call_span'] = distribution([b['span_ns'] for b in batches])
    report['incomplete_inferred_batches'] = [b['calls'] for b in decomposition['incomplete']]
    report['incomplete_sequence_details'] = decomposition['incomplete']
    report['unassigned_entries'] = decomposition['unassigned']
    report['sequence_holes'] = decomposition['sequence_holes']
    metrics = {key: distribution([b[key] for b in batches]) for key in
               ['remaining12_sum_ns', 'remaining12_span_ns', 'remaining12_gaps_ns']}
    for scope in ['slowest_full', 'slowest_remaining12']:
        metrics[scope + '_duration'] = distribution([b[scope]['duration_ns'] for b in batches])
        metrics[scope + '_contribution_to_span'] = percent_distribution([b[scope]['contribution_to_span'] for b in batches])
        metrics[scope + '_contribution_to_sdk_sum'] = percent_distribution([b[scope]['contribution_to_sdk_sum'] for b in batches])
        metrics[scope + '_winner_counts'] = {name: sum(b[scope]['api'] == i for b in batches) for i, name in enumerate(APIS[:13])}
    metrics['semantics'] = ('same-batch decomposition only; remaining span starts at API 2 entry and ends at API 13 return; '
                            'not predicted replacement performance, not an 8ms cycle/deadline measurement')
    metrics['eligible_complete_sequences'] = len(batches)
    metrics['incomplete_candidates'] = len(decomposition['incomplete'])
    report['decomposition'] = metrics
    groups = {}
    for batch in batches:
        rs = [pairs[call][1] for call in batch['calls']]
        state = 'unknown'
        if all(r['kind'] == 2 and r['valid'] for r in rs):
            state = ('robot_raw=' + repr(rs[0]['i'][:7]) + ';motion_raw=' + repr(rs[1]['i'][:7]) +
                     ';program=' + repr(rs[2]['i'][0]) + ';ft_servo=' + repr([rs[8]['i'][0], rs[9]['i'][0]]) +
                     ';sensor=' + repr(rs[12]['i'][:2]))
        if any(output_contract_warnings(r) for r in rs):
            state = 'raw_only_noncanonical_flag; ' + state
        groups.setdefault(state, []).append(batch['span_ns'])
    report['observed_state_groups'] = {key: distribution(value) for key, value in groups.items()}
    next_by_call, last = {}, {}
    for record in reversed(events):
        if record['kind'] == 1:
            next_by_call[record['call']] = last.get(record['tid'])
            last[record['tid']] = record
    read_submit = []
    for batch in batches:
        following = next_by_call.get(batch['calls'][-1])
        if (following and following['object'] == batch['object'] and following['api'] == 13 and
                following['call'] in pairs):
            read_submit.append(pairs[following['call']][1]['end_ns'] - batch['start_ns'])
    report['inferred_read_through_next_servo_span_not_cycle'] = distribution(read_submit)
    servo, gaps, intervals, last = {}, [], [], {}
    for record in events:
        if record['kind'] != 1:
            continue
        key = (record['tid'], record['object'])
        previous = last.get(record['tid'])
        if previous and previous['object'] == record['object'] and previous['call'] in pairs and record['call'] in pairs:
            gaps.append(record['start_ns'] - pairs[previous['call']][1]['end_ns'])
        last[record['tid']] = record
        if record['api'] == 13:
            if key in servo:
                intervals.append(record['start_ns'] - servo[key])
            servo[key] = record['start_ns']
    report['servo_submit_intervals'] = distribution(intervals)
    report['application_intercall_gaps'] = distribution(gaps)
    report['complete'] = bool(h[7]) and not (
        audited['anomalies'] or h[3] < len(events) or h[4] or bad or trailing or
        report['missing_reserved_slots'] or audited['unfinished'] or audited['orphans'] or
        decomposition['sequence_holes'] or len(entries) != h[5])
    report['limitations'] = ('Live header is not a transactional termination receipt. Failures/exceptions stay in durations; '
                            'unfinished calls are listed/right-censored. Invalid pairs are excluded explicitly. No source '
                            'sample time/sequence, loop deadline, replacement performance or causal root cause.')
    outputs = [prefix + suffix for suffix in ['.json', '.csv', '.batches.jsonl', '.batches.csv', '.decomposition.json']]
    if any(os.path.exists(p) for p in outputs):
        raise ValueError('output already exists; use a new analysis prefix')
    with exclusive(prefix + '.json') as stream:
        json.dump(report, stream, indent=2, sort_keys=True)
    with exclusive(prefix + '.decomposition.json') as stream:
        json.dump(metrics, stream, indent=2, sort_keys=True)
    with exclusive(prefix + '.csv') as stream:
        writer = csv.writer(stream)
        keys = ['version', 'sequence', 'call', 'tid', 'object', 'api', 'kind', 'start_ns', 'end_ns', 'ret', 'valid', 'i', 'd', 'motion_raw', 'file_offset']
        writer.writerow(keys)
        for record in events:
            writer.writerow([json.dumps(record[k]) if isinstance(record[k], (dict, list)) else record[k] for k in keys])
    with exclusive(prefix + '.batches.jsonl') as stream:
        for batch in batches:
            stream.write(json.dumps(batch, sort_keys=True) + '\n')
    with exclusive(prefix + '.batches.csv') as stream:
        writer = csv.writer(stream)
        keys = ['batch_index', 'tid', 'object', 'remaining12_sum_ns', 'remaining12_span_ns', 'remaining12_gaps_ns', 'slowest_full', 'slowest_remaining12', 'raw_indexes']
        writer.writerow(keys)
        for batch in batches:
            writer.writerow([json.dumps(batch[k]) if isinstance(batch[k], (dict, list)) else batch[k] for k in keys])
    return report


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit('usage: analyze.py CAPTURE.bin NEW_OUTPUT_PREFIX (never overwrites)')
    analyze(sys.argv[1], sys.argv[2])
