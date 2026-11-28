"""Strict application-event pairing and serial-sequence decomposition (no SDK access)."""
from collections import defaultdict


def index(record):
    return dict(call=record['call'], sequence=record['sequence'],
                file_offset=record['file_offset'], api=record['api'], kind=record['kind'])


def audit(events):
    entered = defaultdict(list)
    ended = defaultdict(list)
    for record in events:
        (entered if record['kind'] == 1 else ended)[record['call']].append(record)
    anomalies = []
    invalid = set()
    pairs = {}
    for call in set(entered) | set(ended):
        ins, outs = entered[call], ended[call]
        reasons = []
        if len(ins) > 1 or len(outs) > 1:
            reasons.append('duplicate call event')
        if call <= 0:
            reasons.append('nonpositive call ID')
        if len(ins) == 1 and len(outs) == 1:
            entry, result = ins[0], outs[0]
            if any(entry[key] != result[key] for key in ['api', 'tid', 'object', 'start_ns', 'version']):
                reasons.append('entry/return identity mismatch')
            if result['sequence'] <= entry['sequence']:
                reasons.append('return published before entry')
            if result['end_ns'] < result['start_ns']:
                reasons.append('negative call duration')
            if (result['kind'] == 3 or result['ret'] != 0) and result['valid']:
                reasons.append('failure/exception marked output-valid')
            if not reasons:
                pairs[call] = (entry, result)
        if reasons:
            invalid.add(call)
            anomalies.append(dict(call=call, reasons=reasons,
                                  events=[index(r) for r in ins + outs]))
    # This interposer records outer calls: one thread cannot have overlapping outer SDK calls.
    previous = {}
    for record in events:
        if record['kind'] != 1:
            continue
        last = previous.get(record['tid'])
        if last and last['call'] in pairs:
            end = pairs[last['call']][1]
            if end['end_ns'] > record['start_ns'] or end['sequence'] >= record['sequence']:
                anomalies.append(dict(call=record['call'], reasons=['negative gap or overlapping same-thread calls'],
                                      events=[index(last), index(end), index(record)]))
                invalid.update([last['call'], record['call']])
        previous[record['tid']] = record
    for call in invalid:
        pairs.pop(call, None)
    entries = {call: rows[0] for call, rows in entered.items() if rows}
    returns = {call: rows[0] for call, rows in ended.items() if rows}
    return dict(entries=entries, returns=returns, pairs=pairs, invalid=invalid,
                anomalies=anomalies,
                unfinished=[r for call, rows in entered.items() if not ended[call] for r in rows],
                orphans=[r for call, rows in ended.items() if not entered[call] for r in rows])


def decompose(events, audited, capture_corrupt=False):
    candidates = {}
    batches = []
    incomplete = []
    unassigned = []
    pairs = audited['pairs']
    sequences = sorted(set(r['sequence'] for r in events))
    holes = [(a + 1, b - 1) for a, b in zip(sequences, sequences[1:]) if b > a + 1]
    if sequences and sequences[0] > 1:
        holes.insert(0, (1, sequences[0] - 1))

    def reject(batch, reason):
        incomplete.append(dict(reason=reason, inferred=True, calls=[r['call'] for r in batch],
                               entry_indexes=[index(r) for r in batch]))

    for entry in events:
        if entry['kind'] != 1:
            continue
        tid = entry['tid']
        batch = candidates.get(tid, [])
        if batch and (entry['object'] != batch[0]['object'] or entry['api'] != len(batch)):
            reject(batch, 'same-thread object interleaving' if entry['object'] != batch[0]['object'] else 'unexpected API order/short sequence')
            batch = []
        if not batch and entry['api'] != 0:
            unassigned.append(index(entry))
            candidates[tid] = []
            continue
        batch.append(entry)
        candidates[tid] = batch
        if len(batch) != 13:
            continue
        candidates[tid] = []
        if capture_corrupt or any(r['call'] not in pairs for r in batch):
            reject(batch, 'capture corruption or missing/invalid paired event')
            continue
        results = [pairs[r['call']][1] for r in batch]
        if any(lo <= results[-1]['sequence'] and hi >= batch[0]['sequence'] for lo, hi in holes):
            reject(batch, 'missing sequence inside candidate; unseen interleaving cannot be excluded')
            continue
        gaps = [batch[i + 1]['start_ns'] - results[i]['end_ns'] for i in range(12)]
        if min(gaps) < 0:
            reject(batch, 'negative within-sequence gap')
            continue
        durations = [r['end_ns'] - r['start_ns'] for r in results]
        span = results[-1]['end_ns'] - batch[0]['start_ns']
        remaining_sum = sum(durations[1:])
        remaining_span = results[-1]['end_ns'] - batch[1]['start_ns']
        remaining_gaps = sum(gaps[1:])
        if remaining_span != remaining_sum + remaining_gaps or span != sum(durations) + sum(gaps):
            reject(batch, 'time identity mismatch')
            continue
        all_winner = max(range(13), key=lambda i: durations[i])
        remaining_winner = max(range(1, 13), key=lambda i: durations[i])
        def winner(i, sdk_sum, window):
            return dict(api=i, call=batch[i]['call'], duration_ns=durations[i],
                        contribution_to_sdk_sum=durations[i] / float(sdk_sum) if sdk_sum else None,
                        contribution_to_span=durations[i] / float(window) if window else None)
        raw_indexes = []
        for start, end in zip(batch, results):
            raw_indexes.append(dict(api=start['api'], call=start['call'],
                                    entry_sequence=start['sequence'], return_sequence=end['sequence'],
                                    entry_file_offset=start['file_offset'], return_file_offset=end['file_offset'],
                                    start_ns=start['start_ns'], end_ns=end['end_ns'], kind=end['kind'],
                                    ret=end['ret'] if end['kind'] == 2 else None))
        batches.append(dict(batch_index=len(batches) + 1, inferred=True, phase='unknown',
                            tid=tid, object=entry['object'], calls=[r['call'] for r in batch],
                            start_ns=batch[0]['start_ns'], end_ns=results[-1]['end_ns'], span_ns=span,
                            remaining12_sum_ns=remaining_sum, remaining12_span_ns=remaining_span,
                            remaining12_gaps_ns=remaining_gaps, first_to_second_gap_ns=gaps[0],
                            durations_ns=durations, raw_indexes=raw_indexes,
                            slowest_full=winner(all_winner, sum(durations), span),
                            slowest_remaining12=winner(remaining_winner, remaining_sum, remaining_span),
                            failed_calls=[r['call'] for r in results if r['kind'] == 2 and r['ret'] != 0],
                            exception_calls=[r['call'] for r in results if r['kind'] == 3]))
    for batch in candidates.values():
        if batch:
            reject(batch, 'end of capture/unfinished sequence')
    return dict(batches=batches, incomplete=incomplete, unassigned=unassigned,
                sequence_holes=holes)
