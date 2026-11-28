#!/usr/bin/env python3
"""Check immutable T1 trial references; export host-read quality, never human acceptance."""
import argparse
import csv
import fcntl
import hashlib
import json
import math
import statistics
import os
from pathlib import Path
import socket
import time
import uuid
from contextlib import contextmanager


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(65536), b''):
            h.update(block)
    return h.hexdigest()


def read_json(path):
    def invalid(value):
        raise ValueError(f'non-finite JSON token: {value}')
    return json.loads(path.read_text(), parse_constant=invalid)


def read_lines(path):
    result = []
    with path.open() as source:
        for line, raw in enumerate(source, 1):
            try:
                result.append(json.loads(raw, parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x))))
            except (ValueError, TypeError) as error:
                raise ValueError(f'{path.name}:{line}: {error}') from error
    return result


def local_file(trial, name):
    relative = Path(name)
    if relative.is_absolute() or len(relative.parts) != 1 or relative.name in ('.', '..'):
        raise ValueError(f'invalid local reference: {name}')
    path = trial / relative
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'missing or non-regular reference: {name}')
    return path


@contextmanager
def finalized_snapshot(trial):
    # The recorder holds EX through the final directory sync/failure marker.
    fd = os.open(local_file(trial, 'WRITER.lock'), os.O_RDONLY | os.O_NOFOLLOW)
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError('recorder is still writing/finalizing') from error
        yield
    finally:
        os.close(fd)


def read_notes(trial):
    path = trial / 'operator_events.jsonl'
    if not path.exists():
        return [], None, ""
    fd = os.open(local_file(trial, path.name), os.O_RDONLY | os.O_NOFOLLOW)
    try:
        fcntl.flock(fd, fcntl.LOCK_SH)
        with os.fdopen(os.dup(fd), 'rb') as source:
            raw = source.read()
        notes = [json.loads(line, parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x))) for line in raw.splitlines()]
        return notes, hashlib.sha256(raw).hexdigest(), raw.decode()
    finally:
        os.close(fd)


def check(trial):
    try:
        with finalized_snapshot(trial):
            return check_locked(trial)
    except (OSError, ValueError) as error:
        return dict(schema_version='t1_quality_export_1', record_integrity_pass=False,
                    errors=[str(error)], physical_outcome=None, human_T1_accepted=False), []


def require_schema(record, expected):
    if record.get('schema_version') != expected:
        raise ValueError(f'unsupported schema: {record.get("schema_version")} (expected {expected})')


def require_bools(record, keys):
    for key in keys:
        if type(record.get(key)) is not bool:
            raise ValueError(f"non-boolean field: {key}")


def stream_quality(observations, counts, gap_limit_ns):
    streams = {}
    for source in sorted(set(counts) | {r['source_id'] for r in observations}):
        records = [r for r in observations if r['source_id'] == source]
        intervals, repeats, regressions, gaps = [], 0, 0, []
        previous, seen_headers, read_ids = None, set(), set()
        for record in records:
            stamp = record.get('receive_monotonic_ns')
            if type(stamp) is int and stamp > 0:
                if previous is not None:
                    interval = stamp - previous
                    intervals.append(interval)
                    if interval <= 0:
                        regressions += 1
                    if gap_limit_ns is not None and interval > gap_limit_ns:
                        gaps.append(dict(before_receive_ns=previous, after_receive_ns=stamp, interval_ns=interval))
                previous = stamp
            header = record.get('source_header_stamp_ns')
            if header is not None:
                repeats += header in seen_headers
                seen_headers.add(header)
            if record.get('source_read_id'):
                read_ids.add(record['source_read_id'])
        counter = counts.get(source, {})
        streams[source] = dict(received=counter.get('received'), written=len(records),
            recorder_dropped=counter.get('recorder_dropped'), transport_dropped=None,
            hardware_sample_count=None, unique_host_read_batches=len(read_ids) if read_ids else None,
            repeated_header_stamps=repeats, nonpositive_receive_intervals=regressions,
            interval_min_ns=min(intervals) if intervals else None,
            interval_median_ns=statistics.median(intervals) if intervals else None,
            interval_max_ns=max(intervals) if intervals else None,
            gap_limit_ns=gap_limit_ns, gaps=gaps,
            invalid_observations=sum(r.get('valid') is not True for r in records),
            availability='observed' if records else 'not_observed',
            frequency_basis='host_receipts_not_sensor_sampling_rate')
        if counter.get('written') is not None and counter['written'] != len(records):
            raise ValueError(f'per-stream written counter mismatch: {source}')
        if counter.get('received') is not None and counter.get('recorder_dropped') is not None:
            if counter['received'] != len(records) + counter['recorder_dropped']:
                raise ValueError(f'per-stream received/written/drop mismatch: {source}')
    return streams


def timeline(manifest, outcome, events, samples, rows, limit):
    phases = [e for e in events if e.get('event') == 'phase_transition']
    phases.sort(key=lambda e: e['generated_time_ns'])
    intervals, totals = [], {}
    end = outcome.get('end_monotonic_ns')
    for i, event in enumerate(phases):
        stop = phases[i + 1]['generated_time_ns'] if i + 1 < len(phases) else end
        start = event['generated_time_ns']
        duration = (stop - start) * 1e-9 if type(stop) is int and stop >= start else None
        phase = event['phase']
        intervals.append(dict(phase=phase, cycle_index=event['cycle_index'],
                              start_monotonic_ns=start, end_monotonic_ns=stop,
                              duration_s=duration, basis='host_state_machine_phase_events'))
        if duration is not None:
            totals[str(phase)] = totals.get(str(phase), 0) + duration
    # An observation proxy: only adjacent, eligible, unique host reads above
    # the existing contact threshold; gaps never become measured contact time.
    threshold = (manifest.get('adopted_configuration') or {}).get('press_force', {}).get('contact_threshold')
    observed_contact_s, previous = 0.0, None
    for sample, quality in zip(samples, rows):
        if not quality['new_host_read']:
            continue
        force = sample.get('contact', {}).get('normal_force')
        above = (isinstance(threshold, (int, float)) and isinstance(force, (int, float))
                 and force >= threshold and quality['eligible_host_observation'])
        clock = tuple(sample['batch'].get(k) for k in ('host_id', 'boot_id', 'reader_instance_id', 'session_id'))
        now = sample['batch'].get('start_monotonic_ns')
        if previous and previous[1] and above and clock == previous[2]:
            gap = now - previous[0]
            if limit is not None and 0 < gap <= limit:
                observed_contact_s += gap * 1e-9
        previous = (now, above, clock)
    return dict(start_unix_ns=manifest.get('created_unix_ns'), end_unix_ns=outcome.get('end_unix_ns'),
                total_duration_s=outcome.get('total_duration_s'), phase_intervals=intervals,
                phase_duration_s=totals, completed_cycles=outcome.get('completed_cycles'),
                physical_total_contact_time_s=None,
                observed_contact_threshold_time_s=observed_contact_s if threshold is not None else None,
                contact_time_basis='adjacent_eligible_unique_host_reads_above_existing_threshold_no_gap_fill',
                force_time_integral=None)


def check_locked(trial):
    errors, rows = [], []
    manifest = outcome = None
    try:
        manifest = read_json(local_file(trial, 'manifest.json'))
        outcome = read_json(local_file(trial, 'outcome.json'))
        index_path = local_file(trial, 'evidence_index.json')
        index = read_json(index_path)
        require_schema(manifest, 't1_trial_1')
        require_schema(outcome, 't1_record_1')
        require_schema(index, 't1_evidence_index_1')
        require_bools(manifest, ('recovery_only', 'sensor_time_available', 'sensor_sequence_available'))
        require_bools(outcome, ('trial_started', 'physical_success', 'recovery_succeeded', 'force_start_attempted'))
        indexed = {}
        for entry in index['files']:
            name = entry['path']
            if name in indexed:
                raise ValueError(f'duplicate indexed path: {name}')
            path = local_file(trial, name)
            if digest(path) != entry['sha256']:
                raise ValueError(f'SHA mismatch: {name}')
            indexed[name] = entry['sha256']
        required = {'manifest.json', 'samples.jsonl', 'decisions.jsonl', 'events.jsonl', 'outcome.json', 'quality.json'}
        new_contract = manifest.get('recording_contract') == 't1_back_press_2'
        if new_contract:
            required.add('observations.jsonl')
        if not required <= indexed.keys():
            raise ValueError('missing mandatory indexed files')
        finalized = read_json(local_file(trial, 'FINALIZED'))
        if finalized['evidence_index_sha256'] != digest(index_path):
            raise ValueError('finalization reference mismatch')
        quality = read_json(trial / 'quality.json')
        require_schema(quality, 't1_quality_1')
        require_bools(quality, ('complete', 'truncation', 'source_completeness_unknown'))
        if not quality['complete'] or (trial / 'INCOMPLETE').exists():
            errors.append('recorder marked trial incomplete')
        for reference in manifest.get('frozen_references', []):
            if indexed.get(reference['path']) != reference['sha256']:
                errors.append(f'frozen external reference mismatch: {reference["path"]}')
        samples = read_lines(trial / 'samples.jsonl')
        decisions = read_lines(trial / 'decisions.jsonl')
        events = read_lines(trial / 'events.jsonl')
        native = read_lines(trial / 'observations.jsonl') if 'observations.jsonl' in indexed else []
        ids, sample_ids = set(), set()
        for record in [*samples, *decisions, *events, *native, outcome]:
            require_schema(record, 't1_record_1')
            identity = record.get('record_id')
            if not identity or identity in ids:
                errors.append('missing/duplicate immutable record_id')
            ids.add(identity)
            if record.get('enqueue_time_ns', 0) > record.get('write_time_ns', 0):
                errors.append(f'write before enqueue: {identity}')
            if new_contract and (record.get('trial_id') != manifest['trial_id'] or
                                 record.get('session_id') != manifest['session_id'] or
                                 record.get('task_id') != manifest['task_id']):
                errors.append(f'record trial/session/task mismatch: {identity}')
        for sample in samples:
            identity = sample.get('sample_id')
            if not identity or identity in sample_ids:
                errors.append('missing/duplicate observation sample_id')
            sample_ids.add(identity)
        for record in native:
            if not isinstance(record.get('values'), list) or len(record['values']) != 6:
                errors.append('native wrench must contain six components')
            require_bools(record, ('valid',))
            if record.get('control_sample_id') and record['control_sample_id'] not in sample_ids:
                errors.append('native observation references absent control sample')
        decision_ids = set()
        for decision in decisions:
            if decision.get("decision_id") in decision_ids:
                errors.append("duplicate decision_id")
            decision_ids.add(decision.get("decision_id"))
            if not decision.get('decision_id') or not decision.get('used_sample_ids'):
                errors.append('missing decision identity/sample reference')
            if any(identity not in sample_ids for identity in decision.get('used_sample_ids', [])):
                errors.append('decision references an absent sample')
        limit = None
        for field in manifest.get('profile_summary', '').split(';'):
            if field.startswith('feedback_timeout='):
                limit = float(field.split('=', 1)[1]) * 1e9
        seen, previous = set(), {}
        host_covered_ns = 0
        for sample in samples:
            b, flags = sample['batch'], ['sensor_time_and_sequence_unknown']
            require_bools(b, ('valid', 'mode_valid', 'joints_valid', 'force_enabled', 'sensor_time_available', 'sensor_sequence_available'))
            require_bools(sample, ('mode_valid', 'stale', 'force_enabled', 'release_active'))
            clock = (b['host_id'], b['boot_id'], b['reader_instance_id'], b['session_id'])
            same_clock = clock[:2] == (manifest['host_id'], manifest['boot_id'])
            start, end, used = b['start_monotonic_ns'], b['end_monotonic_ns'], sample['decision_time_ns']
            valid = (same_clock and b['reader_instance_id'] and b['batch_id'] > 0 and
                     b['feedback_source'] == 'state_sdk' and b['session_id'] == sample['contact']['session_id'] and
                     b['valid'] and b['mode_valid'] and b['joints_valid'] and
                     sample['mode_valid'] and not sample['stale'] and start > 0 and start <= end <= used)
            age = used - start if same_clock and start > 0 else None
            if age is None:
                flags.append('clock_domain_unmatched')
            elif age < 0 or (limit is not None and age > limit):
                flags.append('decision_age_invalid'); valid = False
            source = sample['source_read_id']
            if source != f'{b["reader_instance_id"]}/{b["batch_id"]}':
                errors.append('source_read_id does not match batch identity')
                valid = False
            phase = sample['contact']['stage']
            new_read = source not in seen
            gap = None
            if not new_read:
                flags.append('reused_host_read')
            else:
                seen.add(source)
                if clock in previous:
                    previous_start, previous_valid, previous_phase = previous[clock]
                    gap = start - previous_start
                    if gap <= 0:
                        flags.append('read_rollback'); valid = False
                    elif limit is not None and gap > limit:
                        flags.append('host_read_gap')
                    elif limit is not None and valid and previous_valid and phase == previous_phase:
                        host_covered_ns += gap
                previous[clock] = (start, bool(valid), phase)
            if not valid:
                flags.append('ineligible_host_observation')
            rows.append(dict(sample_id=sample['sample_id'], source_read_id=source,
                             phase=sample['contact']['stage'], decision_time_ns=used,
                             host_read_age_ns=age, gap_ns=gap, new_host_read=new_read,
                             eligible_host_observation=valid, flags=';'.join(flags)))
            row = rows[-1]
            for key, value in zip(('Fx_N', 'Fy_N', 'Fz_N', 'Tx_Nm', 'Ty_Nm', 'Tz_Nm'), sample['force_world_N_torque_tcp_Nm']):
                row[key] = value
            row.update(cycle_index=sample['contact']['current_cycle'],
                       target_normal_force_N=sample['contact']['target_normal_force'],
                       normal_force_N=sample['contact']['normal_force'],
                       tcp_position_m=json.dumps(sample['tcp_position_m']),
                       control_used_source=sample.get('control_used_measurement_source', sample.get('feedback_source')),
                       relative_time_s=sample.get('relative_time_s'))
        if new_contract:
            context = manifest.get('context') or {}
            if context.get('institutional_matters') != 'externally_managed_not_collected_or_reviewed':
                errors.append('new context must exclude institutional review')
            if context.get('institutional_review_performed') is not False:
                errors.append('institutional review must not be represented as performed')
            if manifest.get('frozen_references'):
                errors.append('new context must not copy legacy approval/condition documents')
        elif manifest['environment'] == 'real':
            context = manifest.get('context') or {}
            for key in ('person_id', 'session_id', 'region_id', 'person_partition', 'conditions_id', 'approval_id'):
                if not context.get(key):
                    errors.append(f'missing real context: {key}')
            if context.get('purpose') != 'dev' or context.get('person_partition') != 'dev':
                errors.append('T1 persons must retain development purpose/partition')
            refs = {entry['path']: entry for entry in manifest.get('frozen_references', [])}
            expected = {
                'reference-implementation_manifest.data': ('t1_loaded_implementation_1', ('source_head', 'source_dirty_digest', 'loaded_binary_manifest', 'config_sha', 'sdk_id', 'firmware_id')),
                'reference-conditions_file.data': ('t1_conditions_1', ('posture', 'support', 'region_landmarks', 'tool_geometry', 'tcp_id', 'operator_id', 'threshold_basis', 'calibration_or_evaluation')),
                'reference-approval_file.data': ('t1_approval_match_1', ('approval_id', 'approved_population', 'approved_region', 'approved_stimulus', 'approved_purpose', 'scope_match_evidence')),
            }
            if set(refs) != set(expected):
                errors.append('real external reference kinds are incomplete')
            else:
                for name, (schema, fields) in expected.items():
                    ref = read_json(local_file(trial, name))
                    require_schema(ref, schema)
                    if any(not ref.get(key) for key in fields):
                        errors.append(f'missing real reference content: {name}')
                    for key in ('session_id', 'region_id'):
                        if ref.get(key) != context.get(key):
                            errors.append(f'reference context mismatch: {name}/{key}')
                if read_json(trial / 'reference-approval_file.data').get('approval_id') != context.get('approval_id'):
                    errors.append('approval reference ID mismatch')
        notes, notes_sha, notes_text = read_notes(trial)
        for n in notes:
            require_schema(n, 't1_operator_event_1')
            identity = n.get('record_id')
            if not isinstance(identity, str) or not identity or identity in ids:
                errors.append('missing/duplicate operator record_id')
            ids.add(identity)
            if n['trial_id'] != manifest['trial_id'] or n['purpose'] != 'dev':
                errors.append('operator note identity/purpose mismatch')
        comfort = [n for n in notes if n['type'] == 'comfort']
        comfort_reason = 'not recorded'
        if comfort:
            data = comfort[-1]['data']
            comfort_reason = data.get('missing_reason') or (None if data.get('instrument') and
                (data.get('score') is not None or data.get('discomfort_score') is not None) else 'score not recorded')
        summary = dict(schema_version='t1_quality_export_1', trial_id=manifest['trial_id'],
                       environment=manifest['environment'], purpose=manifest['purpose'],
                       record_integrity_pass=not errors, errors=errors,
                       observations=len(samples), decisions=len(decisions), events=len(events),
                       unique_host_reads=len(seen), reused_host_observations=len(samples) - len(seen),
                       eligible_host_observations=sum(row['eligible_host_observation'] for row in rows),
                       host_read_covered_ns=host_covered_ns, valid_time_coverage=None,
                       source_completeness_unknown=True, source_age_ns=None,
                       physical_outcome=outcome, operator_notes=len(notes),
                       comfort_missing_reason=comfort_reason,
                       timing_quality_flags=['sensor_time_and_sequence_unknown'] + ([] if limit is not None else ['feedback_limit_missing']),
                       observation_coverage_basis='two_eligible_unique_host_reads_same_clock_and_phase_within_feedback_timeout',
                       recorder_counter_unit='enqueue_transactions_not_rows_or_source_samples',
                       trial_started=outcome['trial_started'], recovery_only=manifest['recovery_only'],
                       person_id=(manifest.get('context') or {}).get('person_id'),
                       session_id=(manifest.get('context') or {}).get('session_id'),
                       person_partition=(manifest.get('context') or {}).get('person_partition'),
                       evidence_index_sha256=digest(index_path),
                       operator_events_sha256=notes_sha, operator_events_snapshot_text=notes_text,
                       immutable_input_files=[dict(path=entry['path'], sha256=entry['sha256']) for entry in index['files']],
                       field_match_verified=False,
                       human_T1_accepted=False)
        if new_contract:
            summary.update(recording_contract=manifest['recording_contract'],
                stream_quality=stream_quality(native, quality.get('stream_counts', {}), limit),
                native_observations=len(native),
                timeline=timeline(manifest, outcome, events, samples, rows, limit),
                requested_configuration=manifest.get('requested_configuration'),
                adopted_configuration=manifest.get('adopted_configuration'),
                configuration_scope='this_trial_execution_request_not_proof_of_physical_application',
                institutional_matters='externally_managed_not_collected_or_reviewed',
                institution_reviewed=False, independent_evaluation_partition='deferred',
                positioning_accuracy_accepted=False, A_tuning_complete=False)
    except (OSError, ValueError, TypeError, KeyError) as error:
        errors.append(str(error))
        summary = dict(schema_version='t1_quality_export_1', record_integrity_pass=False,
                       errors=errors, physical_outcome=outcome, human_T1_accepted=False)
    return summary, rows


def note(trial, kind, actor, data):
    # Supplements never change person partition, physical outcome, or raw index.
    allowed = {
        'comfort': {'instrument', 'score', 'discomfort_score', 'question_unix_ns', 'missing_reason'},
        'subject_stop': {'reason', 'request_unix_ns'},
        'deviation': {'reason', 'detail'},
        'reposition': {'repeat_error_m', 'repeat_error_rad', 'respiration_or_motion_note', 'detail'},
        'baseline_history': {'previous_trial', 'previous_group', 'previous_peak_N', 'previous_dose', 'previous_phase_durations_s', 'first_trial', 'interval_s', 'pretrial_baseline', 'repositioned', 'history_reset_rule'},
    }
    manifest = read_json(local_file(trial, 'manifest.json'))
    if not isinstance(data, dict) or not data.keys() <= allowed[kind]:
        raise ValueError('supported note fields required')
    if kind == 'comfort' and not data.get('instrument') and not data.get('missing_reason'):
        raise ValueError('comfort instrument or explicit missing reason required')
    record = dict(schema_version='t1_operator_event_1', type=kind, actor_id=actor or 'local_user',
                  trial_id=manifest['trial_id'], purpose=manifest['purpose'],
                  host_id=socket.gethostname(), boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                  unix_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(), data=data)
    record['record_id'] = manifest['trial_id'] + '/operator/' + str(record['monotonic_ns'])
    raw = (json.dumps(record, allow_nan=False, ensure_ascii=False) + '\n').encode()
    fd = os.open(trial / 'operator_events.jsonl', os.O_WRONLY | os.O_APPEND | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        offset = 0
        while offset < len(raw):
            written = os.write(fd, raw[offset:])
            if written <= 0:
                raise OSError('operator note write failed')
            offset += written
        os.fsync(fd)
    finally:
        os.close(fd)
    return {'record_id': record['record_id'], 'persisted': True}


def salvage_incomplete(trial, output):
    """Preserve readable bytes and complete JSONL lines without certifying them."""
    result = dict(status='unverified_partial_copy', record_integrity_pass=False,
                  usable_for_acceptance=False, files=[], parse_errors=[])
    try:
        with finalized_snapshot(trial):
            for name in ('samples.jsonl', 'decisions.jsonl', 'events.jsonl', 'observations.jsonl', 'outcome.json'):
                path = trial / name
                if not path.exists():
                    continue
                raw = local_file(trial, name).read_bytes()
                (output / ('partial-' + name)).write_bytes(raw)
                result['files'].append(dict(path=name, sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw)))
                records = []
                for index, line in enumerate(raw.splitlines(), 1):
                    try:
                        record = json.loads(line, parse_constant=lambda x: (_ for _ in ()).throw(ValueError(x)))
                        if not isinstance(record, dict):
                            raise ValueError('expected object')
                        records.append(record)
                    except (ValueError, TypeError, UnicodeDecodeError) as error:
                        result['parse_errors'].append(dict(file=name, line=index, error=str(error)))
                if records and name.endswith('.jsonl'):
                    flat = [{k: json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v
                             for k, v in record.items()} for record in records]
                    with (output / ('partial-' + name.replace('.jsonl', '.csv'))).open('w', newline='') as target:
                        writer = csv.DictWriter(target, fieldnames=list(dict.fromkeys(k for row in flat for k in row)))
                        writer.writeheader(); writer.writerows(flat)
    except (OSError, ValueError) as error:
        result['status'] = 'partial_copy_unavailable'
        result['error'] = str(error)
    return result


def export(trial, output):
    summary, rows = check(trial)
    output.mkdir(parents=True, exist_ok=False)
    output.chmod(0o700)
    if not summary['record_integrity_pass']:
        summary['partial_recovery'] = salvage_incomplete(trial, output)
    notes_text = summary.pop('operator_events_snapshot_text', '')
    if notes_text:
        (output / 'operator_events_snapshot.jsonl').write_text(notes_text)
    (output / 'quality.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    if rows:
        with (output / 'samples.csv').open('w', newline='') as target:
            writer = csv.DictWriter(target, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
    if summary.get('record_integrity_pass') and summary.get('recording_contract') == 't1_back_press_2':
        with finalized_snapshot(trial):
            native = read_lines(local_file(trial, 'observations.jsonl'))
            events = read_lines(local_file(trial, 'events.jsonl'))
        for name, records in [('observations.csv', native), ('events.csv', events)]:
            if records:
                flat = [{k: json.dumps(v, ensure_ascii=False) if isinstance(v, (dict, list)) else v
                         for k, v in r.items()} for r in records]
                fields = list(dict.fromkeys(k for r in flat for k in r))
                with (output / name).open('w', newline='') as target:
                    writer = csv.DictWriter(target, fieldnames=fields)
                    writer.writeheader(); writer.writerows(flat)
    manifest = dict(schema_version='t1_export_manifest_1', export_manifest_id=str(uuid.uuid4()),
                    created_unix_ns=time.time_ns(), input_trial=str(trial.resolve()),
                    input_files=summary.get('immutable_input_files', []),
                    evidence_index_sha256=summary.get('evidence_index_sha256'),
                    operator_events_sha256=summary.get('operator_events_sha256'),
                    tool_path=str(Path(__file__).resolve()), tool_sha256=digest(Path(__file__)),
                    rule_version='t1_quality_rules_1', interpolation=False, raw_modified=False,
                    source_completeness_unknown=True, human_T1_accepted=False,
                    outputs=[dict(path=p.name, sha256=digest(p)) for p in sorted(output.iterdir())])
    (output / 'export_manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')
    return summary


def session_export(trials, output):
    if len({t.resolve() for t in trials}) != len(trials):
        raise ValueError("duplicate input trial; counts must not be inflated")
    output.mkdir(parents=True, exist_ok=False)
    summaries = []
    for index, trial in enumerate(trials):
        summaries.append(export(trial, output / f'trial-{index + 1}'))
    people = {s['person_id'] for s in summaries if s.get('person_id')}
    partitions = {}
    for s in summaries:
        if s.get('person_id'):
            partitions.setdefault(s['person_id'], set()).add(s.get('person_partition'))
    errors = ['non-development legacy person partition'] if any(v - {None, 'dev'} for v in partitions.values()) else []
    trial_ids = [s['trial_id'] for s in summaries if s.get('trial_id')]
    if len(set(trial_ids)) != len(trial_ids):
        errors.append('duplicate input trial identity')
    summary = dict(schema_version='t1_session_quality_1', trials_requested=len(trials),
                   finalized_integrity_pass=sum(s['record_integrity_pass'] for s in summaries),
                   known_started_trials=len({s['trial_id'] for s in summaries if s.get('trial_id') and s.get('trial_started') is True and s.get('recovery_only') is False}),
                   known_not_started_packages=sum(s.get('trial_started') is False for s in summaries),
                   unknown_start_packages=sum(type(s.get('trial_started')) is not bool for s in summaries),
                   recovery_packages=sum(s.get('recovery_only') is True for s in summaries),
                   unknown_recovery_packages=sum(type(s.get('recovery_only')) is not bool for s in summaries),
                   anonymous_development_persons=len(people), sessions=len({s['session_id'] for s in summaries if s.get('session_id')}),
                   observations=sum(s.get('observations', 0) for s in summaries), errors=errors,
                   completed_cycles=sum((s.get('physical_outcome') or {}).get('completed_cycles', 0) for s in summaries),
                   recorded_package_duration_s=sum((s.get('timeline') or {}).get('total_duration_s') or 0 for s in summaries),
                   physical_total_contact_time_s=None, independent_evaluation_partition='deferred',
                   record_integrity_pass=not errors and all(s['record_integrity_pass'] for s in summaries),
                   source_completeness_unknown=True, human_T1_accepted=False)
    (output / 'session_quality.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    files = [p for p in output.rglob('*') if p.is_file()]
    manifest = dict(schema_version='t1_session_export_manifest_1', export_manifest_id=str(uuid.uuid4()),
                    tool_sha256=digest(Path(__file__)), rule_version='t1_quality_rules_1',
                    inputs=[str(t.resolve()) for t in trials], human_T1_accepted=False,
                    outputs=[dict(path=str(p.relative_to(output)), sha256=digest(p)) for p in sorted(files)])
    (output / 'export_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return summary

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    check_parser = sub.add_parser('check')
    check_parser.add_argument('trial', type=Path)
    check_parser.add_argument('--output', type=Path, required=True, help='new exclusive export directory')
    session_parser = sub.add_parser('session')
    session_parser.add_argument('--trial', type=Path, action='append', required=True)
    session_parser.add_argument('--output', type=Path, required=True)
    note_parser = sub.add_parser('note')
    note_parser.add_argument('trial', type=Path)
    note_parser.add_argument('--type', required=True, choices=['comfort', 'subject_stop', 'deviation', 'reposition', 'baseline_history'])
    note_parser.add_argument('--actor', default='local_user', help='optional local anonymous code')
    note_parser.add_argument('--data-json', required=True)
    args = parser.parse_args()
    if args.command == 'note':
        print(json.dumps(note(args.trial, args.type, args.actor, json.loads(args.data_json)), ensure_ascii=False))
        return
    summary = session_export(args.trial, args.output) if args.command == 'session' else export(args.trial, args.output)
    print(json.dumps({'record_integrity_pass': summary['record_integrity_pass'], 'export': str(args.output), 'human_T1_accepted': False}))
    raise SystemExit(0 if summary['record_integrity_pass'] else 2)


if __name__ == '__main__':
    main()
