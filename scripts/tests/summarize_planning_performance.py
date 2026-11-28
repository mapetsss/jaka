#!/usr/bin/env python3
"""Summarize retained A/B requests; failures stay in the denominator."""
import argparse
import collections
import csv
import json
import math
from pathlib import Path
import re
import statistics


def distribution(values):
    values = sorted(v for v in values if v is not None and math.isfinite(v))
    if not values:
        return None
    return {'n': len(values), 'median': statistics.median(values),
            'p95': values[math.ceil(0.95 * len(values)) - 1],
            'min': values[0], 'max': values[-1]}


def pose_selections(directory):
    """Read the final IK choice from the existing source's summary log.

    Candidate competitions inside a pose planner are not all returned plans.
    Their timing parent links identify the enclosing pose, whose PASS summary
    selects exactly one candidate. Keep that distinction in trajectory metrics.
    """
    choices = {}
    for path in sorted(directory.glob('batch_*/simulation.launch.log')):
        batch = int(path.parent.name.split('_')[1])
        current = None
        for line in path.read_text().splitlines():
            if 'PLANNING TIMING: ' in line:
                fields = dict(re.findall(r'(\w+)=([^\s]+)', line.split('PLANNING TIMING: ', 1)[1]))
                if fields.get('scope', '').endswith('/pose_ik'):
                    if fields.get('phase') == 'begin':
                        current = fields['id']
                    elif fields.get('phase') == 'total':
                        current = None
            selected = re.search(r'PTP IK 竞争汇总: PASS: selected=(\d+)', line)
            if selected and current is not None:
                choices[(batch, current)] = int(selected[1])
    return choices


def measure(row, choices):
    timings = row['timings']
    totals = [t for t in timings if t.get('phase') == 'total']
    begins = {t['id']: t for t in timings if t.get('phase') == 'begin'}
    clients = {t['event']: t for t in timings if t['kind'] == 'client'}
    events = [t for t in timings if t['kind'] == 'event']
    has_whole_plan = any(t['scope'] == 'whole_plan' for t in totals)
    planning_totals = [t for t in totals if not has_whole_plan or t.get('context', '').endswith('/plan')]
    planning_rows = [t for t in timings if not has_whole_plan or t.get('context', '').endswith('/plan')]
    leaf = lambda suffix: sum(float(t['wall_ms']) for t in planning_totals if t['scope'].endswith(suffix))
    fields = {'task': row['task'], 'case': row['case'], 'attempts': row['attempts'],
              'batch': row['batch'], 'domain': row['domain'], 'warmup': row['warmup'],
              'success': row['success'], 'timeout': row['timeout'],
              'failure_class': row['failure_class'],
              'deduplicate_ptp': row.get('deduplicate_ptp', 'legacy'),
              'client_wall_ms': row['client_wall_s'] * 1000,
              'cpu_seconds': row['cpu_seconds'], 'rss_peak_mb': row['process_rss_peak_mb'],
              'start_error_rad': row['start_error_rad'],
              'whole_plan_ms': next((float(t['wall_ms']) for t in totals if t['scope'] == 'whole_plan'), None),
              'planning_pipeline_ms': sum(float(t['wall_ms']) for t in planning_totals
                                           if t['scope'] == 'task_pipeline'),
              'goal_validation_ms': sum(float(t['wall_ms']) for t in totals if t['scope'] == 'goal_validation'),
              'ptp_ms': leaf('/native_ptp'), 'lin_ms': leaf('/LIN'), 'circ_ms': leaf('/CIRC'),
              'ik_generation_ms': sum(float(t['wall_ms']) for t in timings if t.get('phase') == 'ik_generation' and
                                       (not has_whole_plan or t.get('context', '').endswith('/plan'))),
              'alignment_ms': leaf('alignment_trajectory'), 'return_safety_ms': leaf('return_safety'),
              'cache_validation_ms': sum(float(t['wall_ms']) for t in totals if t['scope'] == 'cache_validation'),
              'ptp_calls': sum(t['scope'].endswith('/native_ptp') for t in begins.values()),
              'lin_calls': sum(t['scope'].endswith('/LIN') for t in begins.values()),
              'circ_calls': sum(t['scope'].endswith('/CIRC') for t in begins.values()),
              'motion_entries': sum(t['scope'] == 'motion_entry' for t in begins.values()),
              'technique_entries': sum(t['scope'] == 'technique' for t in begins.values()),
              'ik_seed_attempts': sum(int(t['attempts']) for t in events if t.get('event') == 'ik_candidates'),
              'ik_unique_candidates': sum(int(t['unique']) for t in events if t.get('event') == 'ik_candidates'),
              'competition_attempts': sum(int(t['attempts']) for t in events if t.get('event') == 'candidates'),
              'runtime_planning_calls': sum(t['scope'] in ('motion_entry', 'technique') and
                                             t.get('context', '').endswith('/dispatch') for t in begins.values())}
    for label, suffix, phase in [
        ('ptp_scene_request_ms', '/native_ptp', 'scene_request'),
        ('ptp_state_setup_ms', '/native_ptp', 'scene_and_start_state'),
        ('ptp_profile_ms', '/native_ptp', 'target_and_profile'),
        ('ptp_collision_ms', '/native_ptp', 'collision_check'),
        ('lin_request_ms', '/LIN', 'request_roundtrip'),
        ('circ_request_ms', '/CIRC', 'request_roundtrip'),
        ('task_request_validation_ms', 'task_pipeline', 'request_validation'),
        ('path_generation_ms', 'task_pipeline', 'path_generation'),
    ]:
        fields[label] = sum(float(t['wall_ms']) for t in planning_rows
                            if t.get('phase') == phase and t.get('scope', '').endswith(suffix))
    fields['cache_scene_request_ms'] = sum(float(t['wall_ms']) for t in timings
        if t.get('scope') == 'live_cache_check' and t.get('phase') == 'scene_request')
    fields['execution_start_gate_ms'] = sum(float(t['wall_ms']) for t in timings
        if t.get('phase') == 'start_state_gate')
    selected = []
    by_parent = collections.defaultdict(list)
    for event in events:
        if event.get('event') == 'candidates' and event.get('success') == '1':
            by_parent[event['parent']].append(event)
    for parent, candidates in by_parent.items():
        if begins.get(parent, {}).get('scope', '').endswith('/pose_ik'):
            index = choices.get((row['batch'], parent))
            if index is None or index >= len(candidates):
                if row['success']:
                    raise ValueError(f"Missing final IK selection for {row['task']} parent={parent}")
                continue
            selected.append(candidates[index])
        else:
            selected.extend(candidates)
    row['selected_subplans'] = selected
    fields['selected_subplans'] = len(selected)
    fields['selected_joint_path_rad'] = sum(float(t['path_rad']) for t in selected)
    fields['selected_duration_s'] = sum(float(t['duration_s']) for t in selected)
    fields['selected_max_joint_rad'] = max((float(t['max_joint_rad']) for t in selected), default=None)
    for name, first, last in [('goal_accept_ms', 'goal_send', 'goal_accepted'),
                              ('discovery_ms', 'discovery_begin', 'discovery_ready')]:
        fields[name] = (int(clients[last]['steady_ns']) - int(clients[first]['steady_ns'])) / 1e6 if first in clients and last in clients else None
    movements = []
    current = None
    for event in sorted(events, key=lambda t: int(t['steady_ns'])):
        if event.get('event') == 'submit':
            parent = begins.get(event['parent'], {})
            current = {'context': event['context'], 'scope': parent.get('scope', ''),
                       'submit_ns': int(event['steady_ns'])}
        elif event.get('event') == 'motion_terminal' and current:
            current.update(terminal_ns=int(event['steady_ns']), success=event.get('success') == '1',
                           terminal_scope=event['scope'])
            movements.append(current)
            current = None
    received = next((int(t['steady_ns']) for t in events if t.get('event') == 'received'), None)
    fields['pre_motion_wait_ms'] = (movements[0]['submit_ns'] - received) / 1e6 if movements and received else None
    gaps = [(b['submit_ns'] - a['terminal_ns']) / 1e6 for a, b in zip(movements, movements[1:]) if a['context'] != b['context']]
    fields['segment_gap_max_ms'] = max(gaps) if gaps else None
    fields['segment_gap_sum_ms'] = sum(gaps) if gaps else None
    fields['motion_window_ms'] = (movements[-1]['terminal_ns'] - movements[0]['submit_ns']) / 1e6 if movements else None
    fields['motion_goals'] = len(movements)
    role_counts = collections.Counter()
    for motion in movements:
        scope = motion['terminal_scope']
        if '_move_standby_execution' in scope:
            role = 'standby_check'
        elif '_return_standby_execution' in scope:
            role = 'final_standby'
        elif '_move_technique_start_execution' in scope:
            role_counts[motion['context']] += 1
            role = ('push_return' if role_counts[motion['context']] > 1 else
                    'initial_entry' if '/segment/push_1/' in scope else 'segment_transition')
        else:
            role = 'technique'
        motion['role'] = role
        motion['action_span_ms'] = (motion['terminal_ns'] - motion['submit_ns']) / 1e6
    for role in ('standby_check', 'initial_entry', 'push_return', 'segment_transition', 'technique', 'final_standby'):
        fields[f'{role}_ms'] = sum(m['action_span_ms'] for m in movements if m['role'] == role)
    fields['whole_unallocated_ms'] = (fields['whole_plan_ms'] - sum(fields[k] for k in
        ('ptp_ms', 'lin_ms', 'circ_ms', 'ik_generation_ms', 'alignment_ms', 'return_safety_ms'))) if fields['whole_plan_ms'] is not None else None
    row['derived'] = fields
    row['motions'] = movements
    row['segment_gaps_ms'] = gaps
    return fields


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    rows = [json.loads(line) for line in (args.directory / 'requests.jsonl').read_text().splitlines()]
    if not rows or len({row['task'] for row in rows}) != len(rows):
        raise ValueError('Requests must be nonempty and have unique task IDs')
    for row in rows:
        text = (args.directory / row['log']).read_text()
        row['failure_class'] = (
            'goal_acceptance_timeout' if 'Goal acceptance timed out' in text else
            'result_timeout' if 'task result timed out' in text else
            'outer_timeout' if row['timeout'] else
            'other_failure' if not row['success'] else '')
    choices = pose_selections(args.directory)
    fields = [measure(row, choices) for row in rows]
    with (args.directory / 'per-request.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields[0].keys())
        writer.writeheader()
        writer.writerows(fields)
    groups = collections.defaultdict(list)
    for row in rows:
        if not row['warmup']:
            groups[(row['case'], row['attempts'], row.get('deduplicate_ptp', 'legacy'))].append(row)
    summary = {'requests': len(rows), 'formal': sum(not r['warmup'] for r in rows),
               'warmup': sum(r['warmup'] for r in rows),
               'warmup_failures': sum(r['warmup'] and not r['success'] for r in rows),
               'formal_failures': sum(not r['warmup'] and not r['success'] for r in rows),
               'groups': {}}
    def summarize_group(group):
        successes = [r for r in group if r['success']]
        return {
            'requests': len(group), 'successes': len(successes),
            'failures': sum(not r['success'] for r in group),
            'timeouts': sum(r['failure_class'].endswith('timeout') for r in group),
            'failure_classes': dict(collections.Counter(r['failure_class'] for r in group if not r['success'])),
            'batches': sorted(set(r['batch'] for r in group)),
            'metrics': {key: distribution([r['derived'][key] for r in successes]) for key, value in group[0]['derived'].items()
                        if key not in ('task', 'case', 'attempts', 'batch', 'domain', 'warmup', 'success', 'timeout', 'failure_class', 'deduplicate_ptp')},
            'scene_hashes': sorted(set(r['scene_hash'] for r in group)),
            'selected_sources': dict(collections.Counter(t['selected_source']
                for r in successes for t in r['selected_subplans'])),
            'selected_attempts': dict(collections.Counter(t['selected_attempt']
                for r in successes for t in r['selected_subplans'])),
        }
    for (case, attempts, dedup), group in sorted(groups.items()):
        key = f'{case}:{attempts}' + (f':dedup={dedup}' if dedup != 'legacy' else '')
        summary['groups'][key] = summarize_group(group)
    batch_groups = collections.defaultdict(list)
    for row in rows:
        if not row['warmup']:
            batch_groups[(row['batch'], row['case'], row['attempts'], row.get('deduplicate_ptp', 'legacy'))].append(row)
    summary['batch_groups'] = {f'{batch}:{case}:{attempts}:dedup={dedup}': summarize_group(group)
        for (batch, case, attempts, dedup), group in sorted(batch_groups.items())}
    summary['full_matrix'] = len(groups) == 8 and all(len(g) >= 30 for g in groups.values())
    (args.directory / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')
    (args.directory / 'analyzed-requests.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
