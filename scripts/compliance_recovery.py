#!/usr/bin/env python3
"""Offline evidence inspection, SHA guarded code restoration and cabinet R plan.

Cabinet planning never calls ROS/SDK. No automatic retry, rollback or calibration.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def inspect_operation(directory):
    """Missing return after durable intent means possibly executed, including crash."""
    directory = Path(directory)
    result = []
    for intent in sorted(directory.glob('intent-*.json')):
        returned = directory/intent.name.replace('intent-', 'return-', 1)
        item = dict(intent=str(intent), may_have_executed=True,
                    classification='possibly_executed_no_durable_return')
        if returned.exists():
            try:
                record = json.loads(returned.read_text())
                item.update(classification='SDK_return_recorded_not_physical_confirmation',
                            sdk_return_code=record['sdk_return_code'], returned=str(returned))
            except (ValueError, KeyError):
                item['classification'] = 'possibly_executed_incomplete_return'
        result.append(item)
    return dict(directory=str(directory), write_steps=result,
                hidden_calibration_restorable=False,
                no_intent_means='No recorded intent; only known if intact baseline/plan proves write was never started')


def restore_code(manifest, apply=False, receipt=None):
    """Preflight all selected files, preserve current copies, then restore originals.

    The command is explicitly invoked, never used from an error handler. An
    unexpected filesystem failure can leave a partial restore and raises; the
    original/current copies and per-file receipt remain available for inspection.
    """
    rows = manifest['files']
    conflicts = []
    for row in rows:
        current = Path(row['source'])
        if not current.is_file() or current.is_symlink() or sha(current) != row['after_sha256']:
            conflicts.append(dict(source=str(current), reason='current SHA/type differs from recorded after file'))
        if row['before_snapshot'] and sha(row['before_snapshot']) != row['before_sha256']:
            conflicts.append(dict(source=row['source'], reason='before snapshot SHA mismatch'))
    if conflicts or not apply:
        return dict(applied=False, conflicts=conflicts, planned_files=len(rows))
    if not receipt:
        raise ValueError('explicit restore receipt directory required')
    receipt = Path(receipt)
    receipt.mkdir(parents=True, exist_ok=False)
    completed = []
    for index, row in enumerate(rows):
        current = Path(row['source'])
        # Recheck immediately before each mutation; later changes are never overwritten.
        if sha(current) != row['after_sha256']:
            raise RuntimeError('external change during restoration; previous steps retained in receipt')
        shutil.copy2(current, receipt/f'{index:03d}-current')
        if row['before_snapshot']:
            before = Path(row['before_snapshot'])
            fd, temporary = tempfile.mkstemp(prefix='.compliance-restore-', dir=current.parent)
            try:
                with os.fdopen(fd, 'wb') as output:
                    output.write(before.read_bytes())
                    output.flush()
                    os.fsync(output.fileno())
                shutil.copymode(before, temporary)
                os.replace(temporary, current)
            finally:
                if os.path.exists(temporary):
                    os.unlink(temporary)
        else:
            current.unlink()  # A new file, identified by its exact recorded after SHA.
        completed.append(row['source'])
        with (receipt/f'{index:03d}-completed.json').open('x') as out:
            json.dump(dict(source=row['source'], before_sha256=row['before_sha256']), out)
            out.flush()
            os.fsync(out.fileno())
        fd = os.open(current.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    return dict(applied=True, conflicts=[], completed=completed, receipt=str(receipt))


def values(context):
    return {k: dict(valid=v.get('valid'), value=v.get('value'))
            for k, v in context['reads'].items()}


def cabinet_restore_plan(original, expected_after, current, groups, physical_assembly_confirmed=False):
    """Select supported configuration groups, refuse changed context or identity.

    The result is reviewable JSON, never an execution request sent by this tool.
    Physical/tool binding and matched vendor semantics are separate prerequisites.
    """
    allowed = {
        'set_compliant_speed_limit': ('get_compliant_speed_limit',),
        'set_approach_speed_limit': ('get_approach_speed_limit',),
        'set_compliant_type': ('get_compliant_type',),
    }
    if not groups or len(set(groups)) != len(groups) or any(g not in allowed for g in groups):
        raise ValueError('select nonduplicated compliance write groups only')
    if not physical_assembly_confirmed:
        raise ValueError('current physical assembly must be explicitly bound before cabinet recovery planning')
    if current.get('identity') != expected_after.get('identity'):
        raise ValueError('runtime/SDK/assembly identity differs')
    if values(current) != values(expected_after):
        raise ValueError('external configuration or current state changed; refuse automatic overwrite')
    if any(not v.get('valid') for v in current['reads'].values()):
        raise ValueError('current full readback incomplete')
    request = {}
    for key in ('get_compliant_type', 'get_compliant_speed_limit', 'get_approach_speed_limit'):
        read = current['reads'][key]
        request.update(read['value'])
    for group in groups:
        for getter in allowed[group]:
            read = original['original_context']['reads'][getter]
            if not read.get('valid'):
                raise ValueError('original selected fields unavailable; not exactly restorable')
            request.update(read['value'])
    return dict(review_only=True, restore_of_operation_id=original['operation_id'],
                expected_current_context=current, selected_groups=groups, request=request,
                automatic_execution=False, maximum_setter_calls=len(groups),
                order=[g for g in allowed if g in groups],
                order_basis='Original driver speed guards before compensation/type. Vendor semantics still required; gate remains closed.',
                compatibility_verified=False, firmware_version=current.get('identity', {}).get('firmware_version'),
                calibration_restored=False, hidden_zero_offset=None,
                forbidden_implicit_actions=['power', 'enable', 'force_mode', 'motion', 'zero', 'retry'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    inspect = sub.add_parser('inspect')
    inspect.add_argument('directory', type=Path)
    code = sub.add_parser('code')
    code.add_argument('manifest', type=Path)
    code.add_argument('--apply', action='store_true')
    code.add_argument('--receipt', type=Path)
    cabinet = sub.add_parser('cabinet-plan')
    cabinet.add_argument('--original', type=Path, required=True)
    cabinet.add_argument('--expected-after', type=Path, required=True)
    cabinet.add_argument('--current', type=Path, required=True)
    cabinet.add_argument('--selected', nargs='+', required=True)
    cabinet.add_argument('--physical-assembly-confirmed', action='store_true')
    args = parser.parse_args()
    if args.command == 'inspect':
        result = inspect_operation(args.directory)
    elif args.command == 'code':
        result = restore_code(json.loads(args.manifest.read_text()), args.apply, args.receipt)
    else:
        result = cabinet_restore_plan(json.loads(args.original.read_text()),
            json.loads(args.expected_after.read_text()), json.loads(args.current.read_text()),
            args.selected, args.physical_assembly_confirmed)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 2 if result.get('conflicts') else 0


if __name__ == '__main__':
    raise SystemExit(main())
