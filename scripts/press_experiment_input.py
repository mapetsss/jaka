#!/usr/bin/env python3
"""Prepare a back-press request and recording context offline; never start ROS or a robot."""
import argparse
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import time
import uuid

import yaml
from tool_assembly import (SOURCE_DESCRIPTION, attach_tool_readback, load_tool_assembly,
                           validate_tcp_configuration)


def finite(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f'{name} must be a finite number')
    return float(value)


def vector(value, name):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'{name} must contain three coordinates')
    return [finite(x, name) for x in value]


def anonymous(value, name):
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,96}', value):
        raise ValueError(f'{name} must be a local anonymous code (letters/digits/_.-)')
    return value


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, list):
        return [json_safe(v) for v in value]
    return value


def tool_identity(assembly):
    if (not isinstance(assembly, dict) or not assembly.get('assembly_id') or
            not isinstance(assembly.get('assets_sha256'), dict) or not assembly['assets_sha256']):
        return None
    return {key: assembly[key] for key in ('assembly_id', 'assets_sha256')}


def bind_previous_position(previous, previous_trial, position, assembly, before, adopted):
    """An intact historical point still needs tool/coordinate semantics before reuse."""
    rebind = position.get('rebind')
    if previous is None:
        if rebind is not None:
            raise ValueError('position.rebind requires --previous-trial provenance')
        return None
    prior = previous.get('requested_configuration') or {}
    old_tool, new_tool = tool_identity(prior.get('tool_assembly')), tool_identity(assembly)
    relation = ('unknown_previous_assembly' if old_tool is None else
                'same_assembly' if old_tool == new_tool else 'different_assembly')
    if relation != 'same_assembly' and rebind is None:
        raise ValueError(f'{relation}: previous position cannot be inherited silently; '
                         'supply position.rebind with explicit world-point semantics/source '
                         'or a current-tool workpoint archive')
    binding = dict(relation=relation, previous_tool=old_tool,
        current_assembly_id=assembly['assembly_id'], previous_position_m=before,
        previous_semantics=(prior.get('position_binding') or {}).get('semantics', 'not_recorded'),
        previous_manifest=dict(path=str((previous_trial / 'manifest.json').resolve()),
                               sha256=hashlib.sha256((previous_trial / 'manifest.json').read_bytes()).hexdigest()),
        semantics='inherited_same_assembly', source='previous adopted configuration')
    if rebind is None:
        return binding
    if not isinstance(rebind, dict) or set(rebind) - {'semantics', 'source', 'workpoint_archive'}:
        raise ValueError('position.rebind requires semantics/source and optional workpoint_archive')
    semantics, source = rebind.get('semantics'), rebind.get('source')
    if not isinstance(source, str) or not source.strip():
        raise ValueError('position.rebind.source must describe the coordinate confirmation or recomputation')
    if semantics not in ('confirmed_world_surface_point', 'explicit_current_world_point',
                          'recomputed_tool_workpoint'):
        raise ValueError('unknown position.rebind.semantics')
    if semantics != 'confirmed_world_surface_point' and position.get('mode', 'absolute') != 'absolute':
        raise ValueError('a new or recomputed tool point requires absolute coordinates; no automatic TCP offset')
    if semantics == 'recomputed_tool_workpoint':
        archive_path = Path(rebind.get('workpoint_archive', ''))
        if not archive_path.is_absolute():
            raise ValueError('recomputed_tool_workpoint requires an absolute workpoint_archive path')
        raw = archive_path.read_bytes()
        archive = json.loads(raw)
        if tool_identity(archive.get('tool_assembly')) != new_tool:
            raise ValueError('workpoint archive tool identity differs from the selected description')
        point = archive['work_point']
        expected = vector([point['position'][axis] for axis in ('x', 'y', 'z')], 'archive position')
        if point['frame_id'] != 'world' or any(abs(a-b) > 1e-12 for a, b in zip(adopted, expected)):
            raise ValueError('absolute position differs from the current-tool world workpoint archive')
        binding['workpoint_archive'] = dict(path=str(archive_path.resolve()),
                                           sha256=hashlib.sha256(raw).hexdigest())
    elif 'workpoint_archive' in rebind:
        raise ValueError('workpoint_archive is only used with recomputed_tool_workpoint')
    binding.update(semantics=semantics, source=source)
    return binding


def prepare(spec, base_profile, output, previous_trial=None, client='manual_task_client',
            description=SOURCE_DESCRIPTION, tool_readback=None):
    if not isinstance(spec, dict):
        raise ValueError('input must be an object')
    allowed = {'session_id', 'person_code', 'position', 'force', 'hold_s', 'cycles',
               'press_force', 'planned_budgets', 'waveform', 'environment'}
    if set(spec) - allowed:
        raise ValueError('unsupported input fields; institution/identity materials are not collected')
    if spec.get('waveform', 'constant') != 'constant':
        raise ValueError('executor supports native constant force only, not arbitrary waveforms')
    environment = spec.get('environment', 'real')
    if environment not in ('real', 'simulation'):
        raise ValueError('environment must be real or simulation')
    profile_document = yaml.safe_load(base_profile.read_text())
    profile = copy.deepcopy(profile_document['technique_task_real_node']['ros__parameters']['press_force'])
    overrides = spec.get('press_force', {})
    if not isinstance(overrides, dict) or set(overrides) - set(profile):
        raise ValueError('press_force contains a parameter unsupported by the existing profile')
    profile.update(overrides)
    if not profile.get('id'):
        raise ValueError('base profile needs an explicit id; no automatic physical readiness confirmations')
    profile['revision'] = max(time.time_ns(), int(profile['revision']) + 1,
        int(profile_document['technique_task_real_node']['ros__parameters']['press_force']['revision']) + 1)
    force = spec.get('force', {})
    if not isinstance(force, dict) or set(force) - {'component', 'frame_id', 'min_N', 'max_N', 'target_N'}:
        raise ValueError('unsupported force fields')
    if force.get('component', 'Fz') != 'Fz' or force.get('frame_id', 'world') != 'world':
        raise ValueError('existing strict press executor supports the world Fz component only')
    lo, hi = finite(force.get('min_N', -30), 'min_N'), finite(force.get('max_N', 30), 'max_N')
    target = finite(force['target_N'], 'target_N')
    if lo > hi or not lo <= target <= hi:
        raise ValueError('signed world Fz target is outside the requested interval')
    sign = finite(profile['native_force_sign'], 'profile.native_force_sign')
    if sign not in (-1, 1) or target * sign <= 0:
        raise ValueError('target direction must match the existing profile sign; zero contact target is unsupported')
    magnitude = target * sign
    if not profile['minimum_force'] <= magnitude <= profile['maximum_target_force']:
        raise ValueError('target exceeds the existing profile target limits; interval does not override protection')
    hold = finite(spec.get('hold_s', 0), 'hold_s')
    cycles = spec.get('cycles', 1)
    if not 0 <= hold <= 5 or type(cycles) is not int or not 1 <= cycles <= min(20, profile['maximum_cycles']):
        raise ValueError('hold must be 0..5 s; cycles must fit 1..20 and existing maximum_cycles')
    position = spec['position']
    if not isinstance(position, dict) or set(position) - {'mode', 'frame_id', 'unit', 'value', 'before_m', 'rebind'}:
        raise ValueError('unsupported position fields')
    if position.get('frame_id', 'world') != 'world' or position.get('unit', 'm') not in ('m', 'mm'):
        raise ValueError('position requires world frame and explicit m or mm units')
    mode, unit = position.get('mode', 'absolute'), position.get('unit', 'm')
    if mode not in ('absolute', 'delta'):
        raise ValueError('position mode must be absolute or delta')
    supplied = vector(position['value'], 'position.value')
    values = [v * (0.001 if unit == 'mm' else 1) for v in supplied]
    assembly = load_tool_assembly(description)
    before, previous = None, None
    if previous_trial is not None:
        # Use the existing integrity reader; never edit or silently restart an old trial.
        import press_trial_quality
        quality, _ = press_trial_quality.check(previous_trial)
        if not quality['record_integrity_pass']:
            raise ValueError('previous trial is incomplete or corrupt; resolve recording failure first')
        previous = json.loads((previous_trial / 'manifest.json').read_text())
        before = vector(previous['adopted_configuration']['position_m'], 'previous position')
    if 'before_m' in position:
        declared = vector(position['before_m'], 'before_m')
        if before is not None and declared != before:
            raise ValueError('before_m differs from the previous adopted position')
        before = declared
    if mode == 'delta' and before is None:
        raise ValueError('delta correction requires before_m or an immutable previous trial')
    adopted_position = [a + b for a, b in zip(before, values)] if mode == 'delta' else values
    binding = bind_previous_position(previous, previous_trial, position, assembly, before, adopted_position)
    budgets = spec.get('planned_budgets', {})
    if not isinstance(budgets, dict) or set(budgets) - {'trial_duration_s', 'total_contact_s', 'force_time_abs_Ns', 'stopping_displacement_m'}:
        raise ValueError('unsupported planned budget fields')
    for name, value in budgets.items():
        if finite(value, name) <= 0:
            raise ValueError('planned budget values must be positive')
    if tool_readback is not None:
        attach_tool_readback(assembly, tool_readback)
        validate_tcp_configuration(assembly['controller_readback']['values'], assembly)
        assembly['controller_readback']['tcp_comparison'] = 'matches_nominal_in_supplied_file_only'
        assembly['controller_readback']['not_verified'] = [
            'live_capture_time', 'loaded_robot_description', 'selected_tool_identity',
            'mass_kg', 'centroid_mm', 'FT_frame_and_torque_reference']
    version = 'input-' + uuid.uuid4().hex
    task = 'task-' + uuid.uuid4().hex
    session = anonymous(spec.get('session_id') or (previous or {}).get('session_id') or 'session-' + uuid.uuid4().hex, 'session_id')
    requested = dict(task_id=task, profile_id=profile['id'], profile_revision=profile['revision'],
                     frame_id='world', position_m=adopted_position, target_selected_force_N=target,
                     cycles=cycles, hold_s=hold, press_force=json_safe(profile),
                     planned_budgets=budgets, waveform='constant', tool_assembly=assembly)
    if binding is not None:
        requested['position_binding'] = binding
    context = dict(schema_version='t1_development_context_2', session_id=session,
                   purpose='dev', region_id='back', input_version=version,
                   institutional_matters='externally_managed_not_collected_or_reviewed',
                   requested_configuration=requested)
    if 'person_code' in spec:
        context['person_id'] = anonymous(spec['person_code'], 'person_code')
    elif previous and previous.get('context', {}).get('person_id'):
        context['person_id'] = previous['context']['person_id']
    client_path = Path(client)
    client_identity = dict(requested_path=str(client_path), resolved_path=None, sha256=None)
    if client_path.is_file():
        client_identity.update(resolved_path=str(client_path.resolve()),
                               sha256=hashlib.sha256(client_path.read_bytes()).hexdigest())
    when = time.time_ns()
    if binding is not None:
        binding['requested_unix_ns'] = when
        binding['effect_scope'] = 'next_new_trial_request'
    if before is not None:
        context['manual_correction'] = dict(before_position_m=before, requested_mode=mode,
            requested_value=supplied, requested_unit=unit, frame_id='world',
            adopted_position_m=adopted_position, requested_unix_ns=when,
            previous_trial_id=(previous or {}).get('trial_id'), next_task_id=task,
            restarts_trial=True, effect_scope='next_new_trial_request',
            physical_application_confirmed=False)
    context['configuration_change'] = dict(version=version, requested_unix_ns=when,
        previous_trial_id=(previous or {}).get('trial_id'), previous_configuration=(previous or {}).get('adopted_configuration'),
        requested_configuration=requested, effect_scope='new_node_configuration_then_next_new_trial',
        planned_budgets_enforced=False,
        unsupported=['arbitrary_waveform', 'live_contact_position_update', 'planned_budgets_as_hard_limits'])
    output = output.resolve()
    # No partial overwrite: every prepared experiment is a new immutable directory.
    output.mkdir(parents=True, exist_ok=False)
    os.chmod(output, 0o700)
    def write(name, content):
        path = output / name
        with path.open('x') as stream:
            stream.write(content)
        path.chmod(0o600)
    write('context.json', json.dumps(context, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    recording = dict(root=str(output / 'trials'), context_file=str(output / 'context.json'),
                     session_id=session, selected_force_min_N=lo, selected_force_max_N=hi)
    params = {'technique_task_real_node': {'ros__parameters': {'press_force': profile, 'press_recording': recording}}}
    write('node-parameters.yaml', yaml.safe_dump(params, allow_unicode=True, sort_keys=False))
    segment = ','.join(map(str, ['back_press', *adopted_position, magnitude, cycles, hold]))
    argv = [client, '--environment', environment, '--task-id', task, '--revision', '1',
            '--contact', '--force-profile', profile['id'], '--force-profile-revision', str(profile['revision']),
            '--press-force-segment', segment, '--dry-run']
    write('request.json', json.dumps(dict(schema_version='t1_prepared_input_2',
        version=version, created_unix_ns=when, session_id=session, task_id=task,
        requested_configuration=requested, argv=argv,
        base_profile_sha256=hashlib.sha256(base_profile.read_bytes()).hexdigest(),
        node_parameters_sha256=hashlib.sha256((output / 'node-parameters.yaml').read_bytes()).hexdigest(),
        candidate_identity=dict(host_file_read_completed_unix_ns=when, client=client_identity,
            scope='client file and tool assets read during offline preparation; not process-loaded or live cabinet evidence'),
        sends_commands=False, physical_readiness_verified=False), ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    write('dry-run.bash', '#!/usr/bin/env bash\nset -e\n' + shlex.join(argv) + '\n')
    return dict(output=str(output), task_id=task, session_id=session, sends_commands=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('--base-profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--previous-trial', type=Path)
    parser.add_argument('--client', default='manual_task_client')
    parser.add_argument('--description', type=Path, default=SOURCE_DESCRIPTION,
                        help='explicit source or installed massage_description share directory')
    parser.add_argument('--tool-readback', type=Path,
                        help='existing get_tool_configuration JSON; not a new/live controller read')
    args = parser.parse_args()
    try:
        print(json.dumps(prepare(yaml.safe_load(args.input.read_text()), args.base_profile,
            args.output, args.previous_trial, args.client, args.description, args.tool_readback), ensure_ascii=False))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, str(error) + '\n')


if __name__ == '__main__':
    main()
