"""Nominal tool inputs and provenance. Pure file/math operations; no ROS or SDK."""
import hashlib
import json
import math
from pathlib import Path

import yaml


SOURCE_DESCRIPTION = Path(__file__).resolve().parents[1] / 'src/massage_description'


def _digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError('tool configuration requires finite numeric SI values')
    return float(value)


def _vector(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError('tool configuration requires three coordinates')
    return [_number(v) for v in value]


def load_tool_assembly(description=SOURCE_DESCRIPTION):
    """Read one explicit source/installed description; derive totals without extra bodies."""
    description = Path(description).resolve()
    config_path = description / 'config/tool_assembly.yaml'
    config = yaml.safe_load(config_path.read_text())
    geometry = config['geometry']
    thickness = _number(geometry['spacer_thickness_m'])
    if thickness <= 0:
        raise ValueError('spacer_thickness_m must be positive (metres)')
    tip = _vector(geometry['legacy_tip_xyz_m'])
    tip[2] += thickness
    rpy = _vector(geometry['tcp_rpy_rad'])
    source_path = description / config['inertia_source']['file']
    if _digest(source_path) != config['inertia_source']['sha256']:
        raise ValueError('inertia source changed; recheck the affected mass-property inputs')
    source = json.loads(source_path.read_text())
    frozen = {part['name']: part for part in source['parts']}
    assets = {str(config_path.relative_to(description)): _digest(config_path),
              str(source_path.relative_to(description)): _digest(source_path)}
    parts, centers = config['parts'], {}
    for name, part in parts.items():
        for field in ('mass_kg', 'center_local_m', 'inertia_center_kg_m2'):
            if part[field] != frozen[name][field]:
                raise ValueError(f'{name}/{field} differs from the frozen inertia calculation')
        mass = _number(part['mass_kg'])
        if mass <= 0:
            raise ValueError('part mass_kg must be positive')
        centers[name] = _vector(part['center_local_m'])
        if name == 'current_head':
            centers[name][2] += thickness
        matrix = [_vector(row) for row in part['inertia_center_kg_m2']]
        if len(matrix) != 3:
            raise ValueError('inertia requires a 3 by 3 tensor in kg*m^2')
        mesh = description / part['mesh']
        if _digest(mesh) != part['mesh_sha256']:
            raise ValueError(f'{name} mesh changed; recheck geometry/inertia before use')
        assets[part['mesh']] = _digest(mesh)
    for relative in ('urdf/massage_head.xacro', 'urdf/jaka_s5_massage.urdf.xacro',
                     'config/jaka_s5_massage.srdf'):
        assets[relative] = _digest(description / relative)
    total_mass = sum(part['mass_kg'] for part in parts.values())
    center = [sum(parts[n]['mass_kg'] * c[i] for n, c in centers.items()) / total_mass
              for i in range(3)]
    inertia = [[0.0] * 3 for _ in range(3)]
    for name, part in parts.items():
        d = [centers[name][i] - center[i] for i in range(3)]
        for i in range(3):
            for j in range(3):
                inertia[i][j] += part['inertia_center_kg_m2'][i][j] + part['mass_kg'] * (
                    (sum(v*v for v in d) if i == j else 0) - d[i]*d[j])
    # The frozen calculation also binds the installation offsets, not just masses.
    if any(abs(center[i] - source['total']['center_flange_m'][i]) > 1e-12 for i in range(3)):
        raise ValueError('assembly geometry differs from the inertia calculation')
    return dict(assembly_id=config['assembly_id'], flange_frame=config['flange_frame'],
                tcp_frame=config['tcp_frame'], nominal_tcp_flange_m=tip, tcp_rpy_rad=rpy,
                geometry=geometry, parts=parts, total_mass_kg=total_mass,
                center_flange_m=center, inertia_center_kg_m2=inertia,
                inertia_basis=config['inertia_basis'], assumptions=config['assumptions'],
                head_material_report=config['head_material_report'],
                description_path=str(description), assets_sha256=assets,
                inertia_source=config['inertia_source'],
                controller_readback=None,
                controller_readback_source='not_supplied; no controller read performed')


def validate_tcp_configuration(actual, assembly):
    """Cabinet boundary is mm/rad; preserve the existing strict comparison limits."""
    expected_mm = [v * 1000 for v in assembly['nominal_tcp_flange_m']]
    try:
        actual_mm = _vector(actual['tcp_mm'])
        actual_rpy = _vector(actual['tcp_rpy_rad'])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('actual TCP requires finite tcp_mm and tcp_rpy_rad triples') from error
    if (any(abs(a-b) > 1e-6 for a, b in zip(actual_mm, expected_mm)) or
            any(abs(a-b) > 1e-9 for a, b in zip(actual_rpy, assembly['tcp_rpy_rad']))):
        raise ValueError(f'actual TCP {actual_mm} mm / {actual_rpy} rad differs from '
                         f'{assembly["assembly_id"]}: {expected_mm} mm / '
                         f'{assembly["tcp_rpy_rad"]} rad; no automatic correction')


def attach_tool_readback(assembly, path):
    """Preserve an existing driver JSON as file evidence, never a live confirmation."""
    path = Path(path).resolve()
    raw = json.loads(path.read_text())
    for key in ('tcp_mm', 'tcp_rpy_rad', 'centroid_mm'):
        _vector(raw[key])
    _number(raw['mass_kg'])
    if type(raw['tool_id']) is not int:
        raise ValueError('tool readback requires the selected tool_id')
    assembly['controller_readback'] = dict(values=raw, path=str(path), sha256=_digest(path),
        source='/jaka_driver/get_tool_configuration', capture_time=None,
        time_semantics='capture time unavailable in bare driver JSON; file is not live confirmation')
    assembly['controller_readback_source'] = 'supplied_driver_json_file'
    return assembly
