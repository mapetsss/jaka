#!/usr/bin/env python3
"""Offline six-axis sample -> world massage_tool_tip WorkPoint archive. No ROS/SDK I/O.

Use the expanded production URDF (massage head enabled), its controller-origin YAML
and tool xacro as versioned evidence. This prepares input; it does not confirm the
current installation, freshness, collision clearance or route feasibility.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from tool_assembly import load_tool_assembly


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def axis_rotation(axis, angle):
    length = math.sqrt(sum(v * v for v in axis))
    if length == 0:
        raise ValueError('Zero joint axis')
    x, y, z = (v / length for v in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    result = identity()
    result[:3] = [[t*x*x+c, t*x*y-s*z, t*x*z+s*y, 0],
                  [t*x*y+s*z, t*y*y+c, t*y*z-s*x, 0],
                  [t*x*z-s*y, t*y*z+s*x, t*z*z+c, 0]]
    return result


def triple(text):
    values = [float(v) for v in text.split()]
    if len(values) != 3 or not all(math.isfinite(v) for v in values):
        raise ValueError('Expected three finite transform/axis values')
    return values


def origin_transform(joint):
    element = joint.find('origin')
    xyz = triple(element.get('xyz', '0 0 0')) if element is not None else [0, 0, 0]
    roll, pitch, yaw = triple(element.get('rpy', '0 0 0')) if element is not None else [0, 0, 0]
    result = multiply(multiply(axis_rotation([0, 0, 1], yaw),
                               axis_rotation([0, 1, 0], pitch)), axis_rotation([1, 0, 0], roll))
    for i in range(3):
        result[i][3] = xyz[i]
    return result


def convert(sample, robot, correction):
    if sample.get('unit') not in ('rad', 'deg'):
        raise ValueError('unit must explicitly be rad or deg')
    values = sample.get('joints')
    if not isinstance(values, list) or len(values) != 6 or any(
            isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v) for v in values):
        raise ValueError('joints must contain six finite numbers in J1 -> J6 order')
    if sample.get('order') != ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']:
        raise ValueError('order must explicitly be [J1,J2,J3,J4,J5,J6]')
    if not isinstance(sample.get('source'), str) or not sample['source'].strip():
        raise ValueError('Record the sample source')
    radians = [v * (math.pi / 180 if sample['unit'] == 'deg' else 1) for v in values]
    joints = {j.get('name'): j for j in robot.findall('joint')}
    names = [f'joint_{i}' for i in range(1, 7)]
    if set(correction) != set(names):
        raise ValueError('Expected controller corrections for six axes')
    for name, angle in zip(names, radians):
        joint = joints[name]
        if joint.get('type') != 'revolute':
            raise ValueError(f'{name}: expected bounded revolute joint')
        limit = joint.find('limit')
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        if not math.isfinite(lower) or not math.isfinite(upper) or not lower <= angle <= upper:
            raise ValueError(f'{name}: {angle} rad outside [{lower}, {upper}]; no angle wrapping')
        for key in ('xyz', 'rpy'):
            actual = triple(joint.find('origin').get(key, '0 0 0'))
            expected = correction[name][key]
            if len(expected) != 3 or any(not math.isfinite(v) for v in expected) or any(
                    abs(a-b) > 1e-12 for a, b in zip(actual, expected)):
                raise ValueError(f'{name}/{key}: expanded URDF does not match controller correction')
    by_child = {}
    for joint in joints.values():
        child = joint.find('child').get('link')
        if child in by_child:
            raise ValueError('Ambiguous kinematic tree')
        by_child[child] = joint
    chain, visited, link = [], set(), 'massage_tool_tip'
    while link != 'world':
        if link in visited or link not in by_child:
            raise ValueError('Expected a complete world -> massage_tool_tip chain')
        visited.add(link)
        joint = by_child[link]
        chain.append(joint)
        link = joint.find('parent').get('link')
    chain.reverse()
    moving = [j.get('name') for j in chain if j.get('type') != 'fixed']
    if moving != names:
        raise ValueError('Unexpected moving joints/tool chain')
    positions = dict(zip(names, radians))
    result = identity()
    transforms = []
    for joint in chain:
        transform = origin_transform(joint)
        if joint.get('name') in positions:
            transform = multiply(transform, axis_rotation(triple(joint.find('axis').get('xyz')),
                                                         positions[joint.get('name')]))
        result = multiply(result, transform)
        transforms.append({'joint': joint.get('name'), 'type': joint.get('type'),
                           'parent': joint.find('parent').get('link'),
                           'child': joint.find('child').get('link'), 'transform': transform})
    point = [result[i][3] for i in range(3)]
    semantic = sample.get('point_semantics', 'common-reference')
    center = point[:]
    if semantic == 'knead-actual-start':
        radius = sample.get('knead_radius_m')
        direction = sample.get('knead_initial_direction_world')
        if isinstance(radius, bool) or not isinstance(radius, (int, float)) or not math.isfinite(radius) or radius <= 0:
            raise ValueError('Confirm a positive finite knead_radius_m')
        if not isinstance(direction, list) or len(direction) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in direction):
            raise ValueError('Confirm knead_initial_direction_world')
        length = math.sqrt(sum(v*v for v in direction))
        if abs(length-1) > 1e-9 or abs(direction[2]) > 1e-9:
            raise ValueError('For world +Z normal, knead initial direction must be a unit tangent')
        center = [p-radius*d for p, d in zip(point, direction)]
    elif semantic != 'common-reference':
        raise ValueError('Unknown point_semantics')
    target = sample.get('target_id', 'sampled_reference')
    if not isinstance(target, str) or not target:
        raise ValueError('target_id must be nonempty')
    return {'input': sample, 'joints_rad': radians, 'sampled_world_tool_transform': result,
            'sampled_tool_position_m': point, 'reference_position_m': center,
            'work_point_usage': 'knead-center-only' if semantic == 'knead-actual-start' else 'common-reference',
            'chain': transforms, 'action_orientation_xyzw': [math.sqrt(.5), math.sqrt(.5), 0, 0],
            'work_point': {'target_id': target, 'revision': 1,
                           'position': dict(zip(('x', 'y', 'z'), center)), 'frame_id': 'world',
                           'stamp': {'sec': 0, 'nanosec': 0}, 'validity_seconds': 0.0,
                           'source': 'offline_joint_sample'},
            'boundary': 'Historical sample; not live feedback, motion target or route approval. '
                        'WorkPoint stamp=0 follows manual CLI; capture time remains in input.'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True, type=Path)
    parser.add_argument('--urdf', required=True, type=Path)
    parser.add_argument('--model-config', required=True, type=Path)
    parser.add_argument('--tool-config', required=True, type=Path)
    parser.add_argument('--description', type=Path,
                        help='current description share directory; binds assembly/mesh provenance when supplied')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    raw = args.input.read_text()
    archive = convert(json.loads(raw), ET.parse(args.urdf).getroot(), yaml.safe_load(args.model_config.read_text()))
    archive['raw_input_text'] = raw
    archive['configuration'] = {name: {'path': str(path.resolve()),
                                      'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
                                for name, path in [('expanded_urdf', args.urdf),
                                                   ('controller_model', args.model_config),
                                                   ('tool_xacro', args.tool_config)]}
    archive['converter_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    if args.description:
        assembly = load_tool_assembly(args.description)
        if archive['configuration']['tool_xacro']['sha256'] != assembly['assets_sha256']['urdf/massage_head.xacro']:
            raise ValueError('tool xacro does not match the supplied description identity')
        tool_transform, in_tool = identity(), False
        for joint in archive['chain']:
            in_tool = in_tool or joint['parent'] == assembly['flange_frame']
            if in_tool:
                tool_transform = multiply(tool_transform, joint['transform'])
        nominal = origin_transform(ET.fromstring(
            '<joint><origin xyz="{}" rpy="{}"/></joint>'.format(
                ' '.join(map(str, assembly['nominal_tcp_flange_m'])),
                ' '.join(map(str, assembly['tcp_rpy_rad'])))))
        if not in_tool or any(abs(tool_transform[i][j] - nominal[i][j]) > 1e-12
                              for i in range(4) for j in range(4)):
            raise ValueError('expanded URDF tool chain differs from the supplied description identity')
        archive['tool_assembly'] = assembly
    # Preserve an existing input/result archive rather than silently replacing it.
    with args.output.open('x') as stream:
        json.dump(archive, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps(archive['work_point'], ensure_ascii=False, allow_nan=False))


if __name__ == '__main__':
    main()
