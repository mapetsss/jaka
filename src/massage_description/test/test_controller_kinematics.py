"""Compare generated URDF to 2026-09-09 read-only SDK FK samples, no robot I/O."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory


def rotation(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * k + (1 - np.cos(angle)) * (k @ k)


def rpy(angles):
    x, y, z = angles
    return rotation([0, 0, 1], z) @ rotation([0, 1, 0], y) @ rotation([1, 0, 0], x)


def test_generated_model_matches_controller():
    model = Path(__file__).parents[1]  # Test source is independent of build location.
    source = Path(get_package_share_directory('massage_description')) / 'urdf/jaka_s5.urdf'
    import importlib.util
    import sys
    import tempfile
    from unittest.mock import patch
    spec = importlib.util.spec_from_file_location('generator', model / 'scripts/generate_kinematic_model.py')
    generator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(generator)
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / 'model.urdf'
        with patch.object(sys, 'argv', ['generator', str(source), str(model / 'config/controller_example_kinematics.yaml'), str(output)]):
            generator.main()
        root = ET.parse(output).getroot()
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}

    def fk(link, positions):
        if link not in joints:
            return np.eye(4)
        joint = joints[link]
        origin = joint.find('origin')
        transform = np.eye(4)
        if origin is not None:
            transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            transform[:3, :3] = rpy(np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
        if joint.get('type') in ('revolute', 'continuous'):
            transform[:3, :3] = transform[:3, :3] @ rotation(
                np.fromstring(joint.find('axis').get('xyz'), sep=' '), positions[joint.get('name')])
        return fk(joint.find('parent').get('link'), positions) @ transform

    samples = json.loads((Path(__file__).parent / 'controller_fk_samples.json').read_text())
    assert len(samples) == 16
    for sample in samples:
        actual = fk('Link_06', dict(zip([f'joint_{i}' for i in range(1, 7)], sample['joints_rad'])))
        expected = sample['tcp_mm_rad']
        assert np.linalg.norm(actual[:3, 3] * 1000 - expected[:3]) < 0.0001, sample['name']
        assert np.linalg.norm(actual[:3, :3] - rpy(expected[3:])) < 1e-6, sample['name']
    # Preserve meshes, inertia, collisions, axes and limits from the vendor model.
    original = ET.parse(source).getroot()
    for robot in (original, root):
        for joint in robot.findall('joint'):
            if joint.get('name') in [f'joint_{i}' for i in range(1, 7)]:
                joint.remove(joint.find('origin'))
    assert ET.tostring(original) == ET.tostring(root)
