"""Validate the imported flange-base-head geometry and physical properties."""

from pathlib import Path
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
import pytest
import xacro


def _expanded_robot():
    description = Path(get_package_share_directory("massage_description"))
    document = xacro.process_file(
        str(description / "urdf/jaka_s5_massage.urdf.xacro"),
        mappings={
            "use_rviz_sim": "false",
            "use_massage_head": "true",
        },
    )
    return ET.fromstring(document.toxml())


def _binary_stl_bounds(path):
    data = path.read_bytes()
    triangle_count = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + triangle_count * 50
    records = np.frombuffer(
        data,
        dtype=np.dtype([
            ("normal", "<f4", (3,)),
            ("vertices", "<f4", (3, 3)),
            ("attribute", "<u2"),
        ]),
        offset=84,
        count=triangle_count,
    )
    vertices = records["vertices"].reshape(-1, 3)
    return triangle_count, vertices.min(axis=0), vertices.max(axis=0)


def _transform(origin):
    xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    r, p, y = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    result = np.eye(4)
    result[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                       [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    result[:3, 3] = xyz
    return result


def _from_flange(root, name):
    joints = {j.find("child").get("link"): j for j in root.findall("joint")}
    result = np.eye(4)
    while name != "Link_06":
        joint = joints[name]
        assert joint.get("type") == "fixed"
        result = _transform(joint.find("origin")) @ result
        name = joint.find("parent").get("link")
    return result


def test_fixed_chain_and_world_tcp_increment():
    root = _expanded_robot()
    tip = _from_flange(root, "massage_tool_tip")
    np.testing.assert_allclose(tip[:3, 3], [0, 0, .060], atol=1e-12)
    np.testing.assert_allclose(tip[:3, :3], np.eye(3), atol=1e-12)
    head = _from_flange(root, "massage_head_link")
    np.testing.assert_allclose(head[:3, 3], [0, 0, .010], atol=1e-12)
    np.testing.assert_allclose(_from_flange(root, "massage_spacer_link"), np.eye(4), atol=1e-12)
    local_tip = root.find("joint[@name='massage_tool_tip_joint']/origin")
    np.testing.assert_allclose(_transform(local_tip)[:3, 3], [0, 0, .050], atol=1e-12)
    # One non-axis-aligned flange: the increment follows local Z, not world Z.
    flange = _transform(ET.fromstring('<origin xyz=".2 -.1 .3" rpy=".4 -.6 .8"/>'))
    old_tip = np.eye(4); old_tip[2, 3] = .050
    delta = (flange @ tip)[:3, 3] - (flange @ old_tip)[:3, 3]
    np.testing.assert_allclose(delta, flange[:3, :3] @ [0, 0, .010], atol=1e-12)
    assert not np.allclose(delta, [0, 0, .010])


def test_link_inertias_close_against_frozen_full_tensor_calculation():
    root = _expanded_robot()
    share = Path(get_package_share_directory("massage_description"))
    source = json.loads((share / "config/tool_mass_properties_20261016.json").read_text())
    mass_sum, moment, pieces = 0.0, np.zeros(3), []
    for part in source["parts"]:
        inertial = root.find(f"link[@name='{part['link']}']/inertial")
        mass = float(inertial.find("mass").get("value"))
        frame = _from_flange(root, part["link"]) @ _transform(inertial.find("origin"))
        xyz = frame[:3, 3]
        raw = inertial.find("inertia")
        tensor = np.array([[float(raw.get("i" + min(i, j) + max(i, j))) for j in "xyz"] for i in "xyz"])
        tensor = frame[:3, :3] @ tensor @ frame[:3, :3].T
        assert mass == pytest.approx(part["mass_kg"], abs=1e-15)
        np.testing.assert_allclose(xyz, part["center_flange_m"], rtol=0, atol=1e-12)
        np.testing.assert_allclose(tensor, part["inertia_center_kg_m2"], rtol=1e-12, atol=1e-20)
        assert np.linalg.eigvalsh(tensor).min() > 0
        mass_sum += mass; moment += mass * xyz
        pieces.append((mass, xyz, tensor))
    center = moment / mass_sum
    combined = sum(t + m * (np.dot(c-center, c-center)*np.eye(3) - np.outer(c-center, c-center))
                   for m, c, t in pieces)
    assert mass_sum == pytest.approx(.077, abs=1e-15)
    np.testing.assert_allclose(center, source["total"]["center_flange_m"], rtol=0, atol=1e-12)
    np.testing.assert_allclose(combined, source["total"]["inertia_center_kg_m2"], rtol=1e-12, atol=1e-20)
    assert np.linalg.eigvalsh(combined).min() > 0


def test_visual_collision_units_offsets_and_frozen_mesh_identity():
    root = _expanded_robot()
    share = Path(get_package_share_directory("massage_description"))
    source = json.loads((share / "config/tool_mass_properties_20261016.json").read_text())
    expected_sha = [e["sha256"] for e in source["sources"]]
    extents = {"massage_base_link": (0, .010), "massage_spacer_link": (.010, .020),
               "massage_head_link": (.02008216095, .060)}
    for name, (low, high) in extents.items():
        link = root.find(f"link[@name='{name}']")
        visual, collision = link.find("visual"), link.find("collision")
        assert ET.tostring(visual.find("geometry")) == ET.tostring(collision.find("geometry"))
        assert visual.find("origin").attrib == collision.find("origin").attrib
        mesh = visual.find("geometry/mesh")
        path = share / mesh.get("filename").split("package://massage_description/")[1]
        assert hashlib.sha256(path.read_bytes()).hexdigest() in expected_sha
        _, lo, hi = _binary_stl_bounds(path)
        scale = np.fromstring(mesh.get("scale"), sep=" ")
        transform = _from_flange(root, name) @ _transform(visual.find("origin"))
        corners = np.array([[x, y, z, 1] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
        corners[:, :3] *= scale
        actual = (transform @ corners.T).T
        np.testing.assert_allclose([actual[:, 2].min(), actual[:, 2].max()], [low, high], atol=1e-9)
        if name == "massage_spacer_link":
            np.testing.assert_array_equal(scale, [1, 1, 1])
            np.testing.assert_allclose((lo + hi)[:2], [0, 0], atol=1e-9)
    semantic = ET.parse(share / "config/jaka_s5_massage.srdf").getroot()
    spacer_pairs = [p for p in semantic.findall("disable_collisions")
                    if "massage_spacer_link" in (p.get("link1"), p.get("link2"))]
    assert len(spacer_pairs) == 3
    assert all(p.get("reason") == "Adjacent" for p in spacer_pairs)
    assert all(set((p.get("link1"), p.get("link2"))) <= set(extents) | {"Link_06"} for p in spacer_pairs)


def test_installed_meshes_keep_millimetre_assembly_coordinates():
    mesh_dir = (
        Path(get_package_share_directory("massage_description"))
        / "meshes/massage_tool"
    )
    base_count, base_min, base_max = _binary_stl_bounds(mesh_dir / "massage_base.stl")
    head_count, head_min, head_max = _binary_stl_bounds(mesh_dir / "massage_head.stl")

    assert base_count == 1940
    assert head_count == 5584
    np.testing.assert_allclose(base_min, [0.04043058, 0.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(base_max, [62.95957184, 10.0, 63.0], atol=1e-6)
    np.testing.assert_allclose(head_min, [0.02311543, 10.08216095, 0.0], atol=1e-6)
    np.testing.assert_allclose(head_max, [62.97688675, 50.0, 63.0], atol=1e-6)
