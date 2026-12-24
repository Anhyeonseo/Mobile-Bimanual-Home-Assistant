"""Fixed-floor URDF for the Phase 3 scene and an independent TCP FK check.

Only the robot subtree is exported. The three planar base coordinates are zero.
Limits, mimic joints and inertials are simulation assumptions, not calibration.
This covers our scene's explicit transforms, not arbitrary MJCF defaults.
"""
from __future__ import annotations

import os
from pathlib import Path
import warnings
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def _vec(text):
    return np.fromstring(text, sep=" ")


def _fmt(values):
    return " ".join(f"{x:.15g}" for x in values)


def _rotation(wxyz):
    return Rotation.from_quat(np.roll(wxyz, -1))


def _origin(element, pos, rotation):
    with warnings.catch_warnings():
        # At pitch = +/- pi/2 SciPy returns an equivalent roll/yaw pair.
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        rpy = rotation.as_euler("xyz")
    ET.SubElement(element, "origin", xyz=_fmt(pos), rpy=_fmt(rpy))


def _pose(node):
    pos = _vec(node.get("pos", "0 0 0"))
    rot = _rotation(_vec(node.get("quat", "1 0 0 0")))
    return pos, rot


def _shapes(geom, meshes):
    """URDF has no capsule. Its cylinder and two endpoint spheres form a union."""
    shape = geom.get("type", "mesh" if "mesh" in geom.attrib else "sphere")
    size = _vec(geom.get("size", ""))
    pos, rot = _pose(geom)
    if shape == "box":
        yield pos, rot, "box", {"size": _fmt(2 * size[:3])}
    elif shape == "sphere":
        yield pos, rot, "sphere", {"radius": str(size[0])}
    elif shape == "mesh":
        yield pos, rot, "mesh", meshes[geom.attrib["mesh"]]
    elif shape in ("capsule", "cylinder"):
        if "fromto" in geom.attrib:
            a, b = _vec(geom.attrib["fromto"]).reshape(2, 3)
            length = np.linalg.norm(b - a)
            z = (b - a) / length
            x = np.cross(np.eye(3)[np.argmin(abs(z))], z)
            x /= np.linalg.norm(x)
            rot = Rotation.from_matrix(np.column_stack((x, np.cross(z, x), z)))
            pos = (a + b) / 2
        else:
            length = 2 * size[1]
            a, b = pos + rot.apply([[0, 0, -size[1]], [0, 0, size[1]]])
        yield pos, rot, "cylinder", {"radius": str(size[0]), "length": str(length)}
        if shape == "capsule":
            for center in (a, b):
                yield center, rot, "sphere", {"radius": str(size[0])}
    else:
        raise ValueError(f"Unsupported robot geometry {shape}")


def _inertial(link, body, model):
    if model is not None:
        # Use the compiler's principal axes, including for mesh-derived inertia.
        b = model.body(body.attrib["name"])
        mass, pos, rot = float(b.mass[0]), b.ipos, _rotation(b.iquat)
        inertia = (*b.inertia, 0., 0., 0.)
    else:
        source = body.find("inertial")
        if source is None:
            return
        mass = float(source.attrib["mass"])
        pos, rot = _pose(source)
        if "fullinertia" in source.attrib:
            inertia = _vec(source.attrib["fullinertia"])
        else:
            inertia = (*_vec(source.attrib["diaginertia"]), 0., 0., 0.)
    if mass > 0:
        node = ET.SubElement(link, "inertial")
        _origin(node, pos, rot)
        ET.SubElement(node, "mass", value=str(mass))
        keys = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        ET.SubElement(node, "inertia", dict(zip(keys, map(str, inertia), strict=True)))


def _joint(robot, parent, child, node, joint):
    if joint is None:
        edge = ET.SubElement(robot, "joint", name=child + "_mount", type="fixed")
    else:
        if np.any(_vec(joint.get("pos", "0 0 0"))):
            raise ValueError("Robot hinges and slides must start at the body origin")
        name = joint.attrib["name"]
        kind = {"hinge": "revolute", "slide": "prismatic"}[joint.get("type", "hinge")]
        if kind == "revolute" and "range" not in joint.attrib:
            kind = "continuous"
        edge = ET.SubElement(robot, "joint", name=name, type=kind)
        axis = _vec(joint.get("axis", "0 0 1"))
        ET.SubElement(edge, "axis", xyz=_fmt(axis / np.linalg.norm(axis)))
        if kind == "continuous" or "wheel" in name:
            effort, speed = "1", "4"
        elif name == "lift":
            effort, speed = "80", "0.08"
        elif "_jaw_" in name:
            effort, speed = "7.4", "0.02"
        else:
            effort, speed = "3.35", "1.5"
        limits = ET.SubElement(edge, "limit", effort=effort, velocity=speed)
        if kind != "continuous":
            lower, upper = joint.attrib["range"].split()
            limits.attrib.update(lower=lower, upper=upper)
        if name.endswith("_jaw_b"):
            # Opposing slide axes mean equal positive travel opens both pads.
            ET.SubElement(edge, "mimic", joint=name[:-1] + "a", multiplier="1", offset="0")
    ET.SubElement(edge, "parent", link=parent)
    ET.SubElement(edge, "child", link=child)
    _origin(edge, *_pose(node))


def export_urdf(scene: ET.Element, path: Path, model=None) -> None:
    """Write a robot-only URDF. Pass a compiled model for inferred masses."""
    path = Path(path)
    robot = ET.Element("robot", name="g474_orin_sim")
    robot.append(ET.Comment(" Fixed planar base. Simulation parameters only. "))
    ET.SubElement(robot, "link", name="base_footprint")
    compiler = scene.find("compiler")
    dirs = compiler.attrib if compiler is not None else {}
    directory = Path(dirs.get("meshdir", dirs.get("assetdir", "")))
    meshes = {}
    for mesh in scene.findall("asset/mesh"):
        filename = directory / mesh.attrib["file"]
        relative = os.path.relpath(filename, path.parent) if filename.is_absolute() else str(filename)
        meshes[mesh.get("name", filename.stem)] = {
            "filename": relative, "scale": mesh.get("scale", "1 1 1")}
    materials = {m.attrib["name"]: m.get("rgba") for m in scene.findall("asset/material")}

    def visit(body, parent):
        name = body.attrib["name"]
        link = ET.SubElement(robot, "link", name=name)
        joints = [] if name == "base" else body.findall("joint")
        if len(joints) > 1:
            raise ValueError(f"Unsupported multi-joint body {name}")
        _joint(robot, parent, name, body, joints[0] if joints else None)
        _inertial(link, body, model)
        for i, geom in enumerate(body.findall("geom")):
            group = geom.get("group")
            color = geom.get("rgba") or materials.get(geom.get("material")) or "0.5 0.55 0.6 1"
            for k, (pos, rot, kind, params) in enumerate(_shapes(geom, meshes)):
                if group != "3":
                    visual = ET.SubElement(link, "visual")
                    _origin(visual, pos, rot)
                    ET.SubElement(ET.SubElement(visual, "geometry"), kind, params)
                    material = ET.SubElement(visual, "material", name=f"{name}_{i}_{k}")
                    ET.SubElement(material, "color", rgba=color)
                if group != "2":
                    collision = ET.SubElement(link, "collision")
                    _origin(collision, pos, rot)
                    ET.SubElement(ET.SubElement(collision, "geometry"), kind, params)
        for site in body.findall("site"):
            if site.get("name") in ("left_tcp", "right_tcp", "color_camera_optical_frame"):
                tcp = site.attrib["name"]
                ET.SubElement(robot, "link", name=tcp)
                _joint(robot, name, tcp, site, None)
        for child in body.findall("body"):
            visit(child, name)

    base = scene.find("worldbody/body[@name='base']")
    if base is None:
        raise ValueError("No base subtree in scene")
    visit(base, "base_footprint")
    ET.indent(robot)
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(robot).write(path, encoding="utf-8", xml_declaration=True)


def verify_urdf(path, model) -> float:
    """Worst of TCP translation norm [m] and angular distance [rad] over six FK comparisons."""
    import mujoco

    robot = ET.parse(path)
    edges = {j.find("child").attrib["link"]: j for j in robot.findall("joint")}
    names = ("shoulder_pan", "shoulder_lift", "elbow", "elbow_roll", "wrist_pitch", "wrist_roll")
    data = mujoco.MjData(model)
    worst = 0.
    for height, row in ((.20, (0.,) * 6), (.23, (.31, -.32, .52, -.26, .27, -.35)),
                        (.16, (-.24, .22, -.27, .31, -.41, .50))):
        q = {"lift": height}
        for side, sign in (("left", 1), ("right", -1)):
            q.update({side + "_" + name: sign * v for name, v in zip(names, row, strict=True)})
        for name, value in q.items():
            data.joint(name).qpos[0] = value
        mujoco.mj_forward(model, data)
        targets = ["left_tcp", "right_tcp"]
        if "color_camera_optical_frame" in edges:
            targets.append("color_camera_optical_frame")
        for tcp in targets:
            current, chain = tcp, []
            while current != "base_footprint":
                joint = edges[current]
                chain.append(joint)
                if len(chain) > len(edges):
                    raise ValueError("Cycle in URDF tree")
                current = joint.find("parent").attrib["link"]
            p, r = np.zeros(3), Rotation.identity()
            for joint in reversed(chain):
                origin = joint.find("origin").attrib
                p += r.apply(_vec(origin["xyz"]))
                r = r * Rotation.from_euler("xyz", _vec(origin["rpy"]))
                kind = joint.attrib["type"]
                if kind != "fixed":
                    delta = _vec(joint.find("axis").attrib["xyz"]) * q[joint.attrib["name"]]
                    if kind == "prismatic":
                        p += r.apply(delta)
                    else:
                        r = r * Rotation.from_rotvec(delta)
            site = data.site(tcp)
            ref = Rotation.from_matrix(site.xmat.reshape(3, 3))
            errors = (np.linalg.norm(p - site.xpos), (r.inv() * ref).magnitude())
            if not np.all(np.isfinite(errors)):
                raise ValueError(f"Invalid FK at {tcp}")
            worst = max(worst, *errors)
    return float(worst)
