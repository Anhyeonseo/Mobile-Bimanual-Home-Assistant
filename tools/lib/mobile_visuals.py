"""Attach the local, display-only Aloha Mini 1 meshes to the MuJoCo scene.

The compact surfaces in tools/diagnostics/s2_viewer/meshes.json are derivatives
of liyiteng/AlohaMini (Apache-2.0). See the viewer README for pinned sources and
config/home_assistant/official_sources for the upstream license. Their original
CAD inertias and the simulator's primitive colliders are handled separately.
"""
from __future__ import annotations

import base64
import json
import math
from xml.etree import ElementTree as ET

import numpy as np


def save_obj(path, mesh, source="AlohaMini (liyiteng)"):
    """Expand the viewer's quantized vertex buffers in their original metres."""
    def unpack(key):
        raw = base64.b64decode(mesh[key], validate=True)
        return np.frombuffer(raw, dtype="<u2").reshape(-1, 3)

    vertices = unpack("vertices") / 65535.0 * mesh["span"] + mesh["min"]
    faces = unpack("faces")
    if (len(vertices) != mesh["vertex_count"] or len(faces) != mesh["triangle_count"]
            or faces.max() >= len(vertices) or not np.isfinite(vertices).all()):
        raise ValueError(f"invalid display mesh: {path.name}")
    with path.open("w", encoding="ascii") as stream:
        stream.write(f"# {source}, Apache-2.0. Reduced S2 visual surface.\n")
        np.savetxt(stream, vertices, fmt="v %.9g %.9g %.9g")
        np.savetxt(stream, faces.astype(int) + 1, fmt="f %d %d %d")


def _visual(body, mesh, name, pos, yaw, color):
    c, s = math.cos(yaw / 2), math.sin(yaw / 2)
    ET.SubElement(body, "geom", name=name, type="mesh", mesh=mesh,
                  pos=" ".join(f"{v:.12g}" for v in pos), quat=f"{c:.12g} 0 0 {s:.12g}",
                  rgba=color, contype="0", conaffinity="0", group="2", mass="0")


def add_mobile_visuals(asset, base, platform, wheels, *, root, outdir):
    """Attach visuals to floor-aligned base, lift and ID-ordered wheel bodies.

    Base and carriage origins coincide at zero lift. Wheel origins already
    include the simulator's axle height, with the spin axis along the left
    normal of the rolling direction in the base frame.
    """
    config = root / "config/home_assistant"
    frames = json.loads((config / "s2_coordinates.development.json").read_text())
    layout = json.loads((config / "s4_base.nominal.json").read_text())
    if (len(wheels) != 3 or layout["wheel_order"] != [7, 8, 9]
            or [w["motor_id"] for w in layout["wheels"]] != layout["wheel_order"]):
        raise ValueError("visuals require wheel bodies in ID order 7, 8, 9")
    bundle = root / "tools/diagnostics/s2_viewer/meshes.json"
    meshes = json.loads(bundle.read_text())["meshes"]
    (outdir / "meshes").mkdir(exist_ok=True, parents=True)
    for name, original in (("mini_base", "base_link.STL"),
                           ("mini_lift", "vertical_link.STL"),
                           ("mini_wheel", "wheel1.STL")):
        filename = f"meshes/{name}.obj"
        save_obj(outdir / filename, meshes[original])
        ET.SubElement(asset, "mesh", name=name, file=filename, inertia="shell")

    for body, name, transform, rgba in (
        (base, "mini_base", frames["base_from_cad"], "0.50 0.61 0.71 1"),
        (platform, "mini_lift", frames["lift"]["platform_at_lift_zero"],
         "0.14 0.47 0.53 1"),
    ):
        position = np.asarray(transform)[:3, 3].copy()
        position[2] -= frames["ground_z_m"]
        _visual(body, name, name + "_visual", position,
                math.atan2(transform[1][0], transform[0][0]), rgba)
    for body, wheel in zip(wheels, layout["wheels"], strict=True):
        _visual(body, "mini_wheel", f"mini_wheel_{wheel['motor_id']}_visual",
                (0, 0, 0), wheel["rolling_angle_rad"], "0.11 0.15 0.20 1")
