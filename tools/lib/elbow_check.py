"""Independent numerical checks against the pinned elbow assembly and ParaFlex STL.

All geometry computations here use mm. These checks compare CAD datums, not
printed tolerances, screw fit, electrical direction or physical joint zero.
"""
from __future__ import annotations

import mujoco as mj
import numpy as np

from . import elbow_assets as elbow
from . import paraflex_assets as paraflex

# One seed triangle on each outward-facing servo horn, and the containing
# triangle span in the SHA-checked assembly. No FK offsets are reused here.
_FACES = (
    ("shoulder_pan", 472960, 475046, 474420),
    ("shoulder_lift", 527100, 529186, 528527),
    ("elbow", 532450, 555940, 547771),
    ("elbow_roll", 1196859, 1220259, 1212319),
    ("wrist_pitch", 599924, 602018, 601357),
    ("wrist_roll", 669024, 671110, 670415),
)
# Stock base to assembled STL registration from corresponding base vertices.
_TRANSLATION_MM = np.array([-81.076656943, .000160317, -2.4404495])


def _horn(triangles, seed):
    """Find a coplanar annulus, then fit the 18.8 mm outer rim in its plane."""
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    n = normals[seed] / np.linalg.norm(normals[seed])
    same = (normals @ n > 0) & (np.abs((triangles - triangles[seed, 0]) @ n).max(axis=1) < .005)
    axis = normals[same].sum(axis=0)
    axis /= np.linalg.norm(axis)
    tangent = np.cross(np.eye(3)[(np.argmax(abs(axis)) + 2) % 3], axis)
    tangent /= np.linalg.norm(tangent)
    basis = np.column_stack((tangent, np.cross(axis, tangent), axis))
    points = np.unique(triangles[same].reshape(-1, 3), axis=0) @ basis
    estimate = (points.min(axis=0) + points.max(axis=0)) / 2
    rim = points[np.linalg.norm(points[:, :2] - estimate[:2], axis=1) > 9., :2]
    design = np.column_stack((2 * rim, np.ones(len(rim))))
    estimate[:2] = np.linalg.lstsq(design, (rim**2).sum(axis=1), rcond=None)[0][:2]
    radii = np.linalg.norm(points[:, :2] - estimate[:2], axis=1)
    if len(rim) < 12 or not np.allclose(radii[radii > 9.], 9.4, atol=.001):
        raise ValueError("Inconsistent assembly horn rim")
    return basis @ estimate, basis, (points[:, :2] - estimate[:2])[(radii > 4) & (radii < 9)]


def _bolt_diameter(points, diagonal):
    # Opposing holes have matching profiles. Subtract the mean to cancel
    # the common centroid bias of the teardrop-shaped printed holes.
    group = np.arctan2(points[:, 1], points[:, 0]) * 2 / np.pi
    group = np.floor(group + (0. if diagonal else .5)).astype(int) % 4
    centers = np.array([points[group == i].mean(axis=0) for i in range(4)])
    diameters = 2 * np.linalg.norm(centers - centers.mean(axis=0), axis=1)
    if not np.allclose(diameters, 14., atol=.01):
        raise ValueError("Unexpected bolt circle")
    return float(diameters.mean())


def _fit(assembly, center, basis, holes):
    # Bound the radius of facets reaching into the rear lip's 1 mm axial band.
    wrist = (assembly[603216:671110].astype(float) - center) @ basis
    horn = wrist[wrist[:, :, 2].max(axis=1) >= -1.0001]
    outer = np.linalg.norm(horn[:, :, :2], axis=2).max()
    buf = paraflex._read("simulation/assets/paraflex/body.stl")
    body = np.frombuffer(buf, dtype=elbow._FACET, offset=84)["xyz"].astype(float)
    body -= [-29.725, .0103, 35.191]
    plane = np.all(np.abs(body[:, :, 0] - 1.) < .0001, axis=1)
    face = np.unique(body[plane].reshape(-1, 3), axis=0)[:, 1:]
    r = np.linalg.norm(face, axis=1)
    lip = body[body[:, :, 0].min(axis=1) < .9999, :, 1:]
    # Closest point of each projected edge to the shaft center.
    edge = np.roll(lip, -1, axis=1) - lip
    u = -(lip * edge).sum(axis=2) / np.maximum((edge**2).sum(axis=2), 1e-16)
    inner = np.linalg.norm(lip + edge * u.clip(0., 1.)[:, :, None], axis=2).min()
    if not np.isfinite(inner - outer) or inner <= outer:
        raise ValueError("No nominal radial clearance at horn lip")
    return dict(horn_bolt_circle_mm=_bolt_diameter(holes, False),
                paraflex_bolt_circle_mm=_bolt_diameter(face[(r > 4) & (r < 9)], True),
                radial_clearance_mm=float(inner - outer))


def verify_cad(model):
    """Compare 12 hinge origins and axes to independently fitted CAD horn faces."""
    path = elbow._checked(elbow.SRC, elbow.ASSEMBLY)
    assembly = np.memmap(path, mode="r", dtype=elbow._FACET, offset=84)["xyz"]
    data = mj.MjData(model)
    sides = ("left", "right")
    for side in sides:
        for name in ("shoulder_lift", "elbow"):
            data.joint(f"{side}_{name}").qpos[0] = -np.pi / 2
    mj.mj_forward(model, data)
    distances, angles = [], []
    for name, first, last, seed in _FACES:
        center, basis, holes = _horn(assembly[first:last].astype(float), seed - first)
        expected = center[[2, 0, 1]] + _TRANSLATION_MM
        # Only shoulder lift is defined opposite to its outward horn normal.
        axis = basis[[2, 0, 1], 2] * (-1. if name == "shoulder_lift" else 1.)
        for side in sides:
            mount = data.body(side + "_mount")
            rotate = mount.xmat.reshape(3, 3).T
            joint = data.joint(f"{side}_{name}")
            distances.append(np.linalg.norm(1e3 * (rotate @ (joint.xanchor - mount.xpos)) - expected))
            angles.append(np.arccos(np.clip((rotate @ joint.xaxis) @ axis, -1., 1.)))
    result = _fit(assembly, center, basis, holes)
    # Check the actual rigid tool frame, independently of the wrist zero.
    for side in sides:
        horn, roll = data.body(side + "_horn"), data.joint(side + "_wrist_roll")
        distances.append(np.linalg.norm((horn.xpos - roll.xanchor) * 1e3 + roll.xaxis))
        angles.append(np.arccos(np.clip(horn.xmat.reshape(3, 3)[:, 0] @ roll.xaxis, -1., 1.)))
    if not np.all(np.isfinite([distances, angles])) or max(distances) > .01 or max(angles) > 1e-5:
        raise ValueError(f"CAD datum mismatch {max(distances):.8g} mm, {max(angles):.8g} rad")
    result.update(horn_checks=12, tool_checks=2, max_origin_error_mm=float(max(distances)),
                  max_axis_error_rad=float(max(angles)))
    return result
