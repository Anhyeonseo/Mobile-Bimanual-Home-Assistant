"""Measure a tabletop object's XY in a fixed two-level cabinet frame.

The origin is the intersection of the cabinet front and the step separating
the two tops. Both observations use the same two physical features. No wheel
measurements, assumed travel distance, or live scene state enter this fit.
"""
from functools import lru_cache

import numpy as np

from .d415_near import MIN_Z, near_profile
from .surface_vision import _recent


@lru_cache(maxsize=1)
def _rays():
    """Native D415 depth rays in the colour camera frame, every second row."""
    cfg = near_profile()[2]
    k = cfg["depth_K"]
    v, u = np.mgrid[0:360:2, 0:640]
    xyz = np.stack(((u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(u)), axis=2)
    return xyz @ cfg["color_from_depth"][:3, :3].T


def _depth(frames, now_ms):
    _recent(frames, now_ms)
    cfg = near_profile()[2]
    images = []
    for frame in frames:
        for name, expected in cfg.items():
            a = np.asarray(frame.payload.get(name))
            if a.shape != expected.shape or a.dtype.kind != "f" or not np.allclose(a, expected):
                raise ValueError("unexpected cabinet camera calibration")
        z = np.asarray(frame.payload.get("native_m"))
        valid = np.asarray(frame.payload.get("native_valid"))
        if z.shape != (360, 640) or z.dtype.kind != "f" or valid.shape != z.shape or valid.dtype != bool:
            raise ValueError("missing cabinet depth")
        z = z[::2]
        images.append(np.where(valid[::2] & np.isfinite(z) & (z >= MIN_Z) & (z <= 3.5), z, 0.))
    # Invalid samples are zero. A pixel needs at least two real returns.
    return np.median(images, axis=0)


def _line(along, across, minimum):
    """Fit an edge in the support plane and return its signed distance to the origin."""
    if len(along) < minimum:
        raise ValueError("missing cabinet edge")
    slope, offset = 0., np.median(across)
    for radius in (.022, .004, .0025):
        keep = abs(across - (slope*along + offset)) < radius
        if keep.sum() < max(minimum, .65*len(along)) or np.ptp(along[keep]) < .085:
            raise ValueError("inadequate cabinet edge support")
        slope, offset = np.polyfit(along[keep], across[keep], 1)
    if abs(slope) > .12 or np.median(abs(across[keep]-slope*along[keep]-offset)) > .001:
        raise ValueError("inconsistent cabinet edge")
    return -offset / np.hypot(1., slope), slope


def cabinet_position(frames, now_ms, foot, dz, *, destination=False):
    """Return metres behind the front and signed metres from the step.

    `foot` is the optical support point and normal from eraser_target on
    these frames. `dz` is the signed, independently surveyed height change.
    The measured normal removes camera tilt. A small residual yaw is fitted
    from each edge instead of assuming the camera and cabinet axes coincide.
    """
    return _registration(_depth(frames, now_ms), foot, dz, destination)


def _registration(depth, foot, dz, destination, *, at_home=False):
    centre, up = np.asarray(foot, float)
    if (centre.shape != (3,) or up.shape != (3,) or not np.isfinite([centre, up]).all()
            or abs(np.linalg.norm(up)-1.) > 1e-5 or not -.020 <= dz <= -.004):
        raise ValueError("invalid cabinet support measurement")
    cfg = near_profile()[2]
    mount = cfg["base_from_optical"]
    if up @ mount[2, :3] < .98:
        raise ValueError("invalid cabinet support normal")
    forward = mount[0, :3] - up*(mount[0, :3] @ up)
    forward /= np.linalg.norm(forward)
    basis = np.column_stack((forward, np.cross(up, forward), up))
    origin = (cfg["color_from_depth"][:3, 3] - centre) @ basis
    rx, ry, rz = np.moveaxis(_rays() @ basis, 2, 0)
    high = -dz if destination else 0.
    height = origin[2] + rz*depth - high
    x, y = origin[0] + rx*depth, origin[1] + ry*depth

    # Front face below both tops, excluding the rim, the object and the floor.
    face = ((depth > 0) & (abs(y) < .145) & (height < dz-.006) & (height > dz-.035)
            & (x > -.18) & (x < -.06))
    forward_m, front_slope = _line(y[face], x[face], 100)

    # Left-to-right in the native depth image goes from low to high.
    # Locate the most strongly supported switch in each row. Only depth
    # consistent with one of the two surfaces or their connecting face votes.
    z_high = (high-origin[2])/rz
    z_low = (high+dz-origin[2])/rz
    x_edge = origin[0] + rx*z_high
    y_high, y_low = origin[1] + ry*z_high, origin[1] + ry*z_low
    # The visible vertical face crosses half height when viewed from below
    # the step. From the high side the rim occludes it, so use the upper ray.
    y_edge = np.minimum(y_high, (y_high+y_low)/2)
    side = -y_edge if destination else y_edge
    search = abs(y_edge) < .052 if at_home else (side > .038) & (side < .142)
    region = ((x_edge > -.088) & (x_edge < .140) & search
              & (depth > 0) & (height > dz-.006) & (height < .006))
    vote = np.where(region, np.clip(1-2*height/dz, -1., 1.), 0.)
    curve = np.cumsum(vote, axis=1)
    u = curve.argmin(axis=1)
    v = np.arange(len(u))
    trough = curve[v, u]
    # Exclude occlusions and rows lacking either top. Do not treat missing
    # depth as an edge, even when there is a gap between two valid surfaces.
    good = (trough < -9) & (curve[:, -1]-trough > 9) & (u+1 < curve.shape[1])
    v, u = v[good], u[good]
    adjacent = region[v, u] & region[v, u+1]
    v, u = v[adjacent], u[adjacent]
    lateral_m, seam_slope = _line(x_edge[v, u], (y_edge[v, u]+y_edge[v, u+1])/2, 20)
    if abs(front_slope+seam_slope) > .02:
        raise ValueError("cabinet edges are not perpendicular")
    return np.array([forward_m, lateral_m])


def cabinet_travel(frames, now_ms, foot, dz, pickup_position):
    """Estimate horizontal base travel while the gripper still obscures the object.

    The camera is fixed on the column and both stations share a level support
    normal. Transport the pickup's optical reference down to the second top,
    then locate that *same camera-relative point* against the cabinet again.
    A fresh object detection after release is still required for completion.
    """
    centre, up = np.asarray(foot, float)
    start = np.asarray(pickup_position, float)
    if start.shape != (2,) or not np.isfinite(start).all():
        raise ValueError("invalid pickup registration")
    projected = (centre+up*dz, up)
    return cabinet_position(frames, now_ms, projected, dz, destination=True) - start


def cabinet_home(frames, now_ms, survey, *, dock=False):
    """Locate the same virtual reference over the seam before and after a route.

    Fit surface tilt in each view. The reference is the upper top at a fixed
    nominal camera XY. At the pickup dock the step lies to the left (+Y).
    Its change in cabinet coordinates measures return drift even with an
    empty lower top at departure and an occupied one at arrival.
    """
    z, dz = survey
    if not np.isfinite(z) or not -.020 <= dz <= -.004:
        raise ValueError("invalid cabinet survey")
    depth = _depth(frames, now_ms)
    cfg = near_profile()[2]
    mount = cfg["base_from_optical"]
    camera = cfg["color_from_depth"][:3, 3]
    sample = depth[::3, ::4]
    points = _rays()[::3, ::4]*sample[:, :, None]+camera
    x, y, h = np.moveaxis(points @ mount[:3, :3].T+mount[:3, 3], 2, 0)
    # Exclude the step itself, object edges and the front rim when fitting tilt.
    strip = (y < .04) if dock else (abs(y) > .046)
    valid = ((sample > 0) & (x > .315) & (x < .52) & strip
             & (abs(y) < .14) & (abs(h-z) < .055))
    x, y, h = x[valid], y[valid], h[valid]
    design = np.c_[x-.4, y, np.ones(len(h))]
    if not dock:
        design = np.c_[design, y > 0]
    keep = np.ones(len(h), bool)
    for band in (.008, .004, .003):
        if keep.sum() < max(250, .65*len(h)) or np.ptp(y[keep]) < .085:
            raise ValueError("inadequate cabinet registration coverage")
        coeff, _, rank, _ = np.linalg.lstsq(design[keep], h[keep], rcond=None)
        if rank < design.shape[1] or np.linalg.norm(coeff[:2]) > .10:
            raise ValueError("invalid cabinet registration surface")
        keep = abs(h-design@coeff) < band
    normal = np.r_[-coeff[:2], 1.]
    if abs(coeff[2]-z) > .003 or (not dock and abs(coeff[3]/np.linalg.norm(normal)-dz) > .001):
        raise ValueError("cabinet return surface changed")
    up = (normal/np.linalg.norm(normal)) @ mount[:3, :3]
    centre = (np.array([.4, 0., coeff[2]])-mount[:3, 3]) @ mount[:3, :3]
    return _registration(depth, (centre, up), dz, False, at_home=not dock)
