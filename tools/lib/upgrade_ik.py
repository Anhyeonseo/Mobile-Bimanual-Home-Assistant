"""Local, offline TCP inverse kinematics for the six-axis simulation profile."""
from __future__ import annotations

from numbers import Real

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .upgrade_calibration import tcp_pose


POSITION_TOL_MM = 0.1
ORIENTATION_TOL_RAD = 0.001


def _numeric(value, shape, name):
    entries = np.asarray(value, dtype=object)
    if entries.shape != shape or any(isinstance(v, (bool, np.bool_)) or not isinstance(v, Real)
                                     for v in entries.flat):
        raise ValueError(f"{name} requires real numbers with shape {shape}")
    try:
        result = entries.astype(float)
    except OverflowError as exc:
        raise ValueError(f"{name} is out of numeric range") from exc
    if not np.isfinite(result).all():
        raise ValueError(f"{name} must be finite")
    return result


def solve_tcp(profile, side, base_from_tcp, lift_m, seed_rad):
    """Return a bounded local solution at fixed lift, or raise ValueError.

    The target is an SE(3) matrix in the base frame. Seed and result are in
    simulation joint order. This checks endpoint geometry only, with no
    collision, trajectory or real-robot authorization implied.
    """
    if not isinstance(profile, dict) or profile.get("motion_authorized") is not False:
        raise ValueError("an offline profile with motion_authorized=False is required")
    if not isinstance(side, str) or side not in ("left", "right"):
        raise ValueError("side must be left or right")
    try:
        limits = [entry["range_rad"] for entry in profile["chain"]]
    except (TypeError, KeyError) as exc:
        raise ValueError("profile must include six joint ranges") from exc
    lower, upper = _numeric(limits, (6, 2), "joint limits").T
    if np.any(lower >= upper):
        raise ValueError("each joint range must be increasing")
    seed = _numeric(seed_rad, (6,), "seed_rad")
    if np.any(seed < lower) or np.any(seed > upper):
        raise ValueError("seed_rad outside joint limits")
    lift = _numeric(lift_m, (), "lift_m").item()
    target = _numeric(base_from_tcp, (4, 4), "base_from_tcp")
    rotation = target[:3, :3]
    if (not np.allclose(target[3], (0, 0, 0, 1), atol=1e-9, rtol=0)
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or np.linalg.det(rotation) <= 0):
        raise ValueError("base_from_tcp must be a rigid transform with a proper rotation")

    def residual(q):
        actual = tcp_pose(profile, side, q, lift)
        translation = actual[:3, 3] - target[:3, 3]
        rotvec = Rotation.from_matrix(rotation.T @ actual[:3, :3]).as_rotvec()
        # Weight each error by its acceptance tolerance, without Euler angles.
        return np.r_[translation * (1000 / POSITION_TOL_MM), rotvec / ORIENTATION_TOL_RAD]

    result = least_squares(residual, seed, bounds=(lower, upper), max_nfev=200,
                           xtol=1e-11, ftol=1e-11, gtol=1e-11)
    err = residual(result.x)
    pos = float(np.linalg.norm(err[:3]) * POSITION_TOL_MM)
    angle = float(np.linalg.norm(err[3:]) * ORIENTATION_TOL_RAD)
    if not (result.success and pos <= POSITION_TOL_MM and angle <= ORIENTATION_TOL_RAD):
        raise ValueError(f"no bounded TCP solution from this seed ({pos:.4g} mm, {angle:.4g} rad)")
    return dict(q_rad=result.x.tolist(), position_error_mm=pos, orientation_error_rad=angle,
                motion_authorized=False)
