"""Convert policy rows to SI endpoints before the Jetson scheduler commits them.

One row ends dt_ms after the previous endpoint. The caller supplies the anchor
at the start of the chunk and owns admission time, resampling and motion limits.
Widths are positive openings. Base velocity is always a body-frame twist.
No ROS, SciPy or device dependency is needed for non-Cartesian actions.
"""
from __future__ import annotations

from .policy_runtime import _finite, _integer, _ordered, _vector


ACTION_DIMS = {
    "whole_body": 18, "velocity": 18, "joint_delta": 18, "joint_position": 14,
    "aloha": 14, "base_velocity": 3, "gripper": 2, "tcp_pose": 18, "tcp_delta": 18,
}
_ZERO_BASE = (0., 0., 0.)
_FRACTION_EPS = 1e-6


def _sequence(values, rank):
    """Also accept dense numeric NumPy arrays without importing NumPy at startup."""
    if hasattr(values, "ndim"):
        if (values.ndim != rank or getattr(getattr(values, "dtype", None), "kind", "") not in
                ("i", "u", "f") or hasattr(values, "mask")):
            raise ValueError(f"expected a dense numeric array of rank {rank}")
        values = values.tolist()
    if not _ordered(values) or not len(values):
        raise ValueError("expected a nonempty ordered sequence")
    return values


class ActionAdapter:
    """Decode a complete [horizon, dimension] chunk or raise without publishing it.

    The optional IK callable receives one side, [xyz, rotation vector] in
    base_link, the previous joint seed and lift, and the requested new lift.
    TCP delta translation and orientation use the axes of base_link.
    """

    def __init__(self, ik=None):
        if ik is not None and not callable(ik):
            raise ValueError("expected a callable IK solver")
        self.ik = ik

    def convert(self, kind, rows, *, anchor, dt_ms):
        if not isinstance(kind, str) or kind not in ACTION_DIMS:
            raise ValueError("unknown action kind")
        dt = _finite(_integer(dt_ms, "dt_ms", 1)) / 1000
        prior = _vector(_sequence(anchor, 1))
        decoded = tuple(_vector(_sequence(row, 1), ACTION_DIMS[kind])
                        for row in _sequence(rows, 2))
        endpoints = []
        for row in decoded:
            prior = _vector(self._endpoint(kind, row, prior, dt))
            endpoints.append(prior)
        return tuple(endpoints)

    def _endpoint(self, kind, row, previous, dt):
        if kind == "whole_body":
            return row
        if kind in ("velocity", "joint_delta"):
            scale = dt if kind == "velocity" else 1.
            return tuple(v if 14 <= i < 17 else previous[i]+scale*v
                         for i, v in enumerate(row))
        if kind in ("joint_position", "aloha"):
            arms = list(row)
            if kind == "aloha":
                for i in (6, 13):
                    # Preserve tiny normalized overshoots for the supervisor
                    # to correct and log consistently with SI policies.
                    if not -_FRACTION_EPS <= arms[i] <= 1+_FRACTION_EPS:
                        raise ValueError("ALOHA opening fraction outside [0, 1] tolerance")
                    arms[i] *= .05
            return (*arms, *_ZERO_BASE, previous[17])
        if kind == "base_velocity":
            return (*previous[:14], *row, previous[17])
        if kind == "gripper":
            return (*previous[:6], row[0], *previous[7:13], row[1], *_ZERO_BASE, previous[17])
        if self.ik is None:
            raise ValueError("TCP commands require IK")
        arms = []
        for side, start in (("left", 0), ("right", 7)):
            q = self.ik(side, row[start:start+6], seed_rad=previous[start:start+6],
                        previous_lift_m=previous[17], lift_m=row[17], delta=kind=="tcp_delta")
            arms.extend(_vector(_sequence(q, 1), 6))
            arms.append(row[start+6])
        return (*arms, *row[14:])
