"""Calibrated depth-only localization at a stationary, surveyed pick station.

The motion planner receives a displacement and never sees fixture coordinates,
segmentation IDs, a body pose or contact forces.  The bench footprint is the
registration datum.  A movable/unknown table requires a new registration.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy import ndimage


@dataclass(frozen=True)
class Station:
    # All z values are in the carried-over base calibration, not MuJoCo world.
    surface_z: float = .5848
    x_range: tuple[float, float] = (.422, .688)
    y_range: tuple[float, float] = (.008, .338)
    pick_xy: tuple[float, float] = (.447, .158)
    footprint: tuple[float, float] = (.030, .030)
    height: float = .060


def _cloud(frame):
    """Back-project optical Z. Reject shape/scale errors before any planning."""
    try:
        k, transform, z, valid = (np.asarray(frame[key]) for key in
                                  ("K", "base_from_optical", "depth_m", "valid"))
    except (KeyError, TypeError) as exc:
        raise ValueError("missing depth calibration or frame") from exc
    if (z.ndim != 2 or z.shape != valid.shape or valid.dtype != bool or
            k.shape != (3, 3) or transform.shape != (4, 4) or
            any(a.dtype.kind not in "fiu" for a in (k, transform, z)) or
            not np.isfinite(k).all() or not np.isfinite(transform).all() or
            min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1]) or
            not np.allclose(transform[3], [0, 0, 0, 1])):
        raise ValueError("invalid depth geometry")
    rotation = transform[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            np.linalg.det(rotation) < .9999):
        raise ValueError("invalid camera orientation")
    y, x = np.indices(z.shape)
    good = valid & np.isfinite(z) & (z > .12) & (z < 3.5)
    depth = np.where(good, z, 0.)
    xyz = np.stack(((x - k[0, 2]) / k[0, 0] * depth,
                    (y - k[1, 2]) / k[1, 1] * depth, depth), axis=-1)
    return xyz @ rotation.T + transform[:3, 3], good


def _edge_slope(across, along, lo, hi):
    """Fit the near visible edge in strips, robust to a few occluded strips."""
    bins = np.linspace(lo, hi, 17)
    points = []
    for a, b in zip(bins, bins[1:]):
        v = along[(across >= a) & (across < b)]
        if len(v) >= 40:
            points.append(((a + b) / 2, np.quantile(v, .01)))
    if len(points) < 10:
        raise ValueError("station edge occluded")
    slopes = [(b[1] - a[1]) / (b[0] - a[0]) for a in points for b in points
              if b[0] - a[0] > (hi - lo) / 3]
    return float(np.median(slopes))


def locate(frame, station=Station()):
    """Fit the support plane and test a single raised, rectangular top in it."""
    cloud, good = _cloud(frame)
    x, y, z = np.moveaxis(cloud, 2, 0)
    x0, x1 = station.x_range
    y0, y1 = station.y_range
    near = good & (x > x0 - .03) & (x < x1 + .03) & (y > y0 - .03) & (y < y1 + .03)
    # Start inside the tabletop away from its vertical sides and the pickup
    # zone. An absolute Z cut over the whole image biases a tilted-plane fit.
    mask = (near & (x > x0 + .085) & (x < x1 - .045) & (y > y0 + .045)
            & (y < y1 - .075) & (abs(z - station.surface_z) < .055))
    # Refit after trimming returns from vertical faces and the table edges.
    for band in (.007, .0035):
        if mask.sum() < 1500:
            raise ValueError("insufficient support plane")
        points = cloud[mask]
        ab, _, rank, _ = np.linalg.lstsq(np.c_[points[:, :2], np.ones(len(points))],
                                          points[:, 2], rcond=None)
        if rank != 3 or np.linalg.norm(ab[:2]) > .07:
            raise ValueError("unregistered or tilted support plane")
        height = z - (x * ab[0] + y * ab[1] + ab[2])
        mask = near & (abs(height) < band)
    if mask.sum() < 1500:
        raise ValueError("support plane missing")
    # A biased camera can return three consistent but wrong centroids. Recover
    # table orientation from two perpendicular edges, then project each point
    # along the plane normal before measuring its in-plane displacement.
    u, v = x[mask], y[mask]
    slopes = [-_edge_slope(v, u, y0 + .04, y1 - .09),
              _edge_slope(u, v, x0 + .05, x1 - .035)]
    if abs(slopes[0] - slopes[1]) > .035 or max(map(abs, slopes)) > .08:
        raise ValueError("inconsistent station orientation")
    angle = np.arctan(np.mean(slopes))
    c, s = np.cos(angle), np.sin(angle)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    norm = 1 + ab[:2] @ ab[:2]
    dx, dy = x - cx + ab[0] * height / norm, y - cy + ab[1] * height / norm
    x, y = cx + c * dx + s * dy, cy - s * dx + c * dy
    # Use both parallel edges, away from image crop and robot occlusions.
    tx = x[mask & (y > y0 + .055) & (y < y1 - .105)]
    ty = y[mask & (x > x0 + .055) & (x < x1 - .045)]
    if min(tx.size, ty.size) < 800:
        raise ValueError("insufficient visible station edges")
    edges = np.array([np.quantile(axis, [.002, .998]) for axis in (tx, ty)])
    residual = edges - np.array([station.x_range, station.y_range])
    shift = residual.mean(axis=1)
    if np.max(abs(residual)) > .025 or np.max(np.ptp(residual, axis=1)) > .009:
        raise ValueError("station registration inconsistent")
    # Reject ambiguous targets by connected depth support. Closing only groups
    # adjacent pixels. It never manufactures points for shape or centre fitting.
    raised = near & (abs(height - station.height) < .0035)
    labels, count = ndimage.label(ndimage.binary_closing(raised, np.ones((3, 3))))
    groups = []
    for tag in range(1, count + 1):
        ids = raised & (labels == tag)
        if ids.sum() < 65:
            continue
        pts = np.column_stack((x[ids], y[ids]))
        lo, hi = np.quantile(pts, [.025, .975], axis=0)
        if np.any(abs(hi - lo - np.asarray(station.footprint)) > .006):
            raise ValueError("unexpected target footprint")
        centre = (lo + hi) / 2 - shift
        # The top must cover the interior as well as the outline.
        coverage = np.histogram2d(*pts.T, bins=4, range=np.stack([lo, hi], axis=1))[0]
        if np.min(coverage) < 2:
            raise ValueError("partially occluded target")
        groups.append((centre, int(len(pts))))
    if len(groups) != 1:
        raise ValueError("expected one visible target")
    centre, n = groups[0]
    return centre - station.pick_xy, dict(top_pixels=n, yaw_deg=round(float(np.degrees(angle)), 4),
                                         registration_mm=(1000 * shift).round(3).tolist())


def consensus(frames, now_ms, station=Station()):
    """A single exposure repeated by a driver cannot count as three votes."""
    if len(frames) != 3 or type(now_ms) is not int:
        raise ValueError("need three recent depth exposures")
    stamps = [t for t, _ in frames]
    if (any(type(t) is not int or t < 0 for t in stamps) or
            any(not 60 <= b - a <= 140 for a, b in zip(stamps, stamps[1:])) or
            not 0 <= now_ms - stamps[-1] <= 120 or now_ms - stamps[0] > 360):
        raise ValueError("stale or reordered depth frames")
    rows = [locate(frame, station) for _, frame in frames]
    observations = np.array([r[0] for r in rows])
    offset = np.median(observations, axis=0)
    spread = float(np.linalg.norm(observations - offset, axis=1).max())
    if spread > .002:
        raise ValueError("target moved or depth estimates disagree")
    return offset, dict(stamps_ms=stamps, spread_mm=round(spread * 1000, 3),
                        frames=[r[1] for r in rows])


class StationCamera:
    """Synchronous D415 fixture. No access to object properties in inference."""

    def __init__(self, realism=None, *, fault=None):
        self.realism = realism
        self.fault = fault
        self.frames = []
        self.summary = {}
        self.sensor = None

    def observe(self, robot):
        from .sim_sensors import SimSensors

        if self.sensor is None:
            self.sensor = SimSensors(robot._lab.plant, realism=self.realism)
            self.sensor.set_enabled("lidar", False)
        fresh = self.sensor(robot.now_ms)
        if "rgbd" in fresh:
            stamp, payload = fresh["rgbd"]
            if self.fault == "blind":
                payload = dict(payload, valid=np.zeros_like(payload["valid"]))
            elif self.fault == "replay" and self.frames:
                stamp, payload = self.frames[0]
            self.frames.append((stamp, payload))

    def __call__(self, robot):
        self.observe(robot)
        offset, self.summary = consensus(self.frames, robot.now_ms)
        return offset

    def close(self):
        if self.sensor is not None:
            self.sensor.close()
            self.sensor = None
        self.frames.clear()
