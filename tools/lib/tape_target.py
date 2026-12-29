"""Localize a single dark tape patch from a stationary D415 wide or near RGB-D frame.

The archived target is only a coarse search hint. Intersect the observed
centroid ray with the surrounding support, never a filled-in tape depth.
"""
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy import ndimage

from .fingertip_calibration import load_fingertips
from .tape_archive import load_paths


@lru_cache(maxsize=2)
def _camera(stream="wide"):
    camera = load_fingertips().profile["camera"]
    profile = camera["streams"][stream]
    k = profile["intrinsics"]
    return (profile, np.asarray(camera["base_from_optical"]),
            np.array([[k["fx"], 0., k["ppx"]], [0., k["fy"], k["ppy"]], [0., 0., 1.]]))


def _plane(depth, valid, k, transform, u, v, scale):
    """Fit the local support outside the patch, allowing near-range depth loss."""
    du, dv = round(90*scale), round(65*scale)
    y, x = np.mgrid[max(0, round(v)-dv):min(depth.shape[0], round(v)+dv+1),
                    max(0, round(u)-du):min(depth.shape[1], round(u)+du+1)]
    mask = valid[y, x] & ((abs(x-u) > 32*scale) | (abs(y-v) > 26*scale))
    x, y = x[mask], y[mask]
    z = depth[y, x]
    q = np.column_stack(((x-k[0, 2])/k[0, 0]*z, (y-k[1, 2])/k[1, 1]*z, z))
    xyz = q @ transform[:3, :3].T + transform[:3, 3]
    keep = np.isfinite(z) & (z > .12) & (z < 1.)
    minimum = round(2000*scale**2)
    if keep.sum() < minimum:
        raise ValueError("missing D415 support depth")
    keep &= abs(xyz[:, 2]-np.median(xyz[keep, 2])) < .012
    for band in (.005, .0035):
        if keep.sum() < minimum:
            raise ValueError("insufficient D415 plane support")
        p = xyz[keep]
        ab, _, rank, _ = np.linalg.lstsq(np.c_[p[:, :2], np.ones(len(p))], p[:, 2], rcond=None)
        if rank != 3 or np.linalg.norm(ab[:2]) > .12:
            raise ValueError("tilted or unobservable tape support")
        normal = np.r_[-ab[:2], 1.]
        keep &= abs(xyz @ normal-ab[2]) < band
    # The closest portion of the plane can fall below the D415 stereo
    # range. Demand bilateral support and cap vertical extrapolation.
    if keep.mean() < .55 or keep.sum() < minimum:
        raise ValueError("insufficient tape plane consensus")
    top, bottom = np.quantile((y[keep]-v)/scale, [.01, .99])
    if (min(np.sum(x[keep] < u-40*scale), np.sum(x[keep] > u+40*scale)) < .25*minimum
            or bottom-top < 45 or top > 18 or bottom < -18):
        raise ValueError("occluded or inconsistent tape support")
    return normal @ transform[:3, :3], ab[2]-normal @ transform[:3, 3]


def locate_tape(frame, expected_xyz, *, return_normal=False):
    """Return optical XYZ in metres and optionally the optical upward unit normal."""
    try:
        rgb, depth, valid, k, mount = (np.asarray(frame[key]) for key in
                                      ("rgb", "depth_m", "valid", "K", "base_from_optical"))
        expected = np.asarray(expected_xyz, dtype=float)
    except (TypeError, KeyError) as exc:
        raise ValueError("missing tape observation") from exc
    profile, transform, nominal = _camera("near" if depth.shape == (480, 640) else "wide")
    intr = profile["intrinsics"]
    # Preserve angular windows and minimum visible area at both focal lengths.
    scale = nominal[1, 1]/_camera()[2][1, 1]
    if (depth.shape != (intr["height"], intr["width"]) or depth.dtype.kind != "f"
            or valid.shape != depth.shape or valid.dtype != bool
            or rgb.shape != (*depth.shape, 3) or rgb.dtype != np.uint8
            or expected.shape != (3,) or not np.isfinite(expected).all()
            or mount.shape != (4, 4) or mount.dtype.kind not in "fi"
            or not np.allclose(mount, transform, atol=1e-7, rtol=0)
            or k.shape != (3, 3) or k.dtype.kind not in "fi"
            or not np.allclose(k, nominal, atol=1e-6, rtol=.001)):
        raise ValueError("expected calibrated wide or near D415 RGB-D")
    hint = transform[:3, :3].T @ (expected-transform[:3, 3])
    if not .15 < hint[2] < 1.:
        raise ValueError("tape outside viewing range")
    u, v = np.rint((k @ hint)[:2]/hint[2]).astype(int)
    radius = round(.085*k[0, 0]/hint[2])
    x0, y0 = max(0, u-radius), max(0, v-radius)
    if u < 0 or v < 0 or u >= depth.shape[1] or v >= depth.shape[0]:
        raise ValueError("tape outside camera frame")
    gray = rgb[y0:v+radius, x0:u+radius] @ np.array([.299, .587, .114])
    background = np.median(gray)
    ids, _ = ndimage.label(gray < min(70., .50*background))
    candidates = []
    for label, box in enumerate(ndimage.find_objects(ids), 1):
        sy, sx = box
        if min(sx.stop-sx.start, sy.stop-sy.start) < round(7*scale):
            continue
        y, x = np.nonzero(ids[box] == label)
        if (not 180*scale**2 <= len(x) <= 4000*scale**2 or min(sy.start, sx.start) == 0
                or sy.stop == gray.shape[0] or sx.stop == gray.shape[1]
                or np.mean(gray[box][y, x]) > background-25):
            continue
        x, y = x+x0+sx.start, y+y0+sy.start
        u, v = x.mean(), y.mean()
        normal, d = _plane(depth, valid, k, transform, u, v, scale)
        rays = np.column_stack(((x-k[0, 2])/k[0, 0], (y-k[1, 2])/k[1, 1], np.ones(len(x))))
        # Dark tape can have no depth. When it does, reject evidence of a
        # raised object rather than projecting its outline onto the table.
        z = depth[y, x]
        measured = valid[y, x] & np.isfinite(z) & (z > 0.)
        if measured.sum() >= len(z)*.2 and abs(np.median((rays[measured] @ normal)*z[measured]-d)) > .006:
            raise ValueError("dark patch inconsistent with support height")
        points = rays*(d/(rays @ normal))[:, None]
        xy = (points @ transform[:3, :3].T)[:, :2]
        # Uniform rectangular surface has variance side_length**2 / 12.
        short, long = np.sqrt(12*np.linalg.eigvalsh(np.cov(xy.T)))
        if not (.005 <= short <= long <= .026 and long/short < 2.5):
            continue
        ray = rays.mean(axis=0)
        optical = ray*(d/(ray @ normal))
        if np.linalg.norm(optical-hint) <= .060:
            candidates.append((optical, normal/np.linalg.norm(normal)))
    if len(candidates) != 1:
        raise ValueError("expected a single visible tape patch")
    return candidates[0] if return_normal else candidates[0][0]


def field_replay(folder):
    """Re-estimate 5 historical requests from 4 distinct stationary captures."""
    wide, transform, k = _camera()
    results = []
    for row in load_paths():
        if row["name"] not in ("tape-04", "tape-09", "tape-11", "tape-13", "tape-20"):
            continue
        path = Path(folder)/row["capture"]/"capture"
        first = row["name"] == "tape-04"
        target = json.loads(((path.parent if first else path)/"target.json").read_bytes())
        meta = json.loads((path/"metadata.json").read_bytes())
        profile = (path/"profile.json").read_bytes()
        report = (path/"report.json").read_bytes()
        if not first and (target["capture_report_sha256"] != hashlib.sha256(report).hexdigest()
                          or target["profile_file_sha256"] != hashlib.sha256(profile).hexdigest()):
            raise ValueError("unbound tape archive")
        profile = json.loads(profile)
        if (profile["calibration_id"] != wide["source_id"] or profile["camera_device"] != wide["identity"]
                or not np.array_equal(transform, profile["base_from_optical"])
                or meta["color_intrinsics"] != wide["intrinsics"]
                or meta["aligned_depth_intrinsics"] != wide["intrinsics"]
                or meta["depth_scale_m"] != wide["depth_scale_m"]
                or not np.array_equal(target["target_base_xyz_m"], row["target_fixed_tip_m"])):
            raise ValueError("archived D415 calibration mismatch")
        hits, numbers = [], set()
        for index, record in enumerate(json.loads(report)["records"]):
            camera = record["camera"]
            number = camera["color_frame"]["number"]
            if (camera["camera_device"] != wide["identity"] or number in numbers
                    or camera["observed_camera_device"] != wide["identity"]
                    or record["file"] != f"{index:03}.npz"):
                raise ValueError("invalid D415 frame sequence")
            numbers.add(number)
            file = path/record["file"]
            if hashlib.sha256(file.read_bytes()).hexdigest() != record["sha256"]:
                raise ValueError("modified D415 exposure")
            with np.load(file, allow_pickle=False) as z:
                depth = z["depth_aligned"]*meta["depth_scale_m"]
                frame = dict(rgb=z["color_bgr"][:, :, ::-1], depth_m=depth, valid=depth > 0,
                             K=k, base_from_optical=transform)
                point = locate_tape(frame, row["target_fixed_tip_m"])
                hits.append(transform[:3, :3] @ point + transform[:3, 3])
        if len(hits) != (10 if first else 3):
            raise ValueError("incomplete field capture")
        xyz = np.median(hits, axis=0)
        delta = 1000*(xyz-row["target_fixed_tip_m"])
        results.append(dict(name=row["name"], exposures=len(hits),
                            capture_sha256=hashlib.sha256(report).hexdigest(),
                            measured_base_m=xyz.tolist(), difference_mm=float(np.linalg.norm(delta)),
                            difference_xy_mm=float(np.linalg.norm(delta[:2])),
                            max_spread_mm=float(1000*np.max(np.linalg.norm(hits-xyz, axis=1)))))
    return results
