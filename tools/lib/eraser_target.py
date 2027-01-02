"""Locate one known eraser on a static tabletop using calibrated D415 RGB-D.

The box dimensions and nominal short-axis direction are task inputs. The
output is the measured support point under the centre, in colour optical
metres. No robot, simulation, segmentation labels or device access here.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from .d415_near import near_profile
from .surface_vision import _recent
from .tape_target import _camera


def _support(z, valid, k, mount, u, v, radius):
    """Fit a robust, approximately horizontal plane around the coarse hint."""
    y, x = np.mgrid[max(0, v-radius):min(z.shape[0], v+radius):2,
                    max(0, u-radius):min(z.shape[1], u+radius):2]
    keep = valid[y, x] & np.isfinite(z[y, x]) & (z[y, x] >= .24) & (z[y, x] < .8)
    x, y = x[keep], y[keep]
    depth = z[y, x]
    p = np.stack([(x-k[0, 2])*depth/k[0, 0], (y-k[1, 2])*depth/k[1, 1], depth], axis=1)
    base = p @ mount[:3, :3].T + mount[:3, 3]
    if len(p) < 700:
        raise ValueError("missing table depth")
    keep = abs(base[:, 2]-np.median(base[:, 2])) < .012
    for band in (.005, .003, .003):
        if keep.sum() < 700 or keep.mean() < .50:
            raise ValueError("insufficient table consensus")
        a = base[keep]
        ab, _, rank, _ = np.linalg.lstsq(np.c_[a[:, :2], np.ones(len(a))], a[:, 2], rcond=None)
        if rank != 3 or np.linalg.norm(ab[:2]) > .12:
            raise ValueError("tilted table or poor plane fit")
        normal = np.r_[-ab[:2], 1.]
        keep = abs(base @ normal-ab[2]) < band
    if (keep.sum() < 700 or keep.mean() < .5 or np.ptp(x[keep]) < radius
            or np.ptp(y[keep]) < .4*radius):
        raise ValueError("insufficient table extent")
    length = np.linalg.norm(normal)
    return normal @ mount[:3, :3]/length, (ab[2]-normal @ mount[:3, 3])/length


def _project(k, points):
    pixels = points @ k.T
    return (pixels[:, :2]/pixels[:, 2:]).astype(np.float32)


def _fit(uv, k, normal, d, corners, height):
    """Invert the projected silhouette centroid, including visible side faces."""
    ray = np.linalg.solve(k, [*uv, 1.])
    middle = ray*((d+height/2)/(ray @ normal))
    for _ in range(3):
        hull = cv2.convexHull(_project(k, middle+corners))
        m = cv2.moments(hull)
        centre = np.array([m["m10"], m["m01"]])/m["m00"]
        ray[:2] += (uv-centre)/np.diag(k)[:2]
        middle = ray*((d+height/2)/(ray @ normal))
    return middle-height/2*normal, hull


def locate_eraser(frame, hint, size=(.0126, .0177, .0457), yaw=1.52652, *, archive=False):
    """Return the optical foot and upward normal. Wide is replay-only."""
    try:
        rgb, z, valid, k, mount = (np.asarray(frame[key]) for key in
                                   ("rgb", "depth_m", "valid", "K", "base_from_optical"))
        hint, size = np.asarray(hint, float), np.asarray(size, float)
    except (KeyError, TypeError) as exc:
        raise ValueError("incomplete eraser observation") from exc
    near = z.shape == (480, 640)
    profile, extrinsic, intrinsics = _camera("near" if near else "wide")
    intr = profile["intrinsics"]
    if (near == archive or z.shape != (intr["height"], intr["width"]) or z.dtype.kind != "f"
            or rgb.shape != (*z.shape, 3) or rgb.dtype != np.uint8
            or valid.shape != z.shape or valid.dtype != bool
            or k.shape != (3, 3) or k.dtype.kind != "f" or not np.allclose(k, intrinsics)
            or mount.shape != (4, 4) or mount.dtype.kind != "f" or not np.allclose(mount, extrinsic)
            or hint.shape != (3,) or not np.isfinite(hint).all()
            or size.shape != (3,) or not np.all((size > .005) & (size < .065)) or not np.isfinite(yaw)):
        raise ValueError("invalid D415 eraser observation or geometry")
    expected = mount[:3, :3].T @ (hint-mount[:3, 3])
    if not .25 <= expected[2] <= .70:
        raise ValueError("eraser outside working range")
    u, v = np.rint(_project(k, expected[None])[0]).astype(int)
    if not 0 <= u < z.shape[1] or not 0 <= v < z.shape[0]:
        raise ValueError("eraser outside image")
    radius = round(.104*k[0, 0]/expected[2])
    normal, d = _support(z, valid, k, mount, u, v, radius)
    axis = mount[:3, :3].T @ [np.cos(yaw), np.sin(yaw), 0.]
    axis -= normal*(normal @ axis)
    axis /= np.linalg.norm(axis)
    a, b, h = size
    base = np.array([i*a*axis+j*b*np.cross(normal, axis) for i, j in
                     ((-1, -1), (1, -1), (1, 1), (-1, 1))])/2
    corners = np.vstack((base-normal*h/2, base+normal*h/2))

    x0, y0 = max(0, u-radius), max(0, v-radius)
    crop = rgb[y0:v+radius, x0:u+radius].astype(np.float32)
    # Chromatic contrast to the local tabletop suppresses shadows. Confirm the
    # full shape and height separately rather than keying on a renderer colour.
    red, blue = crop[:, :, 0], crop[:, :, 2]
    chroma = (red-blue)/np.maximum(red+blue, 30.)
    bg = np.median(chroma)
    mask = (abs(chroma-bg) > max(.072, .48*abs(bg))) & (red+blue > 50)
    binary = cv2.medianBlur(mask.astype(np.uint8), 3)
    _, labels, stats, centres = cv2.connectedComponentsWithStats(binary)
    candidates = []
    for i, (x, y, w, height, count) in enumerate(stats[1:], 1):
        if (count < 90 or min(x, y) <= 0 or x+w >= crop.shape[1] or y+height >= crop.shape[0]):
            continue
        foot, hull = _fit(centres[i]+[x0, y0], k, normal, d, corners, h)
        if np.linalg.norm(foot-expected) > .070:
            continue
        predicted = np.zeros_like(binary)
        cv2.fillConvexPoly(predicted, np.rint(hull[:, 0]-[x0, y0]).astype(np.int32), 1)
        overlap = ((labels == i) & (predicted > 0)).sum()
        if overlap < .74*(count + predicted.sum()-overlap):
            continue
        # The real archived wide frames have a blind band at the eraser.
        # Near-mode operation requires measured depth on the object's top.
        if archive:
            candidates.append(foot)
            continue
        top = _project(k, foot+normal*h+base*.62)
        top_mask = np.zeros(z.shape, np.uint8)
        cv2.fillConvexPoly(top_mask, np.rint(top).astype(np.int32), 1)
        yy, xx = np.nonzero((top_mask > 0) & valid & np.isfinite(z) & (z >= .24))
        if len(xx) < .40*top_mask.sum():
            raise ValueError("missing eraser top depth")
        rays = np.c_[(xx-k[0, 2])/k[0, 0], (yy-k[1, 2])/k[1, 1], np.ones(len(xx))]
        error = (rays @ normal)*z[yy, xx]-d-h
        if np.median(abs(error)) > .004:
            raise ValueError("eraser height inconsistent with table")
        candidates.append(foot)
    if len(candidates) != 1:
        raise ValueError("expected one visible eraser")
    return candidates[0], normal


def eraser_target(frames, now, hint, size=(.0126, .0177, .0457), yaw=1.52652):
    """Stationary three-exposure estimate for the live near profile."""
    _recent(frames, now)
    cfg = near_profile()[2]
    for f in frames:
        for name in ("depth_K", "color_from_depth"):
            observed = np.asarray(f.payload.get(name))
            if (observed.shape != cfg[name].shape or observed.dtype.kind != "f"
                    or not np.allclose(observed, cfg[name])):
                raise ValueError("expected D415 near eraser frames")
    points, normals = zip(*(locate_eraser(f.payload, hint, size, yaw) for f in frames))
    centre = np.median(points, axis=0)
    normal = np.mean(normals, axis=0)
    normal /= np.linalg.norm(normal)
    if np.linalg.norm(points-centre, axis=1).max() > .0015 or np.min(normals @ normal) < .999:
        raise ValueError("moving eraser or inconsistent table")
    return centre, normal


def field_replay(folder):
    """Compare the five independent historical silhouettes with their recorded targets.

    Original wide mode could not measure the top at these distances. Never
    substitute this comparison for the near-mode depth check at execution.
    """
    wide, mount, k = _camera("wide")
    rows = []
    for number in (33, 36, 37, 38, 40):
        path = Path(folder)/f"grasp-object-20261118-{number}"
        target = json.loads((path/"target.json").read_bytes())
        profile = (path/"profile.json").read_bytes()
        report = (path/"report.json").read_bytes()
        metadata = json.loads((path/"metadata.json").read_bytes())
        if (hashlib.sha256(profile).hexdigest() != target["profile_file_sha256"]
                or hashlib.sha256(report).hexdigest() != target["capture_report_sha256"]
                or target["calibration_id"] != wide["source_id"]
                or not np.array_equal(json.loads(profile)["base_from_optical"], mount)
                or metadata["color_intrinsics"] != wide["intrinsics"]
                or metadata["depth_scale_m"] != wide["depth_scale_m"]):
            raise ValueError("unbound eraser field capture")
        goal = np.asarray(target["target_base_xyz_m"])
        obj = target["object"]
        size = [*obj["footprint_m"], obj["height_m"]]
        yaw = np.arctan2(*obj["short_axis_xy"][::-1])
        feet, stamps = [], set()
        for index, entry in enumerate(json.loads(report)["records"]):
            name = f"{index:03}.npz"
            camera = entry["camera"]
            stamp = camera["color_frame"]["number"]
            if (entry["file"] != name or stamp in stamps or camera["camera_device"] != wide["identity"]
                    or camera["observed_camera_device"] != wide["identity"]
                    or hashlib.sha256((path/name).read_bytes()).hexdigest() != entry["sha256"]):
                raise ValueError("invalid eraser exposure")
            stamps.add(stamp)
            with np.load(path/name, allow_pickle=False) as a:
                depth = a["depth_aligned"]*metadata["depth_scale_m"]
                frame = dict(rgb=a["color_bgr"][:, :, ::-1], depth_m=depth, valid=depth > 0,
                             K=k, base_from_optical=mount)
                foot, _ = locate_eraser(frame, goal, size, yaw, archive=True)
                feet.append(mount[:3, :3] @ foot+mount[:3, 3])
        if len(feet) != 3:
            raise ValueError("incomplete eraser capture")
        point = np.median(feet, axis=0)
        delta = (point-goal)*1000
        rows.append(dict(name=f"grasp-{number}", exposures=len(feet),
                         capture_sha256=target["capture_report_sha256"],
                         mode="wide archival silhouette and tabletop only",
                         measured_foot_m=point.tolist(), difference_xy_mm=float(np.linalg.norm(delta[:2])),
                         delta_z_mm=float(delta[2]), max_spread_mm=float(1000*np.max(
                             np.linalg.norm(feet-point, axis=1)))))
    return rows
