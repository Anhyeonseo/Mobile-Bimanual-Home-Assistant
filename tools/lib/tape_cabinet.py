"""Recover the missing grasp cabinet AABBs from the original registered D415 depth."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
BOUNDS = ROOT / "data/g474-orin-sim/grasp_cabinets.json"


def cabinet(capture):
    """Same ROI, subsampling, plane threshold, image corners and margins as the field planner."""
    def read(name):
        return json.loads((capture / name).read_text())
    meta, profile = read("metadata.json"), read("profile.json")
    frame = read("report.json")["records"][0]
    path = capture / frame["file"]
    if hashlib.sha256(path.read_bytes()).hexdigest() != frame["sha256"]:
        raise ValueError("depth capture digest mismatch")
    with np.load(path, allow_pickle=False) as a:
        z = a["native_depth"].astype(float)*meta["depth_scale_m"]
    v, u = np.indices(z.shape)
    mask = (z > .15) & (z < 1.2) & (u % 2 == 0) & (v % 2 == 0)
    z, u, v = z[mask], u[mask], v[mask]
    k = meta["native_depth_intrinsics"]
    q = np.column_stack(((u-k["ppx"])*z/k["fx"], (v-k["ppy"])*z/k["fy"], z))
    extr = meta["depth_to_color"]
    q = q @ np.array(extr["rotation_column_major"]).reshape(3, 3, order="F").T + extr["translation_m"]
    k = meta["color_intrinsics"]
    f, pp = np.array([k["fx"], k["fy"]]), np.array([k["ppx"], k["ppy"]])
    uv = q[:, :2]/q[:, 2:] * f + pp
    points = q[(abs(uv[:, 0]-640)<200) & (abs(uv[:, 1]-400)<150)]
    transform = np.array(profile["base_from_optical"])
    rng = np.random.default_rng(14)
    subset = points[rng.choice(len(points), min(len(points), 2500), replace=False)]
    best = 0
    for _ in range(240):
        a, b, c = subset[rng.choice(len(subset), 3, replace=False)]
        n = np.cross(b-a, c-a)
        if np.linalg.norm(n)<1e-10:
            continue
        n /= np.linalg.norm(n)
        if abs(n @ transform[2, :3]) < np.cos(np.deg2rad(25)):
            continue
        count = np.count_nonzero(abs((subset-a) @ n) < .004)
        if count > best:
            best, mask = count, abs((points-a) @ n) < .004
    if best < 3:
        raise ValueError("no cabinet top")
    for _ in range(6):
        center = points[mask].mean(axis=0)
        n = np.linalg.svd(points[mask]-center, full_matrices=False)[2][-1]
        mask = abs((points-center) @ n) < .004
    pixels = np.array([[30, 600], [1278, 600], [1278, 25], [100, 25]])
    rays = np.column_stack(((pixels-pp)/f, np.ones(4)))
    corners = rays * ((center @ n)/(rays @ n))[:, None]
    xy = (corners @ transform[:3, :3].T + transform[:3, 3])[:, :2]
    low = np.r_[xy.min(axis=0)-.01, profile["ground_z_m"]]
    high = np.r_[xy.max(axis=0)+.03, read("object.json")["table_z_m"]]
    return dict(frame_sha256=frame["sha256"], inliers=int(mask.sum()),
                bounds_m=[low.tolist(), high.tolist()])


if __name__ == "__main__":
    records = {p.name: cabinet(p/"capture") for p in sorted(
        (ROOT.parent/"home-assistant/output").glob("grasp-execution-*"))}
    if len(records) != 8:
        raise ValueError("expected the original eight grasp folders")
    BOUNDS.write_text(json.dumps(records, indent=2, allow_nan=False)+"\n")
