"""D415 near-profile adapter for recorded or simulated synchronised arrays."""
from functools import lru_cache
import json
from pathlib import Path
from types import MappingProxyType

import numpy as np

from .fingertip_calibration import load_fingertips

DEVICE = Path(__file__).resolve().parents[2]/"config/home_assistant/camera_device.near.observed.json"
MIN_Z = .24  # Conservative near-mode operating assumption, see docs/REALSENSE.md.


def _matrix(k):
    return np.array([[k["fx"], 0., k["ppx"]], [0., k["fy"], k["ppy"]], [0., 0., 1.]])


@lru_cache(maxsize=1)
def near_profile():
    record = json.loads(DEVICE.read_bytes())
    camera = load_fingertips().profile["camera"]
    near = camera["streams"]["near"]
    data = record["sdk_calibration"]
    if (near["identity"] != record["camera_device"] or data["color_intrinsics"] != near["intrinsics"]
            or data["depth_scale_m"] != near["depth_scale_m"]
            or any(data["native_depth_intrinsics"]["coeffs"]) or any(near["intrinsics"]["coeffs"])):
        raise ValueError("incompatible D415 calibration")
    matrices = dict(
        K=_matrix(near["intrinsics"]), depth_K=_matrix(data["native_depth_intrinsics"]),
        base_from_optical=np.array(camera["base_from_optical"]),
        color_from_depth=np.array(data["color_optical_from_depth_optical"]))
    frozen = {key: np.frombuffer(value.tobytes(), dtype=value.dtype).reshape(value.shape)
              for key, value in matrices.items()}
    return MappingProxyType(near["identity"]), data["depth_scale_m"], MappingProxyType(frozen)


def _align(depth, k, color, transform):
    # Rasterize each valid native sample at its projected pixel footprint.
    # Keep the nearest surface on overlap and leave unsupported pixels invalid.
    v, u = np.nonzero(depth)
    z = depth[v, u]
    points = np.stack(((u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z), axis=1)
    xyz = points @ transform[:3, :3].T + transform[:3, 3]
    uv = xyz[:, :2] * np.diag(color)[:2]/xyz[:, 2:] + color[:2, 2]
    aligned = np.full((480, 640), np.inf, np.float32)
    lo = np.floor(uv).astype(int)
    half = .5*np.diag(color)[:2]/np.diag(k)[:2]
    for du, dv in ((0, 0), (0, 1), (1, 0), (1, 1)):
        x, y = lo[:, 0]+du, lo[:, 1]+dv
        mask = ((x >= 0) & (x < 640) & (y >= 0) & (y < 480)
                & (abs(x-uv[:, 0]) <= half[0]) & (abs(y-uv[:, 1]) <= half[1]))
        np.minimum.at(aligned, (y[mask], x[mask]), xyz[mask, 2])
    aligned[~np.isfinite(aligned)] = 0.
    return aligned


def near_frame(color_bgr, native_z16, identity):
    """Caller binds acquisition times separately. No device or ROS imports."""
    expected, scale, cfg = near_profile()
    if (identity != expected or color_bgr.shape != (480, 640, 3) or color_bgr.dtype != np.uint8
            or native_z16.shape != (360, 640) or native_z16.dtype != np.uint16):
        raise ValueError("wrong D415 near stream or device")
    depth = native_z16.astype(np.float32)*scale
    depth[(depth < MIN_Z) | (depth > 3.5)] = 0.
    aligned = _align(depth, cfg["depth_K"], cfg["K"], cfg["color_from_depth"])
    return dict(**cfg, rgb=color_bgr[:, :, ::-1].copy(), depth_m=aligned, valid=aligned > 0,
                native_m=depth, native_valid=depth > 0)
