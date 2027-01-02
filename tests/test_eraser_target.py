"""Independent camera rays, archived eraser dimensions and displaced tabletop."""
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("cv2")
Rotation = pytest.importorskip("scipy.spatial.transform").Rotation
from so101_arm_bridge.policy_io import SensorFrame
from tools.lib.d415_near import near_profile
from tools.lib.eraser_target import eraser_target, field_replay, locate_eraser
from tools.lib.tape_archive import load_paths


def _scene(index, shift=(.010, -.010, .008), *, duplicate=False, missing=False):
    # Intersect rays with a tilted camera's table and closed oriented box.
    # The detector receives the nominal extrinsic and unshifted search hint.
    row, = (r for r in load_paths() if r["name"] == f"grasp-{index}")
    obj = row["object"]
    size = np.array([*sorted(obj["footprint_m"]), obj["height_m"]])
    yaw = np.arctan2(*obj["short_axis_xy"][::-1])
    hint = np.r_[obj["center_xy_m"], obj["table_z_m"]+size[2]/2]
    foot = hint+shift-[0, 0, size[2]/2]
    _, _, cfg = near_profile()
    k, mount = cfg["K"], cfg["base_from_optical"]
    position = mount[:3, 3]+[.003, .002, .004]
    rotation = Rotation.from_rotvec([.018, -.009, .011]).as_matrix() @ mount[:3, :3]
    v, u = np.mgrid[:480, :640]
    rays = np.stack([(u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(u)], axis=-1) @ rotation.T
    z = (foot[2]-position[2])/rays[:, :, 2]
    rgb = np.full((*z.shape, 3), [198, 153, 110], np.uint8)
    basis = Rotation.from_euler("z", yaw).as_matrix()
    direction = rays @ basis
    for centre in ([foot, foot+[0., .046, 0.]] if duplicate else [foot]):
        origin = (position-centre-[0., 0., size[2]/2]) @ basis
        t0, t1 = ((sign*size/2-origin)/direction for sign in (-1, 1))
        entry = np.minimum(t0, t1).max(axis=2)
        exit_ = np.maximum(t0, t1).min(axis=2)
        hit = (entry < exit_) & (entry > 0)
        if not missing:
            rgb[hit] = [205, 209, 210]
            z[hit] = entry[hit]
    payload = dict(**cfg, rgb=rgb, depth_m=z, valid=np.ones_like(z, dtype=bool))
    return payload, (hint, size, yaw), rotation.T @ (foot-position), rotation[2]


@pytest.mark.parametrize("index", range(33, 41))
@pytest.mark.parametrize("shift", [(.010, -.010, .008), (-.010, .010, -.008)])
def test_displaced_flat_and_upright_eraser(index, shift):
    frame, args, expected, up = _scene(index, shift)
    foot, normal = locate_eraser(frame, *args)
    np.testing.assert_allclose(foot, expected, atol=.0005)
    assert np.arccos(np.clip(normal @ up, -1., 1.)) < np.deg2rad(.01)


@pytest.mark.parametrize("issue", ["missing", "ambiguous", "no_table", "no_top", "paint", "wrong_profile"])
def test_unverified_data_cannot_authorize_grasp(issue):
    frame, args, *_ = _scene(40, duplicate=issue == "ambiguous", missing=issue == "missing")
    eraser = frame["rgb"][:, :, 2] == 210
    if issue == "no_table":
        frame["valid"][~eraser] = False
    elif issue == "no_top":
        frame["valid"][eraser] = False
    elif issue == "paint":
        background = _scene(40, missing=True)[0]
        frame["depth_m"] = background["depth_m"]
    elif issue == "wrong_profile":
        frame["K"] = np.eye(3)
    with pytest.raises(ValueError):
        locate_eraser(frame, *args)


def test_shift_between_exposures_and_changed_baseline_rejected():
    frame, args, foot, _ = _scene(33)
    burst = [SensorFrame(t, frame) for t in (0, 100, 200)]
    np.testing.assert_allclose(eraser_target(burst, 240, *args)[0], foot, atol=.0005)
    with pytest.raises(ValueError, match="stale"):
        eraser_target(burst, 400, *args)
    burst[-1] = SensorFrame(200, dict(frame, color_from_depth=np.eye(4)))
    with pytest.raises(ValueError, match="near"):
        eraser_target(burst, 240, *args)
    burst[-1] = SensorFrame(200, _scene(33, shift=(-.010, -.010, .008))[0])
    with pytest.raises(ValueError, match="moving"):
        eraser_target(burst, 240, *args)


def test_original_d415_silhouettes_if_available():
    folder = Path(__file__).resolve().parents[2]/"home-assistant/output"
    if not all((folder/f"grasp-object-20261118-{i}/000.npz").exists() for i in (33, 36, 37, 38, 40)):
        pytest.skip("optional archive is not installed")
    rows = field_replay(folder)
    assert len({r["capture_sha256"] for r in rows}) == 5
    assert sum(r["exposures"] for r in rows) == 15
    # Old wide images have no useful depth at the eraser itself. The recorded
    # RGB estimate is an independent comparison, not physical ground truth.
    assert all(r["max_spread_mm"] < .5 and r["difference_xy_mm"] < 8 for r in rows)
