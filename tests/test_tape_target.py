"""The D415 target is a measured patch, not the nominal planning hint."""
from pathlib import Path

import numpy as np
import pytest

from tools.lib.fingertip_calibration import load_fingertips
from tools.lib.tape_target import field_replay, locate_tape


HINT = np.array([.41, .10, .734])
TARGET = HINT + [.022, -.038, .008]


@pytest.fixture(scope="module", params=["wide", "near"])
def scene(request):
    camera = load_fingertips().profile["camera"]
    transform = np.array(camera["base_from_optical"])
    intr = camera["streams"][request.param]["intrinsics"]
    k = np.array([[intr["fx"], 0., intr["ppx"]], [0., intr["fy"], intr["ppy"]], [0., 0., 1.]])
    if request.param == "near":
        k[0, 0] = k[1, 1]  # square pixels in the MuJoCo camera
    y, x = np.mgrid[:intr["height"], :intr["width"]]
    rays = np.stack(((x-k[0, 2])/k[0, 0], (y-k[1, 2])/k[1, 1], np.ones_like(x)), axis=2)
    rays = rays @ transform[:3, :3].T
    depth = (TARGET[2]-transform[2, 3])/rays[:, :, 2]
    xy = rays[:, :, :2]*depth[:, :, None]+transform[:2, 3]
    target = np.all(abs(xy-TARGET[:2]) < [.006, .004], axis=2)
    second = np.all(abs(xy-HINT[:2]) < .010, axis=2)
    rng = np.random.default_rng(129)
    rgb = np.where(target[:, :, None], [25, 20, 15], [150, 130, 110])
    rgb = np.clip(rgb+rng.normal(0., 6., rgb.shape), 0, 255).astype(np.uint8)
    depth = np.round(depth+rng.normal(0., .007, depth.shape)*depth**2, 3)
    valid = rng.random(depth.shape) > .07
    if request.param == "near":
        valid[:30] = False
        valid[np.nonzero(target)[0].max()+13:] = False
    return dict(rgb=rgb, depth_m=depth, valid=valid, K=k, base_from_optical=transform), target, second


def test_off_centre_noisy_tape_with_missing_dark_depth(scene):
    frame, patch, _ = scene
    frame = dict(frame, valid=frame["valid"] & ~patch)
    point, normal = locate_tape(frame, HINT, return_normal=True)
    pose = frame["base_from_optical"]
    assert np.linalg.norm(pose[:3, :3] @ point + pose[:3, 3] - TARGET) < .001
    assert np.isclose(np.linalg.norm(normal), 1.) and (pose[:3, :3] @ normal)[2] > .999
    np.testing.assert_allclose(locate_tape(frame, HINT), point)


@pytest.mark.parametrize("case", ["missing", "ambiguous", "no_plane", "intrinsics", "raised"])
def test_no_silent_fallback_to_expected_coordinates(scene, case):
    original, patch, second = scene
    frame = {key: value.copy() for key, value in original.items()}
    if case == "missing":
        frame["rgb"][patch] = 130
    elif case == "ambiguous":
        frame["rgb"][second] = 20
    elif case == "no_plane":
        frame["valid"][:] = False
    elif case == "intrinsics":
        frame["K"][0, 0] *= .75
    elif case == "raised":
        frame["depth_m"][patch] -= .025
    with pytest.raises(ValueError):
        locate_tape(frame, HINT)


def test_archived_target_reconstruction_when_original_captures_are_available():
    folder = Path(__file__).resolve().parents[2]/"home-assistant/output"
    for index in ("04", "09", "11", "13", "20"):
        source = ("tape-contact-live-20261117-04" if index == "04"
                  else f"tape-frozen-execution-20261118-{index}")
        path = folder/source/"capture"
        if not (path/"report.json").is_file() or not (path/"000.npz").is_file():
            pytest.skip("requires the optional sibling D415 field archive")
    rows = field_replay(folder)
    assert [r["name"] for r in rows] == ["tape-04", "tape-09", "tape-11", "tape-13", "tape-20"]
    assert len({r["capture_sha256"] for r in rows}) == 4
    assert sum(r["exposures"] for r in rows) == 22
    assert all(r["difference_mm"] < 2. and r["max_spread_mm"] < 2. for r in rows)
