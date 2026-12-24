"""Transfer the fixed camera and lift reference without carrying old arm offsets."""
from copy import deepcopy
import json

import numpy as np
import pytest

from tools.lib.upgrade_calibration import (
    PROFILE, ROOT, JOINTS, aligned_pixel_to_base, arm_poses, build_profile, load_calibration,
    optical_to_base, tcp_pose,
)
from tools.lib.calibration_checks import compare_lengths


@pytest.fixture(scope="module")
def p():
    return load_calibration()


def test_reuse_is_restricted_to_unchanged_frames(p):
    old = json.loads((ROOT/"config/home_assistant/s2_coordinates.development.json").read_text())
    assert p == build_profile()
    assert p["calibration_id"] != old["calibration_id"] == p["source_calibration_id"]
    assert p["motion_authorized"] is p["physical_validation_passed"] is p["calibrated"] is False
    assert p["camera"]["base_from_optical"] == old["base_from_optical"]
    assert p["lift"]["meters_per_count"] == old["lift"]["meters_per_count"]
    assert p["lift"]["origin_raw"] is None
    assert [r["joint"] for r in p["chain"]] == list(JOINTS)
    for side, arm in p["arms"].items():
        assert arm["base_from_arm_at_lift_zero"] == old["arms"][side]["base_from_arm_at_lift_zero"]
        assert arm["motor_ids"] == [1, 2, 3, 11, 4, 5, 6]
        assert arm["encoder_alignment"] is arm["measured_jaw_curve"] is None
        assert not {"alignment", "reference_raw", "reference_model_rad", "reference_from_tcp"} & arm.keys()


def test_pinned_bom_lengths(p):
    dims = compare_lengths(p)
    current, old = dims["elbow_paraflex"], dims["stock"]
    assert current["shoulder_to_elbow_mm"] == pytest.approx(116.053, abs=.001)
    assert current["elbow_to_wrist_pitch_mm"] == pytest.approx(134.198, abs=.001)
    assert current["wrist_pitch_axis_to_tcp_mm"] == pytest.approx(180.275, abs=.001)
    assert old["wrist_pitch_axis_to_tcp_mm"] == pytest.approx(159.423, abs=.001)


@pytest.mark.parametrize("side", ["left", "right"])
def test_roll_moves_bent_tool_and_lift_is_applied_once(p, side):
    q = [0., 0., 0., 0., .55, 0.]
    base = tcp_pose(p, side, q, 0.)
    high = tcp_pose(p, side, q, .3)
    assert high[:3, 3]-base[:3, 3] == pytest.approx(np.array(p["lift"]["axis_base"])*.3)
    q[3] = .7
    rotated = tcp_pose(p, side, q, 0.)
    assert np.linalg.norm(rotated[:3, 3]-base[:3, 3]) > .05
    q[5] = -.55
    roll = arm_poses(p, side, q, 0.)
    assert rotated[:3, 3] == pytest.approx(roll["tcp"][:3, 3], abs=1e-10)
    assert not np.allclose(rotated[:3, :3], roll["tcp"][:3, :3])


@pytest.mark.parametrize("mode", ["near", "wide", "legacy"])
def test_center_ray_and_stream_identity(p, mode):
    stream = p["camera"]["streams"][mode]
    k = stream["intrinsics"]
    uv = [k["ppx"], k["ppy"]]
    xyz = aligned_pixel_to_base(p, mode, stream["identity"], uv, .5)
    assert xyz == pytest.approx(optical_to_base(p, [0, 0, .5]))
    other = "near" if mode != "near" else "legacy"
    with pytest.raises(ValueError, match="identity"):
        aligned_pixel_to_base(p, mode, p["camera"]["streams"][other]["identity"], uv, .5)
    for pixel, z in (([-1., 0.], .5), (uv, 0.), (uv, np.inf), (uv, 500)):
        with pytest.raises(ValueError):
            aligned_pixel_to_base(p, mode, stream["identity"], pixel, z)


@pytest.mark.parametrize("change", ["length", "sign", "tcp", "authorization", "old_id"])
def test_stale_profile_rejected(p, change, tmp_path):
    test = deepcopy(p)
    if change == "length":
        test["chain"][3]["offset_m"][0] += .05
    elif change == "sign":
        test["chain"][3]["axis"][0] *= -1
    elif change == "tcp":
        test["tool"]["mount_to_tcp_m"] += .01
    elif change == "authorization":
        test["motion_authorized"] = True
    else:
        test["calibration_id"] = test["source_calibration_id"]
    path = tmp_path / PROFILE.name
    path.write_text(json.dumps(test))
    with pytest.raises(ValueError, match="stale"):
        load_calibration(path)
