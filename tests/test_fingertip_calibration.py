"""Offline-only fingertip transfer and held-out measurement tests."""
from copy import deepcopy
import json

import numpy as np
import pytest

from tools.lib.calibration_observations import evaluate, template
from tools.lib.fingertip_calibration import load_fingertips
from tools.lib.fingertip_checks import ANCHORS, old_targets, solve_position_pair
from tools.lib.upgrade_calibration import tcp_pose
from tools.lib.upgrade_ik import solve_tcp


@pytest.fixture(scope="module")
def tips():
    return load_fingertips()


def test_references_include_both_old_fits_once_and_no_motor_conversion(tips):
    record = tips.record
    assert record["motion_authorized"] is record["calibrated"] is record["physical_validation_passed"] is False
    assert record["encoder_alignment"] is record["measured_jaw_curve"] is record["measured_tool_transform"] is None
    assert record["wrist_roll_origin_to_midpoint_m"] == pytest.approx(.12805566)
    arms = record["reference_comparison"]["arms"]
    assert arms["left"]["new_model_q_rad"] == pytest.approx([0, .09380885, -.01592334, 0, .000591716, 0])
    assert arms["right"]["new_model_q_rad"] == pytest.approx([0, .13423642, -.05546502, 0, .08101655, 0])
    assert arms["left"]["stock_fixed_tcp_xyz_m"] == pytest.approx([.44788183, .15142529, .37277603])
    assert arms["left"]["stock_fixed_tip_xyz_m"] == pytest.approx([.45403143, .15140081, .37108922])
    assert np.linalg.norm(record["stock_tip_in_gripper_frame_m"]) == pytest.approx(.006376791)
    assert arms["right"]["tip_midpoint_xyz_m"] == pytest.approx([.48660841, -.13793767, .36784865])


@pytest.mark.parametrize("side", ["left", "right"])
def test_neutral_tips_follow_local_axes_and_preserve_ik_target(tips, side):
    q = [.21, -.34, .18, -.53, .44, .73]
    tcp = tcp_pose(tips.profile, side, q, .26)
    mid = tips.midpoint_pose(side, q, .26)
    assert mid[:3, 3]-tcp[:3, 3] == pytest.approx(.00933066*tcp[:3, 0])
    for width in (0., .025, .05):
        points = tips.points(side, q, .26, width)
        a, b = points["tip_a"], points["tip_b"]
        assert (a+b)/2 == pytest.approx(mid[:3, 3])
        assert a-b == pytest.approx((width-.000026256)*tcp[:3, 1])
    target = tips.tcp_target(mid)
    assert target == pytest.approx(tcp)
    solution = solve_tcp(tips.profile, side, target, .26, np.array(q)+.015)
    recovered = tips.midpoint_pose(side, solution["q_rad"], .26)
    assert recovered == pytest.approx(mid, abs=1e-6)
    assert not solution["motion_authorized"]


@pytest.mark.parametrize("width", [-.001, .051, 30, np.inf, np.nan, True, "0.03"])
def test_rack_width_units(tips, width):
    with pytest.raises(ValueError):
        tips.points("left", [0]*6, .2, width)


@pytest.mark.parametrize("field,value", [("motion_authorized", True), ("calibrated", True),
                                         ("source_calibration_id", "old"),
                                         ("tip_a_at_zero_rack_in_tcp_m", [.01, 0., 0.])])
def test_edited_conversion_rejected(tips, field, value, tmp_path):
    path = tmp_path/"modified.json"
    path.write_text(json.dumps({**tips.record, field: value}))
    with pytest.raises(ValueError, match="modified"):
        load_fingertips(path)


def test_archived_fixed_point_to_shared_lift(tips):
    archive = json.loads(ANCHORS.read_text())
    samples = old_targets(archive)
    assert len(samples) == 13
    targets = samples["tape-contact-live-20261117-04"]["start"]
    assert targets["left"] == pytest.approx([.243792531, .129570297, .916673588])
    assert targets["right"] == pytest.approx([.230854003, -.160648458, .877883156])
    assert samples["tape-frozen-execution-20261118-28"]["legacy_lift_m"] == .635
    assert samples["tape-frozen-execution-20261118-39"]["legacy_lift_m"] == .630
    lift, q = solve_position_pair(tips, targets)
    assert 0 <= lift <= .60
    for side, point in targets.items():
        assert tips.midpoint_pose(side, q[side], lift)[:3, 3] == pytest.approx(point, abs=.0001)
    for mismatch in ({"side_order": ["right", "left"]}, {"source_calibration_id": "other"}):
        with pytest.raises(ValueError):
            old_targets({**archive, **mismatch})
    archive["samples"][0]["height_um"] += 1
    with pytest.raises(ValueError):
        old_targets(archive)
    archive["samples"][0]["height_um"] -= 1
    archive["samples"][0]["left_plan"]["fixed_lift_m"] -= .01
    with pytest.raises(ValueError, match="archived plan"):
        old_targets(archive)


def test_measure_both_inner_tips_separately_from_grasp_tcp(tips):
    q = [.2, .1, .2, .3, .4, .5]
    points = tips.points("right", q, .25, .03)
    shift = np.array([.003, 0., -.004])
    row = dict(side="right", q_rad=q, lift_m=.25, fingertip_calibration_id=tips.record["calibration_id"],
               tip_a_xyz_m=(points["tip_a"]+shift).tolist(), tip_b_xyz_m=(points["tip_b"]+shift).tolist())
    doc = template(tips.profile)
    doc["sessions"] = [dict(id="fixture", fingertips=[row])]
    original = deepcopy(doc)
    report = evaluate(tips.profile, doc)
    assert doc == original
    assert not report["motion_authorized"]
    assert report["groups"]["right_tcp"]["count"] == 0
    result = report["groups"]["right_tip_midpoint"]
    assert result["rms_m"] == pytest.approx(.005)
    assert result["rows"][0]["residual_xyz_m"] == pytest.approx(-shift)
    assert result["rows"][0]["observed_tip_gap_m"] == pytest.approx(.03-.000026256)
    row["fingertip_calibration_id"] = "another-tool"
    with pytest.raises(ValueError, match="different fingertip"):
        evaluate(tips.profile, doc)
