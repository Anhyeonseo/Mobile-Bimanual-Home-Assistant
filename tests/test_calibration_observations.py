"""Synthetic residuals only. Real observations must come from independent measurements."""
from copy import deepcopy
import json
import math

import numpy as np
import pytest

from tools.lib.calibration_observations import evaluate, template
from tools.lib.upgrade_calibration import build_profile, tcp_pose


@pytest.fixture(scope="module")
def profile():
    return build_profile()


def test_mixed_sessions_signed_residuals_and_no_calibration_change(profile):
    original = deepcopy(profile)
    document = template(profile)
    assert document == {"schema_version": 1, "calibration_id": profile["calibration_id"], "sessions": []}
    xyz = [.1, -.02, .55]
    base = (np.array(profile["camera"]["base_from_optical"]) @ [*xyz, 1.])[:3]
    travel = profile["lift"]["meters_per_count"] * -2000
    document["sessions"] = [
        {"id": "up",
         "camera": [{"optical_xyz_m": xyz, "base_xyz_m": (base - [.003, -.004, .0]).tolist()}],
         "lift": [{"raw_delta": -2000, "observed_travel_m": travel - .002}],
         "jaw": [{"side": "right", "unloaded_width_m": .04, "observed_gap_m": .041}]},
        {"id": "down", "lift": [{"raw_delta": 2000, "observed_travel_m": -travel + .004}]},
    ]
    before = deepcopy(document)
    report = evaluate(profile, document)
    assert report["measurement_count"] == 4 and report["session_count"] == 2
    assert not report["motion_authorized"] and not report["calibration_updated"]
    assert original == profile and before == document
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    groups = report["groups"]
    assert groups["camera"]["max_m"] == pytest.approx(.005)
    assert groups["camera"]["rows"][0]["residual_xyz_m"] == pytest.approx([.003, -.004, 0])
    lift = groups["lift"]
    assert [r["session_id"] for r in lift["rows"]] == ["up", "down"]
    assert [r["residual_m"] for r in lift["rows"]] == pytest.approx([.002, -.004])
    assert lift["mean_m"] == pytest.approx(.003)
    assert lift["rms_m"] == pytest.approx(math.sqrt(.000010))
    assert lift["max_m"] == pytest.approx(.004)
    assert groups["right_jaw"]["rows"][0]["residual_m"] == pytest.approx(-.001)
    assert groups["left_jaw"]["count"] == 0 and groups["left_jaw"]["mean_m"] is None
    assert groups["right_tcp"]["orientation"]["rms_rad"] is None


def test_tcp_side_six_absolute_joints_lift_and_optional_orientation(profile):
    doc = template(profile)
    q = [.1, -.3, .1, -.4, .2, -.1]
    rows = []
    for side, rotation in (("left", [[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
                           ("right", np.diag([1, -1, -1])), ("left", None)):
        pose = tcp_pose(profile, side, q, .24)
        row = dict(side=side, q_rad=q, lift_m=.24, base_xyz_m=(pose[:3, 3] + [0, .006, 0]).tolist())
        if rotation is not None:
            row["base_from_tcp_rotation"] = (pose[:3, :3] @ rotation).tolist()
        rows.append(row)
    doc["sessions"] = [{"id": "poses", "tcp": rows}]
    groups = evaluate(profile, doc)["groups"]
    left, right = groups["left_tcp"], groups["right_tcp"]
    assert left["count"] == 2 and left["orientation"]["count"] == 1
    assert left["rms_m"] == pytest.approx(.006) and right["max_m"] == pytest.approx(.006)
    assert left["orientation"]["mean_rad"] == pytest.approx(math.pi / 2)
    assert right["orientation"]["max_rad"] == pytest.approx(math.pi)
    assert "angle_error_rad" not in left["rows"][1]
    assert left["rows"][1]["index"] == 2 and right["rows"][0]["index"] == 1


def test_reject_stale_empty_duplicate_and_mistyped_session(profile):
    one = {"id": "one", "lift": [{"raw_delta": 12, "observed_travel_m": -.00025}]}
    for patch in ({}, {"sessions": [one, one]}, {"sessions": [{"id": "empty"}]},
                  {"sessions": [{**one, "id": " "}]}, {"sessions": [dict(one, typo=[])]},
                  {"sessions": [one], "schema_version": True},
                  {"sessions": [one], "calibration_id": "other"}):
        with pytest.raises(ValueError):
            evaluate(profile, {**template(profile), **patch})


_TCP = dict(side="left", q_rad=[0] * 6, lift_m=.2, base_xyz_m=[0., 0., 0.])


@pytest.mark.parametrize("group,row", [
    ("camera", {"optical_xyz_m": [0, 0, 0], "base_xyz_m": [0, 0, 0]}),
    ("camera", {"optical_xyz_m": [0, 0, .4], "base_xyz_m": [0, math.nan, 0]}),
    ("camera", {"optical_xyz_m": [0, 0, .4]}),
    ("lift", {"raw_delta": True, "observed_travel_m": 0}),
    ("lift", {"raw_delta": 1.5, "observed_travel_m": 0}),
    ("lift", {"raw_delta": 100, "observed_travel_m": math.inf}),
    ("jaw", {"side": "left", "unloaded_width_m": .04, "observed_gap_m": -.01}),
    ("jaw", {"side": "both", "unloaded_width_m": .04, "observed_gap_m": .039}),
    ("tcp", dict(_TCP, side="Left")),
    ("tcp", dict(_TCP, q_rad=[0] * 5)),
    ("tcp", dict(_TCP, q_rad=[0] * 7)),
    ("tcp", dict(_TCP, q_rad=[0] * 5 + [math.nan])),
    ("tcp", dict(_TCP, q_rad=[0] * 5 + [True])),
    ("tcp", dict(_TCP, lift_m=None)),
    ("tcp", dict(_TCP, base_from_tcp_rotation=np.diag([1, 1, -1]).tolist())),
    ("tcp", dict(_TCP, base_from_tcp_rotation=np.diag([1, 2, 1]).tolist())),
    ("tcp", dict(_TCP, base_from_tcp_rotation=[0, 0, 0])),
])
def test_bad_measurement_identifies_session_group_and_index(profile, group, row):
    doc = template(profile)
    doc["sessions"].append({"id": "bench", group: [row]})
    with pytest.raises(ValueError, match=rf"bench\.{group}\[0\]"):
        evaluate(profile, doc)
