"""Fixture coverage and independent scoring for the 40 g transfer matrix."""
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from tools.lib.step4_pick import (
    _STARTS, _TUCK, _arm_request, _edge_margin_mm, _issues, pick_cases,
)


def test_pick_matrix_covers_each_pose_and_reports_outside_envelope_separately():
    cases = pick_cases()
    assert json.loads(json.dumps(cases, allow_nan=False)) == cases
    strict = [c for c in cases if not c["boundary"]]
    for pose in _STARTS:
        points = {tuple(c["offset_mm"]) for c in strict if c["start_pose"] == pose}
        assert len(points) == 9 and (0, 0) in points
        assert all(1.9 <= math.hypot(*p) <= 2 for p in points if p != (0, 0))
    outside = [c for c in cases if c["boundary"]]
    assert len(outside) == 10 and all(math.hypot(*c["offset_mm"]) >= 5 for c in outside)
    assert all(c in strict for c in pick_cases(quick=True))
    assert {c["start_pose"] for c in pick_cases(quick=True)} == set(_STARTS)


def test_pick_reaches_common_open_waypoint_before_closing():
    pytest.importorskip("mujoco")
    for pose in _STARTS.values():
        assert _arm_request(pose, 0) == pytest.approx([*pose, .044])
        assert _arm_request(pose, 50) == pytest.approx([*_TUCK, .044])
        path = np.array([_arm_request(pose, i) for i in range(656)])
        assert np.max(np.abs(np.diff(path[:, :6], axis=0))) < .03
        assert path[155, 6] == pytest.approx(.044)
        assert path[316:395, 6] == pytest.approx(.018)
        assert path[-1, 6] == pytest.approx(.044)


def test_two_sided_contact_gap_and_transport_miss_are_separate():
    assert list(_issues(266, [.3, .4], False, 50)) == []
    assert list(_issues(266, [.3, 0], False, 50)) == ["bilateral_contact_gap"]
    assert list(_issues(344, [.3, .4], False, 35)) == ["missed_carry"]
    assert list(_issues(344, [.3, .4], True, 50)) == ["missed_carry"]
    assert list(_issues(423, [.3, .4], False, 1)) == ["unsupported_release"]
    assert list(_issues(503, [0, .2], True, 0)) == ["still_in_gripper"]
    assert list(_issues(503, [0, 0], True, 0)) == []


def test_rotated_block_corner_overhang_is_visible_even_with_center_on_table():
    bench = SimpleNamespace(pos=np.zeros(3), size=np.array([.1, .1, .02]))
    payload = SimpleNamespace(size=np.array([.015, .015, .03]))
    model = SimpleNamespace(geom={"bench": bench, "payload": payload}.__getitem__)
    block = SimpleNamespace(xpos=np.array([.08, 0., .05]), xmat=np.eye(3))
    data = SimpleNamespace(geom=lambda _: block)
    assert _edge_margin_mm(model, data) == pytest.approx(5)
    block.xmat[:2, :2] = np.array([[1, -1], [1, 1]]) / math.sqrt(2)
    assert _edge_margin_mm(model, data) < 0
