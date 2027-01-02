"""STEP 6 two-level survey and route acceptance, independent of a rendered scene."""
from pathlib import Path
import re
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("cv2")

from tools.lib.d415_near import near_profile
from tools.lib.step6_bench import mission_score
from tools.lib.step6_mission import HOME, START, PICK, TRAVEL, LIFT_ARRIVAL, supports
from tools.run.verify_step6 import cases


def _camera(dz, *, bias=.007, roll=.018):
    cfg = near_profile()[2]
    k, m = cfg["K"], cfg["base_from_optical"]
    v, u = np.indices((480, 640))
    rays = np.stack([(u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(u)], -1)
    dx, dy, depth = np.moveaxis(rays @ m[:3, :3].T, 2, 0)
    del dx
    # Cast rays against both sides of a stepped support in the robot frame.
    y0, z0 = m[1, 3], m[2, 3]
    z = (.736+bias-z0+roll*y0)/(depth-roll*dy)
    z += (y0+z*dy > 0)*dz*np.hypot(1., roll)/(depth-roll*dy)
    z = np.round(z, 3)
    return dict(**cfg, depth_m=z, valid=np.ones_like(z, dtype=bool))


def _burst(f):
    return [SimpleNamespace(captured_ms=t, payload=f) for t in (20, 120, 220)]


@pytest.mark.parametrize("drop", [.006, .0114, .016])
@pytest.mark.parametrize("roll,bias", [(.018, .007), (-.012, -.011)])
def test_shared_plane_height_from_observations(drop, roll, bias):
    z, dz = supports(_burst(_camera(-drop, roll=roll, bias=bias)), 280)
    assert dz == pytest.approx(-drop, abs=.00025)
    assert z == pytest.approx(.736+bias, abs=.0003)


@pytest.mark.parametrize("fault", ["lost", "stale", "step", "tilt", "inconsistent", "profile"])
def test_bad_survey_rejected(fault):
    camera = _camera(-.010, roll=.15 if fault == "tilt" else 0.)
    frames = _burst(camera)
    if fault == "lost":
        camera["valid"][:, :300] = False
    if fault == "stale":
        frames[0].captured_ms = 120
    if fault == "step":
        frames = _burst(_camera(-.024))
    if fault == "inconsistent":
        frames[-1].payload = _camera(-.014)
    if fault == "profile":
        camera["K"] = np.eye(3)
    with pytest.raises(ValueError):
        supports(frames, 280)


def test_sil_lift_arrival_matches_firmware():
    c = (Path(__file__).resolve().parents[1]/"firmware/whole_body_sil/parity_lift.c").read_text()
    tolerance, margin = [int(re.search(name+r"\s*=\s*(\d+)", c).group(1))
                         for name in ("tolerance_um", "ARRIVAL_MARGIN_UM")]
    assert LIFT_ARRIVAL == pytest.approx((tolerance-margin)*1e-6)


def test_mobile_cases_are_distinct_and_cover_both_poses():
    specs = list(cases())
    normal = [s for s in specs if not s.get("fault")]
    assert len(specs) == len({s["seed"] for s in specs}) == 16 and len(normal) == 12
    assert sum(s["number"] <= 36 for s in normal) == 6
    assert {s.get("stow_delta", 0.) for s in normal} == {0., -.08, .08}
    assert set(s["level"] for s in normal) == {"typical", "stress"}


def _motion():
    labels = ("survey", "dock", "unfold", "view", "inspect", "close", "lift", "transfer",
              "lower", "open", "retreat", "verify", "stow", "return", "stop")
    events = dict(zip(labels, range(0, 1500, 100), strict=True))
    b = np.zeros((60, 16))
    b[:, 1] = HOME[1]
    b[:, 3] = START
    b[5, [1, 3]] = 0., PICK
    b[20, [1, 3]] = TRAVEL, PICK-.010
    row = dict(issues=[], drop=10., survey=(.73, -.010), events_ms=events, fault=None)
    return row, dict(body=b, samples=np.zeros((2400, 8)), tip_x=np.full(len(b), .18))


@pytest.mark.parametrize("fault", ["no_route", "no_dock", "bad_step", "survey", "base", "arm", "moving", "overhang"])
def test_grasp_alone_never_proves_the_route(fault):
    row, trace = _motion()
    assert mission_score(row, trace)["success"]
    b = trace["body"]
    if fault == "no_route":
        del row["events_ms"]["return"]
    if fault == "no_dock":
        b[5, 1] = .03
    if fault == "bad_step":
        b[20, 3] = PICK
    if fault == "survey":
        row["survey"] = (.73, -.014)
    if fault == "base":
        b[-20:, 1] = .12
    if fault == "arm":
        b[-20:, 7] = .15
    if fault == "overhang":
        trace["tip_x"][-1] = .26
    if fault == "moving":
        b[-5, 3] += .001
    assert not mission_score(row, trace)["expected"]


def test_fault_stop_with_a_dropped_load_is_not_a_pass():
    row, trace = _motion()
    row.update(fault="transit_loss", reason="lidar lease exhausted", success=False, stopped=True,
               unexpected=[], moved_before_close=False, issues=["incomplete", "missing_stages"],
               events_ms={"hold": 200, "transfer": 1000, "stop": 1400})
    a = trace["samples"]
    a[200:, 3] = .041
    a[200:, 5:7] = .45
    assert mission_score(row, trace)["expected"]
    a[-1, 6] = 0.
    assert not mission_score(row, trace)["expected"]


def test_late_quiet_period_cannot_hide_motion_during_stop_recheck():
    row, trace = _motion()
    row["stop_observed_ms"] = 3200
    trace["stop_body"] = np.zeros((3200, 16))
    assert mission_score(row, trace)["success"]
    # Both endpoints and the whole final second are identical.
    trace["stop_body"][880, 4] = .0021
    score = mission_score(row, trace)
    assert not score["success"] and "not_at_rest" in score["issues"]
    trace["stop_body"] = trace["stop_body"][1:]
    with pytest.raises(ValueError, match="post-brake"):
        mission_score(row, trace)
