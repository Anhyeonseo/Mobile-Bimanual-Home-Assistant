"""Motor-only contact evidence at 50 Hz, independent of the physics fixture."""
from dataclasses import replace
from math import tau
from pathlib import Path

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import MotorFeedback
from so101_arm_bridge.parity_lift import position_word
from so101_arm_bridge.policy_io import Observation, Ticket
from so101_arm_bridge.surface_contact import SurfaceProbe
from tools.lib.feedback_bus import registers


PROFILE = load_profile(Path(__file__).resolve().parents[1]/"config/robot/g474_orin.json")
RETREAT = (-.0001, -.029, .002, -.004, -.03, .004)
POSE = (-.06, .53, -.12, .05, -.37, .23, .03)
SUPPORT = (16, -12, -6)


def frame(k, current=(0, 0, 0), *, flex=False, height=.599, arm=POSE, rest=False):
    now = 100 + k*20
    ticket = Ticket("probe", 1, PROFILE.crc32, 0, k+1, now-20, now+500)
    row = arm + POSE + (0., 0., 0., height)
    motors = []
    for i, axis in enumerate(PROFILE.axes):
        pos = 2048 + round(row[i]*4096/tau)
        if i == 17:
            pos = position_word(height*1e6)
        raw = registers(pos, 0, 0, 0)
        motors.append(MotorFeedback(axis.bus, axis.motor_id, 0, 0, 1000, raw))
    for i, bias, change, sign in zip((1, 2, 4), (-4, 3, 1), current, (-1, 1, 0)):
        raw = registers(motors[i].position + sign*flex, 0, 0, bias+change)
        motors[i] = replace(motors[i], raw=raw)
    return Observation(ticket, now, tuple(a.name for a in PROFILE.axes), row, row, row,
                       now-20, (), tuple(motors), {}, at_rest=rest, base_at_rest=True)


@pytest.fixture
def probe():
    return SurfaceProbe((-.28, .20, .09), RETREAT)


@pytest.fixture
def seeking(probe):
    for k in range(40):
        assert probe.update(frame(k)).kind == "lift"
    assert probe.phase == "seek"
    return probe


def test_preloaded_baseline_rejected(probe):
    for k in range(40):
        probe.update(frame(k, SUPPORT))
    assert probe.reason == "bad_baseline"


@pytest.mark.parametrize("fault", ["repeat", "stale", "id", "skew", "packet", "truncated", "lift"])
def test_invalid_feedback_latches(seeking, fault):
    obs = frame(39 if fault == "repeat" else 40)
    if fault == "stale":
        obs = replace(obs, now_ms=obs.ticket.observed_ms+41)
    changes = dict(id=dict(motor_id=11), skew=dict(age_us=6000),
                   packet=dict(packet_error=1), truncated=dict(raw=b""), lift=dict(raw=b""))
    motors = list(obs.motors)
    i = 17 if fault == "lift" else 1
    motors[i] = replace(motors[i], **changes.get(fault, {}))
    assert seeking.update(replace(obs, motors=tuple(motors))) is None
    assert seeking.update(frame(41)) is None and seeking.reason == "feedback"


def test_air_and_single_spike_exhaust_search(seeking):
    for k in range(40, 941):
        impulse = k == 100
        action = seeking.update(frame(k, (48, 0, 0) if impulse else (0, 0, 0),
                                      flex=impulse, height=.599-(k-40)*.00004))
        if action is None:
            break
        assert seeking.phase == "seek" and action.kind == "lift"
    assert seeking.reason == "no_surface"


def test_sustained_side_load_is_not_support(seeking):
    for k in range(40, 52):
        seeking.update(frame(k, (20, 30, 0), flex=True))
    assert seeking.reason == "inconsistent"


@pytest.mark.parametrize("case,reason", [("nominal", "released"), ("loss", "lost"),
                                         ("blocked", "release_timeout"), ("jam", "release_timeout")])
def test_ramp_requires_hold_then_measured_release(seeking, case, reason):
    for k in range(40, 85):
        current = tuple(round(v*min(1., (k-39)/10)) for v in SUPPORT)
        action = seeking.update(frame(k, current, flex=k >= 46))
        assert action.kind == "lift"
        if seeking.phase == "hold":
            break
    assert seeking.phase == "hold"
    arm = POSE
    for offset in range(1, 185):
        loaded = case != "loss" and seeking.phase == "hold"
        residual = (20, 30, 0) if case == "jam" else (0, 0, 0)
        action = seeking.update(frame(k+offset, SUPPORT if loaded else residual,
                                      flex=loaded, arm=arm, rest=offset >= 85))
        if action is None:
            break
        if action.kind == "left_arm":
            assert case != "loss" and offset*20 >= seeking.HOLD_MS and action.rows[0][6] == POSE[6]
            if case != "blocked":
                arm = action.rows[0]
    assert seeking.reason == reason


@pytest.mark.parametrize("jac,retreat", [
    ((0., 0., 0.), RETREAT),
    ((-.28, .20, float("nan")), RETREAT),
    ((-.28, .20, .09), tuple(-v for v in RETREAT)),
])
def test_probe_rejects_unobservable_or_downward_retreat(jac, retreat):
    with pytest.raises(ValueError):
        SurfaceProbe(jac, retreat)


def test_motor_overload_immediately_latches(seeking):
    assert seeking.update(frame(40, (90, 0, 0))) is None
    assert seeking.reason == "overload"


def test_session_change_does_not_resume_search(seeking):
    obs = frame(40)
    assert seeking.update(replace(obs, ticket=replace(obs.ticket, generation=1))) is None
    assert seeking.reason == "feedback"
