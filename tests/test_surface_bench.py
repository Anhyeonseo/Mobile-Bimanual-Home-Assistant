"""Shared fixture invariants for the guarded tape trials."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("mujoco")

from tools.lib.motor_dynamics import MotorDynamics
from tools.lib.realism import Realism
from tools.lib.surface_bench import EDGE_RESERVE_M, PATCH_M, contact_task, permitted
from tools.lib.tape_archive import load_paths
from tools.run.verify_surface import expected


def test_hover_and_grasp_are_never_armed_as_probes():
    rows = load_paths()
    assert [r["name"] for r in rows if contact_task(r)] == [
        "tape-04", "tape-09", "tape-11", "tape-13", "tape-20"]
    assert not contact_task({**rows[0], "hover_above_target_m": .003})


def test_jaws_hold_their_actual_initial_opening_during_actuator_latency():
    motor = MotorDynamics(Realism.preset("typical"), .044)
    for invalid in ({6: 500}, {6: -1, 13: 1}, {6: 1, 13: 1_000_001}):
        with pytest.raises(ValueError):
            motor.initialize_pose({1: 2000}, jaw_words=invalid)
    motor.initialize_pose({1: 2000}, jaw_words={6: 321000, 13: 800000})
    assert (motor.applied[1], motor.applied[6], motor.applied[13]) == (2000, 321000, 800000)


def test_safe_patch_is_directional_and_limited_to_the_requested_fin():
    def geom(key):
        return SimpleNamespace(id=1, name={2: "left_b_fin_tip", 3: "left_b_fin_back6",
                                           4: "right_b_fin_tip"}.get(key, "bench"))
    model = SimpleNamespace(geom=geom)
    xy = np.zeros(2)
    c = SimpleNamespace(geom1=1, geom2=2, geom=(1, 2), frame=np.array([0, 0, 1]),
                        pos=np.array([.004, 0., .7]), dist=-.0001)
    assert permitted(model, c, xy)
    assert not permitted(model, c, xy, radius=PATCH_M-EDGE_RESERVE_M)
    for index in (3, 4):
        assert not permitted(model, SimpleNamespace(**{**vars(c), "geom2": index}), xy)
    c.frame = np.array([1, 0, 0])
    assert not permitted(model, c, xy)
    c.frame = np.array([0, 0, 1])
    c.pos[0] = .006
    assert not permitted(model, c, xy)


def test_veto_after_touch_or_unconfirmed_stop_cannot_pass():
    row = dict(success=False, clean=True, reason="collision_veto", first_contact_ms=None, hold_ms=0)
    assert not expected("height", row)
    assert expected("zero_error", row)
    assert not expected("zero_error", dict(row, first_contact_ms=1010))
    assert not expected("zero_error", dict(row, clean=False))
