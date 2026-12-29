"""Guard the shared-load motion and independent contact verdict."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("cv2")

from tools.lib.fingertip_calibration import load_fingertips
from tools.lib.step6_bimanual import paired_feedback, path, score, trajectory
from tools.lib.tape_motion import Chain


def test_paired_ik_preserves_both_frames_without_copying_left_joint_commands():
    rise = path([0., 0., .034])
    assert not np.allclose(rise[-1, 0], rise[-1, 1])
    ends = []
    for i, side in enumerate(("left", "right")):
        points, rotations, *_ = Chain(load_fingertips(), side).forward(rise[:, i], .2)
        ends.append(points)
        np.testing.assert_allclose(points[-1]-points[0], [0., 0., .034], atol=.00002)
        assert np.max(abs(rotations-rotations[0])) < .0003
    assert np.max(np.ptp(ends[0]-ends[1], axis=0)) < .00004


@pytest.mark.parametrize("fault", ["unequal_width", "arm_stall", "wrong_width", "invalid_encoder"])
def test_differential_feedback_aborts_lopsided_motion(fault):
    measured = np.zeros(18)
    measured[[6, 13]] = .024
    applied = measured.copy()
    paired_feedback("carry", measured, applied)
    if fault == "unequal_width":
        measured[6] += .002
    elif fault == "arm_stall":
        measured[9] += .03
    elif fault == "wrong_width":
        measured[[6, 13]] = .043
    else:
        measured[0] = np.nan
    with pytest.raises(ValueError):
        paired_feedback("carry", measured, applied)


@pytest.mark.parametrize("fault", ["base", "encoder", "height", "moving"])
def test_must_not_lower_under_moving_or_off_target_column(fault):
    p = trajectory()
    next(p)
    lift = SimpleNamespace(moving=fault == "moving", speed=0, position=0)
    obs = SimpleNamespace(motors=[None]*17+[lift], base_at_rest=fault != "base",
                          measured=[0.]*17+[.200 if fault == "height" else .2032])
    with pytest.raises(ValueError, match="unsettled carry"):
        for _ in range(800):
            if fault == "encoder":
                lift.position += 1
            phase, _ = p.send(obs)
            assert phase != "lower"


def _history():
    events = {"close": 20, "raise": 100, "carry": 200, "lower": 1250, "open": 1450,
              "retreat": 1600, "stop": 1700}
    a = np.zeros((2700, 14))
    a[:, 3] = 1.
    a[100:1470, 5:9] = .66
    a[:120, 9] = a[1400:, 9] = .59
    a[120:1400, 4] = .032
    u = np.clip((np.arange(len(a))-200)/1000., 0., 1.)
    a[:, 1] = .0363*u
    a[:, 10:] = u[:, None]*[.0363, .003, .035, .038]
    return a, events


@pytest.mark.parametrize("issue", ["left", "right", "column", "wheel", "lost_fin", "low", "early_release",
                                    "tilt", "mistarget", "dragged", "not_at_rest", "early_contact"])
def test_correct_end_pose_alone_cannot_pass(issue):
    a, events = _history()
    assert not score(a, events, np.zeros(3), interrupted=False)["issues"]
    if issue in ("left", "right", "column", "wheel"):
        a[:, {"left": 12, "right": 13, "column": 11, "wheel": 10}[issue]] = 0.
    elif issue == "lost_fin":
        a[400, 7] = 0.
    elif issue == "low":
        a[401, 4] = .025
    elif issue == "early_release":
        a[1350, 5] = 0.
    elif issue == "tilt":
        a[777, 3] = .99
    elif issue == "mistarget":
        a[1500:, 0] = .009
    elif issue == "dragged":
        a[1607, 6] = 1.
    elif issue == "not_at_rest":
        a[-204, 10] += .001
    elif issue == "early_contact":
        a[5, 6] = .04
    assert score(a, events, np.zeros(3), interrupted=False)["issues"]


def test_a_latched_abort_does_not_prove_the_load_stayed_up():
    a, events = _history()
    events = {k: events[k] for k in ("close", "raise", "carry")}
    events["stop"] = 1150
    a[1150:] = a[1149]
    assert not score(a, events, np.zeros(3), interrupted=True)["issues"]
    a[1450, 8] = 0.
    assert "unheld_abort" in score(a, events, np.zeros(3), interrupted=True)["issues"]
