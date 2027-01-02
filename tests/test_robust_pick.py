"""Offline-only planning invariants for image-aligned ParaFlex transfers."""
import math

import numpy as np
import pytest

from tools.lib.robust_pick import (
    _HELD_OUT_STARTS, _offset, _phase, _setdown, holdout_cases, pick_cases, plan_offsets, request,
)
from tools.lib.step4_pick import _STARTS, _TUCK, _arm_request, pick_cases as reference_cases
from tools.lib.upgrade_calibration import load_calibration, tcp_pose


def test_prior_benchmark_preserved_and_extra_starts_disjoint():
    original = reference_cases()
    assert pick_cases() == original + holdout_cases()
    assert pick_cases(quick=True) == reference_cases(quick=True)
    assert not _HELD_OUT_STARTS.keys() & _STARTS.keys()
    offsets = {tuple(c["offset_mm"]) for c in original}
    assert len(holdout_cases()) == 12
    for case in holdout_cases():
        assert case["holdout"] and tuple(case["offset_mm"]) not in offsets
        pose = _HELD_OUT_STARTS[case["start_pose"]]
        assert min(np.linalg.norm(pose - q) for q in _STARTS.values()) > .1


@pytest.mark.parametrize("value", [None, [], "xy", [.001], [0, 0, 0], [True, 0],
                                    [math.nan, 0], [0, math.inf], [0, -.0151],
                                    [.011, .011], [-.0081, 0], [10**350, 0]])
def test_bad_fixes_are_not_saturated_or_replaced_with_nominal(value):
    with pytest.raises(ValueError):
        _offset(value)


def test_lift_must_be_aligned_before_pick():
    with pytest.raises(ValueError, match="lift"):
        plan_offsets([0., 0.], .203)


@pytest.mark.parametrize("offset_mm", [(0., -10.), (0., 10.), (-6.3, 8.4), (7.1, -9.3)])
def test_ik_tracks_cartesian_displacement_and_preserves_local_pitch(offset_mm):
    profile = load_calibration()
    offset = np.array(offset_mm) * .001
    lift = .200
    anchors = plan_offsets(offset, lift)
    assert np.max(np.abs(anchors)) < .20
    for tick in (230, 316, 394, 470):
        reference = np.array(_arm_request(_TUCK, tick))
        actual = np.array(request(_TUCK, tick, anchors))
        reference_pose = tcp_pose(profile, "left", reference[:6], lift)
        actual_pose = tcp_pose(profile, "left", actual[:6], lift)
        np.testing.assert_allclose(actual_pose[:3, 3] - reference_pose[:3, 3],
                                   np.r_[offset, 0.], atol=.0001)
        step = actual - reference
        assert abs(step[1] - step[2] - step[4]) < 1e-9
        assert not np.any(step[[3, 5, 6]])


def test_alignment_is_independent_of_future_observation_and_corrections_are_smooth():
    anchors = plan_offsets([.0071, -.0093], .2)
    for start in _HELD_OUT_STARTS.values():
        path = np.array([request(start, tick, anchors) for tick in range(656)])
        np.testing.assert_allclose(path[:51], [request(start, n, None) for n in range(51)])
        np.testing.assert_allclose(path[50], [*_TUCK, .044])
        np.testing.assert_allclose(path[-1], _arm_request(start, 655))
        assert np.max(np.abs(np.diff(path[:, :6], axis=0))) < .030
    assert [_phase(n) for n in (0, 51, 156, 246, 316, 396, 473, 553, 656)] == [
        "align", "approach", "close", "lift", "transfer", "lower", "release", "retreat", "stop"]


def test_nonzero_start_is_held_during_first_command_delay():
    from tools.lib.motor_dynamics import MotorDynamics
    from tools.lib.realism import Realism

    motor = MotorDynamics(Realism(motor_delay_ms=34), width=.044)
    motor.initialize_pose({1: -890_000, 2: -770_000, 4: -120_000})
    with pytest.raises(RuntimeError, match="precede"):
        motor.initialize_pose({1: 0})
    motor.submit({0: 0, 1: -880_000})
    for _ in range(34):
        assert not motor.step_ms()
        assert motor.applied[1:3] == (-890_000, -770_000)
        assert not any(motor.applied[14:])
    assert motor.step_ms()
    assert motor.applied[1:3] == (-880_000, -770_000)


@pytest.mark.parametrize("bad", [{}, {6: 0}, {13: 0}, {14: 0}, {17: 0}, {0: 0., 1: 0},
                                 {0: True}, {False: 42}, {3: 1_350_001}, {11: -1_450_001}])
def test_initial_pose_is_validated_atomically_and_never_accepted_after_a_write(bad):
    from tools.lib.motor_dynamics import MotorDynamics
    from tools.lib.realism import Realism

    motor = MotorDynamics(Realism(motor_delay_ms=21), width=.044)
    before = motor.applied
    with pytest.raises(ValueError):
        motor.initialize_pose(bad)
    assert motor.applied == before
    motor.submit({0: 0})
    with pytest.raises(RuntimeError):
        motor.initialize_pose({1: -890_000})


def test_supported_setdown_only_changes_final_anchor_and_limits_vertical_preload():
    profile = load_calibration()
    offsets = plan_offsets([0., .010], .2)
    measurements = np.zeros((11, 18))
    measurements[:, :6] = request(_TUCK, 245, offsets)[:6]
    measurements[:, 17] = .2
    ordinary, mm = _setdown(offsets, measurements)
    assert 0 < mm < 2.5
    # A single off-axis reading does not shift the height estimate.
    measurements[0, 2] += .03
    assert _setdown(offsets, measurements)[1] == mm
    measurements[:, 2] -= .025
    measurements[:, 4] += .025
    low, bounded = _setdown(offsets, measurements)
    assert bounded == 2.5
    for anchors, correction in [(ordinary, mm), (low, bounded)]:
        np.testing.assert_array_equal(anchors[:3], offsets[:3])
        pose = tcp_pose(profile, "left", request(_TUCK, 470, anchors)[:6], .2)
        nominal = tcp_pose(profile, "left", request(_TUCK, 470, offsets)[:6], .2)
        np.testing.assert_allclose(pose[:3, 3] - nominal[:3, 3],
                                   [0, 0, -correction / 1000], atol=.0001)


@pytest.mark.parametrize("parameter", ["base_xy_sigma_m", "base_yaw_sigma_rad", "joint_zero_sigma_rad"])
def test_actuation_trial_rejects_unregistered_pose_before_opening_scene(parameter):
    from tools.lib.realism import Realism
    from tools.lib.robust_pick import pick_trial

    with pytest.raises(ValueError, match="stationary base"):
        pick_trial(None, {}, None, actuation=Realism(**{parameter: .001}))
