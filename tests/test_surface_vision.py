"""Camera alignment must converge on fresh evidence or stop before the probe."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("cv2")
pytest.importorskip("scipy")
from so101_arm_bridge.policy_io import SensorFrame
from tools.lib.surface_vision import Align, _contour_depth, _observed_crop, _recent, correction


def _obs(now, wheel=0, measured=0.):
    ticket = SimpleNamespace(session=2, boot=3, profile_crc32=123, generation=4, observed_ms=now)
    motors = [SimpleNamespace(code=0, age_us=1, plausible=lambda: True, position=0) for _ in range(18)]
    motors[14].position = wheel
    return SimpleNamespace(ticket=ticket, motors=motors, now_ms=now, at_rest=True,
                           anchor=(0.,)*17+(.599,), measured=(measured,)+(0.,)*16+(.599,),
                           sensors={}, action=lambda kind, rows, **kwargs: rows[0])


@pytest.mark.parametrize("times", [(0, 0, 100), (0, 100), (0, 100, 270), (0, 100, 200)])
def test_reject_duplicate_incomplete_irregular_and_stale_bursts(times):
    with pytest.raises(ValueError):
        _recent([SensorFrame(t, {}) for t in times], 330)


def test_common_displacement_and_tilt_do_not_turn_height_error_into_lateral_motion():
    angle = np.deg2rad(35)
    rotation = np.array([[1., 0., 0.], [0., np.cos(angle), -np.sin(angle)],
                         [0., np.sin(angle), np.cos(angle)]])
    mount = np.eye(4)
    mount[:3, :3] = rotation
    ref = SimpleNamespace(mount=mount)
    for p in (np.array([.03, .05, .37]), np.array([.06, .04, .40])):
        tape = p, rotation.T[:, 2]
        tip = p+rotation.T @ [-.005, .003, .017]
        xy, gap = correction(ref, tape, tip)
        np.testing.assert_allclose(xy, [.005, -.003], atol=1e-12)
        assert gap == pytest.approx(.017)


@pytest.mark.parametrize("tip", [(.026, 0, .010), (0, 0, .003), (0, 0, .035), (0, np.nan, .01)])
def test_outside_alignment_envelope_is_never_clipped_into_a_command(tip):
    with pytest.raises(ValueError):
        correction(SimpleNamespace(mount=np.eye(4)), (np.zeros(3), np.array([0., 0., 1.])), tip)


def test_one_pixel_contour_gap_needs_background_and_foreground_without_modifying_depth():
    z = np.full((9, 11), .29, np.float32)
    z[:, 5] = 0
    z[:, 6:] = .53
    assert _contour_depth(z, .30)[4, 5] == pytest.approx(.29)
    assert z[4, 5] == 0
    z[:, 6] = 0
    assert (_contour_depth(z, .30)[:, 5:7] == 0).all()


def test_native_depth_cannot_silently_switch_profile_or_average_a_moving_gripper():
    z = np.full((20, 20), .31, np.float32)
    ref = SimpleNamespace(depth=z, k=np.eye(3), mount=np.eye(4), color_from_depth=np.eye(4))
    frames = [SensorFrame(t, dict(native_m=z.copy(), native_valid=z > 0, depth_K=ref.k,
                                  base_from_optical=ref.mount, color_from_depth=ref.color_from_depth))
              for t in (0, 100, 200)]
    region = slice(None), slice(None)
    np.testing.assert_allclose(_observed_crop(frames, ref, *region), z)
    frames[0].payload["native_m"][:10] += .025
    with pytest.raises(ValueError, match="inconsistent"):
        _observed_crop(frames, ref, *region)
    frames[1].payload["depth_K"] = 2*ref.k
    with pytest.raises(ValueError, match="changed"):
        _observed_crop(frames, ref, *region)


@pytest.mark.parametrize("fault", ["boot", "generation", "profile_crc32", "session",
                                   "old", "frozen", "lift", "motor", "wheel", "moving", "jaw"])
def test_bad_feedback_and_movement_latch_vision_fault(fault):
    policy = Align(None, None, SimpleNamespace(width=[0.]))
    for t in range(0, 301, 20):
        assert policy.update(_obs(t)) is not None
    assert policy.capture
    obs = _obs(320, wheel=250 if fault == "wheel" else 0)
    if fault == "old":
        obs.ticket.observed_ms -= 60
    elif fault == "frozen":
        obs.ticket.observed_ms -= 20
    elif fault == "motor":
        obs.motors[1].age_us = 41000
    elif fault == "lift":
        obs.measured = obs.measured[:17]+(.596,)
    elif fault == "jaw":
        obs.measured = obs.measured[:6]+(.002,)+obs.measured[7:]
    elif fault == "moving":
        obs.at_rest = False
    elif fault != "wheel":
        setattr(obs.ticket, fault, 99)
    assert policy.update(obs) is None
    assert policy.error and not policy.aligned and not policy.capture
    assert policy.update(_obs(340)) is None


def test_hold_settled_encoder_pose_and_reobserve_before_descent():
    policy = Align(None, None, SimpleNamespace(width=[0.]))
    policy.update(_obs(0))
    policy.phase = "settle"
    for t in range(20, 241, 20):
        q = policy.update(_obs(t, measured=.003))
    assert q[0] == .003
    assert policy.phase == "inspect" and not policy.aligned and not policy.capture


def test_nonconvergent_measurements_cannot_advance_to_probe():
    policy = Align(None, None, SimpleNamespace(width=[0.]))
    policy.update(_obs(0))
    policy.phase = "processing"
    policy.fits = [dict(xy_mm=[1.9, 0.])]*(Align.MAX_STEPS+1)
    for t in range(20, Align.PROCESS_MS+1, 20):
        policy.update(_obs(t))
    assert policy.error == "XY did not converge" and not policy.aligned
