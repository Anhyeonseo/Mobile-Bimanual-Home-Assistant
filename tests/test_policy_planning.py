"""Policy-to-MCU planning boundaries that do not require a running controller."""
from pathlib import Path

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motion_limits import MotionLimits
from so101_arm_bridge.policy_executor import _resample, _schedule
from so101_arm_bridge.policy_planning import _rack_delta
from so101_arm_bridge.whole_body_sil import START, VirtualPlant


@pytest.fixture(scope="module")
def limits():
    config = Path(__file__).resolve().parents[1] / "config"
    profile = load_profile(config / "robot/g474_orin.json")
    plant = VirtualPlant(profile, config / "home_assistant/s4_base.nominal.json", parity=True)
    return MotionLimits(plant.to_wire, parity=True)


def test_source_interpolation_and_applied_slew_have_different_anchors(limits):
    first, second = list(START), list(START)
    first[0], second[0] = .09, -.001
    path = list(_resample(START, [first, second], 30, limits))
    # At 40 ms, interpolate from the original 30 ms source endpoint. At
    # 60 ms, limit travel from the last conditioned (40 ms) position.
    middle = .09 + (-.001 - .09) / 3
    # The 60,667 µrad wire delta imposes a slightly tighter fraction than SI.
    final = middle + (-.001 - middle) * (30_000 / 60_667)
    assert [point[0] for point, _ in path] == pytest.approx([.03, middle, final], abs=1e-12)
    assert [flags for _, flags in path] == [("rate",), (), ("rate",)]


def test_tick_reports_source_then_conditioning_corrections_once(limits):
    first = list(START)
    first[14], first[17] = .03, .32
    second = first.copy()
    second[6] = -1e-6
    (point, flags), = _resample(START, [first, second], 10, limits,
                                lift_position=.2, lift_only=True)
    assert flags == ("wheel_limit", "lift_follow", "endpoint", "drive_ramp", "rate")
    assert point[6] == pytest.approx(START[6] - .0022)
    assert point[14] == pytest.approx(.0006)


def test_invalid_source_endpoint_takes_precedence_over_lift_staging(limits):
    first, second = list(START), list(START)
    first[17], second[3] = .35, 1.36
    with pytest.raises(ValueError, match="axis 3 outside endpoint tolerance"):
        next(_resample(START, [first, second], 20, limits, lift_position=.2))
    with pytest.raises(ValueError, match="lift trajectory exceeds feedback window"):
        next(_resample(START, [first], 20, limits, lift_position=.2))


def test_receipt_cutoff_does_not_skip_slew_checks_in_expired_suffix(limits):
    timing = dict(now=0, expires=80, receipt_ms=20, sequence=3, kind="whole_body")
    accepted = _schedule(_resample(START, [START, START], 20, limits), **timing)
    assert [p.at for p in accepted] == [40]

    jump = list(START)
    jump[0] += .13
    with pytest.raises(ValueError, match="discontinuous target at axis 0"):
        _schedule(_resample(START, [START, jump], 20, limits), **timing)


@pytest.mark.parametrize("goal", [0., .008, .02499, .02501, .042, .050])
def test_rack_ramp_stops_at_requested_width(goal):
    width, last = .025, 0.
    speeds = []
    for _ in range(145):
        delta = _rack_delta(width, goal - width, last)
        assert abs(delta) <= min(.0005, abs(last) + .000024) + 1e-12
        assert abs(delta) <= abs(goal - width) and delta * (goal - width) >= 0
        width += delta
        last = delta
        speeds.append(abs(delta))
        if width == goal:
            break
    assert width == goal
    assert _rack_delta(width, 0., last) == 0.
    if len(speeds) > 1:
        peak = speeds.index(max(speeds))
        assert 0 < peak < len(speeds) - 1
        assert all(a + 1e-12 >= b for a, b in zip(speeds[peak:], speeds[peak + 1:]))


def test_rack_reversal_and_hold_do_not_inherit_speed(limits):
    close, reverse = list(START), list(START)
    close[6], close[13] = .008, .042
    reverse[6], reverse[13] = .042, .008
    trajectory = list(_resample(START, [close] * 6 + [reverse], 20, limits,
                                rack_widths=(.025, .025)))
    assert [row[6] for row, _ in trajectory[:6]] == pytest.approx(
        [.025 - n * (n + 1) * .000012 for n in range(1, 7)])
    prev, final = trajectory[-2][0], trajectory[-1][0]
    assert (final[6]-prev[6], final[13]-prev[13]) == pytest.approx((.000024, -.000024))
    assert _rack_delta(.025, 0., .0005) == 0.
