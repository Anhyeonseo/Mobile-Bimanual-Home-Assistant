"""Policy and timestamp contract tests with synthetic states, no robot dependencies."""

import math

import pytest

from so101_arm_bridge.policy_runtime import PolicyRuntime, proprioception


INITIAL = ([0.0] * 6 + [0.025]) * 2 + [0.0, 0.0, 0.0, 0.2]


def submit(runtime, kind="whole_body", rows=None, **changes):
    timing = dict(dt_ms=25, observed_ms=90, start_ms=100, now_ms=100,
                  sequence=1, valid_until_ms=500)
    runtime.submit(kind, [INITIAL] if rows is None else rows, **(timing | changes))


def test_latest_row_at_arrival_is_copied_and_expires_at_horizon():
    runtime = PolicyRuntime()
    assert runtime.sample(0) is None
    rows = [[i] + INITIAL[1:] for i in range(3)]
    submit(runtime, rows=rows, now_ms=130)
    rows[1][0] = 999
    assert runtime.sample(130) == (1.0, *INITIAL[1:])
    assert runtime.sample(149)[0] == 1.0
    assert runtime.sample(150)[0] == 2.0
    assert runtime.sample(175) is None


def test_aloha_uses_two_independent_widths_stops_base_and_holds_last_lift():
    runtime = PolicyRuntime(gripper_max_m=0.06)
    first = INITIAL[:14] + [0.1, 0.2, 0.3, 0.4]
    submit(runtime, rows=[first])
    assert runtime.sample(100) == tuple(first)
    row = [0.1] * 6 + [0.25] + [-0.2] * 6 + [1.0]
    submit(runtime, "aloha", [row], sequence=2, now_ms=110, start_ms=110)
    expected = [0.1] * 6 + [0.015] + [-0.2] * 6 + [0.06, 0, 0, 0, 0.4]
    assert runtime.sample(110) == pytest.approx(expected)
    assert runtime.sample(120) == pytest.approx(expected)


def test_velocity_holds_a_row_and_never_integrates_base_or_missed_rows():
    runtime = PolicyRuntime()
    v = [0.4] * 6 + [-0.02] + [-0.8] * 6 + [0.04] + [0.1, -0.2, 0.3, 0.1]
    submit(runtime, "velocity", [v, v, v])
    first = runtime.sample(100)
    assert first == pytest.approx(
        [0.01] * 6 + [0.0245] + [-0.02] * 6 + [0.026] + [0.1, -0.2, 0.3, 0.2025]
    )
    assert runtime.sample(100) == runtime.sample(124) == first
    last = runtime.sample(150)
    assert last[0] == pytest.approx(0.02)
    assert last[14:17] == tuple(v[14:17])
    assert runtime.sample(175) is None


def test_velocity_trims_elapsed_overlapping_and_expired_time():
    runtime = PolicyRuntime(initial=[0] * 18)
    submit(runtime, "velocity", [[1] * 18] * 4, now_ms=130)
    assert runtime.sample(130)[0] == pytest.approx(0.020)
    # Replace the old velocity at 140. Retain just 10ms of the first row.
    submit(runtime, "velocity", [[2] * 18] * 2, start_ms=140, now_ms=140,
           sequence=2, valid_until_ms=170)
    assert runtime.sample(140)[0] == pytest.approx(0.060)
    assert runtime.sample(165)[0] == pytest.approx(0.070)
    assert runtime.sample(170) is None


def test_shorter_velocity_reversal_supersedes_longer_unelapsed_target():
    runtime = PolicyRuntime()
    submit(runtime, "velocity", [[1] * 18], dt_ms=100)
    assert runtime.sample(100)[0] == pytest.approx(0.1)
    submit(runtime, "velocity", [[-1] * 18], sequence=2, start_ms=110, now_ms=110)
    # 10ms forward, then 25ms in reverse. No part of the old tail survives.
    assert runtime.sample(110)[0] == pytest.approx(-0.015)
    assert runtime.sample(134)[0] == pytest.approx(-0.015)
    assert runtime.sample(135) is None


def test_short_replacement_discards_tail_and_never_resurrects_old_sequence():
    runtime = PolicyRuntime()
    submit(runtime, rows=[INITIAL] * 12)
    submit(runtime, rows=[[0] * 18], start_ms=110, now_ms=110, sequence=2, observed_ms=95)
    assert runtime.sample(110) == (0.0,) * 18
    assert runtime.sample(135) is None
    for seq, obs in ((1, 95), (2, 96), (3, 94)):
        with pytest.raises(ValueError, match="out-of-order"):
            submit(runtime, rows=[INITIAL] * 10, now_ms=135, sequence=seq, observed_ms=obs)
    assert runtime.sample(136) is None
    with pytest.raises(ValueError, match="backwards"):
        runtime.sample(134)


def test_invalid_replacement_is_atomic_and_cannot_extend_lifetime():
    runtime = PolicyRuntime(max_observation_age_ms=50)
    submit(runtime, rows=[INITIAL] * 5)
    with pytest.raises(ValueError):
        submit(runtime, rows=[INITIAL, [math.nan] * 18], sequence=2, now_ms=110)
    assert runtime.sample(139) == tuple(INITIAL)
    assert runtime.sample(140) is None
    with pytest.raises(ValueError, match="stale"):
        submit(runtime, rows=[INITIAL] * 5, sequence=2, now_ms=140)


def test_reset_clears_sequence_clock_pending_rows_and_velocity_seed():
    custom = INITIAL[:17] + [0.32]
    runtime = PolicyRuntime(initial=custom)
    submit(runtime, rows=[INITIAL] * 5)
    runtime.sample(120)
    runtime.reset()
    assert runtime.sample(0) is None
    submit(runtime, "velocity", [[0] * 18], sequence=0)
    assert runtime.sample(100) == tuple(custom)


@pytest.mark.parametrize("fields", [
    {"dt_ms": 0}, {"dt_ms": 1.5}, {"now_ms": True}, {"sequence": -1},
    {"sequence": True}, {"observed_ms": -10}, {"observed_ms": 101},
    {"start_ms": 101}, {"start_ms": 89}, {"valid_until_ms": 100},
    {"valid_until_ms": math.inf}, {"now_ms": 125},
])
def test_rejects_bad_timing(fields):
    with pytest.raises(ValueError):
        submit(PolicyRuntime(), **fields)


@pytest.mark.parametrize("kind, rows", [
    ("other", [INITIAL]), ("whole_body", []), ("whole_body", INITIAL),
    ("whole_body", [INITIAL, [0] * 17]), ("velocity", [bytes(18)]),
    ("velocity", [[0] * 17 + [True]]), ("velocity", [[math.inf] * 18]),
    ("whole_body", [[10**500] * 18]), ("aloha", [INITIAL]),
    ("aloha", [[0] * 13 + [1.001]]), ("aloha", [[0] * 6 + [-0.1] + [0] * 7]),
])
def test_rejects_invalid_payloads(kind, rows):
    with pytest.raises(ValueError):
        submit(PolicyRuntime(), kind, rows)


def test_proprioception_retains_joint_order_and_uses_measured_differences():
    measured = list(range(18))
    previous = [v * 0.5 for v in measured]
    joints = (*range(6), *range(7, 13))
    expected = (*joints, *joints, 6, 13, 14, 15, 16, 17, 17)
    assert proprioception(measured, previous, 0.5) == expected
    assert proprioception(measured, previous, 0.5, previous_action=INITIAL) == (*expected, *INITIAL)


@pytest.mark.parametrize("dt", [0, -1, True, math.nan, math.inf])
def test_no_fictitious_velocity_from_invalid_sample_interval(dt):
    with pytest.raises(ValueError):
        proprioception(INITIAL, INITIAL, dt)


def test_no_invalid_state_or_nonfinite_derived_velocity():
    with pytest.raises(ValueError):
        proprioception(INITIAL, INITIAL[:-1], 0.01)
    with pytest.raises(ValueError):
        proprioception(INITIAL, INITIAL, 0.01, previous_action=[math.nan] * 18)
    with pytest.raises(ValueError):
        proprioception([1e308] * 18, [-1e308] * 18, 0.01)
