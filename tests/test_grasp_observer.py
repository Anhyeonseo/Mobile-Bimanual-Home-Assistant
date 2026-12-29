"""Synthetic register, time and scoring checks. No robot or CAD assets."""
from dataclasses import replace
from math import tau

import pytest

from so101_arm_bridge.grasp_observer import Feedback, GraspObserver, IDS


def test_sts_payload_offsets_sign_and_motor_order():
    # Replies are deliberately out of order. Address 69 starts at byte 13.
    blocks = {i: bytes([i, 8]) + bytes(11) + bytes([i, 128]) for i in reversed(IDS)}
    blocks[6] = b"\x01\x80" + bytes(11) + b"\x05\x80"
    sample = Feedback.from_sts(40, blocks)
    assert sample.position == (-1, 2050, 2051, 2052)
    assert sample.current == (-5, -2, -3, -4)


@pytest.mark.parametrize("bad", [None, bytes(14), bytes(9) + b"\x01" + bytes(5)])
def test_sts_rejects_missing_short_or_faulted_reply(bad):
    blocks = {i: bytes(15) for i in IDS}
    if bad is None:
        del blocks[3]
    else:
        blocks[3] = bad
    with pytest.raises(ValueError):
        Feedback.from_sts(0, blocks)


def sample(t, *, loaded=True, grip=True):
    # A 200-tick closure at 300 ms. A load changes both pitch position
    # and current, on top of nonzero unloaded offsets.
    closed = t >= 300
    carried = closed and loaded
    pos = (1800 if closed else 2000, 2000 + 3*carried, 2010, 2020)
    current = (2 - 4*(closed and grip), -25 - 10*carried, 12 + 8*carried, 4 + 6*carried)
    return Feedback(t, pos, current)


def test_confirmation_delay_two_fresh_drops_and_latched_alert():
    obs = GraspObserver()
    for t in range(0, 1600, 20):
        obs.update(sample(t))
        if obs.support_ms is not None and t < obs.support_ms + 1000:
            assert obs.state == "supporting"
    assert obs.held_ms == obs.support_ms + 1000
    assert (obs.arm, obs.grip) == (24, 4)
    assert obs.update(sample(1600, loaded=False)) == "held"
    assert obs.update(sample(1620, loaded=False)) == "alert"
    assert obs.update(sample(1640)) == "alert"
    assert obs.alert_ms == 1620


@pytest.mark.parametrize("bad", ["repeat", "gap", "reopen", "no_current"])
def test_interrupted_attempt_requires_reset(bad):
    obs = GraspObserver()
    for t in range(0, 1600, 20):
        obs.update(sample(t))
    assert obs.state == "held"
    invalid = {"repeat": sample(1580), "gap": sample(1700),
               "reopen": replace(sample(1600), position=sample(0).position),
               "no_current": replace(sample(1600), current=None)}
    assert obs.update(invalid[bad]) == "unknown"
    assert obs.update(sample(1720)) == "unknown"
    assert obs.failed and obs.alert_ms is None


@pytest.mark.parametrize("loaded,grip", [(False, True), (True, False)])
def test_combined_requires_grip_and_lift_evidence(loaded, grip):
    obs = GraspObserver()
    for t in range(0, 2400, 20):
        obs.update(sample(t, loaded=loaded, grip=grip))
    assert obs.state == "unknown" and obs.held_ms is None


def test_ambiguous_jaw_does_not_mask_independent_unload_or_claim_success():
    obs = GraspObserver()
    for t in range(0, 1600, 20):
        obs.update(sample(t, grip=False))
    assert obs.state == "unknown" and obs.held_ms is None
    # A current-only glitch without relaxation and a single unloaded sample
    # cannot trigger the independent loss signal.
    for t in (1600, 1620, 1640):
        assert obs.update(replace(sample(t, loaded=False), position=sample(t).position)) == "unknown"
    assert obs.update(sample(1660, loaded=False)) == "unknown"
    assert obs.update(sample(1680, grip=False)) == "unknown"
    assert obs.update(sample(1700, loaded=False)) == "unknown"
    assert obs.update(sample(1720, loaded=False)) == "alert"
    assert obs.held_ms is None and obs.alert_ms == 1720


@pytest.fixture
def replay():
    pytest.importorskip("mujoco")
    from tools.lib import grasp_replay
    return grasp_replay


def test_position_modes_do_not_use_current(replay):
    frames = [replace(sample(t), current=None) for t in range(0, 1800, 20)]
    result, history = replay.observe(frames, "arm_position", keep=True)
    assert result["final"] == "held" and history[-1]["current"] is None
    assert replay.observe(frames, "jaw_position")[0]["final"] == "unknown"
    assert replay.observe(frames, "combined")[0]["final"] == "unknown"


def test_virtual_registers_use_sample_time_and_delivery_delay(replay):
    import numpy as np
    motors = np.zeros((8, 9))
    motors[:, 0] = np.arange(8)*20
    motors[:, 1] = (np.arange(8) + .2)*tau/4096
    motors[:, 5] = -4.9/replay.COUNTS_PER_NM
    sensor = replace(replay.SENSORS["ideal"], period_ms=60, delay_ms=40)
    frames = replay.motor_stream(motors, sensor, 123)
    assert [(f.t_ms, f.position[0], f.current[0]) for f in frames] == [
        (40, 2048, -5), (100, 2051, -5)]
    with pytest.raises(ValueError):
        replay.motor_stream(motors, replace(sensor, period_ms=25), 123)


def test_object_truth_distinguishes_missed_failed_held_drift_and_loss(replay):
    import numpy as np
    truth = np.zeros((151, 6))
    truth[:, 0] = np.arange(len(truth))*20
    truth[:, 4] = 1
    assert replay.label(truth)["state"] == "miss"
    truth[100:, 5] = 1
    truth[110:115, 1:] = [50, 0, 1, 0, 1]  # 80 ms is too short
    assert replay.label(truth)["state"] == "failed_lift"
    truth[110:, 1:] = [50, 12, 1, 0, 1]
    truth[121:123, 2] = 18  # isolated 2-frame movement
    assert replay.label(truth)["state"] == "held"
    truth[130:, 2] = 17
    drift = replay.label(truth)
    assert drift["state"] == "drift" and drift["onset_ms"] == 2600
    assert replay.label(truth, threshold_mm=8)["state"] == "held"
    truth[140:, 3:] = 0
    lost = replay.label(truth)
    assert (lost["state"], lost["acquired_ms"], lost["loss_ms"]) == ("lost", 2200, 2800)


def test_timing_excludes_pre_acquisition_spurious_and_post_loss_alarms(replay):
    truth = dict(state="lost", acquired_ms=2200, onset_ms=2600, loss_ms=2700)
    records = []
    for t in (2100, 2300, 2640, 2700, 2800, None):
        pred = dict(final="alert" if t else "unknown", held_ms=None, alert_ms=t)
        records.append(dict(truth=truth, predictions={"nominal": {"combined": pred}}))
    result = replay.summarize(records, "nominal", "combined")
    assert result["actual"]["lost"] == 6
    assert result["lost_alarm_after_acquisition"] == 4
    assert result["lost_alarm_before_loss"] == 2
    assert result["more_than_100ms_early"] == 1
    assert result["near_onset_before_loss"] == 1


def test_changing_scoring_truth_and_case_never_changes_predictions(replay):
    import numpy as np
    from tools.lib.grasp_bench import plan
    c = next(plan())
    motor = np.zeros((151, 9))
    motor[:, 0] = np.arange(len(motor))*20
    for row in motor:
        f = sample(int(row[0]))
        row[1:5] = (np.asarray(f.position)-2048)*tau/4096
        row[5:] = np.asarray(f.current)/replay.COUNTS_PER_NM
    truth = np.zeros((len(motor), 6))
    truth[:, 0] = motor[:, 0]
    truth[:, 4] = 1
    miss = replay.evaluate_case(replace(c, case="empty"), motor, truth, {})
    truth[110:, 1:] = [50, 0, 1, 0, 1]
    held = replay.evaluate_case(c, motor, truth, {})
    assert (miss["truth"]["state"], held["truth"]["state"]) == ("miss", "held")
    assert miss["predictions"] == held["predictions"]
    assert held["predictions"]["ideal"]["combined"]["final"] == "held"


def test_surface_integral_uses_only_bilateral_contact_and_stops_at_loss(replay):
    import numpy as np
    from tools.lib.grasp_bench import surface_check
    tr = np.zeros((14, 7))
    tr[:, 0] = np.arange(len(tr))*20
    tr[:, 3] = 1
    tr[:, 6] = 50  # 1 mm per complete interval
    tr[4, 3] = 0    # ignore both intervals either side of the missing contact
    tr[10:, 6] = 1000  # after loss
    score = {"acquired_ms":40,"loss_ms":200}
    assert surface_check(tr, score) == {"peak_mm":5.0,"onset_ms":180}
    tr[5:10, 6] = -50  # upward movements subtract, not accumulate
    assert surface_check(tr, score) == {"peak_mm":1.0,"onset_ms":None}


def test_filtered_sensor_has_no_access_to_future_motion(replay):
    import numpy as np
    motors = np.zeros((16,9))
    motors[:, 0] = np.arange(16)*20
    def read():
        return replay.motor_stream(motors, replay.SENSORS["filtered"], 3215)
    first = read()
    motors[10:,5:] = 1.
    other = read()
    assert first[:10] == other[:10] and first[10] != other[10]
