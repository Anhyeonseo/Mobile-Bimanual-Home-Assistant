"""Wire arithmetic is independent of device I/O and plant motion."""
from dataclasses import replace
import json
from pathlib import Path

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import REQUEST, _PAYLOAD
from so101_arm_bridge.whole_body_sil import BATCH, FEEDBACK, GET_STATE, RESPONSE, SAMPLE, encode
from so101_arm_bridge.wire import CRC, HEADER, cobs_encode
from tools.lib.feedback_budget import calculate, framed_bytes

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def profile():
    return load_profile(ROOT / "config/robot/g474_orin.json")


def test_both_independent_buses_fit_their_worst_tick(profile):
    budget = calculate(profile)
    assert json.loads(json.dumps(budget, allow_nan=False)) == budget
    assert budget["fits"] and not budget["measured"]
    assert budget["tick_us"] == 5_000 and budget["cycle_us"] == 20_000
    left, right = budget["buses"]
    assert left["reads_per_tick"] == [3, 2, 2, 4]
    assert right["reads_per_tick"] == [1, 1, 1, 4]
    assert left["writes_per_tick"] == [29, 20] and right["writes_per_tick"] == [29]
    assert (left["write_slack_us"], right["write_slack_us"]) == (110, 310)
    assert (left["wire_bytes_per_cycle"], right["wire_bytes_per_cycle"]) == (515, 319)
    assert (left["utilization_wire_pct"], right["utilization_wire_pct"]) == (25.75, 15.95)
    assert left["peak_slot_slack_us"] == right["peak_slot_slack_us"] == 0
    assert max(b["write_us"] for b in budget["buses"]) <= budget["write_window_us"]
    assert sum(b["write_us"] for b in budget["buses"]) > budget["write_window_us"]


def test_turnaround_and_response_delay_are_charged_to_each_read(profile):
    at_limit = calculate(profile, turn_us=110, answer_delay_us=500)
    read = at_limit["read"]
    assert read["wire_us"] == 80 + 210
    assert read["response_end_us"] == read["deadline_us"] == 900
    assert read["quiet_us"] == 100 and read["max_extra_delay_us"] == 610
    assert read["last_four_completion_skew_bound_us"] == 3610
    assert read["sweep_completion_skew_bound_us"] == 18610
    assert at_limit["fits"] and read["slack_us"] == 0
    late = calculate(profile, turn_us=111, answer_delay_us=500)
    assert not late["fits"] and late["read"]["slack_us"] == -1
    assert all(b["utilization_wire_pct"] < 30 for b in late["buses"])
    assert late["legacy"]["launch_slack_us"] == -50
    assert late["legacy"]["one_stall_over_slot_us"] == 3200


def test_host_model_includes_both_ack_and_separate_telemetry(profile):
    budget = calculate(profile)
    host = budget["host"]
    frames = host["max_frame_bytes"]
    assert len(REQUEST) == 4 and _PAYLOAD == 498
    assert frames == dict(batch=130, batch_ack=130, get_state=26, extended_state=522)
    for name, kind, length in (("batch", BATCH, 32 + SAMPLE.size),
                               ("batch_ack", RESPONSE, FEEDBACK.size),
                               ("get_state", GET_STATE, len(REQUEST)),
                               ("extended_state", RESPONSE, _PAYLOAD)):
        for fill in (b"\x00", b"\xff"):
            assert len(encode(kind, 5, 80, fill * length)) <= frames[name]
    assert host["request_bytes_per_cycle"] == 156
    assert host["reply_bytes_per_cycle"] == 652
    assert host["serialized_us"] == 2 * 1411 + 283 + 5665
    assert host["slack_us"] == 11230
    assert calculate(profile, host_stall_us=11230)["fits"]
    assert not calculate(profile, host_stall_us=11231)["fits"]
    slow = calculate(replace(profile, host_baud=115200))
    assert slow["host"] == budget["legacy"]["host_115200"]
    assert not slow["fits"] and slow["host"]["serialized_us"] == 70140


@pytest.mark.parametrize("length", [0, 233, 234, 235, 487, 488, 498, 512])
def test_cobs_formula_handles_full_runs_and_final_delimiter(length):
    decoded = bytes([255]) * (length + HEADER.size + CRC.size)
    assert len(cobs_encode(decoded) + b"\0") == framed_bytes(length)


def test_invalid_profile_or_parameters_do_not_produce_optimistic_budget(profile):
    with pytest.raises(ValueError):
        calculate(profile, turn_us=-1)
    with pytest.raises(ValueError):
        calculate(replace(profile, axes=profile.axes[:-1]))
    with pytest.raises(ValueError):
        calculate(replace(profile, host_baud=0))
    with pytest.raises(ValueError):
        framed_bytes(513)
    slower = calculate(replace(profile, servo_baud=500_000), turn_us=20, answer_delay_us=80)
    assert slower["read"]["fits"] and not slower["fits"]
    assert slower["buses"][0]["write_slack_us"] < 0
