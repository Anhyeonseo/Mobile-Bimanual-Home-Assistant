"""Delayed host traffic uses actual C frames and the virtual STS buses."""
from dataclasses import replace
import json
from pathlib import Path
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import REQUEST
from so101_arm_bridge.whole_body_sil import BATCH, GET_STATE
from so101_arm_bridge.wire import HEADER, CRC, cobs_decode
from tools.lib.feedback_timing import _delay_ms, run


ROOT = Path(__file__).resolve().parents[1]
GEOMETRY = ROOT / "config/home_assistant/s4_base.nominal.json"


@pytest.fixture(scope="module")
def firmware(tmp_path_factory):
    folder = tmp_path_factory.mktemp("timed_feedback")
    subprocess.run(["cmake", "-S", ROOT/"firmware/whole_body_sil", "-B", folder], check=True)
    subprocess.run(["cmake", "--build", folder, "--parallel", "2"], check=True)
    return load_profile(ROOT/"config/robot/g474_orin.json"), folder/"libwhole_body_sil.so"


def test_per_frame_ceiling_8n1_and_stall_boundary():
    assert _delay_ms(130, 921600, 0) == 5
    assert _delay_ms(130, 921600, 3589) == 5
    assert _delay_ms(130, 921600, 3590) == 10
    assert _delay_ms(520, 921600, 0) == 10
    assert _delay_ms(520, 921600, 10100) == 20


def test_timing_trace_from_real_protocol_frames(firmware):
    profile, library = firmware
    events = []
    report = run(profile, library, GEOMETRY, events)
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    assert not report["measured"]
    for trial, lead in zip(report["trials"], (40, 60), strict=True):
        assert trial["lookahead_ms"] == lead
        assert trial["commands"] == 20
        assert trial["applied_ms"] == [30 + lead + i*20 for i in range(20)]
        assert trial["batch_delivery_ms"] == [5, 5, 5, 10] * 5
        assert trial["ack_depths"] == [min(i+1, lead//20) for i in range(20)]
        assert trial["fresh_snapshots"] >= 20
        assert trial["oldest_received_us"] == 34_400
        assert trial["rejected_stale_age_us"] == 44_400
        assert trial["rejected_command_lead_ms"] == 15
        assert trial["first_zero_after_motion_ms"] == trial["last_command_received_ms"] + 100
        assert trial["first_watchdog_reply_sent_ms"] == 525

    batches, queries = [], []
    for event in events:
        if event[0] != "host":
            continue
        _, processed, request, reply = event
        frame = cobs_decode(request[:-1])
        _, _, kind, _, _, seq, sent = HEADER.unpack_from(frame)
        assert HEADER.unpack_from(cobs_decode(reply[:-1]))[-2:] == (seq, processed)
        if kind == BATCH:
            batches.append(processed - sent)
        if kind == GET_STATE:
            assert frame[HEADER.size:-CRC.size] == REQUEST
            queries.append(processed - sent)
    assert batches == ([5, 5, 5, 10] * 5 + [5]) * 2
    assert queries == [5] * 52


def test_nonviable_baud_fails_instead_of_simulating_zero_latency(firmware):
    profile, library = firmware
    with pytest.raises(RuntimeError, match="missed host slot"):
        run(replace(profile, host_baud=115200), library, GEOMETRY, [])
