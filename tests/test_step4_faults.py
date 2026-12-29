"""Fault matrix on an isolated build of the same C controller as the simulator."""
import json

import pytest

from tools.lib.step4_faults import _check_brake, compound_trials
from test_parity_runtime import binary  # noqa: F401


@pytest.fixture(scope="module")
def rows(binary):
    log = []
    report = compound_trials(library=binary, events=log)
    assert json.loads(json.dumps(report, allow_nan=False)) == report
    assert report["controls"] == 2 and report["compound_count"] == 9
    assert report["max_cancel_ms"] == 30
    assert {"host", "read", "retry", "delivery", "sts"} <= {item[0] for item in log}
    return {row["case"]: row for row in report["cases"]}


def test_controls_and_post_cancel_lockout(rows):
    for name in ("clean", "isolated_retry"):
        assert rows[name]["host_state"] == "STOPPED" and rows[name]["stationary_verified"]
        assert rows[name]["re_reads"] == (name == "isolated_retry")
    for row in rows.values():
        assert row["base_m_s_before"] > 0
        assert row["host_queue_before"] and row["mcu_queue_before"]
        assert row["restart_result"] == "WRONG_STATE"
        assert row["first_zero_command_ms"] <= row["cancellation_ms"] + 5


def test_fault_during_stop_cannot_supply_stationary_evidence(rows):
    for name in ("stop_then_dual_uart", "recheck_then_heat"):
        r = rows[name]
        assert r["first_failure_ms"] > r["cancellation_ms"]
        assert r["mcu_state"] == r["host_state"] == "FAULT"
        assert not r["stationary_verified"]
    assert rows["recheck_then_heat"]["first_zero_command_ms"] == 20
    assert rows["recheck_then_heat"]["first_failure"]["name"] == "right_gripper"


def test_host_and_motor_failures_remain_distinct(rows):
    for name in ("retry_and_timeout", "retry_and_delay"):
        r = rows[name]
        assert r["host_state"] == "FAULT" and r["mcu_state"] == "STOP_LATCHED"
        assert r["first_failure"] is None and r["stationary_verified"]
    stale = rows["retry_and_sensor_replay"]
    assert stale["re_reads"] == 1 and stale["host_state"] == "STOPPED"
    assert stale["host_error"] == "invalid or reordered sensor frame"
    both = rows["device_and_timeout"]
    assert both["host_error"] == "telemetry response timeout"
    assert both["first_failure"]["servo_status"] == 8
    assert both["first_failure"]["name"] == "right_elbow_roll"


def test_brake_scorer_detects_a_single_restart_between_quiet_samples():
    class Fixture:
        @staticmethod
        def decode_goals(value):
            return {14: 0, 15: 0, 16: value, 17: 0}

    trace = [("sts", 5, 0), ("sts", 10, 1), ("sts", 15, 0)]
    with pytest.raises(RuntimeError, match="drive restarted"):
        _check_brake(Fixture(), trace, "probe", 0, 0)
    with pytest.raises(RuntimeError, match="missing immediate brake"):
        _check_brake(Fixture(), trace[1:], "probe", 0, 0)
