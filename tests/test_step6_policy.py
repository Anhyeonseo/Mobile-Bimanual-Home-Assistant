"""Streaming jaw control, policy time budgets and receipt-audit regressions."""
from dataclasses import replace

import pytest

from so101_arm_bridge.action_adapter import ActionAdapter
from so101_arm_bridge.policy_io import Action, Ticket
from so101_arm_bridge.policy_planning import _resample
from so101_arm_bridge.whole_body_sil import START
from test_parity_runtime import binary, make
from test_policy_planning import limits
from tools.lib.step6_policy import _audit
from tools.lib.system_trials import usable_points


@pytest.mark.parametrize("kind", ["velocity", "joint_delta"])
@pytest.mark.parametrize("dt", [10, 20, 25, 40, 100])
def test_relative_jaws_follow_rate_independently_of_chunk_interval(limits, kind, dt):
    row = [0.]*18
    row[6] = -.004 if kind == "velocity" else -.004*dt/1000
    row[13] = -row[6]
    rows = ActionAdapter().convert(kind, [row]*(200//dt), anchor=START, dt_ms=dt)
    trajectory = list(_resample(START, rows, dt, limits, rack_widths=(.025, .025),
                                incremental_racks=True))
    assert len(trajectory) == 10
    # A ramp from rest at 60 mm/s^2, followed by the requested 4 mm/s.
    expected_steps = [.000024, .000048, .000072] + [.000080]*7
    prev = START
    for (p, _), step in zip(trajectory, expected_steps, strict=True):
        assert p[6]-prev[6] == pytest.approx(-step)
        assert p[13]-prev[13] == pytest.approx(step)
        prev = p


@pytest.mark.parametrize("kind", ["velocity", "joint_delta"])
def test_sil_stream_matches_single_chunk_and_zero_stops_immediately(binary, kind):
    row = [0.]*18
    row[6] = -.004 if kind == "velocity" else -.000080
    row[13] = -row[6]
    actions = [row]*8 + [[0.]*18, [-x for x in row]]
    outputs = []
    for chunk in (True, False):
        with make(binary) as robot:
            robot.initialize()
            o = robot.arm()
            poses = [o.anchor[6]]
            for i, action in enumerate(actions):
                if not i or not chunk:
                    robot.submit_action(o.action(kind, actions if chunk else [action]))
                o = robot.step()
                poses.append(o.anchor[6])
            outputs.append(poses)
    assert outputs[0] == pytest.approx(outputs[1])
    assert poses[8]-poses[7] == pytest.approx(-.000080)
    assert poses[9] == poses[8]
    assert poses[10]-poses[9] == pytest.approx(.000024)


def test_incremental_motion_stays_inside_feedback_and_edge_bounds(limits):
    row = [0.]*18
    row[6], row[13] = -.025, .025
    rows = ActionAdapter().convert("velocity", [row]*45, anchor=START, dt_ms=20)
    path = list(_resample(START, rows, 20, limits, rack_widths=(.025, .025), incremental_racks=True))
    assert min(p[6] for p, _ in path) == pytest.approx(.021)
    assert max(p[13] for p, _ in path) == pytest.approx(.029)
    assert "jaw_follow" in path[-1][1]
    # A reversal can put the reconstructed incremental target closer to
    # the hard edge than the decoded source due to prior acceleration limits.
    for axis, start, direction in ((6, .000003, -1.), (13, .049997, 1.)):
        a = list(START)
        a[axis] = start
        b = a.copy()
        b[axis] -= direction*.001
        path = list(_resample(tuple(a), [b, a], 20, limits, rack_widths=(a[6], a[13]),
                              incremental_racks=True))
        assert all(0. <= p[axis] <= .05 for p, _ in path)


def test_prefix_length_checks_sensor_and_final_receipt_strictly():
    ticket = Ticket("session", 1, 0, 0, 3, 70, 260)
    action = Action(ticket, "gripper", ((.025, .025),)*10, ttl_ms=320)
    assert usable_points(action, 100, 320, 20) == 5
    assert usable_points(replace(action, ticket=replace(ticket, sensor_deadline_ms=261)),
                         100, 320, 20) == 6
    assert usable_points(replace(action, ttl_ms=90), 100, 320, 20) == 0


@pytest.mark.parametrize("problem", ["stale", "revoked", "duplicate", "missing", "echo"])
def test_audit_rejects_broken_handover_and_echo(problem):
    events = [dict(event="arm", ms=0), dict(event="admit", sequence=2, valid_until_ms=70),
              dict(event="send", sequence=2, ms=10, at=40, target=START),
              dict(event="feedback", applied=40)]
    trace = [dict(applied_ms=40, applied=START)]
    assert _audit(events, trace) == 1
    if problem == "stale":
        events[1]["valid_until_ms"] = 60
    elif problem == "revoked":
        events.insert(2, dict(event="discard"))
    elif problem == "duplicate":
        events.append(events[-1])
    elif problem == "missing":
        events.pop()
    else:
        trace[0]["applied"] = None
    with pytest.raises(RuntimeError):
        _audit(events, trace)
