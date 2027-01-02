"""Safety boundaries of the offline STS re-read and verification stop."""
import pytest

from so101_arm_bridge.wire import ProtocolError
from tools.lib.feedback_bus import ENTRY
from tools.lib.safety_trials import transport_case
from tools.lib.sim_runtime import create_simulator
from test_parity_runtime import binary  # noqa: F401


def armed(binary, events=None):
    robot = create_simulator(controller="parity", delayed=False, library=binary, events=events)
    robot.initialize()
    robot.arm()
    return robot


@pytest.mark.parametrize("loss", ["drop", "late", "checksum"])
def test_invalid_sweep_never_reaches_the_policy_or_auto_resumes(binary, loss):
    with armed(binary) as robot:
        lab = robot._lab
        obs = robot.get_observation()
        action = obs.action("base_velocity", [[.01, 0., 0.]] * 5)
        robot.submit_action(action)
        lab.motor_bus.inject[0, 7] = loss
        assert robot.step() is None and not robot.remaining
        status = lab.read()
        assert status.state == "STOP_LATCHED" and status.fault == "RECHECK"
        assert not status.queued and not status.present and not status.stop_confirmed
        with pytest.raises(ProtocolError):
            lab.snapshot().checked()
        assert lab.batch([(lab.now+20, obs.anchor)], lab.now+80).result == "WRONG_STATE"
        for _ in range(30):
            robot.poll_stop()
        status = lab.read()
        assert robot.state == "STOPPED" and status.stop_confirmed and status.fault == "OK"
        assert not any(lab.plant.last_speeds) and not lab.first_failure()
        with pytest.raises(ProtocolError):
            robot.submit_action(action)


@pytest.mark.parametrize("index", [0, 3, 5, 7, 10, 12, 17])
def test_only_unused_slots_after_quarantine_can_be_reread(binary, index):
    events = []
    row = transport_case(index, "drop", library=binary, events=events)
    assert row["outcome"] == "continued"
    (retry,) = [e for e in events if e[0] == "retry"]
    initial, = [e for e in events if e[0]=="read" and e[1]==retry[1]]
    read = list(ENTRY.iter_unpack(initial[2][4:]))
    later = list(ENTRY.iter_unpack(retry[2][4:]))
    expected = [r for r in read if r[0] == row["bus"]]
    start = next(k for k, r in enumerate(expected) if r[3][2] == row["motor_id"])
    assert [r[3] for r in later] == [r[3] for r in expected[start:]]
    assert later[0][2] >= expected[start][2] + 2000
    assert all(r[0] == row["bus"] and r[2]+1000 <= 4600 for r in later)


@pytest.mark.parametrize("fault", ["status", "wrong_id", "duplicate", "echo", "truncated",
                                    (6, 89), (6, 136), (7, 71), (9, 1), (10, 2)])
def test_hard_errors_bypass_retry_even_on_spare_uart(binary, fault):
    with armed(binary) as robot:
        lab = robot._lab
        lab.motor_bus.inject[1, 11] = fault
        lab.advance(20)
        assert not lab.motor_bus.retry_transactions
        assert lab.read().state == "FAULT" and lab.first_failure()["motor_id"] == 11


@pytest.mark.parametrize("failure", ["status", (7, 71), "drop", "wrong_id", "late", "checksum"])
def test_failed_recheck_latches_and_cannot_be_cleared_by_good_packets(binary, failure):
    with armed(binary) as robot:
        lab = robot._lab
        lab.motor_bus.inject[1, 11] = ["checksum", failure]
        lab.advance(20)
        assert lab.read().state == "FAULT" and lab.motor_bus.retry_transactions == 1
        first = lab.first_failure()
        lab.advance(200)
        assert lab.read().state == "FAULT" and first == lab.first_failure()
        assert first["name"] == "right_elbow_roll" and not any(lab.plant.last_speeds)


def test_no_retry_loop_across_sweeps_or_other_axes(binary):
    with armed(binary) as robot:
        lab = robot._lab
        lab.motor_bus.inject[1, 11] = "drop"
        lab.advance(20)
        assert lab.read().state == "ACTIVE"
        lab.motor_bus.inject[0, 11] = "checksum"
        lab.advance(20)
        assert lab.read().state == "FAULT" and lab.motor_bus.retry_transactions == 1
        assert lab.first_failure()["name"] == "left_elbow_roll"


def test_missing_second_transaction_does_not_buy_an_extra_tick(binary):
    with armed(binary) as robot:
        lab = robot._lab
        c = lab.controller
        bus = lab.motor_bus
        bus.inject[1, 1] = "drop"
        data = c.tick()
        lab.now += 5
        lab.plant.dispatch(data)
        plan = c.plan()
        result = bus.exchange(plan, lab.plant, lab.now)
        assert c.delivery(bus.receipt(lab.plant, lab.profile, lab.now, data),
                          *lab.plant.lift_drive_readback())
        assert c.complete(result) and c.evidence() & 8
        command = robot.get_observation().anchor
        assert lab.batch([(lab.now+20, command)], lab.now+80).result == "FEEDBACK"
        lab.advance(5)
        assert lab.read().state == "FAULT" and not any(lab.plant.last_speeds)
        assert lab.first_failure()["name"] == "right_shoulder_pan"
