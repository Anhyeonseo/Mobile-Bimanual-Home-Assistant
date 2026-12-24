"""Safety regressions over the paired virtual STS buses and the parity C image."""
from threading import Event, current_thread

import pytest

from so101_arm_bridge.wire import ProtocolError
from tools.lib.rack_response import _score
from tools.lib.sim_runtime import create_simulator
from tools.lib.system_trials import confirm_stop
from tools.run.simulate_robot import predict, run_policy
from test_parity_runtime import binary  # noqa: F401


def _robot(binary, **options):
    return create_simulator(controller="parity", library=binary, **options)


@pytest.mark.parametrize("direction", [-1, 1])
def test_rack_score_separates_first_entry_peak_and_final_dwell(direction):
    samples = [25.] * 20 + [25. + direction * .7] + [25.] * 199
    physical = _score(samples, 25., 25. - direction, 1)
    assert physical["first_entry_ms"] == 1 and physical["settled_ms"] is None
    assert physical["overshoot_mm"] == pytest.approx(.7) and physical["peak_ms"] == 21
    assert _score(samples[19::20], 25., 25. - direction, 20)["overshoot_mm"] == 0.
    assert _score([*samples, 25.], 25., 25. - direction, 1)["settled_ms"] == 22


@pytest.mark.parametrize("delayed", [False, True])
def test_expired_replacement_preserves_pending_usable_prediction(binary, delayed):
    with _robot(binary, delayed=delayed) as robot:
        robot.initialize()
        older = robot.arm()
        newer = robot.step()
        age = robot.now_ms - newer.ticket.observed_ms
        margin = robot._executor.application_margin_ms
        usable = older.action("left_arm", [[.01, *older.anchor[1:7]]])
        stale = newer.action("left_arm", [[-.01, *newer.anchor[1:7]]], ttl_ms=age + margin)
        assert robot.post_action(usable) and not robot.post_action(stale)
        assert robot.step().anchor[0] == pytest.approx(.01)
        assert robot.counts["admitted"] == 1
        assert not robot.post_action(usable)


def test_blocked_predictor_cannot_postpone_expiry_or_stop(binary):
    entered, released = Event(), Event()
    owner = current_thread()

    def blocked(obs):
        assert current_thread() is not owner
        entered.set()
        assert released.wait(3)
        return predict(obs)

    try:
        with _robot(binary) as robot:
            result = run_policy(robot, blocked, cycles=40, asynchronous=True)
            assert entered.is_set() and not released.is_set()
            assert result["reason"] == "policy_timeout" and result["state"] == "STOPPED"
            assert robot.counts["hold"] and not robot.counts["admitted"]
            assert not robot._lab.read().queued and not any(robot._lab.plant.last_speeds)
    finally:
        released.set()


def test_worker_accepts_fresh_predictions_without_blocking_control(binary):
    owner = current_thread()

    def worker(obs):
        assert current_thread() is not owner
        return predict(obs)

    with _robot(binary) as robot:
        with pytest.raises(ValueError, match="virtual delay"):
            run_policy(robot, worker, cycles=15, asynchronous=True, delay_ms=20)
        assert robot.state == "NEW"
        result = run_policy(robot, worker, cycles=15, hz=10, asynchronous=True)
        assert result["reason"] == "episode_complete" and result["state"] == "STOPPED"
        assert robot.counts["cycles"] == 15 and robot.counts["admitted"] >= 1
        assert not robot._lab.read().queued


@pytest.mark.parametrize("axis", [6, 13])
@pytest.mark.parametrize("request_m", [.007, .045])
@pytest.mark.parametrize("blocked", [False, True])
@pytest.mark.parametrize("delayed", [False, True])
def test_rack_motion_and_obstruction(binary, axis, request_m, blocked, delayed):
    with _robot(binary, delayed=delayed) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        if blocked:
            lab.plant.stuck.add(axis)
        side = "left" if axis == 6 else "right"
        direction = "closing" if request_m < obs.measured[axis] else "opening"
        goal = [obs.anchor[6], obs.anchor[13]]
        goal[axis // 7] = request_m
        # Check the ramp at 1.10 s, then allow another 200 ms for fine approach.
        for cycle in range(55 if blocked else 65):
            points = robot.submit_action(obs.action("gripper", [goal] * 10))
            if not cycle:
                assert "jaw_follow" in points[-1].corrections
                assert "jaw_slew" in points[0].corrections
            previous = obs.anchor[axis]
            for point in points:
                assert abs(point.target[axis] - obs.measured[axis]) <= .00400001
                assert abs(point.target[axis] - previous) <= .00050001
                previous = point.target[axis]
            obs = robot.step()
            if obs is None:
                break
            if not blocked and cycle == 54:
                assert abs(obs.measured[axis] - request_m) < .001
        if blocked:
            assert robot.reason == f"jaw_obstruction/{side}/{direction}"
            assert robot.state == "STOPPING" and 6 <= cycle < 16
            assert not lab.read().queued and not robot.remaining
        else:
            assert robot.state == "RUNNING" and abs(obs.measured[axis] - request_m) < .0001
        assert confirm_stop(robot) > 0 and not lab.first_failure()


def test_only_acknowledged_steps_build_rack_speed(binary):
    with _robot(binary) as robot:
        robot.initialize()
        obs = robot.arm()
        for n in range(1, 7):
            # Replace nine unsent predictions each cycle. Only one went to the MCU.
            points = robot.submit_action(obs.action("gripper", [[.008, .042]] * 10))
            delta = tuple(points[0].target[i] - obs.anchor[i] for i in (6, 13))
            assert delta == pytest.approx((-.000024*n, .000024*n))
            obs = robot.step()
            assert obs is not None
        robot.stop("cancel_while_accelerating")
        assert not robot.remaining and not robot._lab.read().queued
        assert confirm_stop(robot) > 0


def test_stuck_rack_does_not_hide_sustained_overcurrent(binary):
    with _robot(binary) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        bus = lab.motor_bus
        lab.plant.stuck.add(6)

        def overcurrent(plant, axis, now):
            raw = bytearray(bus.raw(plant, axis, now))
            if axis == 6:
                raw[13:15] = (320).to_bytes(2, "little")
            return bytes(raw)

        bus.source = overcurrent
        with pytest.raises(ProtocolError):
            for _ in range(10):
                robot.submit_action(obs.action("gripper", [[.007, .025]]))
                obs = robot.step()
        assert robot.state == lab.read().state == "FAULT"
        assert lab.first_failure()["name"] == "left_gripper"
        assert not lab.read().queued
