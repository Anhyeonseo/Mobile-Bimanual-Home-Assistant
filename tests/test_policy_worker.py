"""Bounded asynchronous prediction over the native controller and virtual bus."""
from threading import Event, current_thread
from time import monotonic, sleep

import pytest

from so101_arm_bridge.policy_worker import PolicyWorker
from so101_arm_bridge.wire import ProtocolError
from test_robot_runtime import library, make, move  # reuse the native SIL fixtures


def drain_result(worker, robot):
    # Wait only in this test harness. Production drain() never waits for inference.
    end = monotonic() + 3
    while not worker.drain(robot):
        assert monotonic() < end, "inference result never reached control owner"
        sleep(.001)


def test_delayed_prediction_skips_backlog_while_controller_keeps_ticking(make):
    robot, lab = make()
    first = robot.get_observation()
    entered, release, latest, finish = Event(), Event(), Event(), Event()
    calls = []

    def predict(obs):
        calls.append((current_thread(), obs.ticket))
        if obs is first:
            entered.set()
            assert release.wait(3)
            return move(obs)
        latest.set()
        assert finish.wait(3)
        return move(obs, -.008)

    with PolicyWorker(predict) as worker:
        assert worker.offer(first) and entered.wait(3)
        for _ in range(6):
            assert not worker.drain(robot)
            fresh = robot.step()
            assert worker.offer(fresh)
            assert not worker.offer(fresh) and not worker.offer(first)
        assert lab.now == first.now_ms + 120 and robot.counts["hold"] == 6
        release.set()
        assert latest.wait(3)
        assert [ticket for _, ticket in calls] == [first.ticket, fresh.ticket]
        assert calls[0][0] is calls[1][0] and calls[0][0] is not current_thread()
        assert robot.counts["admitted"] == 0
        assert worker.drain(robot) and not worker.drain(robot)
        assert robot.step().anchor[14] == pytest.approx(.008)
        finish.set()
        drain_result(worker, robot)
        assert robot.step().anchor[14] == pytest.approx(-.008)


def test_only_latest_completed_action_reaches_owner(make):
    robot, _ = make()
    samples = [robot.get_observation(), robot.step(), robot.step()]
    started = [Event() for _ in samples]
    release = Event()

    def predict(obs):
        i = samples.index(obs)
        started[i].set()
        if i == 2:
            assert release.wait(3)
        return move(obs, .004 * (i + 1))

    with PolicyWorker(predict) as worker:
        for obs, event in zip(samples, started):
            assert worker.offer(obs) and event.wait(3)
        assert worker.drain(robot) and not worker.drain(robot)
        assert robot.step().anchor[14] == pytest.approx(.008)
        release.set()


@pytest.mark.parametrize("failure", ["exception", "wrong_ticket", "malformed"])
def test_current_error_stops_both_queues_before_another_prediction(make, failure):
    robot, lab = make()
    robot.submit_action(move(robot.get_observation(), count=8))
    first, newer = robot.step(), robot.step()
    assert robot.remaining and lab.read().queued
    entered, release = Event(), Event()
    calls = []

    def predict(obs):
        calls.append(obs.ticket)
        if obs is not first:
            return move(obs)
        entered.set()
        assert release.wait(3)
        if failure == "exception":
            raise ArithmeticError("model failed")
        # Even a separately valid, issued ticket must not re-date this prediction.
        return move(newer) if failure == "wrong_ticket" else None

    with PolicyWorker(predict) as worker:
        assert worker.offer(first) and entered.wait(3)
        assert worker.offer(newer)
        release.set()
        with pytest.raises(ProtocolError, match="inference failed") as caught:
            drain_result(worker, robot)
        assert isinstance(caught.value.__cause__, ArithmeticError if failure == "exception" else ValueError)
        assert robot.state == "STOPPING" and robot.reason == "inference_failure"
        assert robot.remaining == lab.read().queued == 0
        assert not worker.drain(robot)
    assert calls == [first.ticket]


@pytest.mark.parametrize("new_session", [False, True])
@pytest.mark.parametrize("failed", [False, True])
def test_stale_completion_cannot_post_or_stop_replacement(make, new_session, failed):
    robot, _ = make()
    old = robot.get_observation()
    entered, release = Event(), Event()
    posted = []

    def predict(obs):
        if obs is old:
            entered.set()
            assert release.wait(3)
            if failed:
                raise RuntimeError("retired model")
            return move(obs, -.008)
        return move(obs)

    with PolicyWorker(predict) as worker:
        assert worker.offer(old) and entered.wait(3)
        if new_session:
            robot.close()
            robot, _ = make()
        else:
            robot.switch_policy()
        fresh = robot.get_observation()
        post = robot.post_action

        def record(action):
            posted.append((current_thread(), action.ticket))
            return post(action)

        robot.post_action = record
        assert worker.offer(fresh)
        release.set()
        drain_result(worker, robot)
        assert posted == [(current_thread(), fresh.ticket)]
        assert robot.step().anchor[14] == pytest.approx(.008)


def test_slow_predictor_cannot_renew_timeout_or_block_context_exit(make):
    robot, lab = make(timeout_ms=120)
    entered, release = Event(), Event()
    calls = []

    def predict(obs):
        calls.append(current_thread())
        entered.set()
        assert release.wait(3)
        return move(obs)

    try:
        with PolicyWorker(predict) as worker:
            assert worker.offer(robot.get_observation()) and entered.wait(3)
            for _ in range(12):
                if not robot.is_running():
                    break
                obs = robot.step()
                if obs is not None:
                    worker.offer(obs)
            assert robot.reason == "policy_timeout" and lab.read().queued == 0
            before = monotonic()
        assert monotonic() - before < 1
        assert calls[0].is_alive() and calls[0].daemon
    finally:
        release.set()
    calls[0].join(3)
    assert len(calls) == 1 and not calls[0].is_alive()
    worker.close()
    with pytest.raises(RuntimeError):
        worker.drain(robot)
    with pytest.raises(RuntimeError):
        with worker:
            pytest.fail("closed worker restarted")
