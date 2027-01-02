"""Check fresh stationary handoff, nonblocking holds and cancellation."""
from threading import Event, get_ident
from types import SimpleNamespace

import pytest

from tools.lib import mission_worker
from tools.lib.mission_worker import MissionWorker


def feedback(stamp, **changes):
    ticket = SimpleNamespace(session="test", boot=7, profile_crc32=42, generation=3,
                             observed_ms=stamp)
    obs = SimpleNamespace(ticket=ticket, now_ms=stamp, anchor=(0.,)*18, at_rest=True)
    for name, value in changes.items():
        setattr(ticket if hasattr(ticket, name) else obs, name, value)
    return obs


class Station:
    def __init__(self):
        self.obs = feedback(0)

    def _hold(self, count, stationary):
        assert count == 1 and stationary and self.obs.at_rest
        self.obs = yield self.obs.anchor[:7]


def test_slow_job_issues_zero_motion_until_new_feedback_after_work():
    release = Event()
    started = Event()
    owner = Station()
    caller = get_ident()

    def task(a, *, b):
        assert get_ident() != caller
        started.set()
        assert release.wait(2)
        return a+b

    with MissionWorker() as worker:
        it = worker.compute(owner, task, 1, b=2)
        try:
            assert next(it) == (0.,)*7 and started.wait(2)
            # Beyond the 300 ms hold the owner still services each observation.
            for tick in range(1, 19):
                assert it.send(feedback(20*tick)) == (0.,)*7
            assert worker.busy
            with pytest.raises(ValueError, match="unavailable"):
                next(worker.compute(owner, task, 5, b=2))
        finally:
            release.set()
        worker._future.result(timeout=2)
        with pytest.raises(StopIteration) as final:
            it.send(feedback(380))
        assert final.value.value == 3 and not worker.busy
        assert owner.obs.ticket.observed_ms == 380
        metrics, = worker.metrics
        assert metrics["holds"] == 19 and metrics["state"] == "complete"
        assert metrics["work_ms"] >= 0 and metrics["command_wait_ms"] == 380


@pytest.mark.parametrize("fault", [
    dict(session="another"), dict(boot=8), dict(generation=4), dict(profile_crc32=10),
    dict(observed_ms=0), dict(now_ms=61), dict(at_rest=False), dict(anchor=(1.,)*18)
])
def test_moved_or_obsolete_feedback_discards_completed_result(fault):
    with MissionWorker() as worker:
        it = worker.compute(Station(), lambda: 12)
        next(it)
        worker._future.result(timeout=2)
        with pytest.raises(ValueError):
            it.send(feedback(20, **fault))
        assert worker.metrics[-1]["state"] == "aborted" and not worker.busy
        with pytest.raises(ValueError, match="unavailable"):
            next(worker.compute(Station(), lambda: 42))


def test_wall_timeout_even_when_virtual_clock_is_fresh(monkeypatch):
    now = [0.]
    monkeypatch.setattr(mission_worker, "time", SimpleNamespace(monotonic=lambda: now[0]))
    with MissionWorker(timeout_ms=100) as worker:
        it = worker.compute(Station(), lambda: True)
        next(it)
        worker._future.result(timeout=2)
        now[0] = .101
        with pytest.raises(ValueError, match="timed out"):
            it.send(feedback(20))
        assert worker.metrics[-1]["elapsed_ms"] == 101


def test_simulation_timeout_cancels_without_waiting_for_stuck_job():
    release = Event()
    with MissionWorker(timeout_ms=30) as worker:
        it = worker.compute(Station(), release.wait, 3)
        try:
            next(it)
            it.send(feedback(20))
            with pytest.raises(ValueError, match="timed out"):
                it.send(feedback(40))
            assert not worker.busy
        finally:
            release.set()


def test_perception_rejection_propagates_and_allows_fresh_view():
    class InsufficientView(ValueError):
        pass

    def reject():
        raise InsufficientView("partial depth")

    with MissionWorker() as worker:
        owner = Station()
        it = worker.compute(owner, reject)
        next(it)
        assert isinstance(worker._future.exception(timeout=2), InsufficientView)
        with pytest.raises(InsufficientView, match="partial depth"):
            it.send(feedback(20))
        it = worker.compute(owner, lambda: "new")
        next(it)
        worker._future.result(timeout=2)
        for step in range(2, 16):
            it.send(feedback(20*step))
        with pytest.raises(StopIteration) as final:
            it.send(feedback(320))
        assert final.value.value == "new"
        assert [m["state"] for m in worker.metrics] == ["rejected", "complete"]


def test_closing_during_calculation_prevents_late_result_and_is_idempotent():
    release = Event()
    started = Event()

    def blocked():
        started.set()
        release.wait(2)
        return "expired"

    worker = MissionWorker()
    it = worker.compute(Station(), blocked)
    try:
        next(it)
        assert started.wait(2)
        pending = worker._future
        worker.close()
        worker.close()
        assert not pending.done()
        with pytest.raises(ValueError, match="interrupted"):
            it.send(feedback(20))
        assert worker.metrics[0]["state"] == "aborted"
    finally:
        release.set()
    assert pending.result(timeout=2) == "expired"
    assert not worker.busy
    with pytest.raises(ValueError, match="unavailable"):
        next(worker.compute(Station(), lambda: True))


def test_non_validation_failure_cannot_skip_controlled_abort():
    with MissionWorker() as worker:
        it = worker.compute(Station(), lambda: 1/0)
        next(it)
        assert isinstance(worker._future.exception(timeout=2), ZeroDivisionError)
        with pytest.raises(ValueError, match="stationary job failed"):
            it.send(feedback(20))
        assert not worker.busy


def test_worker_launch_failure_aborts_without_leaving_a_pending_task(monkeypatch):
    def fail_start(thread):
        raise RuntimeError("cannot start thread")

    monkeypatch.setattr(mission_worker.Thread, "start", fail_start)
    with MissionWorker() as worker:
        with pytest.raises(ValueError, match="cannot start stationary job"):
            next(worker.compute(Station(), lambda: True))
        assert worker.metrics[-1]["state"] == "aborted" and not worker.busy
