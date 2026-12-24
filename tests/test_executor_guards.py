"""Adversarial Jetson policy lifecycle tests through the native C controller."""
from dataclasses import replace
from pathlib import Path
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.policy_executor import PolicyExecutor
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from tools.lib.feedback_bus import RegisterBus


ROOT = Path(__file__).resolve().parents[1]
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
GEOMETRY = ROOT/"config/home_assistant/s4_base.nominal.json"


@pytest.fixture(scope="session")
def guard_library(tmp_path_factory):
    build = tmp_path_factory.mktemp("executor_guard")
    subprocess.run(["cmake","-S",ROOT/"firmware/whole_body_sil","-B",build],check=True)
    subprocess.run(["cmake","--build",build,"--parallel","2"],check=True)
    return build/"libwhole_body_sil.so"


@pytest.fixture
def new_lab(guard_library):
    def make(boot=1):
        return WholeBodyLab(PROFILE,guard_library,GEOMETRY,boot=boot,
                            motor_bus=RegisterBus(),events=[])
    return make


@pytest.fixture
def active(new_lab):
    executor = PolicyExecutor(new_lab())
    executor.arm()
    return executor


def submit(executor, *, seq=1, count=6, rows=None, **changes):
    now = executor.lab.now
    options = dict(sequence=seq, dt_ms=20, observed_ms=now,valid_until_ms=now+300)
    actions = rows if rows is not None else [[.02,0.,0.]]*count
    return executor.submit("base_velocity",actions,**(options|changes))


def confirm(executor):
    for _ in range(6):
        executor.poll_stop()
    assert executor.stable_stop and executor.state=="STOPPED"


def test_cancel_discards_both_queues_and_cannot_restart(active):
    plan = submit(active)
    active.step()
    lab = active.lab
    assert active.remaining==len(plan)-1 and lab.read().queued==1
    active.stop("operator")
    assert not active.remaining and not active.stable_stop
    assert active.state=="STOPPING" and lab.read().queued==0
    active.stop("duplicate")
    with pytest.raises(ProtocolError):
        active.step()
    with pytest.raises(ProtocolError):
        submit(active,seq=2)
    confirm(active)
    assert not any(lab.plant.last_speeds) and lab.read().applied==0
    with pytest.raises(ProtocolError):
        active.arm()


def test_lost_stop_ack_needs_explicit_retry_and_keeps_fault_latched(active,new_lab,monkeypatch):
    submit(active)
    active.step()
    lab = active.lab
    send = lab.exchange
    def drop_response(wire):
        send(wire)
        return b""
    with monkeypatch.context() as patch:
        patch.setattr(lab,"exchange",drop_response)
        with pytest.raises(ProtocolError):
            active.stop()
    assert active.state=="FAULT" and not active.stable_stop
    assert lab.read().state=="STOP_LATCHED" and lab.read().queued==active.remaining==0
    with pytest.raises(ProtocolError):
        active.poll_stop()
    active.stop("retry")
    for _ in range(6):
        active.poll_stop()
    assert active.state=="FAULT" and active.stable_stop
    with pytest.raises(ProtocolError):
        active.recover(new_lab(2))


def test_replacement_preserves_acknowledged_prefix_and_discards_unsent_tail(active):
    first = submit(active)
    active.step()
    next_plan = submit(active,seq=2,rows=[[-.01,0.,0.]]*2)
    assert next_plan[0].at==first[0].at+20
    first_frame = active.step()
    assert first_frame.status.applied==first[0].at and active.applied==first[0].target
    replacement = active.step()
    assert replacement.status.applied==next_plan[0].at
    assert active.applied==next_plan[0].target
    assert active.step().status.applied==next_plan[1].at
    assert active.reason=="plan_complete" and active.lab.read().queued==0
    assert [e["sequence"] for e in active.events if e["event"]=="send"] == [1,2,2]


@pytest.mark.parametrize("invalid", [
    dict(seq=1), dict(observed_ms=0), dict(observed_ms=10_000),
    dict(valid_until_ms=80), dict(rows=[[0,0,0],[float("nan"),0,0]]),
    dict(rows=[[0,0,0],[.4,0,0]],dt_ms=10), dict(rows=[[.4,0,0]],dt_ms=5),
    dict(rows=[[.001,0.,0.]]*30+[[.5,0.,0.]]),
    dict(boot=999), dict(boot=True),
])
def test_rejection_is_atomic_and_cannot_extend_old_expiry(active,invalid):
    old = submit(active,valid_until_ms=100)
    assert len(old)==2 and old[-1].at==80
    active.step()
    before = (active.last_sequence,active.remaining,active.lab.read().queued)
    with pytest.raises(ValueError):
        submit(active,**({"seq":2}|invalid))
    assert (active.last_sequence,active.remaining,active.lab.read().queued)==before
    active.step()
    assert active.step().status.applied==80
    assert active.state=="STOPPING" and active.reason=="plan_complete"
    with pytest.raises(ProtocolError):
        submit(active,seq=3)


def test_validity_excludes_equal_deadline_and_enforces_observation_age(active):
    with pytest.raises(ValueError):
        submit(active,valid_until_ms=active.lab.now+40)
    plan = submit(active,count=80,valid_until_ms=10_000)
    assert plan[-1].at==active.lab.now+480
    assert all(p.at<active.lab.now+500 for p in plan)


@pytest.mark.parametrize("missing", ["empty","missed_cycle","register","guard"])
def test_failures_latch_cancel_and_stay_unrecoverable(active,new_lab,missing):
    if missing!="empty":
        submit(active)
    if missing=="missed_cycle":
        active.lab.advance(5)
    if missing=="register":
        active.lab.motor_bus.inject[0,1]="drop"
    if missing=="guard":
        def failed_guard(_):
            raise ProtocolError("observation consumer failed")
        active.guard = failed_guard
    with pytest.raises(ProtocolError):
        active.step()
    assert active.state=="FAULT" and active.remaining==active.lab.read().queued==0
    for _ in range(6):
        active.poll_stop()
    assert active.state=="FAULT" and not any(active.lab.plant.last_speeds)
    with pytest.raises(ProtocolError):
        active.recover(new_lab(2))


def corrupt(executor, kind):
    """Disturb the transport handoff after generating a genuine native snapshot."""
    lab = executor.lab
    def observe_at(end):
        lab.advance(end-lab.now)
        snap = lab.snapshot()
        if kind=="duplicate":
            return replace(snap,sweep=executor.latest.sweep)
        if kind=="partial":
            return replace(snap,mask=snap.mask^1)
        if kind=="stale_register":
            return replace(snap,axes=(replace(snap.axes[0],age_us=40001),*snap.axes[1:]))
        fields = {"stale_state":dict(age=100),"foreign":dict(boot=lab.boot+1),
                  "clock":dict(now=0),"contradictory_fault":dict(fault="FEEDBACK")}
        return replace(snap,status=replace(snap.status,**fields[kind]))
    lab.observe_at = observe_at


@pytest.mark.parametrize("stage", ["running","stopping"])
@pytest.mark.parametrize("kind", ["duplicate","partial","stale_register","stale_state","foreign",
                                  "clock","contradictory_fault"])
def test_invalid_feedback_cannot_drive_or_confirm_rest(active,stage,kind):
    if stage=="running":
        submit(active)
    else:
        active.stop()
        confirm(active)
    corrupt(active,kind)
    with pytest.raises(ProtocolError):
        (active.step if stage=="running" else active.poll_stop)()
    assert active.state=="FAULT" and not active.stable_stop
    assert active.lab.read().queued==0


def test_revocation_requires_another_stationary_window(active,new_lab):
    active.stop()
    confirm(active)
    active.lab.motor_bus.inject[0,7]=(10,1)
    active.poll_stop()
    assert not active.stable_stop and active.state!="STOPPED"
    with pytest.raises(ProtocolError):
        active.recover(new_lab(2))
    confirm(active)


def test_handover_requires_live_confirmation_even_within_one_period(active,new_lab):
    active.stop()
    confirm(active)
    active.lab.motor_bus.inject[0,7]=(10,1)
    active.lab.advance(5)
    assert not active.lab.read().stop_confirmed
    with pytest.raises(ProtocolError):
        active.recover(new_lab(2))


@pytest.mark.parametrize("elapsed",[5,20,25])
def test_handover_only_with_current_observed_sweep(active,new_lab,elapsed):
    active.stop()
    confirm(active)
    active.lab.advance(elapsed)
    assert active.lab.read().stop_confirmed
    if elapsed<20:
        assert active.recover(new_lab(2)).state=="IDLE"
    else:
        with pytest.raises(ProtocolError):
            active.recover(new_lab(2))


@pytest.mark.parametrize("error", ["same_boot","armed","fault","moving","different_profile"])
def test_handover_rejects_incompatible_successor(active,new_lab,error):
    active.stop()
    confirm(active)
    fresh = new_lab(1 if error=="same_boot" else 2)
    if error=="armed":
        fresh.arm()
    if error=="fault":
        fresh.motor_bus.inject[0,2]="drop"
        fresh.advance(20)
    if error=="moving":
        fresh.motor_bus.inject[0,10]=(10,1)
        fresh.advance(20)
    if error=="different_profile":
        fresh.profile = replace(PROFILE,crc32=PROFILE.crc32^1)
    with pytest.raises(ProtocolError):
        active.recover(fresh)
    assert active.state!="RETIRED"


def test_explicit_recovery_does_not_carry_old_actions_or_accept_delayed_results(active,new_lab):
    submit(active,seq=300)
    active.step()
    active.stop()
    confirm(active)
    successor = active.recover(new_lab(2))
    assert active.state=="RETIRED"
    assert successor.state=="IDLE" and successor.remaining==0
    assert successor.lab.read().state=="READY" and successor.lab.plant.writes==0
    with pytest.raises(ProtocolError):
        active.poll_stop()
    with pytest.raises(ProtocolError):
        active.arm()
    with pytest.raises(ProtocolError):
        submit(active,seq=301)
    successor.arm()
    # Both devices can legitimately report timestamp 20. Time or sequence
    # on its own cannot identify a delayed producer result from the old boot.
    for extra in ({},{"boot":1}):
        with pytest.raises(ValueError):
            submit(successor,seq=301,observed_ms=20,**extra)
    submit(successor,boot=2)
    successor.step()
    assert successor.lab.read().queued==1
    successor.stop()


def test_guarded_session_requires_new_guard_on_explicit_recovery(new_lab):
    old = PolicyExecutor(new_lab(),guard=lambda _:None)
    old.arm()
    old.stop()
    confirm(old)
    fresh = new_lab(2)
    with pytest.raises(ProtocolError):
        old.recover(fresh)
    successor = old.recover(fresh,guard=lambda _:None)
    assert successor.guard is not old.guard


class HistoryGuard:
    """An empty history can be falsey while its callable remains active."""
    def __init__(self):
        self.history = []

    def __len__(self):
        return len(self.history)

    def __call__(self,snapshot):
        self.history.append(snapshot.sweep)
        return "stop now"


def test_empty_history_guard_can_cancel_first_scheduled_point(new_lab):
    guard = HistoryGuard()
    runner = PolicyExecutor(new_lab(),guard=guard)
    runner.arm()
    submit(runner)
    snap = runner.step()
    assert guard.history==[snap.sweep]
    assert runner.state=="STOPPING" and runner.reason=="stop now"
    assert runner.remaining==runner.lab.read().queued==0
    confirm(runner)
    assert runner.lab.read().applied==0


def test_rebinding_same_method_cannot_reuse_old_guard_state(new_lab):
    guard = HistoryGuard()
    runner = PolicyExecutor(new_lab(),guard=guard.__call__)
    runner.arm()
    submit(runner)
    runner.step()
    confirm(runner)
    fresh = new_lab(2)
    with pytest.raises(ProtocolError):
        runner.recover(fresh,guard=guard.__call__)
    successor = runner.recover(fresh,guard=HistoryGuard().__call__)
    assert successor.state=="IDLE" and not successor.guard.__self__.history


def test_handover_cannot_cycle_back_to_first_boot_or_observer(new_lab):
    one, two = HistoryGuard(), HistoryGuard()
    first = PolicyExecutor(new_lab(1),guard=one)
    first.arm()
    submit(first,seq=11,boot=1)
    first.step()
    confirm(first)
    second = first.recover(new_lab(2),guard=two)
    second.arm()
    second.stop()
    confirm(second)
    with pytest.raises(ProtocolError):
        second.recover(new_lab(1),guard=HistoryGuard())
    with pytest.raises(ProtocolError):
        second.recover(new_lab(3),guard=one.__call__)
    third = second.recover(new_lab(3),guard=HistoryGuard())
    third.arm()
    with pytest.raises(ValueError):
        submit(third,seq=11,boot=1)
    submit(third,seq=11,boot=3)
