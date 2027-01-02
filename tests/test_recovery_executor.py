"""Native controller and real recovery guard, with scripted STS current words."""
from pathlib import Path
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.policy_executor import PolicyExecutor, RecoveryGuard
from so101_arm_bridge.recovery_policy import BenchZone, Decision, RuleRecovery
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from tools.lib.executor_timing import DelayedLab
from tools.lib.feedback_bus import RegisterBus, signed


ROOT = Path(__file__).resolve().parents[1]
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
GEOMETRY = ROOT/"config/home_assistant/s4_base.nominal.json"


class LoadBus(RegisterBus):
    """Keep the plant's real register positions, change only simulated effort."""
    loaded = False
    residual = False

    def raw(self, plant, i, now):
        raw = super().raw(plant,i,now)
        current = {1:-30,6:-4}.get(i,0) if self.loaded else 0
        if self.residual and i==1:
            current = 16
        return raw[:13]+signed(current,15).to_bytes(2,"little")


@pytest.fixture(scope="session")
def library(tmp_path_factory):
    build = tmp_path_factory.mktemp("recovery_c")
    subprocess.run(["cmake","-S",ROOT/"firmware/whole_body_sil","-B",build],check=True)
    subprocess.run(["cmake","--build",build,"--parallel","2"],check=True)
    return build/"libwhole_body_sil.so"


def submit(ex,rows,sequence=None):
    now = ex.lab.now
    return ex.submit("whole_body",rows,dt_ms=20,observed_ms=now,valid_until_ms=now+500,
                     sequence=ex.last_sequence+1 if sequence is None else sequence)


def drive(ex,rows):
    assert len(submit(ex,rows))==len(rows)
    for _ in rows:
        ex.step()
        assert ex.state=="RUNNING"


def change(q,axis,delta):
    result = list(q)
    result[axis] += delta
    return tuple(result)


@pytest.fixture(params=[WholeBodyLab,DelayedLab],ids=["direct","delayed"])
def make(request,library):
    def prepare(zone=BenchZone(True,True)):
        lab = request.param(PROFILE,library,GEOMETRY,motor_bus=LoadBus())
        ex = PolicyExecutor(lab,guard=RecoveryGuard(zone))
        ex.arm()
        start = ex.anchor
        goal = list(start)
        goal[6],goal[13],goal[17] = .018,.044,.205
        drive(ex,[start]*14)
        drive(ex,[tuple(a+(b-a)*j/16 for a,b in zip(start,goal,strict=True))
                  for j in range(1,17)])
        drive(ex,[goal]*15)
        assert ex.guard.observer.closed_at is not None
        lab.motor_bus.loaded = True
        for _ in range(4):
            drive(ex,[goal]*18)
        assert ex.guard.observer.state=="held"
        return ex
    return prepare


def trigger(ex,first=None,second=None,tail=6):
    """Two consecutive low-effort observations trigger the real guard."""
    ex.lab.motor_bus.loaded = False
    ex.lab.motor_bus.residual = True
    plan = submit(ex,[first or ex.anchor,second or ex.anchor]+[change(ex.anchor,17,-.001)]*tail)
    ex.step()
    assert ex.state=="RUNNING"
    ex.step()
    assert ex.guard.observer.state=="alert"
    return plan


def until_stopped(ex):
    for _ in range(RuleRecovery.BUDGET_MS//20+2):
        if ex.state!="RECOVERING":
            break
        assert ex.remaining==1
        if ex.recovery_phase=="OPEN":
            ex.lab.motor_bus.residual = False
        ex.step()
    assert ex.state=="STOPPING" and not ex.stable_stop
    assert ex.lab.read().queued==ex.remaining==0
    for _ in range(12):
        ex.poll_stop()
        assert not any(ex.lab.plant.last_speeds)
    assert ex.state=="STOPPED" and ex.stable_stop


def assert_no_restart(ex):
    with pytest.raises(ProtocolError):
        ex.arm()
    with pytest.raises(ProtocolError):
        ex.step()
    with pytest.raises(ProtocolError):
        submit(ex,[ex.anchor],sequence=999999)
    assert not ex.remaining and not ex.lab.read().queued


def test_alert_preserves_only_acknowledged_prefix_and_rejects_late_producer(make):
    ex = make()
    first,second = change(ex.anchor,0,.002),change(ex.anchor,0,.005)
    plan = trigger(ex,first,second)
    now = ex.lab.now
    assert ex.state=="RECOVERING" and ex.recovery_phase=="HOLD"
    assert ex.anchor==second and ex.applied!=second
    assert ex.latest.status.queued==(2 if isinstance(ex.lab,DelayedLab) else 1)
    assert ex.lab.read().queued==1 and plan[1].at==now+20
    takeover, = [e for e in ex.events if e["event"]=="takeover"]
    assert takeover["discarded"]==6 and takeover["committed"]==plan[1].at
    before = ex.last_sequence
    with pytest.raises(ProtocolError):
        submit(ex,[change(second,17,-.001)],sequence=999999)
    assert ex.last_sequence==before and ex.remaining==1
    ex.step()
    assert ex.lab.read().applied==plan[1].at
    until_stopped(ex)
    assert ex.reason=="open_unloaded_verify_clearance"
    sends = [e for e in ex.events if e["event"]=="send" and e["ms"]>=now]
    assert sends[0]["target"]==second and sends[0]["at"]==now+40
    assert all(e["kind"]=="recovery" and e["target"][17]==second[17] for e in sends)
    assert sends[-1]["target"][6]==pytest.approx(.044)
    decisions = [e for e in ex.events if e["event"]=="recovery"]
    assert list(dict.fromkeys(e["phase"] for e in decisions))==["HOLD","OPEN","CHECK","STOP"]
    assert all(b["sample_ms"]-a["sample_ms"]==20 for a,b in zip(decisions,decisions[1:]))
    assert all(0<=e["ms"]-e["sample_ms"]<=40 for e in decisions)
    assert_no_restart(ex)


@pytest.mark.parametrize("axis,delta",[(17,-.001),(14,.01),(6,.0005),(1,.002),(0,.012)])
def test_imminent_descent_drive_opening_or_wrong_pose_forces_stop(make,axis,delta):
    ex = make()
    plan = trigger(ex,second=change(ex.anchor,axis,delta))
    assert ex.reason=="unsafe_recovery_prefix" and ex.recovery_phase is None
    until_stopped(ex)
    assert ex.lab.read().applied < plan[1].at
    assert not any(e["event"]=="takeover" for e in ex.events)


def test_unsafe_predecessor_blocks_even_when_next_target_is_back_in_range(make):
    ex = make()
    # On the delayed link the unsafe first target has become due between
    # serialization and receipt. A check on the final anchor alone misses it.
    trigger(ex,first=change(ex.anchor,14,.01))
    assert ex.reason=="unsafe_recovery_prefix"
    until_stopped(ex)


def test_no_release_permission_requires_stop_without_opening(make):
    ex = make(BenchZone())
    q = ex.anchor
    trigger(ex)
    until_stopped(ex)
    assert ex.reason=="verify_support"
    assert all(e["target"]==q for e in ex.events if e.get("kind")=="recovery")
    assert_no_restart(ex)


@pytest.mark.parametrize("transfer", [True,False])
def test_task_setdown_requires_observed_transfer_before_opening(make,transfer):
    ex = make()
    ex.guard.request_setdown()
    submit(ex,[ex.anchor]*4)
    ex.step()
    assert ex.state=="RECOVERING"
    for _ in range(80):
        if ex.recovery_phase=="SUPPORT":
            break
        ex.step()
        assert ex.anchor[6]==pytest.approx(.018)
    assert ex.recovery_phase=="SUPPORT"
    ex.lab.motor_bus.loaded = not transfer
    until_stopped(ex)
    assert ex.reason==("open_unloaded_verify_clearance" if transfer else "support_unverified")
    assert ex.anchor[6]==pytest.approx(.044 if transfer else .018)
    assert ex.anchor[17]==pytest.approx(.2)
    assert_no_restart(ex)


def test_setdown_requires_known_descent_path(make):
    ex = make(BenchZone(allow_release=True))
    q = ex.anchor
    ex.guard.request_setdown()
    submit(ex,[q]*4)
    ex.step()
    until_stopped(ex)
    assert ex.reason=="no_setdown_path" and ex.anchor==q


def test_explicit_stop_while_recovery_owns_the_queue(make):
    ex = make()
    trigger(ex)
    for _ in range(38):
        ex.step()
    assert ex.recovery_phase=="OPEN" and ex.lab.read().queued==1
    ex.stop("operator")
    assert not ex.remaining and ex.reason=="operator"
    until_stopped(ex)
    assert_no_restart(ex)


@pytest.mark.parametrize("fault",["lost_ack","motor","gap"])
def test_failure_during_recovery_latches_and_clears_commands(make,monkeypatch,fault):
    ex = make()
    trigger(ex)
    assert ex.state=="RECOVERING"
    accepted = []
    if fault=="lost_ack":
        batch = ex.lab.batch
        def accept_then_lose(*args):
            ack = batch(*args).checked()
            accepted.append(ack.queued)
            raise ProtocolError("lost batch ACK")
        monkeypatch.setattr(ex.lab,"batch",accept_then_lose)
    elif fault=="motor":
        ex.lab.motor_bus.inject[0,6]="drop"
    else:
        ex.lab.advance(5)
    with pytest.raises(ProtocolError):
        ex.step()
    if fault=="lost_ack":
        assert accepted==[2]
    assert ex.state=="FAULT" and ex.lab.read().state in ("STOP_LATCHED","FAULT")
    for _ in range(8):
        ex.poll_stop()
        assert not any(ex.lab.plant.last_speeds)
    assert ex.state=="FAULT"
    assert_no_restart(ex)


@pytest.mark.parametrize("axis,delta",[(0,.001),(6,-.0001),(17,.0001),(6,.005)])
def test_recovery_cannot_change_other_axes_close_raise_or_clip(make,monkeypatch,axis,delta):
    ex = make()
    trigger(ex)
    bad = change(ex.anchor,axis,delta)
    monkeypatch.setattr(RuleRecovery,"update",lambda *args:Decision("OPEN",bad))
    with pytest.raises(ProtocolError):
        ex.step()
    assert ex.state=="FAULT"
    assert_no_restart(ex)


@pytest.mark.parametrize("zone,phase,axis,delta",[
    (BenchZone(),"OPEN",6,.0003),
    (BenchZone(allow_release=True),"LOWER",17,-.0005),
    (BenchZone(True,True),"HOLD",6,.0003),
    (BenchZone(True,True),"OPEN",17,-.0005),
    (BenchZone(True,True),"OPEN",6,.001),
    (BenchZone(True,True),"LOWER",17,-.001),
])
def test_independent_zone_phase_and_rate_checks(make,monkeypatch,zone,phase,axis,delta):
    ex = make(zone)
    trigger(ex)
    target = change(ex.anchor,axis,delta)
    monkeypatch.setattr(RuleRecovery,"update",lambda *args:Decision(phase,target))
    with pytest.raises(ProtocolError,match="invalid recovery endpoint"):
        ex.step()
    assert ex.state=="FAULT"
    assert_no_restart(ex)


def test_guard_cannot_expand_zone_after_arming(make):
    ex = make(BenchZone())
    ex.guard.zone = BenchZone(True,True)
    trigger(ex)
    assert ex.reason=="unsafe_recovery_prefix" and ex.recovery_phase is None
    until_stopped(ex)


@pytest.mark.parametrize("limit", ["below_bench","past_open"])
def test_small_recovery_step_still_cannot_cross_absolute_limit(make,monkeypatch,limit):
    ex = make()
    if limit=="past_open":
        trigger(ex)
        phase,axis,endpoint,delta = "OPEN",6,.044,.0002
    else:
        ex.guard.request_setdown()
        submit(ex,[ex.anchor]*3)
        ex.step()
        phase,axis,endpoint,delta = "LOWER",17,.200,-.0002
    # Inject only once the actual recovery has reached the permitted endpoint.
    for _ in range(160):
        if ex.anchor[axis]==endpoint:
            break
        ex.step()
    assert ex.anchor[axis]==endpoint and ex.state=="RECOVERING"
    def beyond_end(self,frame,measured,anchor,now):
        return Decision(phase,change(anchor,axis,delta))
    monkeypatch.setattr(RuleRecovery,"update",beyond_end)
    with pytest.raises(ProtocolError,match="invalid recovery endpoint"):
        ex.step()
    assert ex.state=="FAULT"
    assert_no_restart(ex)
