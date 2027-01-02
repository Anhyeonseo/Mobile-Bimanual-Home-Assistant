"""Policy timebase, applied action history and nonzero transfer latency."""
from pathlib import Path
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.policy_executor import PolicyExecutor
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from tools.lib.executor_timing import DelayedLab
from tools.lib.feedback_bus import RegisterBus

ROOT = Path(__file__).resolve().parents[1]
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
GEOMETRY = ROOT/"config/home_assistant/s4_base.nominal.json"


@pytest.fixture(scope="session")
def library(tmp_path_factory):
    build = tmp_path_factory.mktemp("executor_c")
    subprocess.run(["cmake","-S",ROOT/"firmware/whole_body_sil","-B",build],check=True)
    subprocess.run(["cmake","--build",build,"--parallel","2"],check=True)
    return build/"libwhole_body_sil.so"


@pytest.fixture
def start(library):
    def make(port=WholeBodyLab):
        executor = PolicyExecutor(port(PROFILE,library,GEOMETRY,motor_bus=RegisterBus()))
        executor.arm()
        return executor
    return make


def propose(ex, kind, rows, dt=20, ttl=499, seq=1):
    return ex.submit(kind,rows,dt_ms=dt,sequence=seq,observed_ms=ex.lab.now,
                     valid_until_ms=ex.lab.now+ttl)


@pytest.mark.parametrize("port",[WholeBodyLab,DelayedLab])
def test_history_is_last_reported_application_not_future_target(start,port):
    ex = start(port)
    initial = ex.anchor
    rows = [[i*.006,0.,0.] for i in range(1,6)]
    plan = propose(ex,"base_velocity",rows)
    by_time = {0:initial,**{p.at:p.target for p in plan}}
    seen = []
    while ex.state in ("RUNNING","DRAINING"):
        s = ex.step()
        assert len(ex.observation)==49
        assert tuple(ex.observation[-18:])==by_time[s.status.applied]
        if s.status.applied:
            seen.append(s.status.applied)
        if len(seen)==0:
            assert ex.applied!=ex.anchor
    assert seen==[p.at for p in plan]
    assert ex.reason=="plan_complete" and ex.state=="STOPPING" and not ex.stable_stop
    if port is DelayedLab:
        assert {d["transmit_us"] for d in ex.lab.delays}=={0,400,950,3200}
        assert s.transit_ms==10
    for _ in range(8):
        ex.poll_stop()
    assert ex.state=="STOPPED" and ex.stable_stop


@pytest.mark.parametrize("dt", [1,5,10,20,25,33,40,100,200])
def test_fractional_last_interval_does_not_invent_displacement(start,dt):
    ex = start()
    action = [0.]*18
    action[0],action[14],action[17] = .25,.02,.01
    initial = ex.anchor
    plan = propose(ex,"velocity",[action]*2,dt)
    assert len(plan)==(2*dt+19)//20
    assert all(not p.corrections for p in plan)
    for j,p in enumerate(plan):
        t = min((j+1)*20,2*dt)/1000
        assert p.target[0]==pytest.approx(initial[0]+.25*t)
        assert p.target[17]==pytest.approx(initial[17]+.01*t)
    assert sum(p.target[14]*.020 for p in plan)==pytest.approx(.02*2*dt/1000)


def test_resample_weights_two_different_body_twists(start):
    ex = start()
    plan = propose(ex,"base_velocity",[[.02,0.,0.],[-.01,0.,0.]],33)
    assert [p.target[14] for p in plan]==pytest.approx([.02,.0095,-.01,-.003])


def test_replacement_delta_anchors_on_pending_corrected_setpoint(start):
    ex = start(DelayedLab)
    q = list(ex.anchor)
    q[0] += .06
    first = propose(ex,"whole_body",[q,q,q])
    ex.step()
    delta = [.005]+[0.]*17
    second = propose(ex,"joint_delta",[delta],seq=2)
    assert first[0].corrections==("rate",)
    assert second[0].target[0]==pytest.approx(first[0].target[0]+.005)
    assert ex.applied!=first[0].target and ex.remaining==1
    assert ex.events[-1]["replaced"]==2
    while ex.state in ("RUNNING","DRAINING"):
        ex.step()
    assert ex.applied==second[0].target


@pytest.mark.parametrize("ttl, count", [(40,0),(41,0),(60,0),(61,1),(80,1),(81,2),(500,22)])
def test_delayed_final_receipt_precedes_expiry_without_extending_deadline(start,ttl,count):
    ex = start(DelayedLab)
    begin = ex.lab.now
    rows = [[.01,0.,0.]]*128
    if not count:
        with pytest.raises(ValueError):
            propose(ex,"base_velocity",rows,ttl=ttl)
        assert ex.remaining==0 and ex.state=="ARMED"
        return
    plan = propose(ex,"base_velocity",rows,ttl=ttl)
    assert len(plan)==count
    while ex.state in ("RUNNING","DRAINING"):
        ex.step()
    assert ex.lab.now==plan[-1].at+20 < begin+ttl
    assert ex.lab.read().fault=="OK" and ex.reason=="plan_complete"


@pytest.mark.parametrize("count,dt", [(0,20),(129,20),(1,0),(1,1.5),(1,201),(1,True)])
def test_horizon_and_time_contract(start,count,dt):
    ex = start()
    with pytest.raises(ValueError):
        propose(ex,"gripper",[[.02,.025]]*count,dt)
    assert ex.state=="ARMED" and not ex.remaining


def test_skipped_source_impulse_cannot_average_to_a_safe_endpoint(start):
    ex = start()
    p = list(ex.anchor)
    p[0] += .13
    with pytest.raises(ValueError,match="discontinuous"):
        propose(ex,"whole_body",[p,ex.anchor],10)
    assert not ex.remaining


@pytest.mark.parametrize("mode",["late_reply","drop_reply"])
@pytest.mark.parametrize("phase",range(4))
def test_failed_delivery_cancels_both_queues_and_faults(start,mode,phase):
    ex = start(DelayedLab)
    propose(ex,"base_velocity",[[.03,0.,0.]]*6)
    for _ in range(phase):
        ex.step()
    setattr(ex.lab,mode,True)
    with pytest.raises(ProtocolError):
        ex.step()
    assert ex.state=="FAULT" and not ex.remaining and ex.lab.read().queued==0
    setattr(ex.lab,mode,False)
    for _ in range(8):
        ex.poll_stop()
    assert ex.state=="FAULT" and ex.stable_stop and not any(ex.lab.plant.last_speeds)


def test_no_phantom_motion_while_waiting_for_stop(start):
    ex = start()
    ex.stop()
    for _ in range(10):
        ex.lab.motor_bus.inject[0,7]=(10,1)
        ex.poll_stop()
    assert ex.state=="UNCONFIRMED" and not ex.stable_stop
    for _ in range(7):
        ex.poll_stop()
    assert ex.state=="STOPPED" and ex.stable_stop


@pytest.mark.parametrize("bus",[0,1])
def test_carry_guard_reads_only_the_selected_arm_and_starts_fresh(start,bus):
    from so101_arm_bridge.policy_executor import CarryGuard
    ex = start()
    ex.guard = CarryGuard(bus=bus)
    propose(ex,"gripper",[[.024,.026]]*5)
    s = ex.step()
    assert ex.guard.last_frame==s.grasp(bus)
    assert ex.guard.observer.state=="unknown" and ex.state=="RUNNING"
    assert CarryGuard(bus=bus).last_frame is None
    with pytest.raises(ValueError):
        CarryGuard(bus=True)


def test_invalidated_grasp_observer_cannot_silently_keep_running(start):
    from so101_arm_bridge.policy_executor import CarryGuard
    ex = start()
    ex.guard = CarryGuard()
    propose(ex,"gripper",[[.024,.026]]*5)
    ex.step()
    ex.guard.observer.failed = True
    with pytest.raises(ProtocolError,match="monitor invalidated"):
        ex.step()
    assert ex.state=="FAULT" and ex.remaining==ex.lab.read().queued==0
