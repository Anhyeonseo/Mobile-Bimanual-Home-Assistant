"""Offline lift reference, legacy firmware transitions, and real simulated feedback."""
from __future__ import annotations

import ctypes
import json
from pathlib import Path
import subprocess

import pytest

from tools.lib.parity_lift import (
    COUNTS, M_PER_COUNT, START_RAW, START_UM, UM_PER_TURN,
    linear_velocity, position_word, speed_word,
)

ROOT = Path(__file__).resolve().parents[1]
FW = ROOT/"firmware/whole_body_sil"
LEGACY = ROOT/"firmware/stm32_actuator"
PROFILE = json.loads((ROOT/"config/home_assistant/firmware-profiles/wheel-raw400/mobile_profile.json")
                     .read_text())["board"]


@pytest.fixture(scope="module")
def parity_lib(tmp_path_factory):
    directory = tmp_path_factory.mktemp("lift-integration")
    # Give the linked probe its own dependency name. Otherwise the ELF loader
    # can reuse an already loaded standard SIL library despite the probe's rpath.
    subprocess.run(["cmake", "-S", FW, "-B", directory, "-DWB_PARITY=ON",
                    "-DCMAKE_BUILD_TYPE=Debug", "-DCMAKE_DEBUG_POSTFIX=_parity_lift"], check=True)
    subprocess.run(["cmake", "--build", directory, "--parallel", "2"], check=True)
    subprocess.run(["ctest", "--test-dir", directory, "--output-on-failure"], check=True)
    return directory/"libwhole_body_sil_parity_lift.so"


@pytest.fixture(scope="module")
def core(tmp_path_factory, parity_lib):
    """Inspect the linked controller, without adding a test API to production."""
    directory = tmp_path_factory.mktemp("lift-check")
    code = directory/"lift.c"
    code.write_text("""
#include "controller.h"
#include "actuator_core/wire_bytes.h"
#include <string.h>
static wb_controller b;
int init(void){memset(&b,0,sizeof b);return wb_lift_init(&b.lift);}
int held(void){return wb_lift_held(&b.lift);}
int height(void){return b.lift.core.height_um;}
int goal(void){return wb_lift_speed(&b.lift);}
int fault(void){return b.lift.core.fault;}
int flags(void){return b.lift.core.state;}
void stop(void){wb_lift_stop(&b.lift);}
void written(uint32_t now){wb_lift_written(&b.lift,now);}
int step(uint32_t now,int target){return wb_lift_step(&b.lift,target,true,now);}
int read_lift(uint32_t now,uint16_t pos,int velocity,int current,int goal,int torque){
    uint8_t raw[15]={0};
    b.now=now;
    if(torque>=0) wb_lift_drive(&b,(uint32_t)torque,goal);
    actuator_write_u16_le(raw,pos);
    actuator_write_u16_le(raw+2,velocity<0?0x8000-velocity:velocity);
    actuator_write_u16_le(raw+13,current<0?0x8000-current:current);
    raw[10]=velocity!=0;
    return wb_lift_sample(&b.lift,raw,now);
}
int setting(int i) {
    const actuator_lift_config_t *c=&b.lift.core.config;
    const int v[]={""" + ",".join("c->"+k for k in PROFILE["lift"]) + """};
    return v[i];
}
""")
    lib = directory/"lift_check.so"
    subprocess.run(["cc","-shared","-fPIC","-std=c11","-Wall","-Werror","-DWB_PARITY=1",
                    "-DACTUATOR_SIL_SEVEN_AXIS=1","-DACTUATOR_PROTOCOL_VERSION=3",
                    "-I",FW,"-I",LEGACY/"include",code,parity_lib,"-o",lib,
                    "-Wl,-rpath,"+str(parity_lib.parent)], check=True)
    dll = ctypes.CDLL(str(lib))
    dll.written.restype = dll.stop.restype = None
    return dll


def read(core, t, *, pos=START_RAW, speed=0, current=0, goal=0, torque=1):
    return core.read_lift(t, pos, speed, current, goal, torque)


@pytest.fixture
def ready(core):
    assert core.init()
    for t in range(15,116,20):
        assert read(core,t)
        assert core.held()==(t==115)
    assert core.height()==START_UM
    return core


def test_commissioned_profile_matches_actual_legacy_core(ready):
    assert {k:ready.setting(i) for i,k in enumerate(PROFILE["lift"])} == PROFILE["lift"]
    assert PROFILE["lift"]["um_per_turn"] == UM_PER_TURN
    assert PROFILE["output"]["velocity_direction"][-1] == -1
    assert PROFILE["feedback"]["axes"][-1]["velocity_direction"] == -1
    assert M_PER_COUNT == pytest.approx(.087287/4096)
    assert linear_velocity(-100) == pytest.approx(.0021310302734375)
    for raw in (-100, -21, 0, 21, 100):
        assert speed_word(linear_velocity(raw)) == raw


@pytest.mark.parametrize("kwargs", [dict(torque=-1), dict(torque=0), dict(speed=1), dict(goal=1),
                                     dict(current=321),dict(current=-321)])
def test_first_read_requires_independent_healthy_stationary_drive(core,kwargs):
    assert core.init()
    assert not read(core,15,**kwargs)
    assert core.fault() and not core.held() and not core.goal()


def test_lift_reference_has_no_powered_homing_and_requires_dwell(core):
    assert core.init()
    for t in range(15,115,20):
        assert read(core,t)
        assert core.step(t,220_000)
        assert not core.held() and not core.goal()
    assert read(core,115) and core.held()
    assert core.step(120,220_000) and core.goal()==-100 and not core.held()


def test_tolerance_approach_saturation_and_stream_updates(ready):
    c=ready
    for target in (200_000,201_000,202_000,198_000):
        assert c.step(120,target) and c.held() and not c.goal()
    for t,target,word in ((125,202_100,-21),(130,205_000,-50),(135,211_000,-100),
                          (140,209_000,-90),(145,191_000,90),(150,188_000,100)):
        assert c.step(t,target) and c.goal()==word and not c.held()
    assert c.step(155,198_500) and not c.goal() and not c.held()
    c.written(155)
    for t in range(175,275,20):
        assert read(c,t)
        assert c.step(t,190_000) and not c.held() and not c.goal()
    assert read(c,275) and c.held()
    assert c.step(280,190_000) and c.goal()==100


def _approach(c, direction, travel_um):
    """Cross the old 2 mm boundary, then stop just inside the new 1.8 mm one."""
    target = START_UM + direction * travel_um
    assert c.step(120, target)
    t = 115
    for count in range(1, travel_um * COUNTS // UM_PER_TURN):
        t += 20
        pos = (START_RAW - direction * count) % COUNTS
        assert read(c, t, pos=pos, speed=c.goal(), goal=c.goal())
        assert c.step(t, target)
        if not c.goal():
            assert 1_778 <= abs(target - c.height()) <= 1_800
            c.written(t)
            return t, pos, target
        assert direction * c.goal() < 0 and abs(target - c.height()) > 1_800
    pytest.fail("lift failed to stop inside the arrival band")


@pytest.mark.parametrize("direction", [1, -1])
@pytest.mark.parametrize("travel_um", [12_000, 132_000])
def test_one_count_at_hold_is_stable_but_cumulative_sag_latches(ready, direction, travel_um):
    c = ready
    t, pos, target = _approach(c, direction, travel_um)
    for i in range(1, 7):
        t += 20
        assert read(c, t, pos=pos)
        assert c.held() == (i == 6)
    # The 212 and 332 mm regressions used to fault on a single downward count.
    # Retain the measured speed byte, withholding proof until it has cleared.
    for i in range(30):
        t += 20
        offset = direction * (i % 2)
        speed = 50 * offset if i % 3 == 0 else 0
        assert read(c, t, pos=(pos + offset) % COUNTS, speed=speed)
        assert c.step(t, target) and not c.goal() and not c.fault()
        assert c.held() == (speed == 0)
    # A false zero speed must not let the drive walk its reference over time.
    for offset in range(1, 13):
        t += 20
        ok = read(c, t, pos=(pos + direction * offset) % COUNTS)
        if abs(target - c.height()) > 2_000:
            assert not ok and c.fault() == 1 and not c.held()
            assert not c.step(t, target) and not c.goal()
            return
        assert ok and c.held() and c.step(t, target) and not c.goal()
    pytest.fail("cumulative sag exceeded the absolute hold limit")


def test_drift_during_zero_speed_dwell_cannot_escape_the_outer_limit(ready):
    c = ready
    t, pos, _ = _approach(c, 1, 12_000)
    assert not c.held()
    assert not read(c, t + 20, pos=(pos + 12) % COUNTS, speed=50)
    assert c.fault() == 1 and not c.goal()


def test_stall_timeout_still_applies_in_the_inner_approach_band(ready):
    c = ready
    assert c.step(120, 203_000) and c.goal() == -30
    pos = (START_RAW - 54) % COUNTS
    assert read(c, 135, pos=pos, goal=c.goal())
    assert c.step(135, 203_000) and c.goal() == -18
    for t in range(155, 636, 20):
        assert read(c, t, pos=pos, goal=c.goal())
        assert c.step(t, 203_000) == (t < 635)
    assert c.fault() == 2 and not c.goal()


@pytest.mark.parametrize("direction", [1,-1])
def test_multiple_turns_and_encoder_wrap_are_unambiguous(ready,direction):
    c=ready
    assert c.step(120,START_UM+direction*180_000)
    for j in range(1,81):
        raw=(START_RAW-direction*j*100)%COUNTS
        assert read(c,115+j*20,pos=raw,speed=-direction*100,goal=-direction*100)
        assert c.height()==START_UM+direction*(j*100*UM_PER_TURN//COUNTS)
        assert position_word(c.height())==raw
    assert not c.held() and not c.fault()


def test_stop_requires_new_delivery_and_independent_drive_readback(ready):
    c=ready
    assert c.step(120,212_000) and c.goal()==-100
    c.stop()
    assert not c.held() and not c.goal()
    c.written(125)
    # Previous speed request can remain in the simulated motor after STOP.
    for t in range(135,255,20):
        assert read(c,t,goal=-100)
        assert c.step(t,220_000) and not c.goal() and not c.held()
    for t in range(255,356,20):
        assert read(c,t)
        assert c.held()==(t==355)
        assert c.step(t,220_000) and not c.goal()


def test_stop_requires_drive_evidence_newer_than_the_stop(ready):
    c=ready
    c.stop()
    c.written(120)
    assert not read(c,135,torque=-1)
    assert not c.held() and not c.goal()


def test_stop_acknowledgement_without_zero_packet_cannot_prove_hold(ready):
    c=ready
    c.stop()
    for t in range(135,276,20):
        assert read(c,t)
        assert not c.held()
    c.written(275)
    assert not c.held()


@pytest.mark.parametrize("kwargs", [dict(pos=START_RAW+257),dict(current=321),dict(current=-321),
                                     dict(torque=0),dict(goal=1)])
def test_hold_faults_latch_and_do_not_reissue_motion(ready,kwargs):
    c=ready
    assert not read(c,135,**kwargs)
    assert c.fault() and not c.goal() and not c.held()
    assert not c.step(140,230_000) and not c.goal()


def test_current_boundary_and_stale_feedback(ready):
    c=ready
    assert read(c,135,current=-320)
    assert c.step(384,210_000) and c.goal()==-100
    assert not c.step(385,210_000) and c.fault() and not c.goal()


def test_same_or_old_read_cannot_renew_drive_proof(ready):
    c=ready
    assert not read(c,115)
    assert not read(c,95)
    assert not c.step(365,210_000) and c.fault() and not c.goal()


def test_stale_drive_readback_does_not_hide_behind_fresh_encoder(ready):
    c=ready
    for t in range(135,365,20):
        assert read(c,t,torque=-1)
    assert not read(c,365,torque=-1) and c.fault() and not c.held()


@pytest.mark.parametrize("direction", [1,-1])
def test_fresh_but_stalled_or_opposite_encoder_does_not_hide_stall(ready,direction):
    c=ready
    target=START_UM+direction*2010
    assert c.step(120,target) and c.goal()==-direction*20
    for j,t in enumerate(range(135,620,20)):
        pos=START_RAW+direction*(j%2)
        assert read(c,t,pos=pos,goal=c.goal())
        assert c.step(t,target)
    assert c.step(619,target)
    assert not c.step(620,target) and c.fault()==2 and not c.goal()
    assert not c.step(625,target) and not c.held()


def test_delayed_encoder_progress_and_real_direction_reversal_reset_stall_timer(ready):
    c=ready
    assert c.step(120,212000)
    for t in range(135,1300,20):
        pos=START_RAW-(t>=555)
        assert read(c,t,pos=pos,goal=c.goal())
        assert c.step(t,212000 if t<995 else 188000)
    assert not c.fault() and c.goal()==100


def test_native_stalled_lift_latches_without_waiting_for_host_timeout(parity_lib):
    from so101_arm_bridge.wire import ProtocolError
    from tools.lib.sim_runtime import create_simulator
    with create_simulator("registers",library=parity_lib,controller="parity") as r:
        r.initialize()
        obs=r.arm()
        lab=r._lab
        lab.plant.stuck.add(17)
        start=r.now_ms
        with pytest.raises(ProtocolError):
            for i in range(50):
                if i%5==0:
                    rows=[[.2+.012*min(1.,(j+1)/20)] for j in range(i,i+5)]
                    r.submit_action(obs.action("lift",rows))
                obs=r.step()
        status=lab.read()
        assert status.state==r.state=="FAULT" and status.fault in ("TRACKING","FEEDBACK")
        assert 500<=r.now_ms-start<800
        assert not status.queued and not r.remaining
        lab.advance(40)
        assert not any(lab.plant.last_speeds) and not lab.controller.evidence()&1


def test_native_lift_wrap_arrival_and_hold_with_delayed_mujoco_servo(parity_lib,tmp_path):
    pytest.importorskip("mujoco")
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.sim_runtime import PROFILE as profile_path, Realism, create_simulator
    from tools.lib.upgrade_trials import prepare_upgrade

    prepare_upgrade(load_profile(profile_path),tmp_path)
    with create_simulator("mujoco",scene=tmp_path/"scene.xml",library=parity_lib,
                          realism=Realism.preset("stress",24),controller="parity") as r:
        r.initialize()
        obs=r.arm()
        lab=r._lab
        plant=lab.plant
        assert lab.controller.evidence()&1
        assert obs.measured[17]==.2 and obs.motors[17].position==START_RAW
        raw=[]
        first=held=arrived=None
        observed_lag=False
        for i in range(485):
            if i%5==0:
                # Simultaneous arm motion exercises inertial coupling to the lift.
                rows=[]
                for j in range(i,i+5):
                    t=min((j+1)/20,1.)
                    q=[.08*t,-.075*t,.12*t,-.09*t,.07*t,-.05*t,.025+.006*t]
                    rows.append([*q,-q[0],*q[1:5],-q[5],q[6],0.,0.,0.,.2+.012*t])
                r.submit_action(obs.action("whole_body",rows))
            obs=r.step()
            assert obs and r.state=="RUNNING"
            t=20*(i+1)
            raw.append(obs.motors[17].position)
            commanded=plant.last_speeds[3]
            assert -100<=commanded<=0
            if commanded and first is None:
                first=t
            if first and not commanded and arrived is None:
                arrived=t
            if first and lab.controller.evidence()&1 and held is None:
                held=t
            if plant.lift_drive_readback()[1]!=commanded:
                observed_lag=True
        assert observed_lag and min(raw)<5 and max(raw)>4090
        assert 0<first<500 and 8000<arrived<9500 and held>=arrived+100
        assert .210<=obs.measured[17]<=.212
        assert plant.data.joint("lift").qpos[0]==pytest.approx(obs.measured[17],abs=M_PER_COUNT)
        assert not obs.motors[17].speed and plant.lift_drive_readback()==(1,0)
        r.stop()
        assert not lab.controller.evidence()&1
        for _ in range(35):
            r.poll_stop()
            if r.state=="STOPPED":
                break
        assert r.state=="STOPPED" and lab.controller.evidence()&1
