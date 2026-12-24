"""Hardware-free delivery, placement and STS telemetry perturbation checks."""
from dataclasses import replace
import os
from types import SimpleNamespace

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL","egl")
pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import MotorFeedback
from so101_arm_bridge.wire import ProtocolError
from test_robot_runtime import library  # builds the same native C controller
from tools.lib.feedback_bus import registers
from tools.lib.realism import Realism
from tools.lib.realism_io import EffortBus, SensorDelivery
from tools.lib.sim_runtime import PROFILE, create_simulator
from tools.lib.upgrade_trials import prepare_upgrade


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    folder = tmp_path_factory.mktemp("realism_io")
    prepare_upgrade(load_profile(PROFILE),folder)
    return folder/"scene.xml"


class Source:
    def __init__(self,schedule):
        self.schedule = schedule
        self.enabled = {"rgbd":True,"lidar":True}
        self.closed = False

    def __call__(self,now):
        return {k:v for k,v in self.schedule.pop(now,{}).items() if self.enabled.get(k,True)}

    def set_enabled(self,name,enabled):
        self.enabled[name] = enabled

    def close(self):
        self.closed = True


def test_delay_is_measured_from_capture_and_outage_keeps_in_flight_samples():
    source = Source({20:{"rgbd":(20,b"a"),"lidar":(20,b"b")},120:{"rgbd":(120,b"c")}})
    delivery = SensorDelivery(source,Realism(rgbd_delay_ms=36,lidar_delay_ms=60))
    assert not delivery(20)
    delivery.set_enabled("rgbd",False)
    assert not delivery(55)
    assert delivery(56)=={"rgbd":(20,b"a")}
    assert not delivery(79)
    assert delivery(80)=={"lidar":(20,b"b")}
    assert not delivery(120) and not delivery(160)
    with pytest.raises(ValueError):
        delivery(159)
    delivery.close()
    assert source.closed and not any(delivery.waiting.values())


def test_jitter_can_overtake_and_old_capture_never_returns():
    # Seed 4 on camera stream 60 adds 36 and -71 ms. The capture at t=120
    # becomes available at t=149, before the first one due at t=156.
    profile = Realism(seed=4,rgbd_delay_ms=100,lidar_delay_ms=100,sensor_jitter_ms=100)
    source = Source({20:{"rgbd":(20,b"old")},120:{"rgbd":(120,b"new")}})
    delivery = SensorDelivery(source,profile)
    assert not delivery(20) and not delivery(120) and not delivery(148)
    assert delivery(149)=={"rgbd":(120,b"new")}
    assert not delivery(156) and not delivery(500)
    assert not delivery.waiting["rgbd"]


def test_poll_coalesces_same_channel_and_jitter_does_not_cross_streams():
    def arrivals(seed,disable):
        profile = Realism(seed=seed,rgbd_delay_ms=23,lidar_delay_ms=40,sensor_jitter_ms=15)
        source = Source({ms:{"rgbd":(ms,b"x"),"lidar":(ms,b"y")} for ms in range(0,300,50)})
        delivery = SensorDelivery(source,profile)
        delivery.set_enabled("rgbd",not disable)
        return [(ms,msg["lidar"][0]) for ms in range(310) if "lidar" in (msg:=delivery(ms))]

    timeline = arrivals(2,False)
    assert timeline==arrivals(2,True) and timeline!=arrivals(3,False)
    assert len(timeline)==6 and all(25<=arrival-stamp<=55 for arrival,stamp in timeline)
    source = Source({0:{"rgbd":(0,b"old")},10:{"rgbd":(10,b"new")}})
    delivery = SensorDelivery(source,Realism(rgbd_delay_ms=40))
    assert not delivery(0) and not delivery(10)
    assert delivery(60)=={"rgbd":(10,b"new")} and not delivery(60)


@pytest.mark.parametrize("name,stamp,payload",[
    ("unknown",20,b"x"),("rgbd",31,b"x"),("rgbd",True,b"x"),("rgbd",-1,b"x"),
    ("rgbd",20,b"x"),("rgbd",19,b"x"),("rgbd",30,None),
])
def test_invalid_captures_cannot_be_rehabilitated_by_queue_delay(name,stamp,payload):
    source = Source({20:{"rgbd":(20,b"valid")},30:{name:(stamp,payload)}})
    delivery = SensorDelivery(source,Realism(rgbd_delay_ms=100))
    assert not delivery(20)
    with pytest.raises(ProtocolError,match="invalid or reordered sensor frame"):
        delivery(30)


def test_prime_waits_on_disarmed_virtual_clock_once_and_has_a_deadline():
    lab = SimpleNamespace(armed=True,now=20)

    def advance(step):
        assert not lab.armed and step==20
        lab.now += step

    lab.advance = advance
    profile = Realism(rgbd_delay_ms=39,lidar_delay_ms=61)
    delivery = SensorDelivery(Source({20:{"rgbd":(20,b"rgb"),"lidar":(20,b"scan")}}),profile)
    with pytest.raises(ValueError):
        delivery.prime(lab)
    lab.armed = False
    delivery.prime(lab)
    assert lab.now==100
    assert delivery(lab.now)=={"rgbd":(20,b"rgb"),"lidar":(20,b"scan")}
    with pytest.raises(ValueError):
        delivery.prime(lab)
    missing = SensorDelivery(Source({100:{"rgbd":(100,b"rgb")}}),profile)
    with pytest.raises(RuntimeError,match="no initial sensor delivery"):
        missing.prime(lab)
    assert lab.now==180


def samples(profile,raw,count):
    bus = EffortBus(profile)
    bus.sampled = {0:raw}
    return [MotorFeedback(0,1,0,0,0,bus.raw(None,0,t)) for t in range(count)]


def test_effort_only_updates_two_signed_registers_repeatably():
    profile = Realism(seed=61,current_sigma_counts=3.,load_sigma_counts=8.)
    original = registers(2044,-314,-150,-32)
    series = samples(profile,original,2000)
    assert series[:5]==samples(profile,original,5)
    assert series[:5]!=samples(replace(profile,seed=99),original,5)
    current_only = samples(replace(profile,load_sigma_counts=0.),original,5)
    assert all(a.current==b.current and b.load==-150 for a,b in zip(series[:5],current_only))
    assert all(m.plausible() and m.raw[:4]==original[:4] and m.raw[6:13]==original[6:13] for m in series)
    loads = np.array([a.load for a in series])
    currents = np.array([a.current for a in series])
    assert loads.mean()==pytest.approx(-150,abs=.6) and loads.std()==pytest.approx(8.,rel=.07)
    assert currents.mean()==pytest.approx(-32,abs=.25) and currents.std()==pytest.approx(3.,rel=.07)
    assert samples(Realism(),original,1)[0].raw==original


def test_effort_clips_noisy_values_but_preserves_preexisting_faults():
    profile = Realism(seed=42,load_sigma_counts=500.,current_sigma_counts=500.)
    for sign in (-1,1):
        series = samples(profile,registers(2048,0,sign*999,sign*510),20)
        assert all(a.plausible() for a in series)
        assert any(a.load==sign*1000 for a in series) and any(a.current==sign*511 for a in series)
        bad = registers(2048,0,sign*1001,sign*512)
        assert all(not a.plausible() and a.raw==bad for a in samples(profile,bad,10))
    reserved = bytearray(registers(2048,0,10,0))
    reserved[5] |= 0x08
    assert samples(profile,bytes(reserved),1)[0].raw[4:6]==reserved[4:6]


def test_factory_places_entire_base_without_changing_logical_channels(library,scene):
    p = Realism(seed=44,base_xy_sigma_m=.006,base_yaw_sigma_rad=.01)
    rng = np.random.default_rng([44,1])
    expected = rng.normal(0.,[.006,.006,.01])
    def sample(profile):
        with create_simulator("mujoco",library=library,scene=scene,realism=profile) as robot:
            robot.initialize()
            obs = robot.arm()
            plant = robot._lab.plant
            return (np.array(plant.pose),plant.data.body("base").xpos.copy(),
                    plant.data.body("block").xpos.copy(),plant.data.geom("bench").xpos.copy(),
                    obs.measured,obs.features)

    ideal,actual = sample(Realism()),sample(p)
    np.testing.assert_allclose(actual[0]-ideal[0],expected,atol=1e-12)
    np.testing.assert_allclose(actual[1]-ideal[1],[*expected[:2],0.],atol=1e-12)
    for a,b in zip(ideal[2:],actual[2:]):
        np.testing.assert_array_equal(a,b)
    np.testing.assert_array_equal(actual[0],sample(p)[0])


def test_factory_delivers_custom_effort_through_native_firmware(library,scene):
    def sample(profile):
        with create_simulator("mujoco",library=library,scene=scene,realism=profile) as robot:
            robot.initialize()
            obs = robot.arm()
            return obs.measured,[(a.load,a.current,a.position,a.speed) for a in obs.motors]

    ideal,base = sample(Realism())
    p = Realism(seed=16,load_sigma_counts=20.,current_sigma_counts=15.)
    measured,raw = sample(p)
    assert measured==ideal and len(raw)==18 and raw!=base
    assert all(a[2:]==b[2:] for a,b in zip(raw,base))
    assert (measured,raw)==sample(p)


@pytest.mark.parametrize("channel",["rgbd","lidar"])
def test_delayed_capture_outage_stops_against_original_exposure_lease(library,scene,channel):
    p = Realism(rgbd_delay_ms=40,lidar_delay_ms=60)
    with create_simulator("mujoco",scene=scene,library=library,sensors=True,
                          required_sensors={channel:240},realism=p) as robot:
        lab = robot._lab
        assert robot.now_ms==80 and not lab.armed and not lab.plant.writes
        robot.initialize()
        obs = robot.arm()
        assert obs.now_ms==90 and obs.sensors[channel].captured_ms==20
        deadline = obs.ticket.sensor_deadline_ms
        assert deadline==260
        robot._source.set_enabled(channel,False)
        plan = robot.submit_action(obs.action("base_velocity",[[.02,0.,0.]]*20))
        assert len(plan)==6 and plan[-1].at==230
        for _ in range(20):
            if not robot.is_running():
                break
            robot.step()
        assert robot.reason=="sensor_deadline/"+channel
        assert robot.now_ms==250<deadline and not robot.remaining and not lab.read().queued
        for _ in range(50):
            robot.poll_stop()
            if robot.state=="STOPPED":
                break
        assert robot.state=="STOPPED"


def test_primed_but_stale_frame_does_not_arm(library,scene):
    p = Realism(rgbd_delay_ms=60,lidar_delay_ms=60)
    with create_simulator("mujoco",scene=scene,library=library,sensors=True,
                          required_sensors={"rgbd":60},realism=p) as robot:
        with pytest.raises(ProtocolError,match="required sensors unavailable"):
            robot.initialize()
        assert not robot._lab.armed and robot.state=="NEW"
