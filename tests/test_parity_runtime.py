"""System contracts for the commissioned-behaviour simulation variant."""
from pathlib import Path
import subprocess

import pytest

from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.wire import ProtocolError
from tools.lib.parity_trials import fault_trials
from tools.lib.sim_runtime import create_simulator
from tools.lib.system_trials import confirm_stop, stream


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    root = Path(__file__).resolve().parents[1]
    folder = tmp_path_factory.mktemp("parity-controller")
    subprocess.run(["cmake","-S",root/"firmware/whole_body_sil","-B",folder,"-DWB_PARITY=ON"],check=True)
    subprocess.run(["cmake","--build",folder,"--parallel","2"],check=True)
    return folder/"libwhole_body_sil.so"


def make(binary,**kwargs):
    return create_simulator(controller="parity",library=binary,**kwargs)


def test_reject_parity_binary_for_standard_plant(binary):
    with pytest.raises(ProtocolError,match="must match"):
        create_simulator(library=binary)


def test_all_formats_unchanged(binary):
    result,trace,_ = stream("registers",library=binary,controller="parity")
    assert len(result["formats"])==12 and result["applied"]==120
    assert result["moving_channels"]==18 and result["state"]=="STOPPED"
    assert all(len(row["measured"])==18 for row in trace)


def test_latched_failure_attribution(binary):
    f = fault_trials(library=binary)
    assert len(f)==12
    assert f["stuck_arm"]["reason"]=="TRACKING" and f["stuck_lift"]["first_failure"]["lift_fault"]
    for case in ("power","wrong_mode","torque"):
        assert f[case]["first_failure"]["source"]=="configuration"
    for case in ("left","right","drive"):
        assert f[case]["first_failure"]["source"]=="delivery"
    for case,bus,mid in (("elbow_11",1,11),("arm_load",0,11),("jaw_current",1,6),
                         ("wheel_current",0,8),("stuck_arm",0,11)):
        record = f[case]["first_failure"]
        assert (record["bus"],record["motor_id"])==(bus,mid)
    assert f["arm_load"]["elapsed_ms"]>=100 and f["jaw_current"]["elapsed_ms"]>=100


def test_load_spikes_do_not_accumulate_across_axes_or_time(binary):
    with make(binary) as robot:
        robot.initialize()
        obs = robot.arm()
        bus = robot._lab.motor_bus
        def source(plant,i,now):
            raw = bytearray(bus.raw(plant,i,now))
            if i in (3,10) and (now//20)%2==i%2:
                raw[13:15] = (0x8000+320).to_bytes(2,"little")
            return bytes(raw)
        bus.source = source
        for _ in range(25):
            robot.submit_action(obs.action("whole_body",[obs.anchor]))
            obs = robot.step()
        assert robot.state=="RUNNING" and not robot._lab.first_failure()
        assert obs.at_rest and obs.base_at_rest
        assert confirm_stop(robot)>=100


@pytest.mark.parametrize("fault",["mode","power","torque"])
def test_interlock_before_arm(binary,fault):
    with make(binary) as robot:
        robot.initialize()
        plant = robot._lab.plant
        if fault=="mode":
            plant.modes[3] ^= 1
        elif fault=="torque":
            plant.lift_torque = False
        else:
            plant.power_good = False
        with pytest.raises(ProtocolError):
            robot.arm()
        assert not robot._lab.armed and not plant.writes and robot._lab.read().state=="FAULT"


def test_distant_lift_request_bounded_by_measurement_and_lease(binary):
    with make(binary) as robot:
        robot.initialize()
        obs = robot.arm()
        for _ in range(10):
            batch = robot.submit_action(obs.action("lift",[[.32]]*5))
            assert all(p.target[17]<=obs.measured[17]+.0200001 for p in batch)
            assert "lift_follow" in batch[-1].corrections
            for _ in range(5):
                obs = robot.step()
        assert not obs.at_rest and obs.base_at_rest and obs.measured[17]>.2
        assert obs.anchor[17]<.225
        for _ in range(20):
            if not robot.is_running():
                break
            robot.step()
        assert robot.reason=="policy_timeout"
        assert confirm_stop(robot)>0
        assert not any(robot._lab.plant.last_speeds)


def test_controlled_brake_and_unfiltered_stop(binary):
    with make(binary) as robot:
        robot.initialize()
        obs = robot.arm()
        for i in range(40):
            if i%5==0:
                robot.submit_action(obs.action("base_velocity",[(.016,0.,0.)]*5))
            obs = robot.step()
        assert not obs.base_at_rest
        speed = abs(robot._lab.plant.last_speeds[0])
        assert speed>150
        q = list(obs.anchor[:7])
        q[0]+=.012
        point, = robot.submit_action(obs.action("left_arm",[q]))
        assert "drive_ramp" in point.corrections and point.target[0]==q[0]
        assert abs(ParityDrive.to_raw(point.target[14:17])[0])>=speed-8
        robot.stop()
        robot.poll_stop()
        assert not any(robot._lab.plant.last_speeds) and robot.state!="STOPPED"
        assert confirm_stop(robot)>0


def test_revokes_stationary_proof_on_drift_and_missing_receipt(binary):
    with make(binary) as robot:
        robot.initialize()
        robot.arm()
        lab = robot._lab
        assert confirm_stop(robot)>=100
        assert lab.controller.evidence()==7
        # No motion flag, but the wrist has been displaced from its fixed target.
        plant = lab.plant
        plant.stuck.add(5)
        plant.values[5]+=60000
        for _ in range(12):
            robot.poll_stop()
        assert not lab.read().stop_confirmed and robot.state=="UNCONFIRMED"
        lab.motor_bus.missing_receipt = "right"
        with pytest.raises(ProtocolError,match="TLM1"):
            robot.poll_stop()
        assert lab.read().state=="FAULT" and not lab.read().stop_confirmed


def test_mcu_rejects_unshaped_drive_and_wrong_new_joint_range(binary):
    with make(binary,delayed=False) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        for i,x,reason in ((14,.002,"RATE"),(14,.018,"RANGE"),(3,1.36,"RANGE"),(11,1.46,"RANGE")):
            q = list(obs.anchor)
            q[i] = x
            status = lab.batch([(lab.now+20,q)],lab.now+80)
            assert status.result==reason and not status.queued
        assert confirm_stop(robot)>=100


def test_fractional_wheel_motion_does_not_round_away_forever(binary):
    with make(binary) as robot:
        lab = robot._lab
        plant = lab.plant
        plant.values[14] = 1
        for j in range(1,51):
            raw = lab.motor_bus.raw(plant,14,125+20*j)
        assert int.from_bytes(raw[:2],"little")==2049


def test_travel_check_uses_delivered_extrinsics_and_keeps_invalid_rays_unknown():
    import numpy as np
    from types import SimpleNamespace
    from tools.lib.parity_travel import TravelCheck, scan_points
    identity = np.eye(4)
    identity[0,0] = identity[1,1] = -1
    identity[0,3] = .151
    distances = np.zeros(360)
    distances[279] = .204
    valid = distances>0
    scan = dict(frame_id="lidar_a",ranges_m=distances,valid=valid,base_from_lidar=identity,
                angle_min_rad=0.,angle_increment_rad=np.pi/180,range_min_m=.12,range_max_m=3.5)
    assert np.allclose(scan_points(scan),[[.119,.2015]],atol=.0001)
    travel = TravelCheck(lambda now:dict(lidar=(now-50,scan)),None,500)
    travel(100)
    row = (*([0.]*14),.016,0.,0.,.2)
    with pytest.raises(ProtocolError,match="obstacle"):
        travel.guard(row,[SimpleNamespace(target=row)],200)
    distances[279] = 2.
    travel(120)
    travel.guard(row,[],200)
    with pytest.raises(ProtocolError,match="usable"):
        travel.guard(row,[],570)
    distances[279] = np.nan
    with pytest.raises(ProtocolError,match="invalid lidar"):
        scan_points(scan)
    valid[279] = False
    assert not len(scan_points(scan))
