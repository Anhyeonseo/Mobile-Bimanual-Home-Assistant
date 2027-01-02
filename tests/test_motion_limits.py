"""Offline STEP 2 motion conditioning and parity with the C setpoint gate."""
import json
import math
from pathlib import Path
import random
import subprocess

import pytest

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motion_limits import MotionLimits
from so101_arm_bridge.whole_body_sil import START, VirtualPlant, WholeBodyLab
from tools.lib.feedback_bus import RegisterBus


ROOT = Path(__file__).resolve().parents[1]
GEOMETRY = ROOT/"config/home_assistant/s4_base.nominal.json"
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
BOM = json.loads((ROOT/"config/robot/elbow_paraflex.calibration.json").read_text())
PLANT = VirtualPlant(PROFILE, GEOMETRY)
LIMITS = MotionLimits(PLANT.to_wire)


def axis(i, x, base=START):
    values = list(base)
    values[i] = x
    return tuple(values)


def wheels(rates):
    twist = PLANT.base.body_twist(tuple(v/100 for v in rates))
    return (*START[:14], *twist, START[17])


@pytest.mark.parametrize("i,step", [(0,.03), (6,.0022), (10,.03), (13,.0022), (17,.0016)])
@pytest.mark.parametrize("sign", [-1,1])
def test_inclusive_firmware_rates_and_common_projection(i, step, sign):
    at_limit = axis(i, START[i]+sign*step)
    assert LIMITS.condition(START,at_limit) == (at_limit,())
    target = axis(i, START[i]+2*sign*step, axis(9,-.02))
    actual, reasons = LIMITS.condition(START,target)
    assert reasons == ("rate",)
    assert actual == pytest.approx(axis(9,-.01,at_limit))


@pytest.mark.parametrize("sign", [-1,1])
def test_combined_base_twist_in_wheel_space_with_rounding(sign):
    # A body-space limit on vx, vy and yaw separately would miss this case.
    start = wheels([0,0,0])
    target = wheels([400*sign,100,-72])
    row,flags = LIMITS.condition(start,target)
    assert flags == ("rate",)
    assert PLANT.to_wire(row)[14:17] == (200*sign,50,-36)
    assert row[14:17] == pytest.approx([x/2 for x in target[14:17]])
    # A one-count overshoot at the absolute limit can be projected.
    row,flags = LIMITS.condition(target,wheels([401*sign,100,-72]))
    assert flags == ("wheel_limit",)
    assert PLANT.to_wire(row)[14] == 400*sign
    with pytest.raises(ValueError):
        LIMITS.condition(target,wheels([402*sign,100,-72]))
    with pytest.raises(ValueError):
        LIMITS.condition(wheels([401*sign,0,0]),start)


def test_default_matches_c_intersection_with_assembly_for_both_arms():
    ranges = [r["range_rad"] for r in BOM["chain"]]
    supplied = MotionLimits(PLANT.to_wire,ranges)
    for arm in (0,7):
        for i,(lo,hi) in enumerate(ranges):
            for sign,boundary in ((-1,max(-1.5,lo)), (1,min(hi,1.5))):
                index = arm+i
                at_limit = axis(index,boundary)
                epsilon_over = axis(index,boundary+sign*1e-5)
                for limits in (LIMITS,supplied):
                    assert limits.condition(at_limit,at_limit) == (at_limit,())
                    assert limits.condition(at_limit,epsilon_over) == (at_limit,("endpoint",))
                    with pytest.raises(ValueError):
                        limits.condition(at_limit,axis(index,boundary+sign*.001))


def test_asymmetric_tighter_joint_ranges_only():
    bounds = [(-5,5)]*12
    bounds[9] = (-.1,.3)
    limits = MotionLimits(PLANT.to_wire,bounds)
    lo = axis(10,-.1)
    assert limits.condition(lo,axis(10,-.10001)) == (lo,("endpoint",))
    with pytest.raises(ValueError):
        limits.condition(lo,axis(10,-.11))
    with pytest.raises(ValueError):
        limits.condition(axis(3,1.35),axis(3,1.4))
    assert limits.condition(axis(3,-.1),axis(3,-.11)) == (axis(3,-.11),())


@pytest.mark.parametrize("ranges", [[], [(-1,1)]*7, [(1,1)]*6, [(2,3)]*6,
                                    [(False,1)]*6, [(-1,math.inf)]*6])
def test_invalid_joint_ranges(ranges):
    with pytest.raises(ValueError):
        MotionLimits(PLANT.to_wire,ranges)


@pytest.mark.parametrize("i,endpoint,sign", [(6,.05,1),(13,0.,-1),(17,.6,1),(17,0.,-1)])
def test_linear_endpoint_tolerance(i,endpoint,sign):
    at_limit = axis(i,endpoint)
    assert LIMITS.condition(at_limit,axis(i,endpoint+sign*1e-6)) == (at_limit,("endpoint",))
    with pytest.raises(ValueError):
        LIMITS.condition(at_limit,axis(i,endpoint+sign*.0001))


def test_full_gripper_stroke_is_slewed_without_jumping_to_destination():
    start = axis(6,0.,axis(13,.05))
    end = axis(6,.05,axis(13,0.))
    for _ in range(23):
        point, _ = LIMITS.condition(start,end)
        assert point[6]-start[6] <= .0022+1e-12
        assert start[13]-point[13] <= .0022+1e-12
        assert point[6]+point[13] == pytest.approx(.05)
        start = point
    assert start == end


@pytest.mark.parametrize("i,x", [(0,.13),(6,-.3),(7,180),(14,1.),(15,1e308),
                                 (16,6.),(17,.21),(8,math.nan),(9,math.inf),
                                 (17,True),(1,10**400)])
def test_reject_gross_physical_or_malformed_inputs(i,x):
    with pytest.raises(ValueError):
        LIMITS.condition(START,axis(i,x))


@pytest.mark.parametrize("dt", [0,-1,False,1,6,19.0,100])
def test_invalid_mcu_spacing(dt):
    with pytest.raises(ValueError):
        LIMITS.condition(START,START,dt)


def test_baseline_compliant_trajectory_needs_no_correction():
    pytest.importorskip("mujoco")
    from tools.lib.upgrade_trials import grasp_command
    previous = grasp_command(0.)
    for k in range(1,481):
        requested = grasp_command(k*.02)
        point,flags = LIMITS.condition(previous,requested)
        assert point == tuple(requested) and not flags
        previous = point


def test_seeded_stress_all_accepted_outputs_obey_wire_rates():
    rng = random.Random(3215)
    for _ in range(500):
        anchor = list(wheels([rng.uniform(-400,400) for _ in range(3)]))
        target = list(wheels([rng.uniform(-400,400) for _ in range(3)]))
        for i in (*range(6),*range(7,13)):
            anchor[i] = rng.uniform(-1.,1.)
            target[i] = anchor[i]+rng.uniform(-.119,.119)
        for i in (6,13):
            anchor[i],target[i] = rng.uniform(0,.05),rng.uniform(0,.05)
        target[17] += rng.uniform(-.006,.006)
        projected,_ = LIMITS.condition(anchor,target)
        limits = ((30_000,)*6+(44_000,))*2 + (200,200,200,1600)
        assert all(abs(x-y)<=cap for x,y,cap in
                   zip(PLANT.to_wire(anchor),PLANT.to_wire(projected),limits,strict=True))


def test_c_gate_accepts_synchronized_projected_targets(tmp_path):
    build = tmp_path/"motion"
    subprocess.run(["cmake","-S",ROOT/"firmware/whole_body_sil","-B",build],check=True)
    subprocess.run(["cmake","--build",build,"--parallel","2"],check=True)
    lab = WholeBodyLab(PROFILE,build/"libwhole_body_sil.so",GEOMETRY,motor_bus=RegisterBus())
    limits = MotionLimits(lab.plant.to_wire)
    previous = lab.plant.to_si(lab.arm().measured)
    for k in range(30):
        sign = 1 if k%2 else -1
        target = list(wheels((sign*360,sign*210,-sign*180)))
        target[10],target[13],target[17] = sign*.07, (.05 if sign>0 else 0.), .2+sign*.004
        projected,flags = limits.condition(previous,target)
        assert flags == ("rate",)
        lab.batch([(lab.now+20,projected)],lab.now+80).checked()
        lab.advance(20)
        assert lab.fresh_snapshot().status.applied == lab.now
        previous = projected
    lab.stop().checked()
