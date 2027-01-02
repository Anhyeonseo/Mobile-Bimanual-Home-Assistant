"""The mobile parity envelope follows the reviewed floor model and Nav2 template."""
import json
import math
from pathlib import Path
import random

import pytest
import yaml

from home_robot_tasks.base_motion import TeleopCommandModel
from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motion_limits import MotionLimits
from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.whole_body_sil import START, VirtualPlant


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/"config/home_assistant"
MODEL = json.loads((CONFIG/"s4_base.command-candidate.json").read_text())
GEOMETRY = CONFIG/"s4_base.nominal.json"
PROFILE = load_profile(ROOT/"config/robot/g474_orin.json")
PLANT = VirtualPlant(PROFILE, GEOMETRY)

PARITY_PLANT = VirtualPlant(PROFILE,GEOMETRY,parity=True)
encode = PARITY_PLANT.to_wire


def body(twist,pose=START):
    return (*pose[:14],*twist,pose[17])


LIMITS = MotionLimits(encode,parity=True)


def test_recorded_gain_and_amended_nav2_caps_match_profile_sources():
    assert tuple(MODEL["axis_speed_at_reference"])==ParityDrive.AXIS_SPEED
    assert MODEL["reference_raw"]==MODEL["maximum_raw"]==ParityDrive.REFERENCE==ParityDrive.MAX_RAW==200
    mobile = json.loads((CONFIG/"firmware-profiles/wheel-raw400/mobile_profile.json").read_text())["board"]
    assert mobile["mobile"]["max_velocity_raw"][:3]==[400]*3
    assert mobile["output"]["velocity_direction"][:3]==[1]*3
    assert mobile["output"]["schedule"]["wheels_period_us"]==20_000
    template = yaml.safe_load((ROOT/"config/nav2.alohamini.candidate.yaml").read_text())
    nav = template["/offline_nav2/controller_server"]["ros__parameters"]["FollowPath"]
    assert tuple(nav["max_vel_"+k] for k in ("x","y","theta"))==ParityDrive.MAX_TWIST
    assert nav["max_speed_xy"]==ParityDrive.MAX_XY
    assert tuple(nav["acc_lim_"+k] for k in ("x","y","theta"))==ParityDrive.ACCEL
    assert tuple(-nav["decel_lim_"+k] for k in ("x","y","theta"))==ParityDrive.ACCEL
    step = ParityDrive.REFERENCE/ParityDrive.AXIS_SPEED[0]*ParityDrive.ACCEL[0]*.020
    assert math.ceil(step)==ParityDrive.STEP_20_MS==8


@pytest.mark.parametrize("index,key",[(0,"F"),(1,"L"),(2,"A")])
@pytest.mark.parametrize("sign",[-1,1])
def test_basis_preserves_wheel_signs_and_observed_floor_speeds(index,key,sign):
    expected = tuple(sign*x for x in MODEL["patterns"][key])
    twist = tuple(sign*v if index==i else 0. for i,v in enumerate(ParityDrive.AXIS_SPEED))
    assert ParityDrive.to_raw(twist)==expected
    assert ParityDrive.to_twist(expected)==pytest.approx(twist)
    # The command shaper owns saturation. Feedback outside the envelope is
    # visible to guard logic rather than silently clipped to a healthy value.
    assert ParityDrive.to_raw(tuple(2*v for v in twist))==tuple(2*x for x in expected)


def test_speed_saturation_preserves_the_direction_of_mixed_motion():
    model = TeleopCommandModel(MODEL)
    for twist in ((.02,-.01,.025),(-.016,.013,-.09),(.016,.013,0.),(.06,.07,.1)):
        target,flags = LIMITS.endpoint(body(twist))
        chosen = target[14:17]
        assert "wheel_limit" in flags
        ratios = [v/input_v for v,input_v in zip(chosen,twist) if input_v]
        assert min(ratios)>0 and max(ratios)<1 and min(ratios)==pytest.approx(max(ratios))
        assert all(abs(v)<=cap+1e-12 for v,cap in zip(chosen,ParityDrive.MAX_TWIST))
        assert math.hypot(*chosen[:2])<=ParityDrive.MAX_XY+1e-12
        assert ParityDrive.to_raw(chosen)==tuple(round(x) for x in model.raw_command(chosen))
        assert max(map(abs,ParityDrive.to_raw(chosen)))<=200
        assert ParityDrive.to_twist(ParityDrive.to_raw(chosen))==pytest.approx(
            model.expected_twist(ParityDrive.to_raw(chosen)))


@pytest.mark.parametrize("dt_ms",[5,10,15,20,25,35,50,95])
def test_combined_reversals_and_braking_bound_both_si_and_rounded_words(dt_ms):
    rng = random.Random(3215+dt_ms)
    previous = START
    for _ in range(120):
        requested = body([rng.uniform(-.06,.06),rng.uniform(-.06,.06),rng.uniform(-.3,.3)])
        row,_ = LIMITS.condition(previous,requested,dt_ms)
        start,end = encode(previous),encode(row)
        assert max(abs(end[i]-start[i]) for i in (14,15,16))<=8*dt_ms//20
        assert max(map(abs,end[14:17]))<=200
        for a,b,acc in zip(previous[14:17],row[14:17],ParityDrive.ACCEL):
            assert abs(b-a)<=acc*dt_ms/1000+1e-12
        goal,_ = LIMITS.endpoint(requested)
        ratios = [(z-x)/(y-x) for x,y,z in zip(previous[14:17],goal[14:17],row[14:17]) if abs(y-x)>1e-8]
        assert 0<min(ratios)<=max(ratios)<=1+1e-12 and min(ratios)==pytest.approx(max(ratios))
        previous = row


def test_steady_request_reaches_plateau_and_ordinary_zero_decelerates():
    target = body((.016,0.,0.))
    previous = START
    for tick in range(1,41):
        current,flags = LIMITS.condition(previous,target)
        assert current[14]==pytest.approx(min(tick*.0006,.016))
        assert ("drive_ramp" in flags)==(tick<27)
        previous = current
    assert current==target
    for tick in range(1,31):
        current,_ = LIMITS.condition(previous,START)
        assert current[14]==pytest.approx(max(.016-tick*.0006,0.))
        previous = current
    assert current==START


def test_limited_drive_does_not_starve_an_arm_or_break_arm_lift_coordination():
    previous = body((.016,0.,0.))
    pose = list(START)
    pose[0],pose[7],pose[17] = .06,-.03,.202
    # Targeting a position-only motion requests zero base speed. Existing
    # velocity decreases immediately while both arms and lift make progress.
    upper,flags = LIMITS.condition(previous,pose)
    assert upper[14]==pytest.approx(.0154)
    assert (upper[0],upper[7],upper[17])==pytest.approx((.03,-.015,.201))
    assert "drive_ramp" in flags and "rate" in flags
    pose[14] = -.016
    for tick in range(1,21):
        pose[0] = tick*.02
        pose[7] = -tick*.01
        pose[17] = .20
        row,_ = LIMITS.condition(previous,pose)
        assert row[:14]==pytest.approx(pose[:14])
        assert row[14]==pytest.approx(.016-tick*.0006)
        previous = row


def test_virtual_plant_preserves_unclipped_values_and_uses_the_floor_inverse():
    for raw in ((-191,191,0),(-250,250,0),(-68,200,-12)):
        twist = TeleopCommandModel(MODEL).expected_twist(raw)
        words = encode(body(twist))
        assert words[14:17]==raw
        assert PARITY_PLANT.to_si(words)[14:17]==pytest.approx(twist)


def test_parity_does_not_change_prior_profiles():
    goal = body((.02,-.01,.025))
    assert PLANT.to_wire(goal)[14:17]==(-16,54,-11)
    assert MotionLimits(PLANT.to_wire).condition(START,goal)==(goal,())
    row,flags = MotionLimits(PLANT.to_wire,damped_drive=True).condition(START,goal)
    assert "drive_ramp" in flags and max(map(abs,PLANT.to_wire(row)[14:17]))==8
    for args in (dict(parity=1),dict(damped_drive=True,parity=True)):
        with pytest.raises(ValueError):
            MotionLimits(encode,**args)


@pytest.mark.parametrize("twist",[(True,0.,0.),(math.inf,0.,0.),(0.,1e308,0.),(0.,0.,math.nan)])
def test_no_invalid_twist_can_enter_mobile_profile(twist):
    with pytest.raises(ValueError):
        LIMITS.condition(START,body(twist))
