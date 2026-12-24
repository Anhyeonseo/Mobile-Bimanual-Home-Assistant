"""Kinematic counterexamples on the actual cached upgraded model, offline only."""
from __future__ import annotations

from dataclasses import replace
import math

import numpy as np
import pytest

mj = pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.policy_executor import Point
from tools.lib import elbow_assets, paraflex_assets
from tools.lib.physics_scene import LAYOUT, PROFILE
from tools.lib.sim_collision import CollisionCheck
from tools.lib.upgrade_trials import CompliantPlant, prepare_upgrade


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    if not (elbow_assets.SRC/elbow_assets.ASSEMBLY).is_file() or not (
            paraflex_assets.SRC/"simulation/paraflex_gripper_test.xml").is_file():
        pytest.skip("cache the pinned upgrade CAD before running this test")
    return prepare_upgrade(load_profile(PROFILE),tmp_path_factory.mktemp("collision"))[0]


def robot(model,bench=False):
    return CompliantPlant(load_profile(PROFILE),LAYOUT,model,bench=bench)


def pose(plant):
    mj.mj_forward(plant.model,plant.data)
    plant._sense()
    return plant.to_si(plant.values)


def ramp(anchor,changes,steps=14):
    return tuple(Point(20+20*i,tuple(x+(changes.get(j,x)-x)*i/steps for j,x in enumerate(anchor)),
                       (),1,"whole_body") for i in range(1,steps+1))


def fingerprint(plant):
    d,m = plant.data,plant.model
    return (d.time,d.ncon,plant.writes,
            *(x.tobytes() for x in (d.qpos,d.qvel,d.qacc,d.ctrl,d.xpos,d.geom_xpos,
                                    m.geom_margin,m.geom_contype,m.geom_conaffinity,
                                    m.body_contype,m.body_conaffinity)))


@pytest.mark.parametrize("bench",[False,True])
def test_stationary_hold_and_intended_finger_contact_leave_scene_untouched(model,bench):
    plant = robot(model,bench)
    q = pose(plant)
    before = fingerprint(plant)
    guard = CollisionCheck(plant)
    assert guard(q,ramp(q,{}),now_ms=0,anchor_ms=0) is None
    guard(q,ramp(q,{6:.018}),now_ms=0)
    if bench:
        assert any(model.geom(c.geom1).name=="payload" or model.geom(c.geom2).name=="payload"
                   for c in guard._data.contact)
    assert fingerprint(plant)==before


def test_cross_arm_path_is_rejected_atomically_and_reuse_has_no_stale_state(model):
    plant = robot(model)
    q = pose(plant)
    guard = CollisionCheck(plant)
    before = fingerprint(plant)
    with pytest.raises(ValueError,match="collision.*left_.*right_"):
        guard(q,ramp(q,{0:-.35,7:.35}),now_ms=0)
    assert fingerprint(plant)==before
    guard.check(q,ramp(q,{0:.18,7:-.18}),now_ms=0)
    assert fingerprint(plant)==before


@pytest.mark.parametrize("offset",[0,7])
def test_same_arm_shoulder_to_elbow_mod_overlap(model,offset):
    plant = robot(model)
    for i,angle in ((2,-1.27),(3,-.75)):
        plant.data.joint(plant.arms[offset+i]).qpos[0] = .7*angle
    q = pose(plant)
    guard = CollisionCheck(plant)
    guard(q,ramp(q,{}),now_ms=0)
    with pytest.raises(ValueError,match="shoulder_lift_guard.*elbow_roll_housing"):
        guard(q,ramp(q,{offset+2:-1.27,offset+3:-.75},15),now_ms=0)


def test_lift_sweep_detects_table_even_with_two_clear_endpoints(model):
    plant = robot(model,bench=True)
    guard = CollisionCheck(plant)
    q = pose(plant)
    guard(q,ramp(q,{}),now_ms=0)
    # This excessive single step is deliberate: prove an intermediate
    # collision cannot be hidden by two clear endpoint-only checks.
    with pytest.raises(ValueError,match="bench.*left_"):
        guard(q,ramp(q,{17:.11},1),now_ms=0)
    with pytest.raises(ValueError,match="bench.*left_"):
        guard(q,ramp(q,{17:.18}),now_ms=0)
    plant.data.joint("lift").qpos[0] = .11
    below = pose(plant)
    guard(below,ramp(below,{}),now_ms=0)


def test_check_committed_prefix_even_when_new_target_is_clear(model):
    plant = robot(model,bench=True)
    guard = CollisionCheck(plant)
    q = pose(plant)
    pending = ramp(q,{17:.18},1)[0].target
    with pytest.raises(ValueError,match="bench.*left_"):
        guard(pending,ramp(q,{}),now_ms=0,anchor_ms=20)


def test_mobile_chassis_sweeps_into_table_leg_and_refreshes_base_pose(model):
    plant = robot(model)
    plant.data.joint("lift").qpos[0] = .38
    guard = CollisionCheck(plant)
    q = pose(plant)
    points = ramp(q,{14:.14},21)
    guard(q,points,now_ms=0)
    plant.data.joint("base_x").qpos[0] = .225
    before = fingerprint(plant)
    with pytest.raises(ValueError,match="leg_.*chassis"):
        guard(q,points,now_ms=0)
    assert fingerprint(plant)==before
    guard(q,ramp(q,{15:-.14},21),now_ms=0)


def test_body_twist_and_committed_interval_are_integrated_once(model):
    plant = robot(model)
    plant.data.joint("base_heading").qpos[0] = math.pi/2
    q = pose(plant)
    guard = CollisionCheck(plant)
    first = ramp(q,{14:.1},1)[0]
    guard(first.target,(first,),now_ms=0,anchor_ms=20)
    # Start at rest, reach +0.1 m/s in 20 ms, maintain it for another 20 ms.
    assert guard._data.qpos[:3]==pytest.approx([-.38,.003,math.pi/2],abs=1e-9)


def test_live_payload_is_not_whitelisted_against_rigid_links(model):
    plant = robot(model)
    q = pose(plant)
    guard = CollisionCheck(plant)
    guard(q,ramp(q,{}),now_ms=0)
    plant.data.joint("block_free").qpos[:3] = plant.data.geom("right_elbow_roll_housing").xpos
    with pytest.raises(ValueError,match="payload"):
        guard(q,ramp(q,{}),now_ms=0)


@pytest.mark.parametrize("bad",["expired","not_future","inverted","empty","nan","invalid_pose"])
def test_invalid_check_inputs_cannot_approve_motion(model,bad):
    plant = robot(model)
    q = pose(plant)
    guard = CollisionCheck(plant)
    point = ramp(q,{},1)[0]
    points = {"expired":(replace(point,at=501),),"not_future":(replace(point,at=20),),
              "inverted":(point,replace(point,at=39)),"empty":(),
              "nan":(replace(point,target=(math.nan,*q[1:])),)}.get(bad,(point,))
    if bad=="invalid_pose":
        plant.data.qpos[0] = math.nan
    with pytest.raises(ValueError):
        guard(q,points,now_ms=0,anchor_ms=20)
