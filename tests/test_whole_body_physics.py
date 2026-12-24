"""Run through verify_physics.py, or skip in legacy hosts without MuJoCo."""
import xml.etree.ElementTree as ET

import pytest

mj = pytest.importorskip("mujoco")
from so101_arm_bridge.hardware_profile import load_profile
from tools.lib.physics_scene import LAYOUT, PROFILE
from tools.lib.physics_runtime import BASIC, PhysicsPlant, pairs
from tools.lib.physics_urdf import verify_urdf
from tools.lib.physics_validation import check_boundaries, grasp_result, prepare


@pytest.fixture(scope="module")
def bench(tmp_path_factory):
    folder = tmp_path_factory.mktemp("offline_physics")
    profile=load_profile(PROFILE)
    model, _=prepare(folder,profile)
    return folder,profile,model


def test_fk_check_catches_shifted_tool(bench):
    folder,_,model=bench
    xml=ET.parse(folder/"robot.urdf")
    origin=next(
        j.find("origin") for j in xml.findall("joint") if j.find("child").get("link")=="left_tcp")
    pos=list(map(float,origin.get("xyz").split()))
    pos[0]+=.01
    origin.set("xyz"," ".join(map(str,pos)))
    xml.write(folder/"shifted.urdf")
    assert verify_urdf(folder/"shifted.urdf",model)==pytest.approx(.01,abs=1e-9)


def test_arm_contacts_and_limits(bench):
    _,profile,model=bench
    checks=check_boundaries(profile,model)
    assert checks["outside_commands_rejected"]==24
    assert set(checks["roll_stops"]) == {
        f"{side}_elbow_roll_{end}" for side in ("left", "right") for end in ("lower", "upper")
    }
    for stop in checks["roll_stops"].values():
        assert 0 < stop["peak_rad"] < .005
        assert 0 < stop["recovery_ms"] <= 20
    assert ("left_pad_b","right_pad_a") in checks["deliberate_collision"]


@pytest.mark.parametrize("side",["left","right"])
def test_one_gripper_servo_per_rack(bench, side):
    _,profile,model=bench
    plant=PhysicsPlant(profile,LAYOUT,model)
    assert model.actuator(side+"_gripper").trntype[0]==mj.mjtTrn.mjTRN_TENDON
    assert not pairs(model,plant.data)
    for jaw in "ab":
        assert plant.data.joint(side+"_jaw_"+jaw).qpos[0]==pytest.approx(.022)
    assert plant.values[6:14:7]==pytest.approx([880000,880000],abs=770)


def test_payload_is_unattached_and_settles_by_gravity(bench):
    _,profile,model=bench
    plant=PhysicsPlant(profile,LAYOUT,model)
    data=plant.data
    data.joint("block_free").qpos[2]+=.01
    mj.mj_step(model,data,nstep=200)
    assert data.body("block").xpos[2]==pytest.approx(.685,abs=.001)
    assert ("bench","payload") in pairs(model,data)


@pytest.mark.parametrize("change",[{"supported":True},{"contact":[True,False]},{"rise_m":.002}])
def test_contact_without_unsupported_transport_is_not_success(change):
    record=dict(phase="hold",block_m=[0.,0.,.74],rise_m=.055,contact=[True,True],
                supported=False,rack_mismatch_m=0.)
    record.update(change)
    release=dict(record,phase="open",block_m=[0.,.06,.685],rise_m=0.,
                 contact=[False,False],supported=True)
    assert not grasp_result([record,release])["transfer"]


@pytest.mark.parametrize("side,offset", [("left", 0), ("right", 7)])
def test_elbow_roll_limit_before_packet_generation(bench, side, offset):
    _,profile,model=bench
    plant=PhysicsPlant(profile,LAYOUT,model)
    row=list(BASIC)
    names = ("elbow", "elbow_roll", "wrist_pitch", "wrist_roll")
    indices = range(offset+2, offset+6)
    assert [plant.arms[i] for i in indices] == [f"{side}_{joint}" for joint in names]
    assert [profile.axes[i].motor_id for i in indices] == [3, 11, 4, 5]
    row[offset+3]=1.4
    with pytest.raises(ValueError,match=f"{side}_elbow_roll"):
        plant.to_wire(row)
    row[offset+3]=0.
    row[offset+4]=1.4
    assert plant.to_wire(row)[offset+4] == 1_400_000
    assert not plant.writes
