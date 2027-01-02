"""Regression checks for the pinned assembly. No physical ports or network."""
from copy import copy
from xml.etree import ElementTree as ET

import pytest

mj=pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from tools.lib import elbow_assets, paraflex_assets
from tools.lib.elbow_check import verify_cad
from tools.lib.physics_scene import LAYOUT, PROFILE
from tools.lib.upgrade_trials import (
    CompliantPlant, check_grasp, grasp_command, prepare_upgrade, sweep, tip_gap,
)


@pytest.fixture(scope="module")
def assembly(tmp_path_factory):
    if not (elbow_assets.SRC/elbow_assets.ASSEMBLY).is_file() or not (
            paraflex_assets.SRC/"simulation/paraflex_gripper_test.xml").is_file():
        pytest.skip("run tools/run/verify_upgrade.py --fetch to cache geometry")
    folder=tmp_path_factory.mktemp("elbow")
    profile=load_profile(PROFILE)
    model,geometry=prepare_upgrade(profile,folder)
    return folder,profile,model,geometry


def test_cad_and_model_files(assembly):
    folder,profile,model,geometry=assembly
    cad=verify_cad(model)
    assert cad["horn_checks"]==12 and cad["tool_checks"]==2
    assert cad["radial_clearance_mm"]==pytest.approx(.345,abs=.001)
    assert geometry["passive_fin_dofs"]==116
    assert sweep(profile,model)["deliberate_overlap"]
    urdf=ET.parse(folder/"robot.urdf")
    assert all((folder/mesh.get("filename")).is_file() for mesh in urdf.findall(".//mesh"))
    assert len(urdf.findall("joint/mimic"))==2


@pytest.mark.parametrize("fault",("elbow_direction","wrist_position","tool_position"))
def test_cad_rejects_wrong_assembly(assembly,fault):
    _,_,model,_=assembly
    model=copy(model)
    if fault=="elbow_direction":
        model.joint("left_elbow_roll").axis[:]*=-1
    elif fault=="wrist_position":
        model.body("right_wrist_roll_link").pos[0]+=.001
    else:
        model.body("left_horn").pos[0]+=.001
    with pytest.raises(ValueError,match="CAD datum mismatch"):
        verify_cad(model)


@pytest.mark.parametrize("side",("left","right"))
def test_jaw_sensor_is_not_tip_gap(assembly,side):
    _,profile,model,_=assembly
    plant=CompliantPlant(profile,LAYOUT,model)
    d=plant.data
    prior=tip_gap(d,side)
    assert prior==pytest.approx(.044,abs=.0001)
    raw=tuple(plant.values)
    d.joint(side+"_a_fin_front1").qpos[0]=.10
    mj.mj_forward(model,d)
    plant._sense()
    assert tuple(plant.values)==raw
    assert abs(tip_gap(d,side)-prior)>.001


def test_open_control_changes_only_grasp_request():
    for i in range(481):
        command=grasp_command(i/50)
        opened=grasp_command(i/50,False)
        assert opened[6]==.044
        assert command[:6]+command[7:]==opened[:6]+opened[7:]


def test_transfer_requires_recovering_fins():
    result=dict(transfer=True,stop_confirmed=True,max_jaw_mismatch_mm=.01,
                mean_bending_delta_mm=8.,recovery_error_mm=.9,contact_pairs=[])
    with pytest.raises(RuntimeError,match="compliant grasp failed"):
        check_grasp(result,grip=True)
