"""The original path, timed wrist targets, surface reference and strict replay gate."""
import json

import numpy as np
import pytest

from tools.lib.fingertip_calibration import load_fingertips, legacy_source, s2
from tools.lib.tape_archive import load_paths
from tools.lib.tape_motion import Chain, errors, targets, track
from tools.lib.tape_replay import dense, peak_speed


@pytest.fixture(scope="module")
def paths():
    return {row["name"]: row for row in load_paths()}


def test_archives_and_reference_semantics(paths):
    assert len(paths)==21 and sum(len(row["model_rad"])-1 for row in paths.values())==22246
    assert sum(row["execution"]=="reached" for row in paths.values())==12
    assert sum(row["execution"]=="fault" for row in paths.values())==4
    assert sum(row["execution"]=="unconfirmed" for row in paths.values())==5
    for key, row in paths.items():
        z = targets(row)
        assert z["time_s"][0]==0 and np.all(np.diff(z["time_s"])>0)
        assert z["time_s"][-1]==row["duration_s"]
        if key=="tape-02":
            assert z["original_ref_error_m"]==pytest.approx(.000257665,abs=1e-8)
        else:
            assert z["original_ref_error_m"]<1e-9
        if row["task"]=="grasp":
            assert z["rack_width_m"][:,0].max()==pytest.approx(row["open_gap_mm"]/1000)
            assert z["rack_width_m"][-1,0]==pytest.approx(row["close_gap_mm"]/1000)
            assert z["object_center_m"][2]-z["object_size_m"][2]/2==pytest.approx(z["cabinet_bounds_m"][1,2])
    assert paths["grasp-40"]["inner_reference_mm"]==10


def test_frame_map_and_original_time_interpolation(paths):
    row=paths["tape-04"]
    z=track(row,load_fingertips())
    geo,source=legacy_source()
    for i,side in enumerate(s2.ARMS):
        q=dict(zip(s2.JOINTS,row["model_rad"][0,6*i:6*i+6],strict=True))
        wrist=s2.arm_transforms(geo,q)["gripper_frame_link"]
        stock=(s2.rigid(source["arms"][side]["base_from_arm_at_lift_zero"])@wrist)[:3,:3]
        new=z["target_rotation"][0,i]
        assert new[:,0]==pytest.approx(stock[:,2])
        assert new[:,1]==pytest.approx(-stock[:,0])
        assert np.linalg.det(new)==pytest.approx(1.)
    d=dense(z)
    assert np.max(np.diff(d["time_s"]))<=.025000001
    idx=np.searchsorted(d["time_s"],z["time_s"])
    for key in ("time_s","target_xyz_m","target_rotation","q_rad","rack_width_m"):
        assert d[key][idx]==pytest.approx(z[key],abs=1e-10)
    assert peak_speed(d["q_rad"],d["time_s"])<1.5
    with pytest.raises(ValueError):
        dense(dict(z,time_s=z["time_s"][::-1]))


@pytest.mark.parametrize("side", ["left","right"])
def test_calibrated_batch_jacobian(side):
    cal=load_fingertips()
    chain=Chain(cal,side)
    q=np.array([[.41,-.69,.13,.71,.6,-.5],[.4,.8,-.31,-.83,-.2,.47]])
    h=np.array([.6,.02])
    p,r,linear,angular=chain.forward(q,h)
    for k in range(2):
        frame=cal.midpoint_pose(side,q[k],h[k])
        assert frame[:3,3]==pytest.approx(p[k],abs=1e-10)
        assert frame[:3,:3]==pytest.approx(r[k],abs=1e-10)
    for k in range(6):
        alt=q.copy()
        alt[:,k]+=1e-7
        x,y,*_=chain.forward(alt,h)
        assert (x-p)/1e-7==pytest.approx(linear[:,k],abs=1e-7)
        assert errors(y,r)/1e-7==pytest.approx(angular[:,k],abs=1e-7)


def test_saved_audit_is_bound_to_each_route_and_uses_distinct_criteria(paths):
    from tools.lib.tape_archive import DATA
    report=json.loads((DATA/"tape"/"report.json").read_text())
    assert report["calibration_id"]==load_fingertips().record["calibration_id"]
    assert not report["motion_authorized"]
    for key, arms in (("paths",2),("alternatives",1)):
        assert len(report[key])==len(paths)
        for record in report[key]:
            row=paths[record["name"]]
            assert row["route_sha256"]==record["route_sha256"]
            assert record["samples"]>=len(row["offset_ms"])
            assert record["task_arms"]==arms and record["optimizer_converged"]
            assert (record["task_start_s"]==0)==(arms==2)
            assert record["collision"]==(record["min_clearance_mm"]<0)
            expected=(record["task_max_mm"]<=report["position_tolerance_mm"]
                      and record["task_max_deg"]<=report["rotation_tolerance_deg"]
                      and record["rate_ok"] and not record["collision"]
                      and record.get("opposing_contact_possible",True))
            assert record["geometry_pass"]==expected
    assert not report["paths"][-1]["swapped"] and report["alternatives"][-1]["swapped"]


def test_physics_reports_do_not_treat_free_space_or_contact_as_success():
    from tools.lib.tape_archive import DATA
    profile = load_fingertips().record["calibration_id"]
    surface, grasp = (json.loads((DATA/"tape"/(name+"_physics.json")).read_text())
                      for name in ("surface", "grasp"))
    for report in (surface, grasp):
        assert report["calibration_id"] == profile
        assert not report["physical_validation_passed"] and not report["motion_authorized"]
    assert len(surface["trials"]) == 39 and len(grasp["trials"]) == 24
    touch = {(x["name"], x["height_error_mm"]): x for x in surface["trials"]}
    assert touch["tape-04", 0]["fin_touch"]
    assert not touch["replan-tape-04", 0]["fin_touch"]
    assert touch["replan-tape-04", 3]["fin_touch"]
    pick = {(x["name"], x["friction"]): x for x in grasp["trials"]}
    assert not pick["grasp-40", 1]["retained"]
    assert pick["replan-grasp-40", 1]["retained"]
    assert not pick["replan-grasp-40", .3]["retained"]
    for trial in pick.values():
        assert trial["retained"] == (trial["last_half_second_hold_fraction"] == 1.)
