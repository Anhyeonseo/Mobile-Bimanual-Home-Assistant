"""Measure optical and scan errors against the unperturbed MuJoCo bench."""
from dataclasses import replace
import math
import os

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL","egl")
mj = pytest.importorskip("mujoco")

from test_sim_sensors import bench, plant  # reuse the assembled, unmodified fixture
from tools.lib.realism import Realism
from tools.lib.sim_sensors import SimSensors
from tools.lib.upgrade_calibration import load_calibration


def capture(plant, errors=None, *, steps=1, camera=True):
    source = SimSensors(plant,realism=errors)
    try:
        source.set_enabled("rgbd",camera)
        return [source(20+200*i) for i in range(steps)]
    finally:
        source.close()


def assert_same(first,second):
    assert first.keys()==second.keys()
    for channel,(stamp,frame) in first.items():
        other_stamp,other = second[channel]
        assert other_stamp==stamp and frame.keys()==other.keys()
        for key,value in frame.items():
            if isinstance(value,np.ndarray):
                assert value.dtype==other[key].dtype
                np.testing.assert_array_equal(value,other[key])
            else:
                assert value==other[key]


def test_zero_error_profile_preserves_ideal_output(plant):
    ideal = capture(plant)[0]
    assert_same(ideal,capture(plant,Realism(seed=734))[0])
    with pytest.raises(TypeError,match="Realism"):
        SimSensors(plant,realism={"seed":0})


def test_seeds_replay_and_noise_sources_are_independent(plant):
    errors = Realism.preset("typical",seed=24)
    before = plant.data.qpos.copy()
    a,b = capture(plant,errors,steps=2)
    x,y = capture(plant,errors,steps=2)
    assert_same(a,x)
    assert_same(b,y)
    other = capture(plant,replace(errors,seed=25))[0]
    for channel,field in (("rgbd","rgb"),("rgbd","depth_m"),("lidar","ranges_m")):
        initial = a[channel][1][field]
        assert not np.array_equal(initial,b[channel][1][field])
        assert not np.array_equal(initial,other[channel][1][field])
    # Suppressing RGB-D captures or varying image noise does not shift lidar.
    scans = capture(plant,replace(errors,rgb_sigma_dn=0.),camera=False,steps=2)
    assert_same({"lidar":a["lidar"]},scans[0])
    assert_same({"lidar":b["lidar"]},scans[1])
    no_colour = capture(plant,replace(errors,rgb_sigma_dn=0.))[0]
    np.testing.assert_array_equal(a["rgbd"][1]["depth_m"],no_colour["rgbd"][1]["depth_m"])
    np.testing.assert_array_equal(before,plant.data.qpos)
    for _,frame in a.values():
        for value in frame.values():
            if isinstance(value,np.ndarray):
                with pytest.raises(ValueError):
                    value.setflags(write=True)


def deproject(frame):
    z = frame["depth_m"]
    y,x = np.indices(z.shape)
    rays = np.stack((x,y,np.ones_like(x)),axis=-1)@np.linalg.inv(frame["K"]).T
    transform = frame["base_from_optical"]
    return (rays*z[...,None])@transform[:3,:3].T+transform[:3,3]


@pytest.mark.parametrize("position,angle",[(.002,0.),(0.,.006)])
def test_mount_errors_are_persistent_at_the_viewpoint_without_leaking_true_pose(plant,position,angle):
    errors = Realism(seed=123,mount_position_sigma_m=position,mount_angle_sigma_rad=angle)
    ideal = capture(plant)[0]
    a,b = capture(plant,errors,steps=2)
    for channel,field in (("rgbd","base_from_optical"),("lidar","base_from_lidar")):
        frame = a[channel][1]
        assert frame.keys()==ideal[channel][1].keys()
        np.testing.assert_array_equal(frame[field],ideal[channel][1][field])
        for name,item in frame.items():
            if isinstance(item,np.ndarray):
                np.testing.assert_array_equal(item,b[channel][1][name])
    # A real viewpoint change moves both silhouette and depth while the
    # calibrated pose still places the tabletop at the wrong height.
    frame = a["rgbd"][1]
    assert np.count_nonzero(frame["rgb"]!=ideal["rgbd"][1]["rgb"])>1000
    top = .655+load_calibration()["ground_z_m"]
    point = deproject(frame)[120,160]
    assert abs(point[2]-top)>.0001
    scan = a["lidar"][1]
    assert scan["valid"][188]
    assert abs(scan["ranges_m"][188]-ideal["lidar"][1]["ranges_m"][188])>1e-5
    if position:
        # Verify the actual physical offset, not just a changed returned pose.
        shift = np.random.default_rng([123,10]).normal(0.,position,3)
        assert point[2]+shift[2]==pytest.approx(top,abs=2e-5)
        side = np.random.default_rng([123,11]).normal(0.,position,3)
        face = (.46-.015-scan["base_from_lidar"][0,3]-side[0])/math.cos(math.radians(8))
        assert scan["ranges_m"][188]==pytest.approx(face,abs=1e-5)


def test_range_dependent_depth_and_rgb_statistics(plant):
    errors = Realism(seed=71,depth_sigma_at_1m_m=.003,rgb_sigma_dn=2.)
    clean = capture(plant)[0]["rgbd"][1]
    frame = capture(plant,errors)[0]["rgbd"][1]
    z = clean["depth_m"]
    valid = frame["valid"] & clean["valid"]
    delta = frame["depth_m"]-z
    normalized = delta[valid]/z[valid]**2
    assert normalized.std()==pytest.approx(.003,rel=.025)
    assert abs(normalized.mean())<.00005
    assert delta[valid & (z>1.5)].std()>5*delta[valid & (z<.7)].std()
    rgb = clean["rgb"]
    mask = (rgb>10)&(rgb<245)
    dn = frame["rgb"].astype(float)-rgb
    assert dn[mask].std()==pytest.approx(2.,rel=.04)
    assert frame["rgb"].dtype==np.uint8


def test_depth_quantization_and_missing_samples(plant):
    errors = Realism(seed=44,depth_quantum_m=.001,depth_dropout=.17)
    clean = capture(plant)[0]["rgbd"][1]
    frame = capture(plant,errors)[0]["rgbd"][1]
    valid,z = frame["valid"],frame["depth_m"]
    assert not np.any(valid & ~clean["valid"])
    assert 1-valid.sum()/clean["valid"].sum()==pytest.approx(.17,abs=.008)
    assert z.dtype==np.float32 and np.array_equal(z>0,valid)
    assert np.all(z[~valid]==0.)
    np.testing.assert_allclose(z[valid],np.rint(clean["depth_m"][valid]/.001)*.001,atol=1e-6)
    np.testing.assert_array_equal(frame["rgb"],clean["rgb"])


def test_lidar_statistics_and_occlusion(plant):
    errors = Realism(seed=48,lidar_sigma_m=.003,lidar_relative_sigma=.02,lidar_dropout=.14)
    clean = capture(plant,camera=False)[0]["lidar"][1]
    actual = capture(plant,errors,steps=180,camera=False)
    scans = np.array([f["lidar"][1]["ranges_m"] for f in actual])
    valid = np.array([f["lidar"][1]["valid"] for f in actual])
    assert not np.any(valid & ~clean["valid"])
    assert np.array_equal(valid,scans>0.) and np.all(scans[~valid]==0.)
    assert np.all((scans[valid]>=SimSensors.MIN_M)&(scans[valid]<=SimSensors.MAX_M))
    assert 1-valid.sum()/(len(actual)*clean["valid"].sum())==pytest.approx(.14,abs=.024)
    z = clean["ranges_m"]
    delta = scans-z
    near,far = valid & (z<.5),valid & (z>=.5)
    assert delta[near].std()==pytest.approx(.003,rel=.08)
    relative = delta[far]/np.broadcast_to(z,scans.shape)[far]
    assert relative.std()==pytest.approx(.02,rel=.1)
