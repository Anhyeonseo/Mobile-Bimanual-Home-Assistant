"""Exercise the actual upgraded model, its offscreen camera and ray geometry."""
import math
import os

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL","egl")
mj = pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from tools.lib.physics_scene import LAYOUT, PROFILE
from tools.lib.sim_sensors import SimSensors
from tools.lib.upgrade_calibration import load_calibration
from tools.lib.upgrade_trials import CompliantPlant, prepare_upgrade


@pytest.fixture(scope="module")
def bench(tmp_path_factory):
    profile = load_profile(PROFILE)
    model,_ = prepare_upgrade(profile,tmp_path_factory.mktemp("sensor_bench"))
    return profile,model


@pytest.fixture
def plant(bench):
    profile,model = bench
    return CompliantPlant(profile,LAYOUT,model,bench=True)


@pytest.fixture
def sensors(plant):
    source = SimSensors(plant)
    try:
        yield source
    finally:
        source.close()


def test_optical_projection_and_scene_geometry(sensors):
    initial = sensors(20)
    assert set(initial)=={"rgbd","lidar"}
    stamp,frame = initial["rgbd"]
    assert stamp==20 and frame["frame_id"]=="color_camera_optical_frame"
    assert set(frame)=={"frame_id","rgb","depth_m","valid","K","base_from_optical"}
    rgb,depth = frame["rgb"],frame["depth_m"]
    assert rgb.shape==(240,320,3) and rgb.dtype==np.uint8
    assert depth.shape==(240,320) and depth.dtype==np.float32
    assert frame["valid"].dtype==np.bool_ and np.array_equal(frame["valid"],depth>0)
    assert np.isfinite(depth).all() and np.ptp(rgb)>100
    # Deproject actual depth images into the floor frame. The center lies
    # on the bench and the upper-right sample hits the floor beyond it.
    pose = frame["base_from_optical"]
    v,u = np.indices(depth.shape)
    rays = np.stack([u,v,np.ones_like(u)],axis=-1)@np.linalg.inv(frame["K"]).T
    xyz = (rays*depth[...,None])@pose[:3,:3].T+pose[:3,3]
    xyz[:,:,2] -= load_calibration()["ground_z_m"]
    top = np.abs(xyz[:,:,2]-.655)<.001
    assert np.count_nonzero(top)>10000 and top[120,160]
    assert xyz[60,200,2]==pytest.approx(0.,abs=.001)
    assert rgb[120,160,0]>rgb[120,160,1]>rgb[120,160,2]


def test_lidar_uses_the_reviewed_mount_and_moves_with_base(sensors,plant):
    sensors.set_enabled("rgbd",False)
    first = sensors(20)["lidar"][1]
    assert set(first)=={"frame_id","ranges_m","valid","angle_min_rad","angle_increment_rad",
                        "range_min_m","range_max_m","base_from_lidar"}
    assert first["frame_id"]=="lidar_a"
    ranges = first["ranges_m"]
    assert ranges.shape==(360,) and ranges.dtype==np.float32
    assert np.array_equal(ranges>0,first["valid"])
    assert ranges[0]==0. and np.isfinite(ranges).all()
    assert np.all((ranges[first["valid"]]>=.12)&(ranges[first["valid"]]<=3.5))
    # The scanner faces backward. Beam 188 sees the near face of the
    # 30 mm wide bench leg centred 460 mm along simulation world X.
    phi = math.radians(8)
    x = first["base_from_lidar"][0,3]
    assert first["angle_increment_rad"]==pytest.approx(math.pi/180)
    assert ranges[188]==pytest.approx((.46-.015-x)/math.cos(phi),abs=1e-5)
    plant.data.joint("base_x").qpos[0] = -.02
    second = sensors(220)["lidar"][1]
    assert second["ranges_m"][188]-ranges[188]==pytest.approx(.02/math.cos(phi),abs=1e-5)
    plant.data.joint("base_heading").qpos[0] = math.pi
    assert sensors(420)["lidar"][1]["ranges_m"][188]==0.


def test_only_fresh_frames_and_no_backfill_during_outage(sensors):
    assert set(sensors(20))=={"rgbd","lidar"}
    assert not sensors(20) and not sensors(100)
    assert set(sensors(120))=={"rgbd"}
    sensors.set_enabled("rgbd",False)
    assert set(sensors(220))=={"lidar"}
    sensors.set_enabled("lidar",False)
    assert not sensors(420)
    sensors.set_enabled("rgbd",True)
    sensors.set_enabled("lidar",True)
    assert not sensors(440)
    assert set(sensors(520))=={"rgbd"}
    newest = sensors(1040)
    assert newest.keys()=={"rgbd","lidar"} and all(t==1040 for t,_ in newest.values())
    assert not sensors(1040) and not sensors(1060)


def test_capture_does_not_advance_or_write_back_to_control(sensors,plant):
    def read_state():
        kind = mj.mjtState.mjSTATE_INTEGRATION
        buf = np.empty(mj.mj_stateSize(plant.model,kind))
        mj.mj_getState(plant.model,plant.data,buf,kind)
        return buf
    before = read_state()
    frames = sensors(0)
    np.testing.assert_array_equal(before,read_state())
    for _,frame in frames.values():
        with pytest.raises(TypeError):
            frame["injected"] = True
        for field in frame.values():
            if isinstance(field,np.ndarray):
                assert not field.flags.writeable
                with pytest.raises(ValueError):
                    field.setflags(write=True)
    saved = frames["rgbd"][1]["rgb"].copy()
    plant.data.joint("base_x").qpos[0] = -.10
    moved = sensors(200)["rgbd"][1]["rgb"]
    assert not np.array_equal(saved,moved)
    np.testing.assert_array_equal(saved,frames["rgbd"][1]["rgb"])


@pytest.mark.parametrize("invalid",[True,-1,1.2,None,99])
def test_clock_must_be_monotonic_ms(sensors,invalid):
    sensors.set_enabled("rgbd",False)
    sensors(100)
    with pytest.raises(ValueError):
        sensors(invalid)


def test_session_teardown_and_signal_validation(sensors):
    with pytest.raises(ValueError):
        sensors.set_enabled("rgbd",1)
    with pytest.raises(ValueError):
        sensors.set_enabled("camera",False)
    sensors.close()
    sensors.close()
    with pytest.raises(RuntimeError):
        sensors(0)


def test_calibration_mismatch_rejected(plant):
    site = plant.model.site("color_camera_optical_frame")
    origin = site.pos.copy()
    try:
        site.pos[2] += .01
        with pytest.raises(ValueError,match="camera site"):
            SimSensors(plant)
    finally:
        site.pos[:] = origin
