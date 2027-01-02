"""Ray-box tests for measuring in a stationary cabinet frame."""
import numpy as np
import pytest

pytest.importorskip("cv2")
Rotation = pytest.importorskip("scipy.spatial.transform").Rotation
from so101_arm_bridge.policy_io import SensorFrame
from tools.lib.cabinet_registration import cabinet_position, cabinet_travel
from tools.lib.d415_near import near_profile


def _observation(travel, dz, *, object_shift=(0., 0.), missing=None):
    # Intersect native stereo rays with the two full boxes. Render with a
    # displaced, tilted camera while passing the nominal calibration onward.
    cfg = near_profile()[2]
    base, ext = cfg["base_from_optical"], cfg["color_from_depth"]
    color = base[:3, 3] + [.004, -.003+travel, .007]
    rotation = Rotation.from_rotvec([.01, -.014, .017]).as_matrix() @ base[:3, :3]
    origin = color + rotation @ ext[:3, 3]
    k = cfg["depth_K"]
    v, u = np.mgrid[:360, :640]
    rays = np.stack(((u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(u)), axis=2)
    rays = rays @ (rotation @ ext[:3, :3]).T
    table = .736
    depth = np.full(v.shape, np.inf)
    seam = .09
    for left, right, top in ((-.35, seam, table), (seam, .4, table+dz)):
        lo = ([.259, left, -.07]-origin)/rays
        hi = ([.712, right, top]-origin)/rays
        start, end = np.minimum(lo, hi).max(axis=2), np.maximum(lo, hi).min(axis=2)
        depth = np.minimum(depth, np.where(start < end, start, np.inf))
    valid = np.isfinite(depth)
    if missing == "front":
        valid &= abs(origin[0]+depth*rays[:, :, 0]-.259) > .005
    if missing == "seam":
        valid &= abs(origin[1]+depth*rays[:, :, 1]-seam) > .008
    if missing == "stereo":
        valid[:] = False
    rng = np.random.default_rng(130)
    frames = []
    for t in (0, 100, 200):
        sample = np.where(valid, depth+rng.normal(0., .0006, depth.shape), 0.)
        good = valid & (rng.random(depth.shape) > .07)
        data = dict(**cfg, native_m=sample.astype(np.float32), native_valid=good)
        frames.append(SensorFrame(t, data))
    p = np.array([.383+object_shift[0], .008+travel+object_shift[1], table+(dz if travel else 0.)])
    return frames, (rotation.T @ (p-color), rotation[2])


@pytest.mark.parametrize("dz", [-.006, -.010, -.016])
@pytest.mark.parametrize("travel", [.18, .18/1.04])
def test_camera_catches_biased_encoder_before_lower_and_after_release(dz, travel):
    source, foot = _observation(0., dz)
    start = cabinet_position(source, 280, foot, dz)
    final, placed = _observation(travel, dz)
    measured = cabinet_travel(final, 280, foot, dz, start)
    delta = cabinet_position(final, 280, placed, dz, destination=True) - start
    for estimate in (measured, delta):
        np.testing.assert_allclose(estimate, [0., travel], atol=.0006)
        assert (np.linalg.norm(estimate-[0., .18]) <= .005) == (travel == .18)


def test_object_shift_during_release_is_independent_of_base_travel():
    source, foot = _observation(0., -.010)
    start = cabinet_position(source, 280, foot, -.010)
    final, placed = _observation(.18, -.010, object_shift=(.008, -.006))
    measured = cabinet_travel(final, 280, foot, -.010, start)
    delta = cabinet_position(final, 280, placed, -.010, destination=True) - start
    np.testing.assert_allclose(measured, [0., .18], atol=.0006)
    np.testing.assert_allclose(delta, [.008, .174], atol=.0006)


@pytest.mark.parametrize("fault", ["stereo", "front", "seam", "stale", "calibration", "flat"])
def test_missing_or_inconsistent_geometry_cannot_confirm_travel(fault):
    frames, foot = _observation(0., 0. if fault == "flat" else -.010, missing=fault)
    if fault == "calibration":
        frames[1].payload["depth_K"] = np.eye(3)
    with pytest.raises(ValueError):
        cabinet_position(frames, 400 if fault == "stale" else 280, foot, -.010)


@pytest.mark.parametrize("dock", [True, False])
@pytest.mark.parametrize("offset", [-.008, 0., .008])
def test_folded_registration_tracks_docking_and_return_drift(dock, offset):
    from tools.lib.cabinet_registration import cabinet_home

    # Independent nominal-frame intercept for the same displaced camera as
    # _observation. The object detector does not participate in these views.
    orientation = Rotation.from_rotvec([.01, -.014, .017]).as_matrix()
    position = near_profile()[2]["base_from_optical"][:3, 3]
    dz = -.012
    axis = orientation[2]
    surface = position[2]+(.736-position[2]-.007-axis[:2] @ ([.4, 0.]-position[:2]))/axis[2]
    survey = (surface, dz)
    start, _ = _observation(.09, dz)
    end, _ = _observation((0. if dock else .09)+offset, dz)
    a = cabinet_home(start, 280, survey)
    b = cabinet_home(end, 280, survey, dock=dock)
    np.testing.assert_allclose(b-a, [0., (-.09 if dock else 0.)+offset], atol=.0006)
