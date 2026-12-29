"""Raw D415 near-mode adapter checks. No SDK, ROS node or device access."""
import json
from pathlib import Path

import numpy as np
import pytest

from tools.lib.d415_near import DEVICE, near_frame, near_profile
from tools.lib.fingertip_calibration import s2


def _inputs():
    return (np.zeros((480, 640, 3), np.uint8), np.zeros((360, 640), np.uint16),
            dict(near_profile()[0]))


@pytest.mark.parametrize("error", ["identity", "color_size", "color_type", "depth_size", "depth_type"])
def test_near_adapter_rejects_foreign_inputs(error):
    bgr, raw, identity = _inputs()
    if error == "identity":
        identity["device_id_hash"] = "unknown"
    elif error == "color_size":
        bgr = bgr[:360]
    elif error == "color_type":
        bgr = bgr.astype(np.float32)
    elif error == "depth_size":
        raw = np.zeros((480, 640), np.uint16)  # already aligned, not a native stream
    else:
        raw = raw.astype(np.float32)
    with pytest.raises(ValueError):
        near_frame(bgr, raw, identity)


def test_unobserved_and_out_of_range_pixels_stay_invalid():
    bgr, raw, identity = _inputs()
    bgr[15, 20] = [5, 10, 20]
    raw[180, :5] = [0, 1, 239, 3501, 65535]
    frame = near_frame(bgr, raw, identity)
    bgr[15, 20] = 0
    np.testing.assert_array_equal(frame["rgb"][15, 20], [20, 10, 5])
    assert not frame["valid"].any() and not frame["native_valid"].any()
    assert not frame["depth_m"].any() and not frame["native_m"].any()


def test_single_native_ray_uses_extrinsic_and_keeps_closer_surface():
    bgr, raw, identity = _inputs()
    raw[160, 320] = 300
    raw[160, 331] = 600
    frame = near_frame(bgr, raw, identity)
    assert frame["native_valid"].sum() == 2
    assert np.isclose(frame["native_m"][160, 320], .3, atol=1e-7)
    # Both rays project to the same nearest RGB pixel with the recorded D415
    # factory calibration. Compute them independently from the raw metadata.
    record = json.loads(DEVICE.read_bytes())["sdk_calibration"]
    kd, kc = record["native_depth_intrinsics"], record["color_intrinsics"]
    transform = np.array(record["color_optical_from_depth_optical"])
    pixels, depths = [], []
    for col in (320, 331):
        z = raw[160, col]*record["depth_scale_m"]
        x, y, d, _ = transform @ [(col-kd["ppx"])*z/kd["fx"], (160-kd["ppy"])*z/kd["fy"], z, 1.]
        pixels.append((round(kc["fy"]*y/d+kc["ppy"]), round(kc["fx"]*x/d+kc["ppx"])))
        depths.append(d)
    assert pixels[0] == pixels[1] and frame["valid"][pixels[0]]
    assert np.isclose(frame["depth_m"][pixels[0]], min(depths), atol=1e-7)
    assert not frame["valid"][160, 320]


def test_profile_cannot_be_modified_through_prior_frame():
    frame = near_frame(*_inputs())
    with pytest.raises(TypeError):
        near_profile()[0]["stream_profile_id"] = "changed"
    with pytest.raises(TypeError):
        near_profile()[2]["K"] = np.eye(3)
    for key in ("K", "depth_K", "color_from_depth", "base_from_optical"):
        with pytest.raises(ValueError):
            frame[key][0, 0] = 0
        with pytest.raises(ValueError):
            frame[key].setflags(write=True)


@pytest.mark.parametrize("capture", [
    "01_mixed_objects", "02_mixed_objects", "03_similar_objects", "04_similar_objects",
    "05_remote_only", "06_remote_only", "07_same_objects", "08_same_objects",
    "09_misc_objects", "10_misc_objects"])
def test_archived_near_raw_image_agrees_with_sdk_on_shared_pixels(capture):
    folder = Path(__file__).resolve().parents[3]/"captures/tabletop_rgbd_20261101"/capture
    if not (folder/"depth_native.png").is_file():
        pytest.skip("optional original D415 capture is unavailable")
    image = pytest.importorskip("PIL.Image")
    meta = json.loads((folder/"metadata.json").read_bytes())
    identity, scale, cfg = near_profile()
    serial = dict(scheme="realsense_serial_v1", serial=meta["device"]["serial"])
    assert s2.digest(serial) == identity["device_id_hash"]
    record = json.loads(DEVICE.read_bytes())["sdk_calibration"]
    for key in ("color_intrinsics", "native_depth_intrinsics", "depth_scale_m"):
        assert meta[key] == record[key]
    ext = meta["depth_to_color"]
    transform = np.eye(4)
    transform[:3, :3] = np.reshape(ext["rotation_column_major"], (3, 3), order="F")
    transform[:3, 3] = ext["translation_m"]
    np.testing.assert_allclose(transform, cfg["color_from_depth"], atol=2e-9, rtol=0.)
    with image.open(folder/"color.png") as color, image.open(folder/"depth_native.png") as raw:
        frame = near_frame(np.asarray(color)[:, :, ::-1], np.asarray(raw, dtype=np.uint16), identity)
    with image.open(folder/"depth_aligned.png") as aligned:
        sdk = np.asarray(aligned)*scale
    native = frame["native_m"]
    if capture == "08_same_objects":
        assert np.count_nonzero((native > 0) & (native < .300)) > 500
    shared = (sdk > 0) & frame["valid"]
    assert shared.sum() > .9*np.count_nonzero(sdk)
    # The SDK keeps native Z while this adapter reports optical Z. Footprint
    # rasterization also differs at depth discontinuities.
    assert np.median(abs(sdk[shared]-frame["depth_m"][shared])) < .002
