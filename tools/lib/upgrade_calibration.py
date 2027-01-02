"""Offline D415 and lift transfer for the SO101 elbow-roll + stock ParaFlex BOM.

All poses here are in base_link, not the floor frame of the MuJoCo scene.
Angles are absolute model angles. No legacy control or encoder offsets apply.
"""
from __future__ import annotations

import json
from pathlib import Path
import numpy as np

from home_robot_tasks import camera_evidence, s2_development, s2_geometry as s2
from so101_arm_bridge.hardware_profile import load_profile as load_motors
from . import elbow_assets, paraflex_assets

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "config/robot/elbow_paraflex.calibration.json"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow", "elbow_roll", "wrist_pitch", "wrist_roll")


def _xyz(value, length, name):
    a = np.asarray(value)
    if (a.shape != (length,) or a.dtype.kind not in "iuf" or
            any(isinstance(x, (bool, np.bool_)) for x in value) or not np.isfinite(a).all()):
        raise ValueError(f"{name} requires {length} finite numbers")
    return a.astype(float)


def build_profile(root=ROOT):
    """Transfer only the unchanged parts of the original joint fit."""
    root = Path(root)
    config = root / "config"
    geometry = s2.load_geometry(config / "home_assistant/official_geometry.json")
    original = s2_development.released_profile(root, geometry)
    if (original["source_frame"] != "color_camera_optical_frame" or
            original["target_frame"] != "base_link" or
            original["provenance"] != "measured_joint_camera_arm_lift_calibration"):
        raise ValueError("expected the measured fixed color camera in base_link")
    streams = {}
    for mode in ("near", "wide", "legacy"):
        record, evidence = camera_evidence.load_capture_profile(root, mode)
        s2_development.validate(record, geometry)
        sdk = evidence["sdk_calibration"]
        intrinsics = sdk["color_intrinsics"]
        if (record.get("base_profile_id", record["calibration_id"]) != original["calibration_id"]
                or record["base_from_optical"] != original["base_from_optical"]
                or record["camera_device"]["device_id_hash"] != original["camera_device"]["device_id_hash"]
                or sdk["aligned_depth_intrinsics"] != intrinsics or any(intrinsics["coeffs"])):
            raise ValueError(f"incompatible {mode} D415 stream")
        streams[mode] = dict(identity=record["camera_device"], intrinsics=intrinsics,
                             depth_scale_m=sdk["depth_scale_m"], source_id=record["calibration_id"])

    motors = load_motors(config / "robot/g474_orin.json")
    fixture = json.loads((config / "robot/physics_fixture.json").read_text())
    if (fixture["calibrated"] is not False or elbow_assets.REVISION not in fixture["arm_geometry"]
            or tuple(r["joint"] for r in fixture["arm"]) != JOINTS):
        raise ValueError("expected the uncalibrated elbow-roll fixture")
    chain = [{k: row[k] for k in ("joint", "offset_m", "axis", "range_rad")} for row in fixture["arm"]]
    arms = {}
    for bus, side in enumerate(s2.ARMS):
        entries = motors.axes[7*bus:7*bus+7]
        if [a.motor_id for a in entries] != [1, 2, 3, 11, 4, 5, 6]:
            raise ValueError(f"{side} bus differs from the elbow-roll BOM")
        # Both published mount matrices already contain the lift-zero offset.
        # The right one also includes the fitted right base correction.
        arms[side] = dict(bus=bus, motor_ids=[a.motor_id for a in entries],
                          base_from_arm_at_lift_zero=original["arms"][side]["base_from_arm_at_lift_zero"],
                          encoder_alignment=None, measured_joint_limits=None,
                          measured_jaw_curve=None, measured_tool_transform=None)
    source_lift = original["lift"]
    profile = dict(
        schema_version=1, record_kind="offline_elbow_roll_paraflex", motion_authorized=False,
        calibrated=False, physical_validation_passed=False, frame="base_link",
        source_calibration_id=original["calibration_id"], ground_z_m=original["ground_z_m"],
        elbow_revision=elbow_assets.REVISION, assembly_stl=elbow_assets.ASSEMBLY,
        paraflex_revision=paraflex_assets.REVISION, hardware_crc32=motors.crc32,
        camera=dict(frame=original["source_frame"], base_from_optical=original["base_from_optical"],
                    streams=streams, mount_verified=False),
        lift=dict(axis_base=source_lift["axis_base"], meters_per_count=source_lift["meters_per_count"],
                  origin_raw=None, zero_in_mount=True, model_range_m=[0., .60]),
        arms=arms, chain=chain,
        tool=dict(reference="unloaded_parallel_grasp_center",
                  roll_to_mount_m=fixture["tool"]["roll_to_mount_m"],
                  mount_to_tcp_m=fixture["tool"]["mount_to_tcp_m"],
                  simulated_max_width_m=fixture["tool"]["max_width_m"]))
    profile["calibration_id"] = "elbow-pf-" + s2.digest(profile)[:24]
    return profile


def load_calibration(path=PROFILE):
    """Reject old geometry, changed parameters or an edited commissioning flag."""
    profile = json.loads(Path(path).read_text())
    if s2.digest(profile) != s2.digest(build_profile()):
        raise ValueError("stale or modified elbow calibration, regenerate from verified sources")
    return profile


def _offline(profile):
    if (profile.get("record_kind") != "offline_elbow_roll_paraflex"
            or profile.get("motion_authorized") is not False or profile.get("calibrated") is not False):
        raise ValueError("offline elbow calibration required")


def arm_poses(profile, side, q_rad, lift_m):
    """Return hinge frames after each local rotation followed by the nominal TCP."""
    _offline(profile)
    if side not in s2.ARMS:
        raise ValueError("side must be left or right")
    q = _xyz(q_rad, 6, "absolute model angles")
    lift = profile["lift"]
    lo, hi = lift["model_range_m"]
    if (isinstance(lift_m, (bool, np.bool_)) or not isinstance(lift_m, (float,int,np.floating,np.integer))
            or not lo <= lift_m <= hi):
        raise ValueError("lift outside offline range")
    frame = s2.rigid(profile["arms"][side]["base_from_arm_at_lift_zero"]).copy()
    frame[:3, 3] += np.asarray(lift["axis_base"]) * lift_m
    frames = {}
    for row, angle, name in zip(profile["chain"], q, JOINTS, strict=True):
        lower, upper = row["range_rad"]
        if row["joint"] != name or not lower <= angle <= upper:
            raise ValueError(f"wrong order or angle outside model range for {name}")
        local = s2.rotation(row["axis"], float(angle))
        local[:3, 3] = row["offset_m"]
        frame = frame @ local
        frames[name] = frame
    # Roll faces in the CAD are slightly inclined. The jaw opening axis at
    # model zero is the projection of +Y into the plane of the horn.
    x = np.asarray(profile["chain"][-1]["axis"], dtype=float)
    x /= np.linalg.norm(x)
    z = np.cross(x, [0., 1., 0.])
    z /= np.linalg.norm(z)
    local = np.eye(4)
    local[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    tool = profile["tool"]
    local[:3, 3] = x * (tool["roll_to_mount_m"] + tool["mount_to_tcp_m"])
    frames["tcp"] = frame @ local
    return frames


def tcp_pose(profile, side, q_rad, lift_m):
    return arm_poses(profile, side, q_rad, lift_m)["tcp"]


def optical_to_base(profile, optical_xyz_m):
    _offline(profile)
    point = _xyz(optical_xyz_m, 3, "optical XYZ")
    return np.asarray(s2.optical_to_base(profile["camera"]["base_from_optical"], point.tolist()))


def aligned_pixel_to_base(profile, mode, identity, pixel_uv, depth_m):
    """Only registered color pixels and optical Z in metres, never native depth pixels."""
    _offline(profile)
    stream = profile["camera"]["streams"].get(mode)
    if stream is None or identity != stream["identity"]:
        raise ValueError("D415 stream identity mismatch")
    k = stream["intrinsics"]
    u, v = _xyz(pixel_uv, 2, "aligned pixel")
    if not (0 <= u < k["width"] and 0 <= v < k["height"]):
        raise ValueError("pixel outside color image")
    z = s2.number(depth_m, "color optical depth in metres")
    return optical_to_base(profile, [(u-k["ppx"])*z/k["fx"], (v-k["ppy"])*z/k["fy"], z])
