"""Numerical checks for the offline profile, never field measurements."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .upgrade_calibration import (
    ROOT, JOINTS, aligned_pixel_to_base, arm_poses, load_calibration, s2, tcp_pose,
)
from .upgrade_ik import solve_tcp


def compare_lengths(profile):
    """Compare the stock model's joint datums against the 4-part elbow mod."""
    old = s2.load_geometry(ROOT / "config/home_assistant/official_geometry.json")
    stock = s2.arm_transforms(old, dict.fromkeys(s2.JOINTS, 0.))
    names = {j["name"]: j["child"]["link"] for j in old["arm_joints"]}
    previous = [stock[names[j]] for j in ("shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")]
    previous.append(stock["gripper_frame_link"])
    new = arm_poses(profile, "left", [0.]*6, 0.)
    current = [new[j] for j in ("shoulder_lift", "elbow", "wrist_pitch", "wrist_roll", "tcp")]

    def distances(frames, pitch_axis):
        shoulder, elbow, pitch, roll, tcp = (t[:3, 3] for t in frames)
        axis = frames[2][:3, :3] @ pitch_axis
        axis /= np.linalg.norm(axis)
        return dict(shoulder_to_elbow_mm=float(np.linalg.norm(shoulder-elbow)*1000),
                    elbow_to_wrist_pitch_mm=float(np.linalg.norm(elbow-pitch)*1000),
                    wrist_roll_origin_to_tcp_mm=float(np.linalg.norm(tcp-roll)*1000),
                    wrist_pitch_axis_to_tcp_mm=float(np.linalg.norm(np.cross(tcp-pitch, axis))*1000))

    return dict(at_zero_model_angles=True, stock_tcp="gripper_frame_link",
                new_tcp=profile["tool"]["reference"],
                stock=distances(previous, [0., 0., 1.]),
                elbow_paraflex=distances(current, profile["chain"][4]["axis"]))


def verify_model(model):
    """Use MuJoCo as independent synthetic observations for both arm chains."""
    import mujoco as mj
    profile = load_calibration()
    camera = profile["camera"]
    data = mj.MjData(model)
    rows = []
    floor_z = profile["ground_z_m"]
    for side, sign in (("left", 1), ("right", -1)):
        for h, angles in ((.05, [0.]*6), (.20, [-.18*sign,.20,-.25,.37,-.22,.30]),
                          (.30, [-.07*sign,-.09,.17,-.43,.24,-.29])):
            mj.mj_resetData(model, data)
            data.joint("lift").qpos[0] = h
            for key, v in zip(JOINTS, angles, strict=True):
                data.joint(f"{side}_{key}").qpos[0] = v
            mj.mj_forward(model, data)

            def pose(site_name):
                site = data.site(site_name)
                result = np.eye(4)
                result[:3, :3] = site.xmat.reshape(3, 3)
                result[:3, 3] = site.xpos
                result[2, 3] += floor_z
                return result

            measured = pose(side+"_tcp")
            optical = pose(camera["frame"])
            if not np.allclose(optical, camera["base_from_optical"], atol=1e-9, rtol=0):
                raise ValueError("fixed D415 pose changed with arm or lift")
            fk = tcp_pose(profile, side, angles, h)
            if not np.allclose(measured, fk, atol=1e-9, rtol=0):
                raise ValueError(f"{side} FK does not match MuJoCo")
            point = (np.linalg.inv(optical) @ measured)[:3, 3]
            target = measured.copy()
            pixels = {}
            for mode, stream in camera["streams"].items():
                k = stream["intrinsics"]
                u = point[0] / point[2] * k["fx"] + k["ppx"]
                v = point[1] / point[2] * k["fy"] + k["ppy"]
                target[:3, 3] = aligned_pixel_to_base(
                    profile, mode, stream["identity"], [u, v], float(point[2]))
                if not np.allclose(target[:3, 3], measured[:3, 3], atol=1e-9, rtol=0):
                    raise ValueError(f"{mode} projection mismatch")
                pixels[mode] = [float(u), float(v)]
            # Orientation is independently provided here. A pixel has no grasp orientation.
            seed = np.asarray(angles) + [.04, -.03, .025, .04, -.025, .02]
            ik = solve_tcp(profile, side, target, h, seed)
            for key, angle in zip(JOINTS, ik["q_rad"], strict=True):
                data.joint(f"{side}_{key}").qpos[0] = angle
            mj.mj_forward(model, data)
            solved = pose(side+"_tcp")
            pos = float(np.linalg.norm(solved[:3, 3] - measured[:3, 3])*1000)
            rotation = Rotation.from_matrix(solved[:3, :3].T @ measured[:3, :3]).magnitude()
            if not (pos <= .1 and rotation <= .001):
                raise ValueError("IK disagrees with compiled model")
            rows.append(dict(side=side, lift_m=h, q_rad=angles, base_from_tcp=measured.tolist(),
                             pixel_uv=pixels, depth_m=float(point[2]), ik=ik,
                             mj_position_error_mm=pos, mj_orientation_error_rad=float(rotation)))
    return dict(calibration_id=profile["calibration_id"], source_id=profile["source_calibration_id"],
                synthetic=True, physical_validation_passed=False, motion_authorized=False,
                dimensions=compare_lengths(profile), camera_projection_checks=sum(len(r["pixel_uv"]) for r in rows),
                arms_checked=len(rows), samples=rows)
