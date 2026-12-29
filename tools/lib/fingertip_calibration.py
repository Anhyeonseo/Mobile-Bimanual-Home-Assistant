"""Offline S2 → elbow-roll/ParaFlex tool frames. No motor input or output."""
from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
from home_robot_tasks.so101_jaw import load_stock_jaw

from .upgrade_calibration import JOINTS, ROOT, load_calibration, s2, s2_development, tcp_pose

PROFILE = ROOT / "config/robot/elbow_paraflex.fingertips.json"


def legacy_source():
    geometry = s2.load_geometry(ROOT / "config/home_assistant/official_geometry.json")
    return geometry, s2_development.released_profile(ROOT, geometry)


def stock_tip_in_gripper_frame():
    """Historical contact planner's distal fixed vertex, in gripper_frame_link."""
    jaw = load_stock_jaw(ROOT / "config/home_assistant/official_sources/so101_new_calib.urdf",
                         ROOT / "ros2_ws/src/so101_description/meshes")
    return jaw.fixed_vertices[np.argmax(jaw.fixed_vertices[:, 2])].copy()


def stock_tip_xyz(geometry, source, side, model_rad, lift_m):
    """Historical fixed finger in base_link. The moving jaw does not affect this point."""
    lift = s2.number(lift_m, "legacy lift height")
    if not 0 <= lift <= source["lift"]["travel_m"]:
        raise ValueError("legacy lift outside stock travel")
    mount = s2.rigid(source["arms"][side]["base_from_arm_at_lift_zero"]).copy()
    mount[:3, 3] += np.asarray(source["lift"]["axis_base"]) * lift
    frame = s2.arm_transforms(geometry, model_rad)["gripper_frame_link"]
    return (mount @ frame @ np.r_[stock_tip_in_gripper_frame(), 1.])[:3]


def _posture_seed(geometry, profile, angles):
    """Match the stock joint axes in the mount frame at model zero, for comparison only."""
    stock = s2.arm_transforms(geometry, dict.fromkeys(s2.JOINTS, 0.))
    joints = {j["name"]: j for j in geometry["arm_joints"]}
    # The stock gripper has no arm equivalent. Insert a neutral elbow roll.
    result = [0.] * len(JOINTS)
    for i, name, key in zip((0, 1, 2, 4, 5), s2.UPSTREAM[:-1], s2.JOINTS[:-1], strict=True):
        j = joints[name]
        axis = stock[j["child"]["link"]][:3, :3] @ np.fromstring(j["axis"]["xyz"], sep=" ")
        alignment = float(axis @ profile["chain"][i]["axis"])
        if abs(alignment) < .99:
            raise ValueError(f"stock and upgraded {name} axes do not correspond")
        result[i] = angles[key] if alignment > 0 else -angles[key]
    return result


def _record(profile, x, y):
    """Rebuild all derived fields, including the two actual S2 reference postures."""
    geometry, source = legacy_source()
    if source["calibration_id"] != profile["source_calibration_id"]:
        raise ValueError("wrong S2 source")
    raw = {side: arm["reference_raw"] for side, arm in source["arms"].items()}
    original = s2_development.evaluate(source, geometry, raw, 0.)["base_from_tcp"]
    home = {}
    offset = np.eye(4)
    offset[0, 3] = x
    for side in s2.ARMS:
        angles = s2.model_angles(raw[side], source["arms"][side]["alignment"])
        q = _posture_seed(geometry, profile, angles)
        tcp = tcp_pose(profile, side, q, 0.)
        midpoint = (tcp @ offset)[:3, 3]
        old_tcp = np.array(original[side])[:3, 3]
        old_tip = stock_tip_xyz(geometry, source, side, angles, 0.)
        home[side] = dict(stock_fixed_tcp_xyz_m=old_tcp.round(10).tolist(),
                          stock_fixed_tip_xyz_m=old_tip.round(10).tolist(),
                          new_model_q_rad=q, grasp_center_xyz_m=tcp[:3, 3].round(10).tolist(),
                          tip_midpoint_xyz_m=midpoint.round(10).tolist(),
                          delta_from_stock_tip_xyz_m=(midpoint-old_tip).round(10).tolist())
    tool = profile["tool"]
    result = dict(
        schema_version=1, record_kind="offline_neutral_fingertips", frame="base_link",
        motion_authorized=False, calibrated=False, physical_validation_passed=False,
        source_calibration_id=source["calibration_id"], upgrade_calibration_id=profile["calibration_id"],
        elbow_revision=profile["elbow_revision"], paraflex_revision=profile["paraflex_revision"],
        joint_order=list(JOINTS), stock_tcp_definition=source["tcp_definition"],
        stock_reference="distal fixed jaw vertex used by the stock contact planner",
        stock_tip_in_gripper_frame_m=stock_tip_in_gripper_frame().round(12).tolist(),
        new_reference="midpoint of inner Fin Ray tip sites at zero passive deflection",
        axes=dict(approach="+X", jaw_a_opens="+Y", jaw_b_opens="-Y"),
        tcp_from_tip_midpoint=offset.tolist(),
        wrist_roll_origin_to_midpoint_m=round(tool["roll_to_mount_m"]+tool["mount_to_tcp_m"]+x, 12),
        rack_width_range_m=[0., tool["simulated_max_width_m"]],
        tip_a_at_zero_rack_in_tcp_m=[x, y, 0.], tip_b_at_zero_rack_in_tcp_m=[x, -y, 0.],
        measured_tool_transform=None, measured_jaw_curve=None, encoder_alignment=None,
        reference_comparison=dict(lift_m=0., posture="S2 reference with aligned axes and zero elbow roll",
                                  preserves_target=False, arms=home))
    result["calibration_id"] = "pf-tips-" + s2.digest(result)[:24]
    return result


def build_fingertips(model):
    """Extract neutral inner vertices from the compiled, pinned compliant assembly."""
    import mujoco as mj

    profile = load_calibration()
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    offsets = []
    for side in s2.ARMS:
        tcp = data.site(side+"_tcp")
        for suffix, sign in (("a", 1), ("b", -1)):
            if data.joint(f"{side}_jaw_{suffix}").qpos[0] != 0.:
                raise ValueError("expected zero rack travel")
            delta = data.site(f"{side}_tip_{suffix}").xpos - tcp.xpos
            offsets.append((tcp.xmat.reshape(3, 3).T @ delta) * [1, sign, 1])
    x, y, _ = np.round(offsets[0], 12).tolist()
    if not x > 0 or not np.allclose(offsets, [x, y, 0.], atol=1e-10, rtol=0):
        raise ValueError("expected symmetric tips ahead of grasp center")
    return _record(profile, x, y)


@dataclass(frozen=True)
class FingertipCalibration:
    profile: dict
    record: dict

    def midpoint_pose(self, side, q_rad, lift_m):
        """base_link from the neutral midpoint, with the parallel gripper axes."""
        tcp = tcp_pose(self.profile, side, q_rad, lift_m)
        return tcp @ self.record["tcp_from_tip_midpoint"]

    def points(self, side, q_rad, lift_m, rack_width_m):
        """Rack width is the sum of symmetric slide travels, never an encoder count."""
        width = s2.number(rack_width_m, "rack width")
        lo, hi = self.record["rack_width_range_m"]
        if not lo <= width <= hi:
            raise ValueError("rack width outside model range")
        tcp = tcp_pose(self.profile, side, q_rad, lift_m)
        result = {"grasp_center": tcp[:3, 3], "tip_midpoint": (tcp @ self.record["tcp_from_tip_midpoint"])[:3, 3]}
        for suffix, sign in (("a", 1), ("b", -1)):
            local = np.array(self.record[f"tip_{suffix}_at_zero_rack_in_tcp_m"])
            local[1] += sign * width / 2
            result[f"tip_{suffix}"] = tcp[:3, 3] + tcp[:3, :3] @ local
        return result

    def tcp_target(self, base_from_tip_midpoint):
        """For existing solve_tcp callers. Input orientation uses the NEW tool axes."""
        target = s2.rigid(base_from_tip_midpoint)
        return target @ np.linalg.inv(self.record["tcp_from_tip_midpoint"])


def load_fingertips(path=PROFILE):
    profile = load_calibration()
    record = json.loads(Path(path).read_text(encoding="utf-8"))
    point = s2.vector(record["tip_a_at_zero_rack_in_tcp_m"], 3, "neutral tip")
    x, y, _ = point.tolist()
    if x <= 0 or s2.digest(record) != s2.digest(_record(profile, x, y)):
        raise ValueError("stale or modified fingertip calibration")
    return FingertipCalibration(profile, record)
