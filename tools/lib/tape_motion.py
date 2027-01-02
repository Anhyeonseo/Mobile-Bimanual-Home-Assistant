"""Offline retargeting of the recorded SO101 fixed-tip and grasp paths."""
from __future__ import annotations

import json
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from home_robot_tasks.so101_jaw import load_stock_jaw
from so101_arm_bridge.motion_limits import _JOINT_MAX
from .fingertip_calibration import ROOT, legacy_source, stock_tip_in_gripper_frame, s2
from .tape_cabinet import BOUNDS


def _stock_frames(geometry, source, side, lift, q):
    """Vectorised official URDF FK in base_link, no dependency on new TCP convention."""
    joints = {j["name"]: j for j in geometry["arm_joints"]}
    mount = np.array(source["arms"][side]["base_from_arm_at_lift_zero"])
    mount[:3, 3] += np.array(source["lift"]["axis_base"])*lift
    frames = np.tile(mount, (len(q), 1, 1))
    for i, name in enumerate(s2.UPSTREAM[:5]):
        joint = joints[name]
        frames = frames @ s2.origin(joint)
        axis = np.fromstring(joint["axis"]["xyz"], sep=" ")
        rot = Rotation.from_rotvec(q[:, i, None] * axis/np.linalg.norm(axis))
        frames[:, :3, :3] = frames[:, :3, :3] @ rot.as_matrix()
    return frames @ s2.origin(joints["gripper_frame_joint"])


def _grasp_reference(row, source):
    """The field planner fixed its reference at the OPEN jaw, even during closing."""
    jaw = load_stock_jaw(ROOT/"config/home_assistant/official_sources/so101_new_calib.urdf",
                         ROOT/"ros2_ws/src/so101_description/meshes")
    angle = s2.model_from_control(row["open_control_rad"], source["arms"]["left"]["alignment"]["gripper"])
    rotation = Rotation.from_rotvec(jaw.hinge_axis * angle)
    moving = rotation.apply(jaw.moving_vertices-jaw.hinge_point) + jaw.hinge_point
    return (stock_tip_in_gripper_frame()+moving[moving[:, 2].argmax()])/2


def targets(row):
    geometry, source = legacy_source()
    lift, q = row["fixed_lift_m"], row["model_rad"]
    times = row["offset_ms"]/1000
    grasp = row["task"] == "grasp"
    fixed = stock_tip_in_gripper_frame()
    left = _grasp_reference(row, source) if grasp else fixed
    # The early hover planner used an axial STL section rather than a corner.
    if row["plan_file"] == "hover-plan.json":
        jaw = load_stock_jaw(ROOT/"config/home_assistant/official_sources/so101_new_calib.urdf",
                             ROOT/"ros2_ws/src/so101_description/meshes")
        left = np.array([0., 0., jaw.tip_to_section_m])
    xyz, rot = [], []
    for index, side in enumerate(s2.ARMS):
        frames = _stock_frames(geometry, source, side, lift, q[:, 6*index:6*index+6])
        site = left if index == 0 else fixed
        xyz.append(frames[:, :3, 3]+frames[:, :3, :3] @ site)
        # Stock +Z approach, -X closing line. New local X approach, Y jaw axis.
        rot.append(frames[:, :3, :3] @ np.array([[0., -1., 0.], [0., 0., -1.], [1., 0., 0.]]))
    # Old left pad calibration is used only to recover a desired physical width.
    # Right remains stationary; there is no measured right pad curve.
    samples = json.loads((ROOT/"config/home_assistant/left_pad_gap.observed.json").read_text())["samples"]
    raw = 2048 - row["control_rad"][:, 5]*(4096/(2*np.pi))
    width = np.interp(raw, [s["raw"] for s in samples], [s["gap_mm"] for s in samples]) / 1000
    aux = {}
    if grasp:
        obj = row["object"]
        short, long = sorted(obj["footprint_m"])
        height = obj["top_z_m"]-obj["table_z_m"]
        aux.update(object_center_m=np.r_[obj["center_xy_m"], obj["table_z_m"]+height/2],
                   object_size_m=np.array([short, long, height]),
                   close_start_s=row["close_start_s"], close_at_s=row["close_at_s"],
                   object_yaw_rad=np.arctan2(*obj["short_axis_xy"][::-1]))
        cabinet = np.array(json.loads(BOUNDS.read_text())[row["capture"]]["bounds_m"])
        k = np.argmin(abs(times-row["close_start_s"]))
        reference = xyz[0][k] - rot[0][k, :, 0] * (row["inner_reference_mm"] or 0.)/1000
        expected = row["grasp_center_m"]
    else:
        cabinet = row["cabinet_bounds_m"]
        aux["tape_xyz_m"] = row["target_fixed_tip_m"].copy()
        aux["tape_xyz_m"][2] = cabinet[1, 2]
        reference, expected = xyz[0][-1], row["goal_tip_m"]
    residual = float(np.linalg.norm(reference-expected))
    # goal_tip_m is the nominal IK endpoint. MoveIt may end up to 1 mrad off.
    if residual > .001:
        raise ValueError(f"{row['name']}: archived tip mismatch {residual*1000:.4f} mm")
    return dict(time_s=times, target_xyz_m=np.stack(xyz, axis=1), target_rotation=np.stack(rot, axis=1),
                rack_width_m=np.column_stack((np.minimum(width, .05), np.full(len(width), .04))),
                cabinet_bounds_m=cabinet, original_ref_error_m=residual, **aux)


class Chain:
    """Batch midpoint FK and world-frame Jacobian for a calibrated six-joint arm."""
    def __init__(self, cal, side):
        profile = cal.profile
        self.mount = np.array(profile["arms"][side]["base_from_arm_at_lift_zero"])
        self.lift = np.array(profile["lift"]["axis_base"])
        self.axes = np.array([r["axis"] for r in profile["chain"]])
        self.axes /= np.linalg.norm(self.axes, axis=1)[:, None]
        self.offsets = np.array([r["offset_m"] for r in profile["chain"]])
        # Get the final fixed tool transform from the verified calibrated chain.
        neutral = cal.midpoint_pose(side, [0.]*6, 0.)
        self.tool = self.mount[:3, :3].T @ neutral[:3, :3]
        self.length = cal.record["wrist_roll_origin_to_midpoint_m"]

    def forward(self, q, height):
        n = len(q)
        axes = np.empty((n, 6, 3))
        xyz = np.empty_like(axes)
        p = self.mount[:3, 3] + np.asarray(height)[..., None]*self.lift
        r = np.tile(self.mount[:3, :3], (n, 1, 1))
        rotations = Rotation.from_rotvec((q[:, :, None]*self.axes).reshape(-1, 3)).as_matrix().reshape(n, 6, 3, 3)
        for i in range(6):
            p = p + r @ self.offsets[i]
            xyz[:, i] = p
            axes[:, i] = r @ self.axes[i]
            r = r @ rotations[:, i]
        r = r @ self.tool
        p = p + r[:, :, 0]*self.length
        return p, r, np.cross(axes, p[:, None, :]-xyz), axes


def errors(actual, desired):
    """SO(3) logarithm in world axes, preserving wrap through ±pi."""
    return Rotation.from_matrix(actual @ desired.swapaxes(-1, -2)).as_rotvec()


def fit_path(chain, xyz, rot, seed, lift, times):
    """Bounded full-trajectory fit, with a velocity cost across consecutive knots."""
    limit = np.array(_JOINT_MAX)
    dt = np.diff(times)[:, None]
    def evaluate(flat):
        q = flat.reshape(-1, 6)
        pos, frame, linear, angular = chain.forward(q, lift)
        dp = pos-xyz
        dr = errors(frame, rot)
        w2 = .09**2
        cost = np.sum(dp*dp) + w2*np.sum(dr*dr)
        grad = np.einsum("nij,nj->ni", linear, dp) + w2*np.einsum("nij,nj->ni", angular, dr)
        if len(q) > 1:
            speed = np.diff(q, axis=0)/dt
            # Smooth before final time-domain slew checks.
            cost += .004**2 * np.sum(speed*speed)
            g = .004**2 * speed/dt
            grad[:-1] -= g
            grad[1:] += g
        return cost/2, grad.ravel()
    result = minimize(evaluate, seed.ravel(), method="L-BFGS-B", jac=True,
                      bounds=list(zip(-limit, limit))*len(seed),
                      options=dict(maxiter=1000, ftol=1e-10, gtol=1e-7, maxcor=15))
    if not np.isfinite(result.fun):
        raise ValueError("nonfinite trajectory optimizer result")
    return result.x.reshape(-1, 6), float(result.fun), bool(result.success)


def interpolate(t, times, values):
    return np.column_stack([np.interp(t, times, column) for column in values.T])


def track(row, cal):
    """Use original timing and the nearest admissible *fixed* upper lift."""
    out = targets(row)
    t = out["time_s"]
    height = min(row["fixed_lift_m"], cal.profile["lift"]["model_range_m"][1])
    fits, converged = [], []
    for i, side in enumerate(s2.ARMS):
        chain = Chain(cal, side)
        k = np.unique(np.r_[np.searchsorted(t, np.arange(0., t[-1], .25)), len(t)-1]) if i == 0 else [0]
        stock = row["model_rad"][k, 6*i:6*i+5]
        seed = np.column_stack((-stock[:, 0], stock[:, 1], -stock[:, 2], np.zeros(len(k)),
                                -stock[:, 3], np.pi/2-stock[:, 4]))
        pos, rot = out["target_xyz_m"][k, i], out["target_rotation"][k, i]
        if i and not np.allclose(row["model_rad"][:, 6:11], stock[0], rtol=0, atol=1e-9):
            raise ValueError("right arm changed in the source")
        options = [fit_path(chain, pos, rot, start, height, t[k]) for start in (seed, np.zeros_like(seed))]
        q, _, ok = min(options, key=lambda o:o[1])
        fits.append(interpolate(t, t[k], q))
        converged.append(ok)
    out["q_rad"] = np.stack(fits, axis=1)
    out["lift_m"] = np.full_like(t, height)
    out["optimizer_converged"] = np.array(converged)
    return out
