"""Sampled collision and pose audit. No port, controller commands or policy fallbacks."""
from __future__ import annotations

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from .fingertip_calibration import JOINTS, s2
from .tape_collision import CollisionChecker
from .tape_motion import Chain, errors, _JOINT_MAX

# Descriptive replay criteria, deliberately separate from the runtime safety controller.
POSITION_MM = 5.
ANGLE_DEG = 5.
MAX_STEP_S = .025


def dense(trace):
    """Include every source timestamp and check between them. No decimation at scoring."""
    t = trace["time_s"]
    if t[0] != 0 or len(t) < 2 or not np.all(np.diff(t)>0):
        raise ValueError("invalid path clock")
    n = np.ceil(np.diff(t)/MAX_STEP_S-1e-9).astype(int)
    # Further subdivision when a joint traverses more than 0.5 deg per sample.
    qstep = np.max(abs(np.diff(trace["q_rad"], axis=0)), axis=(1, 2))
    n = np.maximum(n, np.ceil(qstep/np.deg2rad(.5)).astype(int))
    k = np.repeat(np.arange(len(n)), n)
    fraction = (np.arange(len(k))-np.repeat(np.cumsum(n)-n, n))/n[k]
    time = np.r_[t[k]+np.diff(t)[k]*fraction, t[-1]]
    result = dict(trace, time_s=time)
    for name in ("target_xyz_m", "q_rad", "lift_m", "rack_width_m"):
        x = trace[name]
        w = fraction.reshape((-1,)+(1,)*(x.ndim-1))
        result[name] = np.concatenate((x[k]+w*(x[k+1]-x[k]), x[-1:]))
    result["target_rotation"] = np.stack([
        Slerp(t, Rotation.from_matrix(trace["target_rotation"][:, i]))(time).as_matrix()
        for i in range(2)], axis=1)
    return result


def peak_speed(values, time):
    return float(np.max(np.abs(np.diff(values, axis=0)).reshape(len(time)-1, -1)/np.diff(time)[:, None]))


class Replay:
    def __init__(self, model, cal):
        self.model = model
        self.cal = cal
        self.data = mj.MjData(model)
        self.checker = CollisionChecker(model)
        self.arm = np.array([[model.joint(s+"_"+j).qposadr[0] for j in JOINTS] for s in s2.ARMS])
        self.jaws = np.array([[model.joint(s+"_jaw_"+k).qposadr[0] for k in "ab"] for s in s2.ARMS])
        self.lift = model.joint("lift").qposadr[0]
        self.sites = np.array([[model.site(s+"_tip_"+k).id for k in "ab"] for s in s2.ARMS])
        self.tcp = np.array([model.site(s+"_tcp").id for s in s2.ARMS])

    def set_pose(self, q, h, width):
        d = self.data
        d.qpos[self.arm] = q
        d.qpos[self.jaws] = width[:, None]/2
        d.qpos[self.lift] = h
        mj.mj_forward(self.model, d)

    def evaluate(self, row, trace):
        z = dense(trace)
        t = z["time_s"]
        count = len(t)
        q, h, width = z["q_rad"], z["lift_m"], z["rack_width_m"]
        if (not all(np.isfinite(x).all() for x in (q, h, width, t, z["target_xyz_m"]))
                or np.any(abs(q)>np.asarray(_JOINT_MAX)+1e-10) or h.min()<0 or h.max()>.6
                or width.min()<0 or width.max()>.05):
            raise ValueError("invalid joint, width or lift values")
        xyz = np.empty((count, 2, 3))
        rotation = np.empty((count, 2, 3, 3))
        witness = np.empty_like(xyz[:, 0])
        nearest = np.empty(count)
        categories = {}
        worst = {}
        grasp = row["task"] == "grasp"
        close = z.get("close_start_s", row.get("close_start_s", t[-1]))
        closed = z.get("close_at_s", row.get("close_at_s", t[-1]))
        mj.mj_resetData(self.model, self.data)
        for j in range(count):
            self.set_pose(q[j], h[j], width[j])
            xyz[j] = self.data.site_xpos[self.sites].mean(axis=1)
            xyz[j, :, 2] += self.cal.profile["ground_z_m"]
            rotation[j] = self.data.site_xmat[self.tcp].reshape(2, 3, 3)
            checks = self.checker.check(self.data, z["cabinet_bounds_m"])
            if grasp:
                # Fixed box checks are meaningful up to closure. Afterwards the
                # payload pose is unknown. Never weld it to the gripper.
                if t[j] <= closed + 1e-8:
                    checks.update(self.checker.object_distances(self.data, z["object_center_m"],
                                  z["object_size_m"], z["object_yaw_rad"]))
            for key, hit in checks.items():
                if key not in categories:
                    categories[key] = np.full(count, np.nan)
                categories[key][j] = hit["distance_m"]*1000
                if key not in worst or hit["distance_m"] < worst[key]["distance_m"]:
                    worst[key] = dict(hit, time_s=float(t[j]))
            # Finger-object overlap at closure is a contact opportunity, not proof
            # of grasp. A pre-close overlap or housing collision remains a conflict.
            candidates = [hit for k, hit in checks.items()
                          if k not in ("left_a","left_b") or t[j] < close-1e-8]
            hit = min(candidates, key=lambda x:x["distance_m"])
            nearest[j] = hit["distance_m"]*1000
            witness[j] = hit["points_m"][0]
        pos = np.linalg.norm(xyz-z["target_xyz_m"], axis=-1)*1000
        angle, approach = [], []
        for i, side in enumerate(s2.ARMS):
            check_p, check_r, *_ = Chain(self.cal, side).forward(q[:, i], h)
            if not (np.allclose(check_p, xyz[:, i], atol=1e-8, rtol=0)
                    and np.allclose(check_r, rotation[:, i], atol=1e-8, rtol=0)):
                raise ValueError("calibration / MuJoCo frame mismatch")
            goal = z["target_rotation"][:, i]
            angle.append(np.rad2deg(np.linalg.norm(errors(rotation[:, i], goal), axis=1)))
            dot = np.sum(rotation[:, i, :, 0]*goal[:, :, 0], axis=1)
            approach.append(np.rad2deg(np.arccos(np.clip(dot,-1,1))))
        angle = np.column_stack(angle)
        approach = np.column_stack(approach)
        collision = nearest < -1e-6
        speed = peak_speed(q,t)
        rack_speed = peak_speed(width,t)
        lift_speed = peak_speed(h,t)
        speed_ok = speed <= 1.5+1e-9 and lift_speed <= .08+1e-9 and rack_speed <= .025+1e-9
        goal_index = int(np.argmin(abs(t-close)))
        start = z.get("task_start_s", 0.)
        active = t >= start
        # Tape alternatives use an offset vertex, not the midpoint, for scoring.
        task_error = pos.copy()
        if "probe_offset_m" in z:
            delta = xyz[:,0]-z["target_xyz_m"][:,0]
            delta += (rotation[:,0]-z["target_rotation"][:,0]) @ z["probe_offset_m"]
            task_error[:,0] = np.linalg.norm(delta, axis=1)*1000
        arms = 1 if "task_start_s" in z else 2
        task_pos = float(task_error[active,:arms].max())
        task_angle = float(angle[active,:arms].max())
        goal_ok = task_error[goal_index,0] <= POSITION_MM and angle[goal_index,0] <= ANGLE_DEG
        tracking_ok = task_pos <= POSITION_MM and task_angle <= ANGLE_DEG
        summary = dict(name=row["name"], task=row["task"], original_status=row["execution"],
            route_sha256=row["route_sha256"], samples=count, duration_s=float(t[-1]),
            goal_s=float(close), min_clearance_mm=float(min(nearest)), collision=bool(collision.any()),
            first_collision_s=float(t[collision][0]) if collision.any() else None,
            closest=worst, optimizer_converged=bool(np.all(z["optimizer_converged"])),
            max_position_mm=pos.max(axis=0).tolist(), max_rotation_deg=angle.max(axis=0).tolist(),
            max_approach_deg=np.max(approach,axis=0).tolist(),
            goal_position_mm=float(task_error[goal_index,0]), goal_rotation_deg=float(angle[goal_index,0]),
            task_start_s=float(start), task_max_mm=task_pos, task_max_deg=task_angle,
            swapped=bool(z.get("swapped",False)), task_arms=arms,
            goal_pose_ok=bool(goal_ok), tracking_ok=bool(tracking_ok), rate_ok=bool(speed_ok),
            max_joint_rad_s=speed, max_rack_mm_s=rack_speed*1000, max_lift_mm_s=lift_speed*1000,
            original_ref_error_mm=float(z["original_ref_error_m"]*1000),
            geometry_pass=bool(tracking_ok and speed_ok and not collision.any() and np.all(z["optimizer_converged"])))
        if grasp:
            window = (t>=close-1e-8) & (t<=closed+1e-8)
            if not np.any(window):
                raise ValueError("missing grasp segment")
            summary["opposing_contact_possible"] = bool(np.any(window &
                (categories["left_a"]<=0) & (categories["left_b"]<=0)))
            summary["geometry_pass"] &= summary["opposing_contact_possible"]
        z.update(actual_xyz_m=xyz, actual_rotation=rotation, position_error_mm=pos,
                 orientation_error_deg=angle, approach_error_deg=approach,
                 collision=collision, clearance_mm=nearest, witness_xyz_m=witness,
                 **{"distance_"+k+"_mm": v for k,v in categories.items()})
        return summary, z
