"""Compare neutral fingertip coordinates against MuJoCo and archived S2 positions."""
from __future__ import annotations

import json
import numpy as np
from scipy.optimize import least_squares

from .fingertip_calibration import (
    JOINTS, ROOT, build_fingertips, legacy_source, load_fingertips, s2, stock_tip_xyz,
)
from .upgrade_ik import POSITION_TOL_MM

ANCHORS = ROOT / "data/g474-orin-sim/fingertip_anchors.json"


def old_targets(archive):
    """Recover stock fingertips at the original plans' respective height datums."""
    geometry, source = legacy_source()
    if (archive["record_kind"] != "archived_s2_control_samples"
            or archive["motion_authorized"] is not False
            or archive["source_calibration_id"] != source["calibration_id"]
            or archive["side_order"] != list(s2.ARMS) or archive["joint_order"] != list(s2.JOINTS)
            or not archive["samples"]):
        raise ValueError("incompatible legacy joint observations")
    targets = {}
    for row in archive["samples"]:
        name = row["capture"]
        h = row["height_um"]
        values = row["positions_urad"]
        travel = source["lift"]["travel_m"]
        if (name in targets or type(h) is not int or not 0 <= h <= round(travel*1e6)
                or len(values) != 12 or any(type(v) is not int for v in values)):
            raise ValueError(f"invalid S2 sample {name}")
        # Wire top registration stayed unchanged even for tape-height / sag trials.
        # Keep each plan's actual model datum, never transfer that sag to the upgrade.
        plan = row["left_plan"]
        lift = s2.number(plan["fixed_lift_m"], "stock planning height")
        start = {}
        for i, side in enumerate(s2.ARMS):
            arm = source["arms"][side]
            q = {joint: s2.model_from_control(values[6*i+k]/1e6, arm["alignment"][joint])
                 for k, joint in enumerate(s2.JOINTS)}
            start[side] = stock_tip_xyz(geometry, source, side, q, lift)
        goal = s2.vector(plan["goal_model_rad"], 5, "stock left arm")
        q = dict(zip(s2.JOINTS, [*goal, 0.], strict=True))
        calculated = stock_tip_xyz(geometry, source, "left", q, lift)
        saved = s2.vector(plan["goal_tip_m"], 3, "stock left tip")
        if not np.allclose(calculated, saved, rtol=0, atol=1e-9):
            raise ValueError(f"stock fixed tip differs from archived plan {name}")
        targets[name] = dict(start=start, left_goal=saved, legacy_lift_m=lift)
    return targets


def solve_position_pair(cal, targets):
    """Geometric test only. Both arms share one bounded lift. Orientation is free."""
    bounds = [cal.profile["lift"]["model_range_m"]] + [r["range_rad"] for r in cal.profile["chain"]]*2
    lower, upper = np.array(bounds).T
    center = (lower + upper)/2
    scale = (upper - lower)/2

    def unpack(x):
        return {"left": x[1:7], "right": x[7:13]}

    def residual(x):
        delta = [cal.midpoint_pose(side, q, x[0])[:3, 3] - targets[side]
                 for side, q in unpack(x).items()]
        # Resolve redundant DOFs towards mid-range. One normalised joint excursion
        # costs as much as 1 mm of translation. Independently check both final XYZs.
        return np.concatenate([*delta, .001 * (x-center)/scale])

    result = least_squares(residual, center, bounds=(lower, upper), max_nfev=200,
                           gtol=1e-10, xtol=1e-10, ftol=1e-10)
    errors = np.linalg.norm(result.fun[:6].reshape(2, 3), axis=1)*1000
    if not result.success or not np.all(errors <= POSITION_TOL_MM):
        raise ValueError(f"no bounded shared-lift position solution, errors in mm {errors}")
    return float(result.x[0]), unpack(result.x)


def verify_fingertips(model, cal=None):
    """Independent FK at varying rolls/widths, then original XYZ → IK → simulated tips."""
    import mujoco as mj

    if cal is None:
        cal = load_fingertips()
    if build_fingertips(model) != cal.record:
        raise ValueError("tip sites differ from the saved calibration")
    data = mj.MjData(model)
    floor = np.array([0., 0., cal.profile["ground_z_m"]])

    def measure(lift, angles, width):
        mj.mj_resetData(model, data)
        data.joint("lift").qpos[0] = lift
        for side, q in angles.items():
            for name, v in zip(JOINTS, q, strict=True):
                data.joint(f"{side}_{name}").qpos[0] = v
            for k in "ab":
                data.joint(f"{side}_jaw_{k}").qpos[0] = width/2
        mj.mj_forward(model, data)
        return {side: np.array([data.site(f"{side}_tip_{k}").xpos + floor for k in "ab"])
                for side in angles}

    rng = np.random.default_rng(101)
    limits = np.array([r["range_rad"] for r in cal.profile["chain"]])
    errors = []
    for lift in (0., .15, .30, .45, .60):
        for width in (0., .01, .025, .04, .05):
            angles = {side: rng.uniform(*limits.T) for side in s2.ARMS}
            sites = measure(lift, angles, width)
            for side, q in angles.items():
                points = cal.points(side, q, lift, width)
                for index, key in enumerate(("tip_a", "tip_b")):
                    errors.append(float(np.linalg.norm(sites[side][index] - points[key])*1000))
    if not max(errors) < 1e-5:
        raise ValueError("fingertip FK disagrees with compiled model")

    archive = json.loads(ANCHORS.read_text())
    def replay(targets):
        lift, angles = solve_position_pair(cal, targets)
        sites = measure(lift, angles, .025)
        arms = {}
        for side, q in angles.items():
            mid = sites[side].mean(axis=0)
            error = float(np.linalg.norm(mid - targets[side])*1000)
            if not error <= POSITION_TOL_MM:
                raise ValueError(f"MuJoCo midpoint misses {capture} {side} by {error:.4g} mm")
            arms[side] = dict(old_fixed_xyz_m=targets[side].tolist(), new_tip_midpoint_xyz_m=mid.tolist(),
                              model_q_rad=q.tolist(), error_mm=error)
        return dict(new_lift_m=lift, arms=arms)

    results = []
    for capture, sample in old_targets(archive).items():
        # This is a second endpoint check. Keep the opposite tip at the start
        # XYZ while allowing its angles and the common lift to change.
        goal = dict(sample["start"], left=sample["left_goal"])
        results.append(dict(capture=capture, legacy_lift_m=sample["legacy_lift_m"],
                            start=replay(sample["start"]), left_goal_with_right_xyz_held=replay(goal)))
    maxima = [arm["error_mm"] for r in results for key in ("start", "left_goal_with_right_xyz_held")
              for arm in r[key]["arms"].values()]
    return dict(calibration_id=cal.record["calibration_id"], source_calibration_id=archive["source_calibration_id"],
                archive_digest=s2.digest(archive), frame="base_link", motion_authorized=False,
                physical_validation_passed=False, orientation_constrained=False, collisions_checked=False,
                reference="Stock fixed fingertip to undeformed ParaFlex tip midpoint, XYZ only",
                site_checks=len(errors), max_site_error_mm=max(errors), positions_checked=2*len(results),
                left_plan_goals_checked=len(results), max_position_error_mm=max(maxima),
                samples=results)
