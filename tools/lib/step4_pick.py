"""Open-loop left-arm transfers at the 200 mm bench, with unobserved XY offsets.

The separate raised_pick_trial covers lift alignment. Here the starting pose is
read from virtual STS registers. The policy is identical after the approach
waypoint. Only the fixture setup and scorer ever access MuJoCo state.
"""
from __future__ import annotations

from collections import Counter
import math

import numpy as np

from .sim_runtime import create_simulator
from .whole_body_validation import require

_TUCK = np.array([0., -.89, -.77, 0., -.12, 0.])
_STARTS = {
    "tucked": _TUCK,
    "outward": np.array([.12, -.76, -.70, .10, -.13, -.05]),
    "inward": np.array([-.12, -.93, -.82, -.10, -.12, .05]),
}
# A center point and eight directions at ~2 mm radial displacement.
_OFFSETS_MM = ((0, 0), (2, 0), (-2, 0), (0, 2), (0, -2),
               (1.4, 1.4), (1.4, -1.4), (-1.4, 1.4), (-1.4, -1.4))
_BOUNDARIES_MM = ((5, 0), (-5, 0), (0, 5), (0, -5), (5, 5), (-5, -5),
                  (5, -5), (-5, 5), (0, 10), (0, -10))
_QUICK_MM = {"tucked": (0, 0), "outward": (0, -2), "inward": (-1.4, -1.4)}
_ALIGN_TICKS = 50
_CARRY = range(266, 345)  # 5.32–6.90 s after alignment, sampled every 20 ms


def pick_cases(quick=False):
    """Deterministic fixtures, not a sample of real-world success rates."""
    cases = [dict(start_pose=name, offset_mm=list(offset), boundary=False)
             for name in _STARTS
             for offset in ([_QUICK_MM[name]] if quick else _OFFSETS_MM)]
    if not quick:
        cases.extend(dict(start_pose="tucked", offset_mm=list(offset), boundary=True)
                     for offset in _BOUNDARIES_MM)
    return cases


def _arm_request(start, tick):
    from .physics_runtime import ramp

    # Direct diagonal approaches from the two off-axis starts can tip the
    # block. Align away from the payload before approaching with open fins.
    if tick <= _ALIGN_TICKS:
        return [*(start + (_TUCK - start) * ramp(tick / 40)), .044]
    t = (tick - _ALIGN_TICKS) * .020
    retreat = ramp((t - 10.05) / 1.8)
    q = _TUCK * (1 - ramp(t / 1.9) + retreat)
    transfer = ramp((t - 5.32) / 1.4)
    q[0] += .16 * transfer
    # Keep the block away from the near edge as the shoulder rotates.
    reach = transfer * (1 - retreat)
    q[1] += .09 * reach
    q[2] += .11 * reach
    q[4] -= .02 * reach
    lift = .46 * (ramp((t - 3.90) / 1.25) - ramp((t - 6.90) / 1.25))
    q[2] += lift
    q[4] -= lift
    gap = .044 - .026 * (ramp((t - 2.1) / 1.5) - ramp((t - 8.45) / 1.4))
    return [*q, gap]


def _prepare(robot, case):
    import mujoco as mj

    lab = robot._lab
    plant = lab.plant
    model, data = plant.model, plant.data
    require(model.nskin == 4 and math.isclose(model.body("block").mass[0], .040)
            and model.joint("block_free").type[0] == mj.mjtJoint.mjJNT_FREE,
            "expected the free 40 g block and four fins")
    start = _STARTS[case["start_pose"]]
    for i, angle in enumerate(start):
        joint = plant.arms[i]
        data.joint(joint).qpos[0] = data.actuator(joint).ctrl[0] = angle
    block = data.joint("block_free").qpos
    block[:2] += np.asarray(case["offset_mm"]) * .001
    xy = block[:2].copy()
    mj.mj_forward(model, data)
    plant._sense()
    # Lab construction performed its first scan at the factory pose. Collect
    # independent scans in the new fixture before exposing it to the host.
    lab.advance(160)
    robot.initialize()
    obs = robot.arm()
    require(np.max(np.abs(start - obs.measured[:6])) < .001, "stale starting pose")
    return obs, xy


def _issues(tick, load, supported, rise_mm):
    """An interrupted two-sided contact sample alone does not prove a drop."""
    if not supported and min(load) <= .001:
        yield "bilateral_contact_gap"
    if tick in _CARRY and (supported or rise_mm <= 35.):
        yield "missed_carry"
    if tick >= 423 and not supported:
        yield "unsupported_release"
    if tick >= 503 and max(load) > .001:
        yield "still_in_gripper"


def _edge_margin_mm(model, data):
    """Projection of the entire oriented block onto the axis-aligned tabletop."""
    bench = model.geom("bench")
    block = data.geom("payload")
    half = np.abs(block.xmat.reshape(3, 3)[:2]) @ model.geom("payload").size
    clearance = bench.size[:2] - np.abs(block.xpos[:2] - bench.pos[:2]) - half
    return 1000 * float(min(clearance))


def pick_trial(scene, case, *, on_frame=None):
    """Check every 20 ms sample, including one second after the STOP request."""
    import mujoco as mj
    from .upgrade_trials import contact_loads

    with create_simulator("mujoco", scene=scene, controller="parity", bench=True) as robot:
        lab = robot._lab
        model, data = lab.plant.model, lab.plant.data
        obs, xy = _prepare(robot, case)
        start = np.array(obs.measured[:6])
        block = data.body("block")
        issues = Counter()
        carry = []
        peak = 0.
        if on_frame:
            on_frame(robot, 0)
        for tick in range(1, 656):
            robot.submit_action(obs.action("left_arm", [_arm_request(start, tick)]))
            obs = robot.step()
            require(obs is not None and robot.is_running(), f"pick stopped at {tick}: {robot.reason}")
            mj.mj_forward(model, data)
            if on_frame:
                on_frame(robot, tick)
            loads, supported = contact_loads(model, data)
            if tick <= _ALIGN_TICKS:
                require(supported and max(loads) <= .001 and
                        np.linalg.norm(block.xpos[:2] - xy) < .0001, "block disturbed on approach")
                if tick == _ALIGN_TICKS:
                    initial = block.xpos.copy()
                continue
            rise = 1000 * float(block.xpos[2] - initial[2])
            peak = max(peak, rise)
            issues.update(_issues(tick - _ALIGN_TICKS, loads, supported, rise))
            if tick - _ALIGN_TICKS in _CARRY:
                carry.append((rise, min(loads)))

        released = block.xpos.copy()
        robot.stop("step4_pick_complete")
        require(not lab.read().queued and not robot.remaining, "pending motion at STOP")
        confirmation = None
        for poll in range(1, 51):
            robot.poll_stop()
            if robot.state == "STOPPED" and confirmation is None:
                confirmation = poll * 20
            if confirmation is not None:
                require(robot.state == "STOPPED", "rest proof revoked")
            mj.mj_forward(model, data)
            if on_frame:
                on_frame(robot, tick + poll)
            loads, supported = contact_loads(model, data)
            if not supported or max(loads) > .001 or np.linalg.norm(block.xpos - released) >= .0001:
                issues["unstable_after_release"] += 1
        delta = 1000 * (block.xpos - initial)
        margin = _edge_margin_mm(model, data)
        require(confirmation and not lab.first_failure(), "STOP not confirmed or motor fault")
        require(len(carry) == len(_CARRY), "missing carry samples")
        if not (50 < delta[1] < 65 and abs(delta[0]) < 8 and abs(delta[2]) < .1 and margin > 0):
            issues["missed_placement"] += 1
        # Only task success is exploratory at the boundary. All trials must
        # complete the same controller, collision, queue and stop checks.
        require(case["boundary"] or not issues, f"pick {case} failed: {dict(issues)}")
        return dict(**case, success=not issues, reason=", ".join(issues) or None,
                    issues=dict(issues), start_rad=start.tolist(), mass_g=40, lift_mm=200,
                    sample_ms=20, carry_samples=len(carry),
                    min_carry_rise_mm=round(min(h for h, _ in carry), 3),
                    min_carry_fin_n=round(min(f for _, f in carry), 5),
                    peak_rise_mm=round(peak, 3), horizontal_mm=round(math.hypot(*delta[:2]), 3),
                    shift_mm=delta.round(3).tolist(), edge_margin_mm=round(margin, 3),
                    confirmation_ms=confirmation, state=robot.state)
