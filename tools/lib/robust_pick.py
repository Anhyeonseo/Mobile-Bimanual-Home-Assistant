"""Measured-offset left arm transfer, with the original STEP 4 scoring rules.

The controller consumes encoder observations and a calibrated XY offset.
Simulator truth is restricted to fixture preparation, scoring and rendering.
The arm remains in a bounded, stationary-base region of the 200 mm bench.
"""
from __future__ import annotations

from collections import Counter
from functools import lru_cache
import math

import numpy as np

from .bench_vision import Station
from .physics_runtime import ramp
from .realism import Realism
from .sim_runtime import create_simulator
from .step4_pick import (_ALIGN_TICKS, _CARRY, _STARTS, _TUCK, _arm_request,
                         _edge_margin_mm, _issues, pick_cases as reference_cases)
from .upgrade_calibration import load_calibration, tcp_pose
from .whole_body_validation import require

# Extra starts and oblique displacements are independent of the planning code.
_HELD_OUT_STARTS = {
    "left_high": np.array([.21, -.98, -.78, .14, -.11, .10]),
    "right_low": np.array([-.19, -.81, -.73, -.13, -.15, -.09]),
    "rolled": np.array([.08, -.86, -.84, .20, -.14, -.16]),
}
_LAST_TICK = 655
_MAX_OFFSET_M = .015
# Known task geometry, in metres: 30 mm square block on the fixed workbench.
# Leave 2 mm of reserve at the only edge within this local observation window.
_STATION = Station()
_MIN_X_M = _STATION.x_range[0] + _STATION.footprint[0] / 2 + .002 - _STATION.pick_xy[0]


def holdout_cases():
    return [dict(start_pose=name, offset_mm=list(offset), boundary=True, holdout=True)
            for name in _HELD_OUT_STARTS
            for offset in [(-6.3, 8.4), (7.1, -9.3), (3.7, 11.2), (-4.8, -7.7)]]


def pick_cases(quick=False):
    return reference_cases(quick) + ([] if quick else holdout_cases())


def _offset(value):
    try:
        points = np.asarray(value, dtype=object)
        if (points.shape != (2,) or any(isinstance(x, (bool, np.bool_)) or
                not isinstance(x, (float, int, np.integer, np.floating)) for x in points)):
            raise ValueError("expected two numeric offsets")
        result = points.astype(float)
    except (OverflowError, TypeError, ValueError) as exc:
        raise ValueError("invalid XY observation") from exc
    if (not np.isfinite(result).all() or math.hypot(*result) > _MAX_OFFSET_M + 1e-12
            or result[0] < _MIN_X_M - 1e-12):
        raise ValueError("outside local observation window")
    return result


@lru_cache(maxsize=1)
def _profile():
    return load_calibration()


def _translation(q, offset, lift, *, dz=0.):
    """Solve XYZ with pitch preserved and free yaw, avoiding a straight-wrist singularity."""
    from scipy.optimize import least_squares

    profile = _profile()
    target = tcp_pose(profile, "left", q, lift)[:3, 3] + np.r_[offset, dz]

    def delta(v):
        pan, shoulder, elbow = v
        return np.array([pan, shoulder, elbow, 0., shoulder - elbow, 0.])

    def error(v):
        return tcp_pose(profile, "left", q + delta(v), lift)[:3, 3] - target

    result = least_squares(error, np.zeros(3), bounds=(-.20, .20), gtol=1e-11)
    if not result.success or np.linalg.norm(result.fun) > .0001:
        raise ValueError("no local Cartesian solution")
    return delta(result.x)


def plan_offsets(measurement, lift):
    """One estimate after alignment, four IK anchors, no object access during transport."""
    offset = _offset(measurement)
    if not math.isfinite(lift) or abs(lift - .200) > .002:
        raise ValueError("lift outside the aligned bench window")
    # Anchor poses are sampled from the same ramp trajectory as the original benchmark.
    anchors = [_arm_request(_TUCK, _ALIGN_TICKS + n)[:6] for n in (180, 266, 344, 420)]
    return np.array([_translation(np.asarray(q), offset, lift) for q in anchors])


def _setdown(anchors, observations):
    """Use the measured supported grasp as the release-height reference.

    Model the vertical effect of one encoder count per joint at placement.
    A small bounded downward allowance engages the compliant fingers before
    opening. This is not a contact sensor or a proof of physical support.
    """
    profile = _profile()
    lift = float(np.median([row[17] for row in observations]))
    grasp_z = float(np.median([tcp_pose(profile, "left", row[:6], row[17])[2, 3]
                               for row in observations]))
    q = np.array(_arm_request(_TUCK, _ALIGN_TICKS + 420)[:6]) + anchors[-1]
    z = tcp_pose(profile, "left", q, lift)[2, 3]
    one_count = math.tau / 4096
    reserve = sum(abs(tcp_pose(profile, "left", q + step, lift)[2, 3] - z)
                  for step in np.eye(6) * one_count)
    dz = float(np.clip(grasp_z - reserve - z, -.0025, 0.))
    adjusted = anchors.copy()
    adjusted[-1] += _translation(q, [0., 0.], lift, dz=dz)
    return adjusted, round(-dz * 1000, 4)


def request(start, tick, anchors):
    row = _arm_request(start, tick)
    if tick <= _ALIGN_TICKS:
        return row
    t = (tick - _ALIGN_TICKS) * .020
    approach = ramp(t / 1.9)
    lift = ramp((t - 3.90) / 1.25)
    transfer = ramp((t - 5.32) / 1.4)
    lower = ramp((t - 6.90) / 1.25)
    retreat = ramp((t - 10.05) / 1.8)
    weights = np.array([approach - lift, lift - transfer, transfer - lower, lower - retreat])
    return [*(np.asarray(row[:6]) + weights @ anchors), row[6]]


def _phase(tick):
    for n, name in ((50, "align"), (155, "approach"), (245, "close"), (315, "lift"),
                    (395, "transfer"), (472, "lower"), (552, "release"), (655, "retreat")):
        if tick <= n:
            return name
    return "stop"


def _prepare(robot, case):
    import mujoco as mj

    lab = robot._lab
    plant = lab.plant
    model, data = plant.model, plant.data
    require(model.nskin == 4 and math.isclose(model.body("block").mass[0], .040)
            and model.joint("block_free").type[0] == mj.mjtJoint.mjJNT_FREE,
            "expected the free 40 g block and four fins")
    start = {**_STARTS, **_HELD_OUT_STARTS}[case["start_pose"]]
    for i, angle in enumerate(start):
        joint = plant.arms[i]
        data.joint(joint).qpos[0] = data.actuator(joint).ctrl[0] = angle
    block = data.joint("block_free").qpos
    block[:2] += np.asarray(case["offset_mm"]) * .001
    xy = block[:2].copy()
    mj.mj_forward(model, data)
    plant._sense()
    if plant.motor_dynamics is not None:
        plant.motor_dynamics.initialize_pose({i: int(plant.values[i]) for i in range(6)})
    lab.advance(160)
    robot.initialize()
    obs = robot.arm()
    require(np.max(np.abs(start - obs.measured[:6])) < .001, "stale starting pose")
    return obs, xy


def pick_trial(scene, case, estimate, *, on_frame=None, actuation=None):
    """Measure at the common waypoint. Reject uncertain input before approaching."""
    import mujoco as mj
    from .upgrade_trials import contact_loads

    if actuation is not None and (type(actuation) is not Realism or actuation.joint_zero_sigma_rad
                                  or actuation.base_xy_sigma_m or actuation.base_yaw_sigma_rad):
        raise ValueError("stationary base and known encoder zeros required")
    with create_simulator("mujoco", scene=scene, controller="parity", bench=True,
                          realism=actuation) as robot:
        lab = robot._lab
        model, data = lab.plant.model, lab.plant.data
        obs, xy = _prepare(robot, case)
        start = np.array(obs.measured[:6])
        block = data.body("block")
        issues = Counter()
        carry = []
        peak = 0.
        closed = []
        setdown_mm = None
        anchors = measured = rejection = None
        if on_frame:
            on_frame(robot, 0, "align")
        for tick in range(1, _LAST_TICK + 1):
            robot.submit_action(obs.action("left_arm", [request(start, tick, anchors)]))
            obs = robot.step()
            require(obs is not None and robot.is_running(), f"pick stopped at {tick}: {robot.reason}")
            mj.mj_forward(model, data)
            if on_frame:
                on_frame(robot, tick, _phase(tick))
            loads, supported = contact_loads(model, data)
            if tick <= _ALIGN_TICKS:
                require(supported and max(loads) <= .001 and
                        np.linalg.norm(block.xpos[:2] - xy) < .0001, "block disturbed on alignment")
                try:
                    if tick in (40, 45) and getattr(estimate, "observe", None):
                        estimate.observe(robot)
                    if tick == _ALIGN_TICKS:
                        initial = block.xpos.copy()
                        measured = _offset(estimate(robot))
                        anchors = plan_offsets(measured, obs.measured[17])
                except ValueError as exc:
                    initial = block.xpos.copy()
                    rejection = str(exc) or "invalid observation"
                    issues["invalid_estimate"] += 1
                    break
                continue
            if 235 <= tick <= 245:
                closed.append(obs.measured)
                if tick == 245:
                    anchors, setdown_mm = _setdown(anchors, closed)
            rise = 1000 * float(block.xpos[2] - initial[2])
            peak = max(peak, rise)
            issues.update(_issues(tick - _ALIGN_TICKS, loads, supported, rise))
            if tick - _ALIGN_TICKS in _CARRY:
                carry.append((rise, min(loads)))

        released = block.xpos.copy()
        robot.stop("invalid_estimate" if rejection else "pick_complete")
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
                on_frame(robot, tick + poll, "stop")
            loads, supported = contact_loads(model, data)
            if not supported or max(loads) > .001 or np.linalg.norm(block.xpos - released) >= .0001:
                issues["unstable_after_release"] += 1
        delta = 1000 * (block.xpos - initial)
        margin = _edge_margin_mm(model, data)
        require(confirmation and not lab.first_failure(), "STOP not confirmed or motor fault")
        if rejection:
            require(not carry and np.linalg.norm(delta) < .1 and len(issues) == 1,
                    "rejected target disturbed the block")
        else:
            require(len(carry) == len(_CARRY), "missing carry samples")
            if not (50 < delta[1] < 65 and abs(delta[0]) < 8 and abs(delta[2]) < .1 and margin > 0):
                issues["missed_placement"] += 1
        motor = lab.plant.motor_dynamics
        latency = ([motor.delay_min_ms, motor.delay_max_ms]
                   if motor is not None and motor.delay_min_ms is not None else None)
        return dict(**case, success=not issues, reason=", ".join(issues) or None,
                    issues=dict(issues), start_rad=start.tolist(), mass_g=40, lift_mm=200,
                    sample_ms=20, carry_samples=len(carry),
                    min_carry_rise_mm=round(min(h for h, _ in carry), 3) if carry else None,
                    min_carry_fin_n=round(min(f for _, f in carry), 5) if carry else None,
                    peak_rise_mm=round(peak, 3), horizontal_mm=round(math.hypot(*delta[:2]), 3),
                    shift_mm=delta.round(3).tolist(), edge_margin_mm=round(margin, 3),
                    confirmation_ms=confirmation, state=robot.state, rejected=bool(rejection),
                    setdown_adjustment_mm=setdown_mm,
                    rejection_reason=rejection, approach_started=not rejection, motor_delay_range_ms=latency,
                    estimate_mm=None if measured is None else (measured * 1000).round(5).tolist())
