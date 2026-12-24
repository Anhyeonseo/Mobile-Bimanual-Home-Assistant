"""Regression for the 332 mm target that failed during the raised-table demo."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .physics_runtime import ramp
from .sim_runtime import create_simulator
from .upgrade_trials import contact_loads
from .whole_body_validation import require


def _raised_table(scene):
    """Move the 40 g free body with its bench. No weld or payload actuator."""
    xml = ET.parse(scene)
    for node in xml.getroot().find("worldbody"):
        name = node.get("name", "")
        leg = name.startswith("leg_")
        if name not in ("bench", "block") and not leg:
            continue
        x, y, z = map(float, node.get("pos").split())
        z += .065 if leg else .130
        node.set("pos", f"{x} {y} {z}")
        if leg:
            node.set("size", f".015 .015 {z}")
        if name == "bench":
            node.set("size", ".15 .165 .02")
    target = scene.with_name("safety_raised_table.xml")
    xml.write(target)
    return target


def raised_pick_trial(scene):
    """Request 332 directly, then lose one elbow READ while carrying the block."""
    with create_simulator("mujoco", scene=_raised_table(scene), controller="parity",
                          bench=True) as robot:
        lab = robot._lab
        plant = lab.plant
        model, data = plant.model, plant.data
        require(model.nskin == 4 and math.isclose(model.body("block").mass[0], .040)
                and model.joint("block_free").type[0] == mj.mjtJoint.mjJNT_FREE,
                "wrong payload or gripper model")
        robot.initialize()
        obs = robot.arm()

        def send(kind, row):
            nonlocal obs
            robot.submit_action(obs.action(kind, [row]))
            obs = robot.step()
            require(obs is not None and robot.is_running(), f"raised pick stopped {robot.reason}")

        tucked = np.array([0., -.89, -.77, 0., -.12, 0.])
        for i in range(1, 131):
            send("left_arm", [*(tucked * ramp(i / 100)), .044])
        start = robot.now_ms
        for _ in range(3800):
            send("lift", [.332])
            if abs(obs.measured[17] - .332) <= .002 and obs.at_rest and lab.controller.evidence() & 1:
                break
        else:
            raise RuntimeError("332 mm approach or lift proof failed")
        alignment = robot.now_ms - start
        for _ in range(15):
            send("left_arm", [*tucked, .044])
        initial = data.body("block").xpos.copy()
        heights, peak = [], 0.
        for k in range(1, 606):
            t = k * .020
            q = tucked * (1 - ramp(t / 1.9) + ramp((t - 10.05) / 1.8))
            q[0] += .28 * ramp((t - 5.32) / 1.4)
            arc = .46 * (ramp((t - 3.90) / 1.25) - ramp((t - 6.90) / 1.25))
            q[2] += arc
            q[4] -= arc
            gap = .044 - .026 * (ramp((t - 2.1) / 1.5) - ramp((t - 8.45) / 1.4))
            if k == 300:
                lab.motor_bus.inject[1, 11] = "drop"
            send("left_arm", [*q, gap])
            mj.mj_forward(model, data)
            forces, supported = contact_loads(model, data)
            height = 1000 * float(data.joint("lift").qpos[0])
            rise = 1000 * float(data.body("block").xpos[2] - initial[2])
            peak = max(peak, rise)
            heights.append(height)
            require(abs(height - 332) <= 2, "lift left the outer envelope")
            if not supported:
                require(min(forces) > .001, "free fall")
            if 5.32 <= t < 6.9:
                require(not supported and rise > 35, "payload was not carried")
            if t >= 8.45:
                require(supported, "release before support")
            if t >= 10.05:
                require(max(forces) <= .001, "payload still in contact")

        robot.stop("raised_pick_complete")
        confirmed = None
        for k in range(1, 51):
            robot.poll_stop()
            if robot.state == "STOPPED" and confirmed is None:
                confirmed = k * 20
            if confirmed:
                require(robot.state == "STOPPED", "rest proof revoked")
        shift = 1000 * (data.body("block").xpos - initial)
        distance = math.hypot(*shift[:2])
        require(confirmed and not lab.first_failure() and lab.motor_bus.retry_transactions == 1
                and distance > 85 and abs(shift[2]) < .1 and max(heights)-min(heights) < .1,
                "raised pick final pose, re-read or stop failed")
        return dict(request_mm=332, mass_g=40, alignment_ms=alignment,
                    reached_mm=round(heights[0], 4), lift_span_mm=round(max(heights)-min(heights), 4),
                    peak_rise_mm=round(peak, 3), horizontal_mm=round(distance, 3),
                    re_reads=lab.motor_bus.retry_transactions, contact_before_release=True,
                    confirmation_ms=confirmed, state=robot.state)
