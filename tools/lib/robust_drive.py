"""Passive drive loads for the offline model, including the moving phase.

The chassis budget models roller/gear resistance per horizontal axis. Lift
friction models guide and transmission losses *after* the fixture's existing
gravity compensation. Both are bounded hypotheses, not measured breakaway
forces or a claim that an unpowered column can support its own weight.
"""
from __future__ import annotations

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .step4_stop import StopProbe
from .whole_body_validation import require


def _force(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
        raise ValueError("expected a finite, nonnegative resistance in N")
    return float(value)


def drive_scene(source, destination, *, base_n=.5, lift_n=1., speed_loop=True):
    """Write an independent sibling MJCF, preserving relative CAD references.

    Resistance is present at load time on every tick. The model has no access
    to STOP, a target position, the carried mass, or predicted fault times.
    A zero setting removes that loss for counterfactual trials.
    """
    base_n, lift_n = _force(base_n), _force(lift_n)
    source, destination = Path(source), Path(destination)
    if (source.resolve() == destination.resolve() or
            source.resolve().parent != destination.resolve().parent):
        raise ValueError("use a different sibling scene to preserve relative assets")
    tree = ET.parse(source)
    option = tree.find("option")
    if option is None or "timestep" not in option.attrib:
        raise ValueError("explicit MuJoCo timestep required")
    dt = float(option.get("timestep"))
    if not math.isfinite(dt) or dt <= 0:
        raise ValueError("positive MuJoCo timestep required")
    base = tree.find(".//body[@name='base']")
    if base is None:
        raise ValueError("missing mobile base")
    radii = []
    for i in range(3):
        wheel = base.find(f"body[@name='wheel_{i}_link']")
        if wheel is None:
            raise ValueError("missing wheel mount")
        x, y, _ = map(float, wheel.get("pos", "").split())
        radii.append(math.hypot(x, y))
    # Keep the same chassis approximation and solver compliance as
    # physics_runtime._base_resistance. Yaw is an axial torque in N m.
    limits = dict(base_x=base_n, base_y=base_n,
                  base_heading=base_n * sum(radii) / len(radii), lift=lift_n)
    for name, limit in limits.items():
        joint = base.find(f".//joint[@name='{name}']")
        if joint is None:
            raise ValueError("missing drive axis " + name)
        joint.set("frictionloss", str(limit))
        joint.set("solreffriction", f"{2 * dt:.12g} 1")
        # The long-loaded lift is particularly sensitive to soft-constraint
        # creep. Reduce regularization until its 60 s drift is below 1/20 of
        # one encoder count. This does not change the breakaway force.
        impedance = ".9999" if name == "lift" else ".999"
        joint.set("solimpfriction", f"{impedance} {impedance} .001")
    if type(speed_loop) is not bool:
        raise ValueError("expected explicit speed-loop setting")
    # Mark only the enhanced simulation. The parity fixture keeps its legacy
    # P-only velocity law unless the scene explicitly requests the integrator.
    custom = tree.find("custom")
    if custom is not None:
        for entry in custom.findall("numeric"):
            if entry.get("name") in ("sim_lift_pi", "sim_base_pi"):
                custom.remove(entry)
    if speed_loop:
        if custom is None:
            custom = ET.SubElement(tree.getroot(), "custom")
        for marker in ("sim_lift_pi", "sim_base_pi"):
            ET.SubElement(custom, "numeric", name=marker, data=".05 .05")
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return destination


# Sustained external loads, applied after the controller has stopped. Neither
# these inputs nor any probe truth are visible to the control software.
_LOADS = {"none": (None, 0.), "base": ("base_x", .9), "lift": ("lift", -3.)}
_LOAD_START_MS = 1000


class DriveProbe(StopProbe):
    """Record true motion as well as every confirmation or revocation."""

    def __init__(self, disturbance, horizon_ms):
        super().__init__(None)
        self.axis, self.force = _LOADS[disturbance]
        self.horizon_ms = horizon_ms
        self.heights = []
        self.first_loss_ms = None
        self.first_table_ms = None

    def before_poll(self, plant, age):
        if age == 0:
            self.budgets = {name: float(plant.model.dof_frictionloss[plant.model.joint(name).dofadr[0]])
                            for name in ("base_x", "base_y", "base_heading", "lift")}
        if self.axis and age == _LOAD_START_MS:
            idx = plant.model.joint(self.axis).dofadr[0]
            plant.data.qfrc_applied[idx] += self.force

    def observe(self, robot, snap, row, sample):
        super().observe(robot, snap, row, sample)
        dt = row["after_stop_ms"]
        if self.first_loss_ms is None and not sample["suspended"]:
            self.first_loss_ms = dt
        if self.first_table_ms is None and sample["on_table"]:
            self.first_table_ms = dt
        lift = robot._lab.plant.data.joint("lift")
        if dt >= _LOAD_START_MS:
            self.heights.append(float(lift.qpos[0]) * 1000)
        if self.samples and self.samples[-1]["after_stop_ms"] == dt:
            self.samples[-1].update(lift_mm=round(float(lift.qpos[0]) * 1000, 7),
                                    lift_velocity_mm_s=round(float(lift.qvel[0]) * 1000, 8),
                                    lift_encoder=snap.axes[17].position)


def _check_drive(probe):
    """Require retained proof, or its prompt withdrawal under sustained motion."""
    states = probe.transitions
    confirmed = next((s["ms"] for s in states if s["state"] == "STOPPED"), None)
    require(confirmed is not None, "never obtained stop confirmation")
    final = states[-1]
    span = max(probe.heights) - min(probe.heights)
    if probe.axis is None:
        require(final["state"] == "STOPPED" and final["ms"] <= probe.horizon_ms - 1000,
                "missing sustained stationary evidence")
        require(span < .01 and probe.max_xy < .01 and probe.max_angle < .01,
                "excessive uncommanded displacement")
    else:
        require(len(states) >= 2 and states[-2]["state"] == "STOPPED"
                and states[-2]["ms"] <= _LOAD_START_MS < final["ms"] <= _LOAD_START_MS + 60
                and final["state"] == "UNCONFIRMED",
                "disturbance did not revoke prior confirmation")
        if probe.axis == "lift":
            require(probe.heights[-1] < probe.heights[0] - .05 and "lift" in final["moving"],
                    "lift overload failed to produce measured descent")
        else:
            require(probe.max_xy > .1 and probe.last_wheel_motion == probe.horizon_ms,
                    "base overload failed to produce measured travel")
    return dict(first_confirmed_ms=confirmed, final_state=final["state"],
                stable_since_ms=final["ms"] if final["state"] == "STOPPED" else None,
                revoked_after_load_ms=final["ms"] - _LOAD_START_MS if probe.axis else None,
                lift_span_after_1s_mm=round(span, 7), max_translation_mm=round(probe.max_xy, 7),
                max_yaw_mrad=probe.max_angle)


def drive_trial(scene, *, disturbance="none", drop=False, horizon_ms=5000):
    """Exercise the same control and STS feedback path for all load directions."""
    from .parity_grasp_trials import grasp_trial

    if (disturbance not in _LOADS or type(horizon_ms) is not int
            or horizon_ms < 2000 or horizon_ms % 20):
        raise ValueError("expected a named disturbance and a 20 ms multiple of at least 2 s")
    probe = DriveProbe(disturbance, horizon_ms)
    data = grasp_trial(scene, drop, stop_probe=probe)
    require(not data["error"] and data["controller_fault"] == "OK" and data["cancellation_ack"]
            and probe.polls * 20 == horizon_ms, "missing drive or queue evidence")
    if drop:
        require(data["before_injection"]["suspended"] and data["first_table_contact_after_injection_ms"]
                and data["alert_received_ms"] == data["stop_requested_ms"],
                "missed injected payload loss")
    else:
        require(data["at_stop"]["suspended"] and not data["alert_received_ms"]
                and probe.first_loss_ms is None, "load not continuously retained")
    return dict(disturbance=disturbance, load_n=probe.force, resistance_n_nm=probe.budgets,
                load_start_ms=_LOAD_START_MS if probe.axis else None, drop=drop,
                horizon_ms=horizon_ms, polls=probe.polls, transitions=probe.transitions,
                stop_requested_ms=data["stop_requested_ms"], alert_ms=data["alert_received_ms"],
                table_after_injection_ms=data["first_table_contact_after_injection_ms"],
                first_table_after_stop_ms=probe.first_table_ms, samples=probe.samples,
                **_check_drive(probe))
