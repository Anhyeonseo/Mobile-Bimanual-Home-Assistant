"""Two offline 40 g pickup checks with the parity MCU and actual compliant fingers.

CarryGuard only sees simulated STS registers. Contact forces, table support and
chassis displacement are scored separately after the control decision. The
finite observation window cannot certify continued retention or a hardware stop.
"""
from __future__ import annotations

import math

from so101_arm_bridge.policy_executor import CarryGuard, PERIOD
from so101_arm_bridge.wire import ProtocolError
from .sim_runtime import create_simulator
from .upgrade_trials import contact_loads, grasp_command


def _command(ms):
    # Keep the observer's shoulder, elbow and wrist pitch references unchanged.
    # Reuse the closure, but omit the horizontal sweep and subsequent release.
    # The 22 mm endpoint is a request. Stop during travel, not on goal arrival.
    row = grasp_command(min(ms / 1000, 3.6))
    row[17] = .200 + min(.022, .014 * max(0., ms / 1000 - 2.1))
    return row


def _score(plant, initial_z):
    loads, table = contact_loads(plant.model, plant.data)
    rise = 1000 * float(plant.data.body("block").xpos[2] - initial_z)
    return dict(rise_mm=round(rise, 4), on_table=table,
                finger_normal_n=[round(x, 5) for x in loads],
                suspended=not table and min(loads) > .001 and rise > 0)


def grasp_trial(scene, drop=False, *, realism=None, stop_probe=None):
    """Measure a normal pickup or lower left-fin friction at 8 s to induce slip.

    All times are milliseconds from ARM unless marked as post-STOP. First
    confirmations use host receive time, including the TLM1 link delay. A STOP
    receipt cancels queues. The MCU stop bit and the runtime's consecutive
    confirmation are separate observations, neither of which measures payload.
    Optional probes can extend scoring or apply a known disturbance after STOP.
    """
    if type(drop) is not bool:
        raise ValueError("expected a boolean drop flag")
    guard = CarryGuard()
    with create_simulator("mujoco", controller="parity", scene=scene,
                          bench=True, guard=guard, realism=realism) as robot:
        lab = robot._lab
        plant = lab.plant
        model, data = plant.model, plant.data
        mass_g = 1000 * float(model.body("block").mass[0])
        fins = [i for i in range(model.ngeom) if model.geom_group[i] == 3
                and model.geom(i).name.startswith(("left_a_fin_", "left_b_fin_"))]
        if not math.isclose(mass_g, 40.) or not fins:
            raise ValueError("expected the upgraded 40 g ParaFlex fixture")
        robot.initialize()
        obs = robot.arm()
        start = robot.now_ms
        z0 = float(data.body("block").xpos[2])
        injection = alert = lifted = lost = None
        before_injection = table_after_injection = None
        peak = 0.
        error = None
        for ms in range(PERIOD, 11_000 + PERIOD, PERIOD):
            if drop and robot.now_ms - start == 8000:
                before_injection = _score(plant, z0)
                model.geom_friction[fins, 0] = .045
                injection = robot.now_ms - start
            try:
                robot.submit_action(obs.action("whole_body", [_command(ms)]))
                obs = robot.step()
            except ProtocolError as exc:
                error = str(exc)
                robot.stop("control_error")
            elapsed = robot.now_ms - start
            if guard.observer.state == "alert" and alert is None:
                alert = elapsed
            sample = _score(plant, z0)
            peak = max(peak, sample["rise_mm"])
            if lifted is None and sample["suspended"] and sample["rise_mm"] >= 1.:
                lifted = elapsed
            if lifted is not None and lost is None and not sample["suspended"]:
                lost = elapsed
            # A brief loss of bilateral contact may precede the friction change.
            # Score actual table support separately from the first such sample.
            if injection is not None and table_after_injection is None and sample["on_table"]:
                table_after_injection = elapsed
            if not robot.is_running():
                break
        if robot.is_running():
            robot.stop("trial_end")

        stop_ms = robot.now_ms - start
        evidence_at_stop = guard.observer.state
        at_stop = _score(plant, z0)
        baseline = lab.snapshot()
        cancelled = (robot._executor.stop_acknowledged and not robot.remaining
                     and not baseline.status.queued and baseline.status.state in ("STOP_LATCHED", "FAULT"))
        origin = plant.pose
        initial_wheels = [a.position for a in baseline.axes[14:17]]
        lift_mm = 1000 * float(data.joint("lift").qpos[0] - .200)
        first_mcu = first_host = None
        checks, trace = [], []
        retained = at_stop["suspended"]
        horizon = stop_probe.horizon_ms if stop_probe is not None else 1500
        for dt in range(PERIOD, horizon + PERIOD, PERIOD):
            if stop_probe is not None:
                stop_probe.before_poll(plant, dt - PERIOD)
            try:
                snap = robot.poll_stop()
            except ProtocolError as exc:
                error = error or str(exc)
                break
            sample = _score(plant, z0)
            if dt <= 1500:
                retained &= sample["suspended"]
            if lifted is not None and lost is None and not sample["suspended"]:
                lost = stop_ms + dt
            if injection is not None and table_after_injection is None and sample["on_table"]:
                table_after_injection = stop_ms + dt
            if first_mcu is None and snap.status.stop_confirmed:
                first_mcu = dt
            if first_host is None and robot.state == "STOPPED":
                first_host = dt
            axes = snap.axes[14:17]
            # Keep physical displacement visible below encoder resolution.
            delta = [((a.position - q + 2048) % 4096) - 2048
                     for a, q in zip(axes, initial_wheels, strict=True)]
            row = dict(after_stop_ms=dt, feedback_ms=snap.status.now - start,
                       age_us_at_feedback=[a.age_us for a in axes],
                       speed_raw=[a.speed for a in axes], moving=[a.moving for a in axes],
                       encoder_delta_raw=delta, last_goal_raw=list(plant.last_speeds[:3]),
                       base_delta_mm_mrad=[round(1000 * (x - y), 6)
                                           for x, y in zip(plant.pose, origin, strict=True)])
            trace.append(row)
            if stop_probe is not None:
                stop_probe.observe(robot, snap, row, sample)
            if dt in (200, 500, 1000, 1500):
                evidence = lab.controller.evidence()
                checks.append(dict(**row, **sample, mcu_confirmed=snap.status.stop_confirmed,
                                   runtime=robot.state, lift_held=bool(evidence & 1),
                                   virtual_tx_complete=bool(evidence & 2), hold_written=bool(evidence & 4),
                                   nonquiet_axes=[axis.name for axis, a in zip(lab.profile.axes, snap.axes)
                                                  if a.speed or a.moving]))
        return dict(simulation_only=True, measured_currents=False, mass_g=mass_g,
                    case="friction_drop" if drop else "nominal", injection_ms=injection,
                    before_injection=before_injection,
                    first_table_contact_after_injection_ms=table_after_injection,
                    injected_friction=.045 if injection is not None else None,
                    requested_lift_travel_mm=22, peak_rise_before_stop_mm=peak,
                    lift_travel_at_stop_mm=round(lift_mm, 4),
                    first_suspended_above_1mm_ms=lifted, first_suspension_loss_ms=lost,
                    observer_at_stop=evidence_at_stop, alert_received_ms=alert,
                    observer_after_stop=robot.payload_evidence,
                    stop_requested_ms=stop_ms, stop_reason=robot.reason, cancellation_ack=cancelled,
                    at_stop=at_stop, first_mcu_confirmation_after_stop_ms=first_mcu,
                    first_host_confirmation_after_stop_ms=first_host, stop_checks=checks,
                    final_runtime=robot.state, controller_fault=lab.read().fault,
                    first_failure=lab.first_failure(), error=error,
                    suspended_through_1500ms=retained if len(trace) >= 1500 // PERIOD else None,
                    retention_source="MuJoCo bilateral contact >1 mN, positive rise, no table contact, sampled every 20 ms",
                    wheel_ids=[a.motor_id for a in lab.profile.axes[14:17]],
                    last_wheel_samples=trace[-10:])
