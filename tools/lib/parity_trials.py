"""Offline parity checks. Only the scorer reads dynamics or controller internals."""
from __future__ import annotations

from .realism_trials import _reference
from .sim_runtime import Realism, create_simulator
from .system_trials import confirm_stop
from .whole_body_validation import require


def _check_final_hold(trace):
    """Require a full second at rest inside the lift's 2 mm goal tolerance."""
    last = trace[-50:]
    require(all(row["at_rest"] and not row["goal_raw"] and
                abs(212000 - row["measured_um"]) <= 2000 for row in last),
            "lift arrival or hold failed")
    heights = [row["height_mm"] for row in last]
    span = max(heights) - min(heights)
    require(span < .05, "excessive lift movement during the last second")
    return heights[-1], span


def lift_trial(job):
    scene, mode, seed = job
    with create_simulator("mujoco", scene=scene, controller="parity",
                          realism=Realism.preset(mode, seed)) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        raw = obs.motors[17].position
        arrival = held = rest = None
        wraps = reversals = 0
        trace = []
        for i in range(525):
            # Renew the 2.4 s realism trajectory's endpoint for the geared column.
            if i % 5 == 0:
                rows = [_reference(j) for j in range(i, i + 5)]
                robot.submit_action(obs.action("whole_body", rows))
            obs = robot.step()
            t = (i + 1) * 20
            require(obs is not None and robot.state == "RUNNING", "lost motion lease")
            word = obs.motors[17].position
            wraps += word - raw > 2048
            raw = word
            speed = lab.plant.last_speeds[3]
            reversals += speed > 0
            require(abs(speed) <= 100, "lift drive over cap")
            measured = round(obs.measured[17] * 1e6)
            physical = float(lab.plant.data.joint("lift").qpos[0]) * 1000
            if measured >= 210000 and arrival is None:
                arrival = t
            if arrival and lab.controller.evidence() & 1 and held is None:
                held = t
            if obs.at_rest and rest is None:
                rest = t
            trace.append(dict(ms=t, height_mm=physical, measured_um=measured, goal_raw=speed,
                              encoder=word, base_vx_m_s=obs.measured[14], at_rest=obs.at_rest))

        require(wraps == 1 and not reversals and arrival and held and rest and
                0 < arrival <= held <= 9500, "lift arrival or hold failed")
        final, span = _check_final_hold(trace)
        confirmed = confirm_stop(robot)
        require(lab.controller.evidence() & 7 == 7 and not lab.first_failure(), "invalid hold evidence")
        return dict(mode=mode, seed=seed, wraps=wraps, arrival_ms=arrival, lift_held_ms=held,
                    rest_ms=rest, final_mm=final, residual_mm=212 - final, final_span_mm=span,
                    positive_commands=reversals, stop_confirm_ms=confirmed, state=robot.state), trace


# Order matters: the host and emulator each append to a single wire event log.
_FAULT_CASES = (
    "power", "wrong_mode", "torque", "left", "right", "drive", "elbow_11",
    "wheel_current", "arm_load", "jaw_current", "stuck_lift", "stuck_arm",
)
# Axis index, byte offset in READ(56, 15), negative sign-magnitude word.
# Present_Load uses bit 10. Present_Current uses bit 15.
_EFFORT_FAULTS = {
    "wheel_current": (15, 13, (1 << 15) | 321),
    "arm_load": (3, 4, (1 << 10) | 950),
    "jaw_current": (13, 13, (1 << 15) | 320),
}


def _inject_fault(lab, case):
    plant, bus = lab.plant, lab.motor_bus
    if case == "power":
        plant.power_good = False
    elif case == "wrong_mode":
        plant.modes[10] ^= 1
    elif case == "torque":
        plant.torque_mask &= ~(1 << 6)
    elif case in ("left", "right", "drive"):
        bus.missing_receipt = case
    elif case == "elbow_11":
        # A persistent loss includes the one independent in-budget re-read.
        bus.inject[1, 11] = ["drop","drop"]
    elif case in _EFFORT_FAULTS:
        index, offset, word = _EFFORT_FAULTS[case]

        def inject(p, i, t):
            data = bytearray(bus.raw(p, i, t))
            if i == index:
                data[offset:offset + 2] = word.to_bytes(2, "little")
            return bytes(data)

        bus.source = inject
    elif case == "stuck_lift":
        plant.stuck.add(17)
    elif case == "stuck_arm":
        plant.stuck.add(3)
    else:
        raise ValueError(f"unknown fault case {case}")


def _fault_trial(robot, case):
    """Drive the MCU directly, then verify the first failure survives later sweeps."""
    robot.initialize()
    obs = robot.arm()
    lab = robot._lab
    start = lab.now
    _inject_fault(lab, case)
    for n in range(1, 46):
        row = list(obs.anchor)
        row[3] = .01 * min(20, n)
        row[17] += .001 * min(12, n)
        lab.batch([(lab.now + 20, row)], lab.now + 80).checked()
        lab.advance(20)
        if lab.read().state == "FAULT":
            break
    status = lab.read()
    failure = lab.first_failure()
    require(status.state == "FAULT" and not status.queued and failure,
            f"failure did not latch for {case}")
    lab.motor_bus.source = None
    lab.advance(100)
    require(lab.first_failure() == failure and not any(lab.plant.last_speeds) and
            lab.read().state == "FAULT", "recovered without reboot or lost first failure")
    return dict(elapsed_ms=failure["tick_ms"] - start, reason=status.fault, first_failure=failure)


def fault_trials(*, library=None, events=None):
    results = {}
    for case in _FAULT_CASES:
        with create_simulator(controller="parity", library=library, delayed=False, events=events) as robot:
            results[case] = _fault_trial(robot, case)
    return results


def _deliver_scan(robot, obs, blank):
    """Substitute exactly one lidar observation, then restore sensor delivery."""
    guard = robot._source
    source = guard.source
    scan = dict(obs.sensors["lidar"].payload)
    scan["valid"] = scan["valid"].copy()
    scan["ranges_m"] = scan["ranges_m"].copy()
    if blank:
        scan["valid"][:] = False
        scan["ranges_m"][:] = 0.
    else:
        # With the configured 180° mount this beam ends near (+119,+200) mm.
        scan["valid"][279] = True
        scan["ranges_m"][279] = .204
    guard.source = lambda now: {"lidar": (now, scan)}
    try:
        robot.step()  # New observation arrives at the end of this cycle.
    finally:
        guard.source = source


def travel_trial(scene, *, blank=False):
    """Require immediate cancellation on a blocked or unavailable lidar scan."""
    from so101_arm_bridge.wire import ProtocolError

    with create_simulator("mujoco", scene=scene, controller="parity", sensors=True,
                          required_sensors={"lidar": 500, "rgbd": 400}) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        for i in range(32):
            if i % 5 == 0:
                robot.submit_action(obs.action("base_velocity", [(.016, 0., 0.)] * 5))
            obs = robot.step()
        require(obs.measured[14] > .015 and robot.remaining > 0 and lab.read().queued,
                "expected live motion with both queues occupied")

        _deliver_scan(robot, obs, blank)
        receipt = robot.now_ms
        try:
            robot.step()  # Preflight must cancel already queued motion before sending.
        except ProtocolError as error:
            reason = str(error)
        else:
            raise RuntimeError("accepted travel through a blocked or unavailable scan")
        require("lidar" in reason and robot.now_ms == receipt and not robot.remaining and
                lab.read().state == "STOP_LATCHED" and not lab.read().queued, "failed to cancel travel")
        for _ in range(50):
            robot.poll_stop()
            if robot._executor.stable_stop:
                break
        require(robot._executor.stable_stop and not any(lab.plant.last_speeds),
                "failed to brake after scan fault")
        return dict(case="blank" if blank else "obstacle", reason=reason,
                    cancellation_after_receive_ms=0, stationary_after_ms=robot.now_ms - receipt,
                    state=robot.state, base_m_s_before=obs.measured[14])
