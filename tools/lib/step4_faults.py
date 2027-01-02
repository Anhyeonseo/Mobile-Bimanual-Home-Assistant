"""Compound failures on moving virtual STS buses, using the parity C image.

The host link and sensor timestamps are synthetic. A zero command here proves
braking was requested, not that a physical chassis stopped in one MCU tick.
"""
from __future__ import annotations

from so101_arm_bridge.sil_protocol import TICK_MS
from so101_arm_bridge.wire import ProtocolError

from .feedback_bus import ENTRY
from .safety_trials import _drive
from .sim_runtime import create_simulator
from .whole_body_validation import require

# (bus, STS ID). The first two trials are positive controls. Matched elbow
# slots are consumed in bus order. A recoverable read is not a hard cause.
_CONTROLS = ("clean", "isolated_retry")
_INJECT = {
    "clean": {},
    "isolated_retry": {(1, 11): "drop"},
    "dual_uart": {(0, 11): "drop", (1, 11): "checksum"},
    "checksum_and_heat": {(0, 11): "checksum", (1, 11): (7, 72)},
    "torque_and_drop": {(1, 11): "drop"},
    "retry_and_timeout": {(1, 11): "drop"},
    "retry_and_delay": {(1, 11): "drop"},
    "retry_and_sensor_replay": {(1, 11): "drop"},
    "device_and_timeout": {(1, 11): "status"},
    "recheck_then_heat": {(0, 7): "checksum"},
    "stop_then_dual_uart": {(0, 11): "drop", (1, 11): (7, 72)},
}
# First *latched* failure, including the read code from sweep.h. For the
# recheck case the wheel error only cancels motion, then the hot jaw trips.
_CAUSES = {
    "dual_uart": ("sample", "right_elbow_roll", 3),
    "checksum_and_heat": ("sample", "right_elbow_roll", 5),
    "torque_and_drop": ("configuration", "left_elbow_roll", 0),
    "device_and_timeout": ("sample", "right_elbow_roll", 4),
    "recheck_then_heat": ("sample", "right_gripper", 5),
    "stop_then_dual_uart": ("sample", "left_elbow_roll", 2),
}
_HOST_ERRORS = {
    "retry_and_timeout": "telemetry response timeout",
    "retry_and_delay": "missed telemetry delivery",
    "retry_and_sensor_replay": "invalid or reordered sensor frame",
    "device_and_timeout": "telemetry response timeout",
}


def _interrupt(robot, name, start):
    lab = robot._lab
    if name == "stop_then_dual_uart":
        robot.stop("operator")
    lab.motor_bus.inject.update(_INJECT[name])
    if name == "torque_and_drop":
        lab.plant.torque_mask &= ~(1 << 3)
    if name == "retry_and_sensor_replay":
        # Replay a real timestamp from the prior cycle, not an obstacle scan.
        robot._source = lambda now: {"lidar": (start, (1.,))}
    lab.drop_reply = name in ("retry_and_timeout", "device_and_timeout")
    lab.late_reply = name == "retry_and_delay"
    error = None
    try:
        # No fresh policy output. The two queues already contain real motion.
        for _ in range(2):
            if robot.is_running():
                robot.step()
    except ProtocolError as exc:
        error = str(exc)
    finally:
        lab.drop_reply = lab.late_reply = False

    if name in _CONTROLS:
        require(error is None and robot.is_running() and lab.read().queued
                and any(lab.plant.last_speeds), "unnecessary cancellation on " + name)
        robot.stop("control_complete")
    elif name in _HOST_ERRORS:
        require(error == _HOST_ERRORS[name], f"unexpected {name} error: {error}")
    elif name == "recheck_then_heat":
        require(robot.reason == "feedback_recheck" and lab.read().fault == "RECHECK"
                and not lab.first_failure(), "busy UART failed to latch a recheck")
        lab.motor_bus.inject[1, 6] = (7, 71)
    return error


def _settle(robot, name, ack):
    lab = robot._lab
    cause = lab.first_failure()
    if name in _CAUSES:
        # Delayed faults can come after STOP and before the next TLM1.
        for _ in range(3):
            if robot.state == "FAULT" and cause:
                break
            try:
                robot.poll_stop()
            except ProtocolError:
                if robot.state != "FAULT" or lab.read().state != "FAULT":
                    raise
            require(not robot._executor.stable_stop, "invalid telemetry confirmed a stop")
            if cause is None:
                cause = lab.first_failure()
        require(cause and (cause["source"], cause["name"], cause["read_code"]) == _CAUSES[name],
                f"incorrect first failure for {name}: {cause}")
        if name == "torque_and_drop":
            lab.plant.torque_mask |= 1 << 3
        # Another unrelated fault, then healthy reads, cannot clear the latch.
        lab.motor_bus.inject[0, 1] = "status"
        lab.advance(120)
    else:
        for _ in range(25):
            robot.poll_stop()
            if robot._executor.stable_stop:
                break
        require(robot._executor.stable_stop and lab.read().stop_confirmed,
                "missing stationary evidence after " + name)
    status = lab.read()
    expected = "FAULT" if name in _CAUSES else "STOP_LATCHED"
    host_fault = name in _CAUSES or name in ("retry_and_timeout", "retry_and_delay")
    require(robot.state == ("FAULT" if host_fault else "STOPPED")
            and status.state == expected and not robot.remaining and not status.queued
            and not lab.motor_bus.inject and not any(lab.plant.last_speeds)
            and status.applied == ack.applied and lab.first_failure() == cause,
            "restarted motion, dropped injection or lost first cause on " + name)
    return cause


def _check_brake(plant, trace, name, start, trigger):
    """Check every outgoing wheel and lift goal, including post-fault holds."""
    if name == "recheck_then_heat":
        # The first failed wheel read cancels motion before the host sees it.
        trigger = next(t for kind, t, plan, *_ in trace if kind == "read" and t > start
                       and any(bus == 0 and read[2] == 7
                               for bus, _, _, read in ENTRY.iter_unpack(plan[4:])))
    zero = None
    for kind, tick, packet, *_ in trace:
        if kind != "sts" or tick <= start:
            continue
        goals = plant.decode_goals(packet)
        if any(goals[i] for i in range(14, 18)):
            require(zero is None, "drive restarted after zero on " + name)
        elif zero is None:
            zero = tick
    require(zero == trigger + TICK_MS, "missing immediate brake command on " + name)
    return zero - start


def _trial(robot, name, trace):
    lab = robot._lab
    robot.initialize()
    obs = robot.arm()
    if name == "retry_and_sensor_replay":
        robot._source = lambda now: {"lidar": (now, (1.,))}
    for _ in range(12):
        obs = _drive(robot, obs)
    host_queue, mcu_queue = robot.remaining, lab.read().queued
    require(obs.measured[14] > .005 and host_queue and mcu_queue, "missing live queued travel")
    start = lab.now
    error = _interrupt(robot, name, start)
    ack = lab.read()
    require(not robot.is_running() and robot._executor.stop_acknowledged and not robot.remaining
            and not ack.queued and not ack.stop_confirmed and ack.state in ("STOP_LATCHED", "FAULT")
            and ack.now - start <= 40, "missing cancellation for " + name)
    require(not robot.post_action(obs.action("base_velocity", [[.008, 0., 0.]])),
            "pre-stop policy result admitted after cancellation")
    cause = _settle(robot, name, ack)
    retries = lab.motor_bus.retry_transactions
    require(retries == int(name == "isolated_retry" or name.startswith("retry_and_")),
            "unexpected re-read count on " + name)
    # Try a fresh command on the same MCU session even after healthy reads.
    reply = lab.batch([(lab.now + 40, obs.anchor)], lab.now + 80)
    require(reply.result == "WRONG_STATE" and not reply.queued and reply.applied == ack.applied,
            "latched controller accepted motion on " + name)

    trigger = min(ack.now, cause["tick_ms"]) if cause else ack.now
    first_zero = _check_brake(lab.plant, trace, name, start, trigger)
    return dict(case=name, host_queue_before=host_queue, mcu_queue_before=mcu_queue,
                base_m_s_before=obs.measured[14], host_error=error, host_state=robot.state,
                cancellation_ms=ack.now-start, first_zero_command_ms=first_zero,
                first_failure_ms=cause["tick_ms"] - start if cause else None,
                mcu_state=reply.state, first_failure=cause, re_reads=retries,
                stationary_verified=robot._executor.stable_stop, restart_result=reply.result)


def compound_trials(*, library=None, events=None):
    """Replay identical stimuli on the native controller or the ARM emulator."""
    cases = []
    for name in _INJECT:
        trace = []
        with create_simulator(controller="parity", library=library, events=trace) as robot:
            cases.append(_trial(robot, name, trace))
        if events is not None:
            events.extend(trace)
    return dict(controls=len(_CONTROLS), compound_count=len(cases)-len(_CONTROLS),
                max_cancel_ms=max(c["cancellation_ms"] for c in cases if c["case"] not in _CONTROLS),
                cases=cases)
