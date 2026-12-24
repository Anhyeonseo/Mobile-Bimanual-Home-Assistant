"""Paired-bus interruption tests with motion and an unconsumed command queue."""
from __future__ import annotations

from collections import Counter

from so101_arm_bridge.wire import ProtocolError
from .sim_runtime import create_simulator
from .system_trials import confirm_stop
from .whole_body_validation import require

# One full idle slot plus the missing tail fits on these UART phases only.
RESERVED = frozenset((0, 3, 5, 7, 10, 12, 17))
ISOLATED = ("drop", "checksum", "late")


def _drive(robot, obs):
    robot.submit_action(obs.action("base_velocity", [[.008, 0., 0.]] * 5))
    return robot.step()


def transport_case(index, action, *, library=None, events=None, baseline=False):
    with create_simulator(controller="parity", library=library, events=events) as robot:
        robot.initialize()
        obs = robot.arm()
        lab = robot._lab
        for _ in range(6):
            obs = _drive(robot, obs)
        require(any(lab.plant.last_speeds) and robot.remaining and lab.read().queued,
                "interruption requires motion and pending targets")
        axis = lab.profile.axes[index]
        bus = lab.motor_bus
        start = lab.now
        bus.inject[axis.bus, axis.motor_id] = (["drop", "drop"] if action == "repeated" else action)
        try:
            for _ in range(4):
                obs = _drive(robot, obs)
                if not robot.is_running():
                    break
        except ProtocolError:
            if lab.read().state != "FAULT" or robot.state != "FAULT":
                raise
        current = lab.read()
        retries = bus.retry_transactions
        case = dict(axis=index, bus=axis.bus, motor_id=axis.motor_id, name=axis.name,
                    injection=action, re_reads=retries)
        if baseline or action == "repeated":
            # With no spare slot the second loss occurs during the next sweep.
            if current.state == "STOP_LATCHED":
                require(not current.queued and not robot.remaining, "pending stop kept motion")
                lab.advance(20)
                current = lab.read()
            failure = lab.first_failure()
            require(current.state == "FAULT" and current.fault == "FEEDBACK" and
                    not current.queued and not robot.remaining and failure and
                    (failure["bus"], failure["motor_id"]) == (axis.bus, axis.motor_id),
                    f"failed loss attribution {case} {failure}")
            lab.advance(100)
            require(lab.read().state == "FAULT" and not any(lab.plant.last_speeds) and
                    lab.first_failure() == failure, "fault not retained after link recovery")
            return dict(**case, outcome="fault", detection_ms=failure["tick_ms"] - start)
        require(not lab.first_failure(), f"spurious hard failure {case}")
        if index in RESERVED:
            require(retries == 1 and obs is not None and current.state == "ACTIVE" and
                    robot.state == "RUNNING" and current.queued and any(lab.plant.last_speeds),
                    f"failed in-budget recovery {case}")
            require(all(not a.code and not a.packet_error for a in obs.motors),
                    "failed read was published as a measurement")
            outcome = "continued"
        else:
            require(not retries and not current.queued and not robot.remaining and
                    current.state == "STOP_LATCHED" and robot.reason == "feedback_recheck" and
                    obs is None and not current.stop_confirmed, f"invalid cancellation {case}")
            outcome = "cancelled"
        delay = confirm_stop(robot)
        require(lab.read().state == "STOP_LATCHED" and not lab.read().queued and
                not any(lab.plant.last_speeds) and not lab.first_failure(),
                f"stop not proven {case}")
        return dict(**case, outcome=outcome, confirmation_ms=delay)


def transport_trials(*, library=None, events=None, baseline=False):
    cases = [transport_case(i, action, library=library, events=events, baseline=baseline)
             for i in range(18) for action in (*ISOLATED, "repeated")]
    counts = Counter(row["outcome"] for row in cases if row["injection"] in ISOLATED)
    lost = [row for row in cases if row["injection"] == "repeated"]
    require(len(lost) == 18 and all(row["outcome"] == "fault" for row in lost),
            "missed a repeated loss")
    return dict(isolated=dict(counts), repeated_faults=len(lost),
                max_repeated_detection_ms=max(row["detection_ms"] for row in lost), cases=cases)
