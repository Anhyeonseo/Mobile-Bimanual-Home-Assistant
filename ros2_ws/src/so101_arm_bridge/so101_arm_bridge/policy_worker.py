"""Optional asynchronous inference for an owner-driven RobotRuntime."""
from __future__ import annotations

from threading import Condition, Thread, current_thread
from typing import Callable

from .robot_runtime import Action, Observation, RobotRuntime, Ticket
from .wire import ProtocolError


def _generation(ticket: Ticket):
    return ticket.session, ticket.boot, ticket.profile_crc32, ticket.generation


class PolicyWorker:
    """One in-flight prediction, one waiting observation, one completed result.

    The thread entering the context owns offer(), drain() and the control loop.
    predict(obs) must treat sensor payloads as read-only and return obs.action(...).
    Only drain() interacts with the robot. Closing drops both slots and waits up
    to 100 ms. Python cannot cancel a blocked predictor, so it runs on a daemon
    thread and any late completion is discarded.
    """

    def __init__(self, predict: Callable[[Observation], Action]):
        if not callable(predict):
            raise TypeError("expected a policy predictor")
        self._predict = predict
        self._condition = Condition()
        self._pending = self._completed = self._last = None
        self._closed = False
        self._owner = None
        self._thread = Thread(target=self._run, name="policy-inference", daemon=True)

    def __enter__(self):
        if self._owner is not None or self._closed:
            raise RuntimeError("policy worker cannot be restarted")
        self._owner = current_thread()
        self._thread.start()
        return self

    def __exit__(self, *_):
        self.close()

    def _check_owner(self):
        if self._owner is not current_thread() or self._closed:
            raise RuntimeError("requires the active policy worker's control owner")

    def offer(self, obs: Observation) -> bool:
        """Replace waiting work. Ignore repeated or reordered samples."""
        self._check_owner()
        if not isinstance(obs, Observation):
            raise TypeError("expected a policy observation")
        with self._condition:
            t = obs.ticket
            if self._last is not None and t.session == self._last.session and (
                    t.generation, t.sample) <= (self._last.generation, self._last.sample):
                return False
            self._pending = obs
            self._last = t
            self._condition.notify()
            return True

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._pending is not None)
                if self._closed:
                    return
                obs, self._pending = self._pending, None
            try:
                action = self._predict(obs)
                if type(action) is not Action or action.ticket != obs.ticket:
                    raise ValueError("predictor must return an Action for the offered ticket")
                result = obs.ticket, action, None
            except BaseException as error:
                # Even a predictor exiting the thread must reach the control owner.
                result = obs.ticket, None, error
            with self._condition:
                if self._closed:
                    return
                self._completed = result
                if result[2] is not None:
                    # Do not let a later success overwrite an unobserved failure.
                    self._condition.wait_for(lambda: self._closed or self._completed is None)

    def drain(self, robot: RobotRuntime) -> bool:
        """Post once without waiting. True means queued for robot.step() validation."""
        self._check_owner()
        with self._condition:
            if self._completed is None:
                return False
            (ticket, action, error), self._completed = self._completed, None
            if error is not None and self._pending is not None and (
                    _generation(self._pending.ticket) == _generation(ticket)):
                self._pending = None
            self._condition.notify()
        if robot.state not in ("ARMED", "RUNNING"):
            return False
        if _generation(robot.get_observation().ticket) != _generation(ticket):
            return False
        if error is not None:
            robot.stop("inference_failure")
            raise ProtocolError("policy inference failed") from error
        return robot.post_action(action)

    def close(self):
        if self._closed:
            return
        with self._condition:
            self._closed = True
            self._pending = self._completed = None
            self._condition.notify()
        if self._owner is not None:
            self._thread.join(timeout=0.1)
