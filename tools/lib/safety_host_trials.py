"""Unloaded ParaFlex travel in the upgraded MuJoCo scene, with the parity MCU."""
from __future__ import annotations

from .realism import Realism
from .sim_runtime import create_simulator
from .system_trials import confirm_stop
from .whole_body_validation import require


def free_rack_trial(scene, profile, request_step_mm, *, seed=24, library=None):
    """Renew an aggressive 25→8→42 mm left rack request on each fresh sample."""
    with create_simulator("mujoco", scene=scene, realism=Realism.preset(profile, seed),
                          controller="parity", library=library) as robot:
        robot.initialize()
        obs = robot.arm()
        positions, lags, steps = [], [], []
        for tick in range(260):
            before = obs.anchor[6]
            increment = request_step_mm / 1000
            target = max(.008, before - increment) if tick < 105 else min(.042, before + increment)
            point, = robot.submit_action(obs.action("gripper", [(target, obs.anchor[13])]))
            steps.append(abs(point.target[6] - before))
            obs = robot.step()
            require(obs is not None, f"free rack stopped at tick {tick}: {robot.reason}")
            positions.append(obs.measured[6])
            lags.append(abs(obs.applied[6] - obs.measured[6]))
        require(max(steps) <= .00050001 and max(lags) < .006, "rack shaping or tracking failed")
        require(abs(positions[104] - .008) < .0002 and abs(positions[-1] - .042) < .0002,
                "rack failed to settle at both endpoints")
        peak = 1000 * max(0., .008 - min(positions[:105]), max(positions[105:]) - .042)
        require(peak <= .2, f"STS rack overshoot {peak:.4f} mm")
        delay = confirm_stop(robot)
        return dict(profile=profile, seed=seed, request_step_mm=request_step_mm,
                    overshoot_mm=round(peak, 5),
                    admitted_peak_step_mm=round(1000 * max(steps), 4),
                    measured_peak_lag_mm=round(1000 * max(lags), 4),
                    minimum_mm=round(1000 * min(positions), 4),
                    maximum_mm=round(1000 * max(positions), 4),
                    settled_mm=[round(1000 * positions[i], 4) for i in (104, -1)],
                    state=robot.state, stop_confirmation_ms=delay)


def free_rack_trials(scene, *, seed=24, library=None):
    """Cover two ramp requests and an immediate endpoint in each model."""
    return [free_rack_trial(scene, profile, step, seed=seed, library=library)
            for profile in ("ideal", "typical", "stress") for step in (1., 2.2, 50.)]
