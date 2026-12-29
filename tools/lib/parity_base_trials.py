"""Base-only MuJoCo stress cases on the no-I/O parity controller."""
from __future__ import annotations

import math
from dataclasses import replace
from statistics import mean

from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.wire import ProtocolError
from .realism import Realism
from .sim_runtime import create_simulator
from .system_trials import confirm_stop
from .whole_body_validation import require


FORWARD = (.016,0.,0.)
ZERO = (0.,0.,0.)


def _go(robot,obs,velocity):
    batch = robot.submit_action(obs.action("base_velocity",[velocity]*5))
    require(len(batch)==5,"incomplete base command")
    return batch


def _reverse(robot,twist):
    """1.6 s steady request, 2.2 s opposite request, 0.9 s ordinary zero."""
    robot.initialize()
    obs = robot.arm()
    goals,reads = [(0,0,0)],[]
    reverse = tuple(-v for v in twist)
    for i in range(235):
        if i%5==0:
            requested = twist if i<80 else reverse if i<190 else ZERO
            for point in _go(robot,obs,requested):
                goals.append(robot._lab.plant.to_wire(point.target)[14:17])
        obs = robot.step()
        require(obs is not None,"base lost telemetry")
        reads.append(obs.measured[14:17])
    peak = max(abs(v) for row in goals for v in row)
    step = max(abs(v-u) for a,b in zip(goals,goals[1:]) for u,v in zip(a,b))
    require(0<peak<=200 and 0<step<=8 and goals[-1]==(0,0,0),"parity speed or slew exceeded")
    target = tuple(v/ParityDrive.speed_ratio(twist) for v in twist)
    def plateau(begin,end,sign):
        expected = tuple(sign*v for v in target)
        words = ParityDrive.to_raw(expected)
        require(all(g==words for g in goals[begin+1:end+1]),"failed to hold wheel targets")
        measured = tuple(mean(col) for col in zip(*reads[begin:end]))
        require(all(abs(m-v)<tol and (v==0 or m*v>0)
                    for m,v,tol in zip(measured,expected,(.001,.001,.003))),
                "wrong plateau direction or steady-state speed")
        return measured

    positive = plateau(55,78,1)
    negative = plateau(155,185,-1)
    require(not any(reads[-1]),"normal braking failed to reach rest")
    delay = confirm_stop(robot)
    return dict(requested=twist,conditioned=target,positive=positive,negative=negative,
                peak_raw=peak,max_step_raw=step,cycles=len(reads),
                stop_confirm_ms=delay,state=robot.state)


def _interrupt(robot,mode):
    """Compare live STOP, lost TLM1, policy silence and new arm-only input."""
    lab = robot._lab
    robot.initialize()
    obs = robot.arm()
    for i in range(55):
        if i%5==0:
            _go(robot,obs,FORWARD)
        obs = robot.step()
    require(.015<obs.measured[14]<.017 and lab.plant.last_speeds[:3]==(-191,191,0),
            "interruption must start on the forward plateau")
    initial_q = obs.measured[0]
    x,y,_ = lab.plant.pose
    start = robot.now_ms
    first_zero = None

    def sample_output():
        nonlocal first_zero
        if not any(lab.plant.last_speeds[:3]):
            if first_zero is None:
                first_zero = robot.now_ms-start
        elif first_zero is not None:
            raise RuntimeError("wheel restarted after braking")

    if mode=="operator":
        robot.stop()
    elif mode=="telemetry_loss":
        lab.drop_reply = True
        try:
            robot.step()
        except ProtocolError:
            require(robot.state=="FAULT" and robot.reason=="telemetry response timeout",
                    "unexpected telemetry error")
        else:
            raise RuntimeError("lost feedback did not fault")
        finally:
            lab.drop_reply = False
    elif mode in ("silence","arm_only"):
        for i in range(40):
            if mode=="arm_only" and i%5==0:
                q = list(obs.anchor[:7])
                q[0] += .012
                robot.submit_action(obs.action("left_arm",[q]*5))
            obs = robot.step()
            sample_output()
            if not robot.is_running():
                break
        if mode=="arm_only":
            require(obs is not None and obs.measured[0]-initial_q>.05 and
                    first_zero is not None and first_zero>20,
                    "arm-only command starved or residual drive did not ramp down")
            robot.stop()
        else:
            require(not robot.is_running() and robot.reason=="policy_timeout",
                    "silence renewed policy lease")
    else:
        raise ValueError("unknown interruption")
    stop_request = robot.now_ms-start
    require(not robot.remaining and not lab.read().queued,"motion left queued")
    for _ in range(50):
        robot.poll_stop()
        sample_output()
        if robot.state=="STOPPED":
            break
    require(first_zero is not None and first_zero<=stop_request+20 and
            not any(lab.plant.values[14:17]),"drive failed to brake")
    faulted = mode=="telemetry_loss"
    require(robot.state==("FAULT" if faulted else "STOPPED"),"stop or fault was not retained")
    return dict(state=robot.state,reason=robot.reason,stop_request_ms=stop_request,
                first_zero_output_poll_ms=first_zero,
                stop_confirm_ms=None if faulted else robot.now_ms-start-stop_request,
                displacement_mm=1000*math.hypot(lab.plant.pose[0]-x,lab.plant.pose[1]-y),
                arm_delta_rad=obs.measured[0]-initial_q if mode=="arm_only" else None)


def base_trial(scene,seed,*,library=None,base_resistance_n=0.):
    """Run seven fresh sessions. Times are virtual, sensor rendering is off."""
    profile = replace(Realism.preset("stress", seed), base_resistance_n=base_resistance_n)
    def start():
        return create_simulator("mujoco",controller="parity",scene=scene,library=library,
                                realism=profile)

    trajectories,stops = [],{}
    for twist in (FORWARD,(.02,-.01,.025),(0.,.013,.09)):
        with start() as robot:
            trajectories.append(_reverse(robot,twist))
    for mode in ("operator","silence","telemetry_loss","arm_only"):
        with start() as robot:
            stops[mode] = _interrupt(robot,mode)
    return dict(seed=seed,stress=True,base_resistance_n=base_resistance_n,
                trajectories=trajectories,stops=stops)
