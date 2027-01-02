#!/usr/bin/env python3
"""Run a local predict(observation) function on a virtual robot. No device transport."""
from __future__ import annotations

import argparse
from importlib import import_module
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = list(map(str,(ROOT,ROOT/"build/physics_deps",ROOT/"build/sil_deps",
                             ROOT/"ros2_ws/src/so101_arm_bridge",ROOT/"ros2_ws/src/home_robot_tasks")))
os.environ.setdefault("MUJOCO_GL","egl")
os.environ["OPENBLAS_NUM_THREADS"] = os.environ["OMP_NUM_THREADS"] = "1"


def predict(obs):
    """Replace this example by passing --policy my_module:predict."""
    rows = []
    for offset in range(1,6):
        t = (obs.now_ms+offset*20)*.001
        rows.append([.013*math.sin(2*t),.008*math.cos(t),.02*math.sin(t)])
    return obs.action("base_velocity",rows)


def _worker_cycles(robot, predictor, obs, cycles, hz):
    """Pace the virtual controller independently of the optional model thread."""
    from so101_arm_bridge.policy_worker import PolicyWorker

    with PolicyWorker(predictor) as worker:
        reason = "policy_failure"
        try:
            for tick in range(cycles):
                # Never replay a backlog of wall clock ticks if physics or
                # rendering runs slowly. All lease checks use simulator time.
                wake = time.monotonic() + .020
                if robot.state in ("ARMED", "RUNNING"):
                    worker.drain(robot)
                    if tick % (50 // hz) == 0:
                        worker.offer(obs)
                obs = robot.step()
                if not robot.is_running():
                    return
                if tick + 1 < cycles:
                    time.sleep(max(0., wake - time.monotonic()))
            reason = "episode_complete"
        finally:
            # Cancel motion before closing a potentially blocked predictor.
            if robot.is_running():
                robot.stop(reason)


def _virtual_cycles(robot, predictor, obs, cycles, hz, delay_ms):
    """Deterministic virtual delay. A synchronous predictor pauses the clock."""
    from so101_arm_bridge.robot_runtime import Action
    from so101_arm_bridge.wire import ProtocolError

    pending = None
    next_start = 0
    for tick in range(cycles):
        if robot.state in ("ARMED","RUNNING"):
            if pending and tick==pending[0]:
                robot.post_action(pending[1])
                pending = None
            if pending is None and tick>=next_start:
                action = predictor(obs)
                if type(action) is not Action or action.ticket!=obs.ticket:
                    raise ProtocolError("predict must return an action for this observation")
                next_start = tick+50//hz
                if delay_ms:
                    pending = (tick+delay_ms//20,action)
                else:
                    robot.post_action(action)
        obs = robot.step()
        if not robot.is_running():
            break


def run_policy(robot, predictor, *, cycles, hz=10, delay_ms=0, asynchronous=False):
    """Run a paced worker or a deterministic simulation with injected latency."""
    if (type(cycles) is not int or cycles<1 or type(hz) is not int or hz not in (5,10,25,50)
            or type(delay_ms) is not int or delay_ms<0 or delay_ms%20):
        raise ValueError("expected positive cycles, supported rate and a whole number of 20 ms ticks")
    if type(asynchronous) is not bool or (asynchronous and delay_ms):
        raise ValueError("choose asynchronous inference or a virtual delay")
    robot.initialize()
    obs = robot.arm()
    try:
        if asynchronous:
            _worker_cycles(robot, predictor, obs, cycles, hz)
        else:
            _virtual_cycles(robot, predictor, obs, cycles, hz, delay_ms)
    except BaseException:
        if robot.is_running():
            robot.stop("policy_failure")
        raise
    if robot.is_running():
        robot.stop("episode_complete")
    for _ in range(50):
        robot.poll_stop()
        if robot.state=="STOPPED":
            break
    return dict(state=robot.state,reason=robot.reason,counts=dict(robot.counts),
                virtual_ms=robot.now_ms,hz=hz,delay_ms=delay_ms,asynchronous=asynchronous)


def main():
    from tools.lib.sil_build import ControllerMode
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--backend",choices=("registers","mujoco"),default="registers")
    cli.add_argument("--dynamics", choices=("station", "reference"),
                     help="MuJoCo parity defaults to station. Use reference for the original free-rolling model.")
    cli.add_argument("--realism",choices=("ideal","typical","stress"),default="ideal")
    cli.add_argument("--seed",type=int,default=0,help="repeatable virtual hardware sample")
    cli.add_argument("--overrides",type=Path,help="JSON file of Realism parameter overrides")
    cli.add_argument("--controller",choices=tuple(mode.value for mode in ControllerMode),default="parity",
                     help="legacy lift / measured base model, or compare earlier SIL modes")
    cli.add_argument("--policy",help="trusted local Python module:function, e.g. my_policy:predict")
    cli.add_argument("--seconds",type=int,default=5)
    cli.add_argument("--hz",type=int,choices=(5,10,25,50),default=10)
    cli.add_argument("--delay-ms",type=int,default=0,help="virtual inference delay in 20 ms steps")
    cli.add_argument("--async-policy",action="store_true",
                     help="run inference on a separate thread and pace each simulated tick to at least 20 ms")
    cli.add_argument("--fetch",action="store_true",help="fetch missing pinned CAD for MuJoCo")
    args = cli.parse_args()
    if not 1<=args.seconds<=7200 or args.delay_ms<0 or args.delay_ms%20:
        cli.error("choose 1..7200 seconds and a nonnegative multiple of 20 ms")
    if args.async_policy and args.delay_ms:
        cli.error("choose --async-policy or --delay-ms")
    from dataclasses import asdict,replace
    from tools.lib.realism import Realism
    try:
        realism = Realism.preset(args.realism,args.seed)
        if args.overrides:
            values = json.loads(args.overrides.read_text(encoding="utf-8"))
            if not isinstance(values,dict) or "seed" in values:
                cli.error("expected a JSON object, supply seed separately")
            realism = replace(realism,**values)
    except (ValueError,TypeError,OSError) as error:
        cli.error(str(error))
    if args.backend!="mujoco" and (args.realism!="ideal" or args.overrides):
        cli.error("realism profiles require --backend mujoco")
    if args.dynamics and (args.backend != "mujoco" or args.controller != "parity"):
        cli.error("--dynamics requires --backend mujoco --controller parity")
    station = args.backend == "mujoco" and args.controller == "parity" and args.dynamics != "reference"
    predictor = predict
    if args.policy:
        mod,sep,name = args.policy.partition(":")
        if not sep or not mod or not name:
            cli.error("expected module:function")
        predictor = getattr(import_module(mod),name)
        if not callable(predictor):
            cli.error("expected a callable predictor")
    from tools.lib.sim_runtime import create_simulator, PROFILE
    subprocess.run([sys.executable,"-B","tools/run/verify_runtime.py","--through","2","--host-only"],
                   cwd=ROOT,check=True)
    if args.controller!="standard":
        from tools.run.verify_runtime import build_sil
        build_sil(args.controller)
    with TemporaryDirectory(dir=ROOT/"build") as tmp:
        options = {}
        if args.backend=="mujoco":
            from so101_arm_bridge.hardware_profile import load_profile
            from tools.lib import elbow_assets, paraflex_assets
            from tools.lib.upgrade_trials import prepare_upgrade
            if args.fetch:
                elbow_assets.fetch()
                paraflex_assets.fetch()
            prepare_upgrade(load_profile(PROFILE),Path(tmp))
            scene = Path(tmp) / "scene.xml"
            if station:
                from tools.lib.robust_bench import build_station
                if not args.overrides or "base_resistance_n" not in values:
                    realism = replace(realism, base_resistance_n=.5)
                scene = build_station(scene, base_n=realism.base_resistance_n)
            options = dict(scene=scene,sensors=True,
                           required_sensors={"rgbd":400,"lidar":500})
            if args.controller == "parity":
                from tools.lib.step6_guard import free_space_guard
                options["measured_guard"] = free_space_guard(scene)
        with create_simulator(args.backend,realism=realism,controller=args.controller,**options) as robot:
            result = run_policy(robot,predictor,cycles=args.seconds*50,hz=args.hz,
                                delay_ms=args.delay_ms,asynchronous=args.async_policy)
    result.update(backend=args.backend,controller=args.controller,profile=args.realism,
                  preflight=("measured + lidar" if "measured_guard" in options else
                             "simulation reference" if args.backend == "mujoco" else "registers only"),
                  dynamics="station" if station else "reference",
                  parameters=asdict(realism))
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if result["state"]!="STOPPED" or result["reason"]!="episode_complete" or not result["counts"].get("admitted"):
        raise SystemExit(1)


if __name__=="__main__":
    main()
