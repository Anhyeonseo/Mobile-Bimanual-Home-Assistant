"""Finite virtual-clock endurance test for the register and C control path."""
from __future__ import annotations

from collections import deque
import math

from .sim_runtime import create_simulator
from .whole_body_validation import require


def soak(minutes=30,*,controller="standard"):
    if type(minutes) is not int or not 1<=minutes<=120:
        raise ValueError("choose a 1..120 minute simulation")
    cycles = minutes*3000
    with create_simulator(controller=controller) as robot:
        robot.initialize()
        obs = robot.arm()
        start = robot.now_ms
        first = obs.measured
        high,low = list(first),list(first)
        oldest = last_applied = applied = switched = 0
        scheduled = deque()

        def verify_receipt(current):
            nonlocal last_applied,applied
            require(scheduled and current.applied_ms==scheduled[0].at and
                    current.applied==scheduled[0].target,"application differs from submitted point")
            scheduled.popleft()
            require(current.applied_ms==(last_applied+20 if last_applied else start+40),
                    "out-of-order or missed application")
            last_applied = current.applied_ms
            applied += 1

        for i in range(cycles):
            interval = (1,2,5,10)[(i//500)%4]
            if i%500==0 and i:
                obs = robot.switch_policy()
                switched += 1
            if i%interval==0:
                rows = []
                for j in range(interval):
                    k = i+j
                    q = [x+.07*math.sin(k*.012+n*.27) for n,x in enumerate(first)]
                    for n in (6,13):
                        q[n] = first[n]+.004*math.sin(k*.01+n)
                    q[14:17] = [.018*math.sin(k*.007),.01*math.cos(k*.006),.045*math.sin(k*.015)]
                    q[17] = first[17]+.012*math.sin(k*.011)
                    rows.append(q)
                batch = robot.submit_action(obs.action("whole_body",rows))
                require(len(batch)==interval,"unexpected chunk truncation")
                scheduled.extend(batch)
            obs = robot.step()
            require(obs is not None and obs.now_ms==start+(i+1)*20,"missing observation or clock drift")
            if obs.applied_ms:
                verify_receipt(obs)
            oldest = max(oldest,obs.now_ms-obs.ticket.observed_ms)
            for n,x in enumerate(obs.measured):
                high[n],low[n] = max(x,high[n]),min(x,low[n])
        moving = sum(b-a>.001 for a,b in zip(low,high))
        require(moving==18 and applied==cycles-2 and not robot.counts["hold"] and
                not robot.counts["rejected"] and oldest<=40,"soak criteria not met")
        # Two telemetry cycles trail command production. Collect them using
        # stationary position references and a base brake, then cancel holds.
        for _ in range(2):
            verify_receipt(robot.step())
        require(not scheduled and applied==cycles and robot.counts["hold"]==2,
                "final policy applications missing")
        robot.stop("end_of_soak")
        for _ in range(25):
            robot.poll_stop()
        require(robot.state=="STOPPED","unconfirmed soak stop")
        return dict(backend="registers",minutes=minutes,cycles=cycles,confirmed_endpoints=applied,
                    receipt_flush_cycles=2,outstanding_policy_points=len(scheduled),switches=switched,oldest_motor_ms=oldest,
                    moving_axes=moving,state=robot.state,counts=dict(robot.counts))
