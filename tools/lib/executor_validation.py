"""Deterministic Jetson acceptance episodes with real TLM1 and BATCH packets."""
from __future__ import annotations

from collections import Counter
import math

from scipy.spatial.transform import Rotation

from so101_arm_bridge.action_adapter import ActionAdapter, ACTION_DIMS
from so101_arm_bridge.policy_executor import PolicyExecutor
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from so101_arm_bridge.wire import ProtocolError
from .action_ik import OfflineIK
from .executor_timing import DelayedLab
from .feedback_bus import RegisterBus
from .upgrade_calibration import tcp_pose
from .whole_body_validation import require


def _cartesian(profile, anchor, delta):
    target = list(anchor)
    for start in (0,7):
        target[start] += .006 if start==0 else -.006
        target[start+2] -= .004
        target[start+4] += .002
    pose = []
    for start,side in ((0,"left"), (7,"right")):
        goal = tcp_pose(profile,side,target[start:start+6],target[17])
        R = goal[:3,:3]
        xyz = goal[:3,3]
        if delta:
            before = tcp_pose(profile,side,anchor[start:start+6],anchor[17])
            R = R @ before[:3,:3].T
            xyz = xyz-before[:3,3]
        pose.extend((*xyz,*Rotation.from_matrix(R).as_rotvec(),target[start+6]))
    return (*pose,0.,0.,0.,target[17])


def _segments(executor, profile):
    # Generate synthetic post-denormalization actions. All units are SI.
    start = executor.anchor
    reach = (.23,-.29,.54,-.22,.28,-.19,.04,
             -.24,-.24,.49,-.20,.24,.21,.038,0.,0.,0.,.235)
    for i in range(5):
        rows = []
        for j in range(12):
            frac = .5-.5*math.cos(math.pi*(12*i+j+1)/60)
            rows.append(tuple(x+(y-x)*frac for x,y in zip(start,reach)))
        yield "whole_body",rows,20,12
    for _ in range(3):
        a = executor.anchor
        # Ten predicted rows; replace the unsent tail after four.
        rows = [(a[0]+j*.01,*a[1:7],a[7]-j*.01,*a[8:14]) for j in range(1,11)]
        yield "joint_position", rows,40,8
    for _ in range(3):
        d = [0.]*18
        d[0],d[7],d[3],d[10],d[17] = -.002,.002,.001,-.001,-.0002
        yield "joint_delta",[d]*20,10,10
    for _ in range(4):
        v = [0.]*18
        v[1],v[8],v[6],v[13],v[17] = .12,.09,-.01,-.012,.012
        yield "velocity",[v]*6,33,10
    for _ in range(2):
        a = list(executor.anchor[:14])
        a[6],a[13] = .38,.44
        yield "aloha",[a]*50,20,12
    for s in (1,-1):
        yield "base_velocity",[[.040*s,-.022,.085*s]]*10,40,20
    for w in ((0.,0.),(.032,.038)):
        yield "gripper",[w]*20,20,20
    for kind in ("tcp_pose","tcp_delta"):
        for _ in range(4):
            yield kind,[_cartesian(profile,executor.anchor,kind=="tcp_delta")],100,5


def _mixed(lab):
    ik = OfflineIK()
    ex = PolicyExecutor(lab,adapter=ActionAdapter(ik))
    ex.arm()
    start = lab.now
    sequence = 0
    planned = {}
    trace = []
    kinds = Counter()
    applied = []
    ages = []
    corrections = Counter()

    def record(snap, label):
        t = snap.status.applied
        if t:
            require(t in planned and planned[t].target==ex.applied, "wrong applied policy action")
            if not applied or applied[-1]!=t:
                applied.append(t)
        require(len(ex.observation)==49 and tuple(ex.observation[-18:])==ex.applied and
                all(map(math.isfinite,ex.observation)), "incorrect action history")
        ages.append(max(a.age_us for a in snap.axes)+1000*snap.transit_ms)
        trace.append(dict(t_ms=lab.now-start,command=ex.applied,
                          measured=lab.plant.to_si(snap.status.measured),
                          state=ex.state,kind=planned[t].kind if t else label,
                          pose=lab.plant.pose,sweep=snap.sweep,applied=t,
                          queue=snap.status.queued,age_us=ages[-1]))

    for kind,rows,dt,n in _segments(ex,ik.profile):
        sequence += 1
        observed = ex.latest.status.now-ex.latest.status.age
        points = ex.submit(kind,rows,dt_ms=dt,sequence=sequence,
                           observed_ms=observed,valid_until_ms=observed+500)
        require(len(points)>=n, "unexpected policy truncation")
        for j in range(n):
            p = points[j]
            planned[p.at] = p
            kinds[kind] += 1
            corrections.update(p.corrections)
            record(ex.step(),kind)
    while ex.state in ("RUNNING","DRAINING"):
        record(ex.step(),"drain")
    require(list(planned)==applied and set(kinds)==set(ACTION_DIMS),"coverage or commitment mismatch")
    require(ex.reason=="plan_complete" and not ex.stable_stop,"unexpected terminal state")
    stop = lab.now
    first_stable = None
    for _ in range(12):
        s = ex.poll_stop()
        require(not s.status.queued and not any(lab.plant.last_speeds),"stop output")
        # Once stopped, the reference line shows the last confirmed policy
        # endpoint only. It is not a new request to the controller.
        trace.append(dict(t_ms=lab.now-start,command=ex.applied,
                          measured=lab.plant.to_si(s.status.measured),
                          state=ex.state,kind="stop_check",pose=lab.plant.pose,
                          sweep=s.sweep,applied=s.status.applied,queue=s.status.queued,
                          age_us=max(a.age_us for a in s.axes)+1000*s.transit_ms))
        if ex.stable_stop and first_stable is None:
            first_stable = lab.now-stop
    require(ex.state=="STOPPED" and ex.stable_stop, "no stable final stop")
    varying = sum(max(v)-min(v)>.001 for v in zip(*(row["measured"] for row in trace)))
    require(varying==18 and corrections["rate"] and max(ages)<=40000,"insufficient movement or stale")
    return dict(kinds=dict(kinds),commands=len(planned),applied=len(applied),
                duration_ms=stop-start,submitted=sequence,active_axes=varying,observation_size=49,
                resampled_intervals_ms=[10,20,33,40,100],corrections=dict(corrections),
                replaced_unsent=sum(r.get("replaced",0) for r in ex.events),
                oldest_us=max(ages),max_queue=max(r["queue"] for r in trace),
                confirmed_after_ms=first_stable,stop_state=ex.state,
                trace=trace,events=list(ex.events))


def _interruptions(make):
    rows = []
    for failure in ("cancel","expired","loss","stale","device","gap","callback","invalid_tail"):
        lab = make(failure in ("loss","stale"))
        ex = PolicyExecutor(lab)
        ex.arm()
        def submit(seq,rows,ttl=300):
            return ex.submit("base_velocity",rows,dt_ms=20,sequence=seq,
                             observed_ms=lab.now,valid_until_ms=lab.now+ttl)
        motion = [[.03,0.,0.]]*8
        submit(1,motion)
        for _ in range(3):
            ex.step()
        require(any(lab.plant.last_speeds),"expected moving drive")
        if failure in ("expired","invalid_tail"):
            try:
                submit(2, [*motion, [float("nan"),0.,0.]] if failure=="invalid_tail" else motion,
                       40 if failure=="expired" else 300)
            except ValueError:
                require(ex.remaining==5 and ex.last_sequence==1,"invalid chunk overwrote active policy")
            else:
                raise RuntimeError("accepted rejected chunk")
            ex.step()
            ex.stop(failure)
        elif failure=="cancel":
            ex.stop("operator_cancel")
        else:
            if failure=="device":
                lab.motor_bus.inject[1,11]="drop"
            if failure=="gap":
                lab.advance(5)
            if failure=="callback":
                ex.guard = lambda snap: 1/0
            lab.late_reply = failure=="stale"
            lab.drop_reply = failure=="loss"
            try:
                ex.step()
            except (ProtocolError,ZeroDivisionError):
                require(ex.state=="FAULT","unsafe fault state")
            else:
                raise RuntimeError(f"missed {failure} failure")
            lab.late_reply = lab.drop_reply = False
        require(ex.remaining==0 and not lab.read().queued,"outstanding motion after interruption")
        for _ in range(8):
            snap = ex.poll_stop()
            require(not any(lab.plant.last_speeds) and not snap.status.queued,"drive not zero")
        try:
            submit(3,motion)
        except ProtocolError:
            pass
        else:
            raise RuntimeError("unsolicited restart")
        rows.append(dict(test=failure,state=ex.state,reason=ex.reason,queue_empty=True))
    old = make()
    ex = PolicyExecutor(old)
    ex.arm()
    ex.stop("session_end")
    for _ in range(6):
        ex.poll_stop()
    successor = ex.recover(make(boot=2))
    require(ex.state=="RETIRED" and successor.state=="IDLE","handover state")
    successor.arm()
    successor.submit("base_velocity",[[0.,0.,0.]],dt_ms=20,sequence=1,boot=2,
                     observed_ms=successor.lab.now,valid_until_ms=successor.lab.now+100)
    successor.step()
    successor.step()
    for _ in range(6):
        successor.poll_stop()
    require(successor.state=="STOPPED","new session did not stop")
    return rows


def run(profile,library,geometry):
    events = []
    def make(delayed=False,boot=1):
        lab = DelayedLab if delayed else WholeBodyLab
        return lab(profile,library,geometry,events=events,boot=boot,motor_bus=RegisterBus())
    immediate = _mixed(make())
    timed = _mixed(make(True))
    failures = _interruptions(make)
    return dict(immediate=immediate,timed=timed,interruptions=failures,
                recovery="fresh compatible boot, explicit arm, new policy only",
                communication_records=len(events)),events
