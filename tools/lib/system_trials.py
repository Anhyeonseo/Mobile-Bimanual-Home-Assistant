"""Cross-backend conformance episodes. Only scoring and fault injection see the lab."""
from __future__ import annotations

from .action_ik import OfflineIK
from .executor_validation import _cartesian
from .sim_runtime import LIBRARY, create_simulator
from .whole_body_validation import require
from so101_arm_bridge.wire import ProtocolError
from so101_arm_bridge.policy_executor import LEAD
from so101_arm_bridge.policy_planning import PERIOD


def usable_points(action, now_ms, timeout_ms, receipt_ms):
    """Independent count of ticks whose final receipt precedes every expiry."""
    end = action.expires_at(timeout_ms)
    return sum(now_ms + LEAD + offset + receipt_ms < end
               for offset in range(0, len(action.rows)*action.dt_ms, PERIOD))


def example_action(obs, kind, profile):
    """Synthetic policy output. Consume only the observation and nominal kinematics."""
    a = list(obs.anchor)
    a[14:17] = [0.,0.,0.]
    if kind=="whole_body":
        goal = (.08,-.075,.12,-.09,.07,-.05,.032,
                -.08,-.075,.12,-.09,.07,.05,.032,0.,0.,0.,.212)
        rows = [[x+(y-x)*j/10 for x,y in zip(a,goal)] for j in range(1,11)]
    elif kind in ("left_arm","right_arm"):
        i = 0 if kind=="left_arm" else 7
        rows = [[a[i]+(.003 if i==0 else -.003)*j,*a[i+1:i+7]] for j in range(1,11)]
    elif kind=="lift":
        rows = [[a[17]-.00065*j] for j in range(1,11)]
    elif kind=="base_velocity":
        rows = [[.02,-.01,.025]]*10
    elif kind=="gripper":
        rows = [[.027,.031]]*10
    elif kind in ("joint_position","aloha"):
        a[5],a[12] = -.02,.02
        if kind=="aloha":
            a[6],a[13] = .6,.56
        rows = [a[:14]]*10
    elif kind in ("joint_delta","velocity"):
        v = [0.]*18
        v[1],v[3],v[8],v[10],v[17] = .1,.13,.08,-.12,.009
        rows = [[x*.02 for x in v] if kind=="joint_delta" else v]*10
    elif kind in ("tcp_pose","tcp_delta"):
        return obs.action(kind,[_cartesian(profile,a,kind=="tcp_delta")],dt_ms=200,ttl_ms=450)
    else:
        raise ValueError("unknown demonstration format")
    return obs.action(kind,rows,ttl_ms=450)


def confirm_stop(robot):
    if robot.is_running():
        robot.stop("demo_complete")
    for i in range(50):
        robot.poll_stop()
        if robot.state=="STOPPED":
            return (i+1)*20
    raise RuntimeError(f"stationary state not confirmed {robot.state} {robot.reason}")


def stream(backend, *, scene=None, library=None, events=None, capture=None,
           realism=None, controller="standard"):
    profile = OfflineIK().profile
    physical = backend=="mujoco"
    sensors = {"rgbd":400,"lidar":500} if physical else None
    with create_simulator(backend,scene=scene,library=library,events=events,
                          sensors=physical,required_sensors=sensors,timeout_ms=450,
                          realism=realism,controller=controller) as robot:
        robot.initialize()
        obs = robot.arm()
        start = obs.now_ms
        trace,frames,planned = [],[],{}
        stamps = {k:set() for k in sensors or {}}
        kinds = ("whole_body","left_arm","right_arm","lift","base_velocity","gripper",
                 "joint_position","joint_delta","velocity","aloha","tcp_pose","tcp_delta")
        require(set(kinds)==set(robot.formats),"incomplete format coverage")

        def record(o):
            require(o is not None and len(o.features)==49 and tuple(o.features[-18:])==o.applied,
                    f"missing or inconsistent observation {robot.state} {robot.reason}")
            if o.applied_ms:
                point,kind = planned[o.applied_ms]
                require(point.target==o.applied,"applied command differs from admitted point")
            else:
                kind = "ARM"
            fresh = False
            for name,seen in stamps.items():
                frame = o.sensors[name]
                require(0<=o.now_ms-frame.captured_ms<sensors[name] and frame.payload["valid"].any(),
                        "stale or empty sensor frame")
                fresh |= frame.captured_ms not in seen
                seen.add(frame.captured_ms)
            frames.append(capture(o.sensors) if fresh and capture else None)
            trace.append(dict(t_ms=o.now_ms-start,kind=kind,command=o.applied,measured=o.measured,
                              state=robot.state,pose=tuple(float(x) for x in robot._lab.plant.pose),
                              applied_ms=o.applied_ms,observed_ms=o.ticket.observed_ms,
                              sensors={k:f.captured_ms for k,f in o.sensors.items()}))

        record(obs)
        for index,kind in enumerate(kinds):
            if index:
                obs = robot.switch_policy()
            action = example_action(obs,kind,profile)
            # Sensor jitter may shorten the usable prefix. Never replay a
            # truncated tail with a fresh ticket to reach a fixed count.
            count = usable_points(action, obs.now_ms, 450, getattr(robot._lab,"final_receipt_ms",0))
            batch = robot.submit_action(action)
            require(0 < len(batch)==count,f"unexpected {kind} horizon {len(batch)} vs {count}")
            for point in batch:
                planned[point.at] = point,kind
                obs = robot.step()
                record(obs)
        # Read back the last two applications before cancelling the new holds.
        if realism is not None:
            # Delayed captures can leave just enough time for the chunk but
            # no spare cycles. Explicitly request a brake on a NEW observation.
            hold = (*obs.anchor[:14],0.,0.,0.,obs.anchor[17])
            robot.submit_action(obs.action("whole_body",[hold]*2))
        for _ in range(2):
            record(robot.step())
        require([r["applied_ms"] for r in trace if r["applied_ms"]]==list(planned),
                "missing, repeated or reordered receipt")
        stopped_ms = confirm_stop(robot)
        moved = sum(max(axis)-min(axis)>.001 for axis in zip(*(r["measured"] for r in trace)))
        require(moved==18,"a policy channel did not move")
        summary = dict(backend=backend,formats=list(kinds),applied=len(planned),moving_channels=moved,
                       counts=dict(robot.counts),sensor_frames={k:len(v) for k,v in stamps.items()},
                       state=robot.state,stop_confirm_ms=stopped_ms,origin_ms=start,
                       max_motor_age_ms=max(start+r["t_ms"]-r["observed_ms"] for r in trace))
        return summary,trace,frames


def _move(obs):
    return obs.action("base_velocity",[[.02,0.,0.]]*5)


def transport_faults(library=LIBRARY,events=None):
    """Inject one fault per independent session, retaining all wire events."""
    results = {}
    for mode in ("silent_policy","stale_policy","drop_reply","late_reply","elbow_11","missed_cycle"):
        with create_simulator(library=library,events=events) as robot:
            lab = robot._lab
            robot.initialize()
            first = robot.arm()
            robot.submit_action(_move(first))
            previous = robot.step()
            if mode=="silent_policy":
                for _ in range(25):
                    if not robot.is_running():
                        break
                    robot.step()
                require(robot.reason=="policy_timeout" and not robot.is_running()
                        and robot.now_ms<first.ticket.observed_ms+320,"timeout did not stop")
                confirm_stop(robot)
            elif mode=="stale_policy":
                new = robot.switch_policy()
                require(not robot.post_action(_move(previous)),"old inference accepted")
                robot.submit_action(new.action("lift",[[new.anchor[17]]]))
                require(robot.step().anchor[14:17]==(0.,0.,0.),"handover retained base velocity")
                confirm_stop(robot)
            else:
                if mode=="elbow_11":
                    lab.motor_bus.inject[1,11] = "drop"
                elif mode=="missed_cycle":
                    lab.advance(5)
                else:
                    setattr(lab,mode,True)
                try:
                    robot.step()
                    if mode=="elbow_11":
                        # A read in the second half of the cycle misses the
                        # TLM1 capture. Firmware must already inhibit motion.
                        status = lab.read()
                        require(status.fault=="FEEDBACK" and not status.queued,
                                "servo loss bypassed firmware interlock")
                        robot.step()
                except ProtocolError:
                    pass
                require(robot.state=="FAULT" and not robot.post_action(_move(previous)),
                        f"{mode} did not latch a fault")
                lab.drop_reply = lab.late_reply = False
                for index in range(10):
                    try:
                        robot.poll_stop()
                    except ProtocolError as error:
                        # Reject the incomplete sweep still in transit. Never
                        # count it as stationary evidence or clear the latch.
                        if (mode!="elbow_11" or index or
                                str(error)!="invalid or expired TLM1 sweep"):
                            raise
                require(robot.state=="FAULT" and not any(lab.plant.last_speeds),"fault reset or output")
            status = lab.read()
            require(not robot.remaining and not status.queued,"unflushed motion")
            results[mode] = dict(state=robot.state,reason=robot.reason,mcu_fault=status.fault)
    return results


def scene_faults(scene):
    """Verify atomic rejections and camera/lidar watchdogs in real simulation frames."""
    results = {}
    for bench in (False,True):
        with create_simulator("mujoco",scene=scene,bench=bench,timeout_ms=480) as robot:
            robot.initialize()
            first = robot.arm()
            robot.submit_action(first.action("base_velocity",[[0.,0.,0.]]*6))
            obs = robot.step()
            rows = []
            for j in range(1,15):
                q = list(obs.anchor)
                if bench:
                    q[17] -= .02*j/14
                else:
                    q[0],q[7] = -.35*j/14,.35*j/14
                rows.append(q)
            mode = "table" if bench else "self"
            try:
                robot.submit_action(obs.action("whole_body",rows,ttl_ms=480))
            except ValueError as exc:
                require(str(exc).startswith("collision at") and robot.remaining==5,
                        f"expected atomic collision rejection, got {exc}")
                results[mode] = str(exc)
            require(mode in results,"unsafe motion accepted")
            require(robot.step().anchor==obs.anchor,"bad plan replaced safe commands")
            confirm_stop(robot)
    for sensor in ("rgbd","lidar"):
        with create_simulator("mujoco",scene=scene,sensors=True,
                              required_sensors={sensor:210}) as robot:
            robot.initialize()
            robot.arm()
            robot._source.set_enabled(sensor,False)
            # Withhold the first inference so that the required channel's
            # own timeout is reached before a policy lease can expire.
            for _ in range(18):
                if not robot.is_running():
                    break
                robot.step()
            require(robot.reason=="sensor_timeout/"+sensor and not robot.remaining
                    and not robot._lab.read().queued,"missing required sensor not handled")
            results[sensor] = dict(reason=robot.reason,ms=robot.now_ms)
            confirm_stop(robot)
        with create_simulator("mujoco",scene=scene,sensors=True,
                              required_sensors={sensor:240}) as robot:
            robot.initialize()
            initial = robot.arm()
            robot._source.set_enabled(sensor,False)
            plan = robot.submit_action(initial.action("base_velocity",[[.02,0.,0.]]*20))
            for _ in range(20):
                if not robot.is_running():
                    break
                robot.step()
            deadline = initial.ticket.sensor_deadline_ms
            require(robot.reason=="sensor_deadline/"+sensor and not robot._lab.read().queued
                    and plan[-1].at<robot.now_ms<deadline,"moving sensor outage exceeded lease")
            results[sensor+"_moving"] = dict(reason=robot.reason,stop_ms=robot.now_ms,
                                             deadline_ms=deadline,points=len(plan))
            confirm_stop(robot)
    return results
