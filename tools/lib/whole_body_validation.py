"""Offline acceptance scenarios. All actions and disturbances are synthetic."""
from __future__ import annotations

import math

from so101_arm_bridge.policy_runtime import PolicyRuntime, proprioception
from so101_arm_bridge.whole_body_sil import (
    ARM, GET_STATE, START, STOP, WholeBodyLab, Status, encode, inventory,
)


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def _blend(a, b, progress):
    t = (1 - math.cos(math.pi * min(1., progress))) / 2
    return tuple(x+(y-x)*t for x, y in zip(a, b))


def _policy_rows(k, measured):
    # A known analytic trajectory, not inference from learned weights.
    reach = (.38, -.52, .84, -.30, .30, -.32, .044,
             -.28, -.43, .68, -.26, -.42, .36, .04, 0.,0.,0.,.26)
    close = (.07, -.21, .55, -.35, -.23, .46, .012,
             -.09, -.39, .74, -.40, .22, -.38, .017, 0.,0.,0.,.26)
    if k < 100:
        row = list(_blend(START,reach,(k+1)/100))
        s = math.sin(math.pi*(k+1)/100)
        row[14:17] = [.068*s,.036*s,.16*s]
        return "whole_body", [row], 1
    if k < 200:
        # Predict 50 absolute rows, replan after 20 to exercise replacement.
        chunk = []
        for j in range(50):
            row = list(_blend(reach,close,(k+j-99)/100)[:14])
            for g in (6,13):
                row[g] /= .05
            chunk.append(row)
        return "aloha",chunk,20
    if k < 360:
        # A velocity feedback law that re-observes at each chunk boundary.
        # Gripper speed is m/s. The base uses body twist and is not integrated here.
        chunk = []
        for j in range(16):
            remaining = max(.48,(360-k)*.02)
            row = [(target-current)/remaining for target,current in zip(START,measured)]
            s = math.sin(math.pi*min(1.,(k+j-199)/160))
            row[14:17] = [-.055*s, .025*s, -.12*s]
            chunk.append(row)
        return "velocity",chunk,8
    # End the velocity controller on measured pose. A direct jump to the
    # original lift height could violate the per-tick travel limit.
    return "whole_body", [_blend(measured,START,(j+1)/20) for j in range(20)],20


def _episode(lab, trace):
    def record(kind, target, status, observation):
        trace.append(dict(t_ms=lab.now,kind=kind,command=target,measured=measured,
                          pose=lab.plant.pose,state=status.state,observation49=observation,
                          feedback_age_ms=status.age,apply_ms=status.applied,
                          stop_confirmed=status.stop_confirmed))

    runtime = PolicyRuntime()
    measured = lab.plant.to_si(lab.arm().measured)
    record("준비",START,lab.read(),None)
    resample = 0
    peak = [0.]*18
    for k in range(400):
        if k == resample:
            kind, rows, consume = _policy_rows(k, measured)
            runtime.submit(kind,rows,dt_ms=20,observed_ms=lab.now,start_ms=lab.now,
                           now_ms=lab.now,sequence=k+1,valid_until_ms=lab.now+len(rows)*20)
            resample = k + consume
        target, status = lab.step_policy(runtime)
        previous, measured = measured, lab.plant.to_si(status.measured)
        obs = proprioception(measured,previous,.02,previous_action=target)
        require(len(obs)==49 and all(math.isfinite(v) for v in obs),"observation")
        record(kind,target,status,obs)
        for i, (a,b) in enumerate(zip(target,measured)):
            peak[i] = max(peak[i],abs(a-b))
    first = lab.stop().checked()
    require(not first.stop_confirmed and first.state=="STOP_LATCHED","stop must await feedback")
    lab.advance(20)
    last = lab.read().checked()
    previous, measured = measured, lab.plant.to_si(last.measured)
    record("정지 확인",target,last,proprioception(measured,previous,.02,previous_action=target))
    require(last.stop_confirmed and not any(lab.plant.last_speeds),"stop not confirmed")
    for i in range(18):
        samples = [f["measured"][i] for f in trace]
        require(max(samples)-min(samples)>.001,f"axis {i} did not move")
    joint_error = max(peak[i] for i in (*range(6),*range(7,13)))
    require(joint_error<.001 and max(peak[6],peak[13])<.00005 and
            max(peak[14:17])<.002 and peak[17]<.002, f"tracking error {peak}")
    return f"8초 · 400개 명령 · 49D 관측 · 관절 최대 오차 {joint_error*1000:.2f} mrad"


def validate(profile, library, geometry, *, events=None):
    names = [a.name for a in profile.axes[:14]] + ["base_vx", "base_vy", "base_yaw_rate", "lift"]
    report = dict(profile_crc32=profile.crc32, axis_names=names,
                  checks=[],trace=[],hardware_connected=False,learned_weights=False)
    def fresh(**kwargs):
        return WholeBodyLab(profile,library,geometry,events=events,**kwargs)

    def wiring():
        expected = inventory(profile)
        healthy = fresh(slots=reversed(expected))
        require(healthy.read().state=="READY" and not healthy.plant.writes,"boot state")
        for i in range(18):
            bad = expected.copy()
            bad[i] = (bad[i][0],bad[i][1],1-bad[i][2],bad[i][3])
            for slots in (expected[:i]+expected[i+1:],bad):
                lab = fresh(slots=slots)
                require(lab.read().fault=="INVENTORY" and not lab.plant.writes,"inventory gate")
        collision=expected.copy()
        collision[4]=(0,7,0,profile.model_raw)
        require(fresh(slots=collision).read().fault=="INVENTORY","duplicate address")
        return "18개 정상 · ID 충돌, 누락, 모드 오류 37건 차단"

    def wire():
        lab = fresh()
        data = encode(ARM,2,0,lab.identity())
        damaged = bytearray(data)
        damaged[-2] ^= 1
        require(not lab.exchange(bytes(damaged)) and lab.read().state=="READY","CRC accepted")
        require(lab.request(ARM,lab.identity()[:-1]+bytes([lab.identity()[-1]^1])).result
                =="PROFILE","profile mismatch accepted")
        lab.arm()
        require(lab.batch([(20,START),(40,START[:-1]+(.9,))],90).result=="RANGE"
                and lab.read().queued==0,"partial batch admission")
        wrong=lab.batch([(20,(1.,)+START[1:])],80)
        require(wrong.result=="RATE","oversized step")
        require(lab.batch([(10,START)],80).result=="TIME","short lead")
        # A late host iteration can still refill a live queue. The controller
        # continues its own ticks through a short gap in feedback.
        lab.batch([(20,START),(40,START),(60,START)],90).checked()
        lab.advance(35, feedback=False)
        require(lab.read().age == 35 and lab.read().applied == 20, "short feedback gap")
        lab.feedback()
        lab.batch([(80,START)],125).checked()
        lab.advance(45)
        require(lab.read().checked().applied == 80, "delayed queue refill")
        return "CRC·프로필·범위·시각 검사 통과, 35 ms 공백 후 예약 실행"

    def stop_test():
        lab = fresh()
        lab.arm()
        move=START[:14]+(.06,0.,0.,.201)
        lab.batch([(20,move),(40,move)],80).checked()
        lab.advance(20)
        require(any(lab.read().measured[14:17]),"drive never started")
        packet = encode(GET_STATE,4,20) + encode(STOP,5,20)
        require(not lab.exchange(packet[:3]),"partial frame")
        ack = Status.parse(lab.exchange(packet[3:]),5)
        require(ack.state=="STOP_LATCHED" and not ack.stop_confirmed and ack.queued==0,
                "incorrect stop acknowledgement")
        lab.advance(30)
        require(lab.read().stop_confirmed and not any(lab.plant.last_speeds),"stop not confirmed")
        require(lab.batch([(lab.now+20,move)],lab.now+80).result=="WRONG_STATE","restart")
        return "정지 접수와 관측 확인 분리 · 예약 폐기 · 재시작 차단"

    def failover():
        for failure,expected in (("silence","WATCHDOG"),("feedback","FEEDBACK"),
                                 ("stuck","TRACKING")):
            lab=fresh()
            lab.arm()
            if failure=="stuck":
                lab.plant.stuck.add(3)
            lab.batch([(20,START[:14]+(.06,0.,0.,.2))],160).checked()
            if failure=="stuck":
                lab.advance(20)
                for i in range(1,7):
                    target=list(START)
                    target[3]=i*.024
                    lab.batch([(lab.now+20,target)],lab.now+80).checked()
                    lab.advance(20)
                    if lab.read().state=="FAULT":
                        break
            else:
                lab.advance(120,feedback=failure!="feedback")
            ack=lab.read()
            require(ack.fault==expected and ack.state=="FAULT" and ack.queued==0,
                    f"{failure} -> {ack.fault}")
            lab.advance(5)
            require(not any(lab.plant.last_speeds),"non-zero drive after fault")
        lab=fresh()
        lab.plant.values[17]=599700
        lab.feedback()
        lab.arm()
        lab.batch([(20, START[:-1]+(.6,))],90).checked()
        lab.advance(60,feedback=False)
        require(lab.plant.values[17] <= 600000 and lab.plant.last_speeds[3]==0,
                "lift crossed endpoint with stale feedback")
        lab=fresh()
        lab.arm()
        lab.plant.stuck.add(3)
        target=list(START)
        target[3]=.08
        lab.batch([(60,target)],160).checked()
        lab.advance(60)
        lab.feedback((1<<18)-2)
        lab.plant.stuck.clear()
        lab.advance(30)
        require(lab.read().stop_confirmed and lab.plant.values[3]==0,
                "old goal resumed after releasing a stuck joint")
        return "통신 단절·센서 누락·팔꿈치 롤 고착과 해제·리프트 끝단 검사"

    for name,fn in (("모터 배치",wiring),("전송 규칙",wire),
                    ("정지와 재시작",stop_test),("고장 대응",failover),
                    ("정책 → 가상 모터 → 관측",lambda:_episode(fresh(),report["trace"]))):
        try:
            detail = fn()
            passed = True
        except Exception as exc:
            detail = f"{type(exc).__name__} · {exc}"
            passed = False
        report["checks"].append(dict(name=name,passed=passed,detail=detail))
    return report
