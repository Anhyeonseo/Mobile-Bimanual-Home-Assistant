"""Generate only STS-readable channels and score a causal observer afterwards."""
from __future__ import annotations

from dataclasses import dataclass, asdict
import math
from statistics import median

import numpy as np

from so101_arm_bridge.grasp_observer import Feedback, GraspObserver, MODES
from .grasp_bench import label


@dataclass(frozen=True)
class Sensor:
    period_ms: int
    delay_ms: int
    tick_noise: float
    current_noise: float
    gain_spread: float
    offset_ticks: float
    offset_current: float
    current_scale: float = 1.
    average_frames: int = 1


# Sensitivity assumptions, not measured noise specifications.
SENSORS = {
    "ideal": Sensor(20,0,0.,0.,0.,0.,0.),
    "nominal": Sensor(20,20,.35,1.,.15,.5,1.),
    "filtered": Sensor(20,20,.35,1.,.15,.5,1.,average_frames=5),
    "half_gain": Sensor(20,20,.35,1.,.15,.5,1.,current_scale=.5),
    "stress": Sensor(60,60,1.,3.,.35,1.,3.),
}
# Illustrative 12 V ST-3215-C018 ratio only. Phase current is not supply
# current. This conversion is a sensitivity hypothesis, not identification.
COUNTS_PER_NM = 2.7 / (30*.0980665) / .0065


def motor_stream(motor, sensor, seed):
    """A causal virtual READ. Input: time, four shaft angles and four torques."""
    if motor.ndim!=2 or motor.shape[1]!=9 or not np.isfinite(motor).all():
        raise ValueError("invalid motor trace")
    if sensor.period_ms % 20 or sensor.delay_ms % 20 or sensor.period_ms<20 or sensor.delay_ms<0:
        raise ValueError("integer multiples of a 20 ms frame required")
    if (not len(motor) or motor[0,0] != 0 or np.any(np.diff(motor[:,0]) != 20)
            or sensor.average_frames < 1 or not sensor.current_scale > 0):
        raise ValueError("invalid motor sampling or sensor settings")
    rng = np.random.default_rng(seed)
    # Noise is independent of scenario outcome. Matched trials get identical
    # realizations so condition-specific random bits cannot serve as a label.
    q0 = rng.uniform(-sensor.offset_ticks,sensor.offset_ticks,4)
    i0 = rng.uniform(-sensor.offset_current,sensor.offset_current,4)
    gain = 1.+rng.uniform(-sensor.gain_spread,sensor.gain_spread,4)
    sample = motor[::sensor.period_ms//20]
    q = sample[:,1:5]*(4096/math.tau)+2048+q0+rng.normal(0.,sensor.tick_noise,(len(sample),4))
    torque = sample[:,5:]
    if sensor.average_frames > 1:
        # Trailing window only. A centred filter would grant advance notice.
        n = sensor.average_frames
        padded = np.pad(torque, ((n-1,0),(0,0)), mode="edge")
        torque = np.lib.stride_tricks.sliding_window_view(padded,n,axis=0).mean(-1)
    i = torque*COUNTS_PER_NM*gain*sensor.current_scale+i0+rng.normal(0.,sensor.current_noise,(len(sample),4))
    frames=[]
    for t, positions, currents in zip(sample[:,0],np.rint(q),np.rint(i),strict=True):
        if t+sensor.delay_ms<=motor[-1,0]:
            frames.append(Feedback(int(t)+sensor.delay_ms,tuple(map(int,positions)),tuple(map(int,currents))))
    return frames


def observe(frames, mode, keep=False):
    estimator = GraspObserver(mode)
    history=[]
    for sample in frames:
        state = estimator.update(sample)
        if keep:
            history.append(dict(t_ms=sample.t_ms,position=sample.position[0], current=None if sample.current is None else sample.current[0],
                                arm=estimator.arm,estimate=state))
    return dict(final=estimator.state,held_ms=estimator.held_ms,alert_ms=estimator.alert_ms),history


def summarize(records, sensor, mode):
    """Count each trial once. No conditioning on the observer's decision."""
    confusion = {name: {key:0 for key in ("held","alert","unknown","closing","supporting")}
                 for name in ("held","lost","drift","failed_lift","miss","ambiguous")}
    alarms_after_acquisition = pre_loss = early = false_lift = timely = early_false = 0
    delays, margins = [], []
    for record in records:
        truth = record["truth"]
        prediction = record["predictions"][sensor][mode]
        kind = truth["state"]
        confusion[kind][prediction["final"]] += 1
        t = prediction["alert_ms"]
        if kind in ("failed_lift","miss") and prediction["held_ms"] is not None:
            false_lift += 1
        if kind!="lost" or t is None or t<truth["acquired_ms"]:
            continue
        alarms_after_acquisition += 1
        margin = truth["loss_ms"]-t
        margins.append(margin)
        pre_loss += int(margin>0)
        if truth["onset_ms"] is not None:
            timely += int(truth["onset_ms"]-100 <= t < truth["loss_ms"])
            early_false += int(t<truth["onset_ms"]-100)
            delays.append(t-truth["onset_ms"])
            early += int(t<truth["onset_ms"])
    total = {k:sum(row.values()) for k,row in confusion.items()}
    held_predictions = sum(row["held"] for row in confusion.values())
    return dict(n=len(records), actual=total, confusion=confusion,
                final_held_total=held_predictions,
                final_held_precision=confusion["held"]["held"]/held_predictions if held_predictions else None,
                held_correct=confusion["held"]["held"], held_false_alarm=confusion["held"]["alert"],
                lost_alarm_after_acquisition=alarms_after_acquisition, lost_alarm_before_loss=pre_loss,
                lost_alarm_before_5mm=early, lost_median_margin_ms=median(margins) if margins else None,
                lost_median_delay_from_5mm_ms=median(delays) if delays else None,
                drift_alarm=confusion["drift"]["alert"],
                failed_lift_or_miss_ever_held=false_lift,
                near_onset_before_loss=timely, more_than_100ms_early=early_false)


def evaluate_case(c,motor,truth,post):
    result = dict(condition=asdict(c),truth=label(truth),postflight=post,predictions={})
    for name,sensor in SENSORS.items():
        frames=motor_stream(motor,sensor,3215+c.family)
        result["predictions"][name]={mode:observe(frames,mode)[0] for mode in MODES}
    return result


def example(title,c,motor,truth):
    frame = motor_stream(motor,SENSORS["nominal"],3215+c.family)
    result,rows = observe(frame,"combined",True)
    score=label(truth)
    ref=score["reference_ms"]//20
    for row in rows:
        row["dz_mm"]=float(truth[row["t_ms"]//20,2]-truth[ref,2])
    return dict(title=title,rows=rows,alert_ms=result["alert_ms"],onset_ms=score["onset_ms"],
                loss_ms=score["loss_ms"])
