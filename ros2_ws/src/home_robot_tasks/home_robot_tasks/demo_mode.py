"""Presentation demo switch (HOME_ROBOT_DEMO=1).

Relaxes procedural checks that stopped field runs without a physical hazard:
lidar freshness margins, repeated-return aborts, the post-park lidar re-check,
and the loaded carry handoff. Kept: e-stop, firmware wheel limit/watchdog,
path obstacle pauses, MoveIt collision checks and controller freshness.
Unset, every check behaves exactly as before.
"""
import os


def enabled():
    return os.environ.get('HOME_ROBOT_DEMO') == '1'


# Lidar runs at 5 Hz with occasional 0.4 s gaps; 0.35 s paused the base ~300 times per approach.
SCAN_MAX_AGE_S = .6
# Seconds a sensor/obstacle wait may last before the trial requires an operator resume.
WAIT_LIMIT_S = 15.
# Accept the final park when the base front is within this distance of the target gap.
PARK_GAP_TOLERANCE_M = .05
# Planning scene crop: observed obstacle boxes farther than this (horizontal,
# base frame) from the target cannot meet an SO-101 arm working at the target;
# the 12-02 capture had 7,694 boxes, ~1,860 within 0.5 m.
SCENE_RADIUS_M = .6


# Highest wheel raw the demo will command: the 0x24930 wheel-raw400 image
# (CRC listed in unified_commissioning) accepts it; older images reject it.
MAX_WHEEL_RAW = 400


def wheel_speed_raw(policy_raw):
    """Demo wheel limit: HOME_ROBOT_WHEEL_RAW (<=MAX_WHEEL_RAW), demo mode only.

    The firmware wheel limit must be at least this value (raw100 image: 100,
    CRC 3026452955: 200, wheel-raw400 image: 400).
    """
    if not enabled():
        return policy_raw
    value = int(os.environ.get('HOME_ROBOT_WHEEL_RAW', policy_raw))
    if not 0 < value <= MAX_WHEEL_RAW:
        raise ValueError(f'HOME_ROBOT_WHEEL_RAW must be within 1..{MAX_WHEEL_RAW}')
    return value


# Fine start-pose hypotheses around where demo runs begin (in front of the
# cabinet). 12-02: the coarse global search missed (0.91,-0.71,1.14) although
# it scored better (0.0417) than the look-alike it chose near (-0.2,-2.65).
START_AREA_XY = (.85, -.65)
START_AREA_HALF_M = .35
START_AREA_YAW = (.4, 1.6)


def start_area_hypotheses(step_m=.04, step_rad=.05):
    if not enabled():
        return []
    import numpy as np
    (cx, cy), h = START_AREA_XY, START_AREA_HALF_M
    return [[float(x), float(y), float(t)]
            for x in np.arange(cx-h, cx+h+1e-9, step_m)
            for y in np.arange(cy-h, cy+h+1e-9, step_m)
            for t in np.arange(START_AREA_YAW[0], START_AREA_YAW[1]+1e-9, step_rad)]
