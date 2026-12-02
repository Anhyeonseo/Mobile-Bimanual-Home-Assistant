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
