"""Preflight from on-board feedback and an independent nominal geometry model.

This path has no access to the physics plant. Only the robot subtree of a
nominal model is retained. External boxes come from a survey or perception.
The reference plane and the two-arm geometry are expressed in base_link.
"""
from __future__ import annotations

from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.observation_state import MOTOR_MAX_AGE_MS
from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.policy_runtime import _integer, _vector
from .sim_collision import KinematicSweep
from .upgrade_calibration import ROOT, load_calibration


def free_space_guard(scene):
    """Public policy runner's surveyed starting pose and no-entry bench volume.

    The bench, legs and stock 60 mm block are one reserved workspace. Allow
    45 mm on each side for initial XY uncertainty (3 sigma of the stress
    preset). A contact task must supply its own surveyed map instead.
    """
    pad = .045
    floor = load_calibration()["ground_z_m"]
    volume = ((.422-pad, .008-pad, floor), (.688+pad, .338+pad, floor+.720))
    return MeasuredCollision(scene, base_pose=(-.38, 0., 0.), boxes=[volume])


class Odometry:
    """Relative planar wheel odometry. Use only with the parity drive profile."""

    def __init__(self, base_pose=(0., 0., 0.)):
        self.pose = _vector(tuple(base_pose), 3)
        self._last = None

    def update(self, obs):
        ticket = obs.ticket
        now = _integer(obs.now_ms, "now")
        stamp = _integer(ticket.observed_ms, "motor feedback stamp")
        if (not 0 <= now-stamp <= MOTOR_MAX_AGE_MS or len(obs.motors) != 18 or
                any(m.code or not m.plausible() or not 0 <= m.age_us <= 40000
                    for m in obs.motors[14:17])):
            raise ValueError("unusable wheel feedback")
        identity = ticket.session, ticket.boot, ticket.profile_crc32
        wheels = tuple(m.position for m in obs.motors[14:17])
        if self._last is not None:
            previous_session, previous_stamp, previous = self._last
            dt = stamp-previous_stamp
            # A policy switch can publish a second ticket for the same sweep.
            if (identity != previous_session or not 0 <= dt <= MOTOR_MAX_AGE_MS or
                    (dt == 0 and wheels != previous)):
                raise ValueError("interrupted wheel odometry")
            # Signed, shortest arc on each 12-bit wheel encoder. The parity
            # model expresses its synthetic speed word in counts per second.
            delta = tuple((b-a+2048) % 4096-2048 for a, b in zip(previous, wheels))
            if max(map(abs, delta)) > 2 + math.ceil(dt*.001*4096):
                raise ValueError("wheel encoder discontinuity")
            dx, dy, dyaw = ParityDrive.to_twist(delta)
            x, y, yaw = self.pose
            c, s = math.cos(yaw+dyaw/2), math.sin(yaw+dyaw/2)
            self.pose = (x+c*dx-s*dy, y+s*dx+c*dy, yaw+dyaw)
        self._last = identity, stamp, wheels
        return self.pose


class MeasuredCollision(KinematicSweep):
    """Guard with explicit 50 Hz feedback and a replaceable obstacle map.

    Call observe(obs) from the control owner after each publication (including
    arm). No inferred joints from actions or simulator-specific zero offsets.
    Boxes are pairs of opposing corners in the initial base_link world frame.
    In the absence of observed obstacles only self and floor are checked.
    """

    def __init__(self, scene_path, *, base_pose=(0., 0., 0.), boxes=()):
        self.odometry = Odometry(base_pose)
        self._measurement = None
        self._profile = load_profile(ROOT/"config/robot/g474_orin.json")
        cal = load_calibration()
        self._ground = cal["ground_z_m"]
        path = Path(scene_path).resolve()
        self._robot = root = ET.parse(path).getroot()
        root.find("compiler").set("meshdir", str(path.parent))
        world = root.find("worldbody")
        body = world.find("body[@name='base']")
        if body is None or cal["hardware_crc32"] != self._profile.crc32:
            raise ValueError("incompatible geometry or hardware profile")
        # Whitelist the robot only. No fixture geometry, props or mocap bodies
        # from the benchmark can affect the measured guard.
        world[:] = [body]
        ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 .02")
        self.set_boxes(boxes)

    def set_boxes(self, boxes):
        """Replace the survey at a stationary scene transition, retaining odometry."""
        root = deepcopy(self._robot)
        world = root.find("worldbody")
        for i, box in enumerate(boxes):
            a = np.asarray(box)
            if (a.shape != (2, 3) or a.dtype.kind not in "iuf" or not np.isfinite(a).all()
                    or not np.all(a[1] > a[0])):
                raise ValueError("invalid world obstacle")
            lo, hi = a.astype(float)
            pos, half = (lo+hi)/2, (hi-lo)/2
            pos[2] -= self._ground
            ET.SubElement(world, "geom", name=f"obstacle_{i}", type="box",
                          pos=" ".join(map(str, pos)), size=" ".join(map(str, half)))
        model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        arms = {i: a.name for i, a in enumerate(self._profile.axes[:14]) if i not in (6, 13)}
        super().__init__(model, arms, slow_lift=True)

    def observe(self, obs):
        self._measurement = None
        if (obs.ticket.profile_crc32 != self._profile.crc32 or len(obs.motors) != 18 or
                any((m.bus, m.motor_id) != (a.bus, a.motor_id) or m.code or not m.plausible()
                    or not 0 <= m.age_us <= 40000 for m, a in zip(obs.motors, self._profile.axes))):
            raise ValueError("unusable collision feedback")
        joints, twist = self._endpoint(obs.measured)
        pose = self.odometry.update(obs)
        self._measurement = (obs.ticket.observed_ms, np.r_[pose, joints], np.array(twist))
        return pose

    def _initial_twist(self, now_ms):
        if self._measurement is None or not 0 <= now_ms-self._measurement[0] <= MOTOR_MAX_AGE_MS:
            raise ValueError("missing or stale collision feedback")
        _, q, twist = self._measurement
        # The private model contains only nominal, unloaded passive links.
        self._data.qpos[:] = self._model.qpos0
        self._data.qpos[self._indices] = q
        return twist
