"""Bridge Jetson TCP actions to the verified offline elbow-roll kinematics."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation

from .upgrade_calibration import load_calibration, tcp_pose
from .upgrade_ik import solve_tcp


class OfflineIK:
    """Local six-joint endpoint solve at one specified lift height."""

    def __init__(self, profile=None):
        # Retain our own verified copy, independent of caller mutation.
        self.profile = load_calibration()
        if profile is not None and profile != self.profile:
            raise ValueError("expected the current offline elbow-roll calibration")

    def __call__(self, side, pose, *, seed_rad, previous_lift_m, lift_m, delta):
        target = np.eye(4)
        target[:3, 3] = pose[:3]
        target[:3, :3] = Rotation.from_rotvec(pose[3:]).as_matrix()
        if delta:
            # The previous TCP is at the old lift. Transform the rotation
            # about the TCP itself, without rotating the translation vector.
            prior = tcp_pose(self.profile, side, seed_rad, previous_lift_m)
            target[:3, 3] += prior[:3, 3]
            target[:3, :3] = target[:3, :3] @ prior[:3, :3]
        return solve_tcp(self.profile, side, target, lift_m, seed_rad)["q_rad"]
