"""Explicit simulation assumptions. All distances and angles use SI units.

The presets are sensitivity cases, not fitted hardware measurements. Distinct
random streams keep sensor, placement and actuator experiments independent.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
import math


@dataclass(frozen=True)
class Realism:
    seed: int = 0
    mount_position_sigma_m: float = 0.
    mount_angle_sigma_rad: float = 0.
    rgb_sigma_dn: float = 0.
    depth_sigma_at_1m_m: float = 0.
    depth_quantum_m: float = 0.
    depth_dropout: float = 0.
    lidar_sigma_m: float = 0.
    lidar_relative_sigma: float = 0.
    lidar_dropout: float = 0.
    rgbd_delay_ms: int = 0
    lidar_delay_ms: int = 0
    sensor_jitter_ms: int = 0
    base_xy_sigma_m: float = 0.
    base_yaw_sigma_rad: float = 0.
    joint_zero_sigma_rad: float = 0.
    joint_deadband_rad: float = 0.
    motor_delay_ms: int = 0
    motor_jitter_ms: int = 0
    current_sigma_counts: float = 0.
    load_sigma_counts: float = 0.
    # Effective dry resistance per horizontal axis in N. Zero keeps the
    # reference fixture available as a conservative free-rolling control.
    base_resistance_n: float = 0.

    def __post_init__(self):
        bounds = dict(seed=2**32-1,rgb_sigma_dn=255,depth_quantum_m=.05,
                      rgbd_delay_ms=400,lidar_delay_ms=400,sensor_jitter_ms=100,
                      motor_delay_ms=150,motor_jitter_ms=75,current_sigma_counts=500,
                      load_sigma_counts=500)
        for f in fields(self):
            value = getattr(self,f.name)
            integral = f.name=="seed" or f.name.endswith("_ms")
            if (type(value) not in ((int,) if integral else (int,float)) or
                    not 0<=value<=bounds.get(f.name,1.) or not math.isfinite(value)):
                raise ValueError("invalid simulation parameter "+f.name)
        if self.motor_jitter_ms>self.motor_delay_ms:
            raise ValueError("motor jitter exceeds delay")
        if self.sensor_jitter_ms>min(self.rgbd_delay_ms,self.lidar_delay_ms):
            raise ValueError("sensor jitter exceeds delay")

    @classmethod
    def preset(cls,name,seed=0):
        if name=="ideal":
            return cls(seed=seed)
        if name=="typical":
            return cls(seed=seed, mount_position_sigma_m=.002, mount_angle_sigma_rad=math.radians(.25),
                       rgb_sigma_dn=2., depth_sigma_at_1m_m=.003, depth_quantum_m=.001,
                       depth_dropout=.01, lidar_sigma_m=.003, lidar_relative_sigma=.01,
                       lidar_dropout=.01, rgbd_delay_ms=36, lidar_delay_ms=60, sensor_jitter_ms=8,
                       base_xy_sigma_m=.005, base_yaw_sigma_rad=math.radians(.5),
                       joint_zero_sigma_rad=math.radians(.25), joint_deadband_rad=math.radians(.09),
                       motor_delay_ms=21, motor_jitter_ms=5, current_sigma_counts=2.,load_sigma_counts=4.)
        if name=="stress":
            return cls(seed=seed, mount_position_sigma_m=.006, mount_angle_sigma_rad=math.radians(1),
                       rgb_sigma_dn=6., depth_sigma_at_1m_m=.009, depth_quantum_m=.001,
                       depth_dropout=.07, lidar_sigma_m=.009, lidar_relative_sigma=.025,
                       lidar_dropout=.06, rgbd_delay_ms=80, lidar_delay_ms=120, sensor_jitter_ms=20,
                       base_xy_sigma_m=.015, base_yaw_sigma_rad=math.radians(1.5),
                       joint_zero_sigma_rad=math.radians(.8), joint_deadband_rad=math.radians(.25),
                       motor_delay_ms=34, motor_jitter_ms=3,current_sigma_counts=6.,load_sigma_counts=12.)
        raise ValueError("choose ideal, typical or stress")
