"""Offline mobile-base response in the recorded three-wheel command basis.

These gains map commanded STS words to observed floor motion. They do not
calibrate a physical encoder or model slip. The simulator uses the same
invertible map for command synthesis and synthetic feedback, including
out-of-envelope measurements. Only the command conditioner may saturate.
"""
from __future__ import annotations

import math

from .policy_runtime import _vector


class ParityDrive:
    # config/home_assistant/s4_base.command-candidate.json, axes F, L, A.
    # Tests compare these constants with the recorded model and Nav2 YAML.
    REFERENCE = 200
    AXIS_SPEED = (.016746657746925096, .013960357947110003, .09164356528978349)
    # The installed firmware accepts 400, but the recorded command basis
    # ends at raw 200. Avoid extrapolating the floor response.
    MAX_RAW = 200
    MAX_TWIST = (.016, .013, .09)
    MAX_XY = .020
    ACCEL = (.03, .03, .15)
    # Raw 200 / .0167466577 m/s × .03 m/s² × 20 ms ≈ 7.17 words.
    # Round up to allow quantized increments of eight. Also bound combined
    # translation and rotation by that peak per-wheel change.
    STEP_20_MS = 8

    @classmethod
    def _words(cls,twist):
        x,y,w = (v/s for v,s in zip(_vector(twist,3),cls.AXIS_SPEED,strict=True))
        words = tuple(cls.REFERENCE*u for u in (-x-.5*y+w, x-.5*y+w, y+w))
        if not all(map(math.isfinite,words)):
            raise ValueError("nonfinite mobile command")
        return words

    @classmethod
    def to_raw(cls,twist):
        """Unclipped signed integer words in logical motor order 7, 8, 9."""
        return tuple(round(x) for x in cls._words(twist))

    @classmethod
    def encoder_delta(cls, before, after):
        """Synthetic fractional counts from a short world-frame pose change.

        Same speed-word/second convention as the register simulator. Heading
        is unwrapped in MuJoCo. Rotate at the midpoint of the 5 ms interval.
        """
        dx, dy, yaw = (b - a for a, b in zip(before, after, strict=True))
        theta = before[2] + yaw / 2
        c, s = math.cos(theta), math.sin(theta)
        return cls._words((c * dx + s * dy, -s * dx + c * dy, yaw))

    @classmethod
    def to_twist(cls,raw):
        """Expected body velocity (m/s, m/s, rad/s) for three speed words."""
        a,b,c = _vector(raw,3)
        coeff = ((b-a)/2,(2*c-a-b)/3,(a+b+c)/3)
        return tuple(v/cls.REFERENCE*s for v,s in zip(coeff,cls.AXIS_SPEED,strict=True))

    @classmethod
    def speed_ratio(cls,twist):
        """One body/drive ratio keeps direction, including reverse travel."""
        words = cls._words(twist)
        return max(1.,math.hypot(*twist[:2])/cls.MAX_XY,
                   *(abs(v)/s for v,s in zip(twist,cls.MAX_TWIST,strict=True)),
                   *(abs(w)/cls.MAX_RAW for w in words))

    @classmethod
    def rate_ratio(cls,previous,target,dt_ms):
        """Limit the whole velocity vector in both SI and quantized wheel units."""
        start,end = cls.to_raw(previous),cls.to_raw(target)
        budget = cls.STEP_20_MS*dt_ms//20
        return max(1.,*(abs(b-a)/(acc*dt_ms/1000)
                        for a,b,acc in zip(previous,target,cls.ACCEL,strict=True)),
                   *(abs(b-a)/budget for a,b in zip(start,end,strict=True)))
