"""Offline near D415 acquisition and scoring. Never expose plant poses to Align."""
from dataclasses import replace
from types import SimpleNamespace

import cv2
import numpy as np

from .fingertip_calibration import load_fingertips
from .realism_io import SensorDelivery
from .sim_sensors import SimSensors
from .d415_near import near_frame, near_profile, MIN_Z
from .surface_bench import START_M, trial
from .surface_vision import Align, Template
from .tape_grasp import _scene
from .tape_replay import Replay


class Near(SimSensors):
    WIDTH, HEIGHT = 640, 480

    def __init__(self, plant, *, realism=None):
        super().__init__(plant, realism=realism)
        self.set_enabled("lidar", False)

    def _rgbd(self):
        # Discard colour-view depth. Render the native depth camera from
        # the measured SDK optical baseline and a different field of view.
        rgb = super()._rgbd()["rgb"]
        identity, scale, cfg = near_profile()
        k, extrinsic = cfg["depth_K"], cfg["color_from_depth"]
        renderer = self._renderer
        for eye in renderer.scene.camera:
            basis = np.column_stack((np.cross(eye.forward, eye.up), -eye.up, eye.forward))
            eye.pos[:] += basis @ extrinsic[:3, 3]
            native = basis @ extrinsic[:3, :3]
            eye.forward[:], eye.up[:] = native[:, 2], -native[:, 1]
            pixel = eye.frustum_near/k[1, 1]
            eye.frustum_center = (320-.5-k[0, 2])*pixel
            # Centre 360 native rows in the 480-row framebuffer.
            eye.frustum_top = (60+k[1, 2]+.5)*pixel
            eye.frustum_bottom = eye.frustum_top-self.HEIGHT*pixel
        renderer.enable_depth_rendering()
        try:
            z = renderer.render()[60:420].copy()
        finally:
            renderer.disable_depth_rendering()
        profile = self._errors
        valid = np.isfinite(z) & (z >= MIN_Z) & (z <= 3.5)
        if profile.depth_sigma_at_1m_m:
            z += self._depth_rng.normal(0., profile.depth_sigma_at_1m_m, z.shape)*z**2
        valid &= self._depth_drop_rng.random(z.shape) >= profile.depth_dropout
        raw = np.rint(np.where(valid, z/scale, 0)).astype(np.uint16)
        return near_frame(rgb[:, :, ::-1], raw, identity)


def template(folder, plan):
    """Precompute from the nominal calibration, never the dynamic scene."""
    cal = load_fingertips()
    replay = Replay(_scene(folder, {"cabinet_bounds_m": plan.bounds}, None, None), cal)
    lift = getattr(plan, "lift", START_M)
    replay.set_pose(plan.q, lift, plan.width)
    sensor = Near(SimpleNamespace(model=replay.model, data=replay.data))
    try:
        frame = sensor(0)["rgbd"][1]
        return Template.from_cad(cal, frame, plan.q[0], lift, plan.offset)
    finally:
        sensor.close()


class BurstCamera(Near):
    def __init__(self, plant, profile, policy, fault):
        super().__init__(plant, realism=profile)
        self.policy, self.fault = policy, fault
        self.samples = {}
        self.count = 0

    def __call__(self, now_ms):
        if not self.policy.capture:
            self.count = 0
            return {}
        if (self.count >= 3 or self.fault == "camera_timeout" or
                self.fault == "lost_verification" and self.policy.phase == "verify"):
            return {}
        if self.count == 0:
            # A new burst starts a new 10 Hz exposure schedule. Do not
            # deliver an old partial period after the camera was gated off.
            self._due["rgbd"] = now_ms
        data = super().__call__(now_ms)
        if "rgbd" in data:
            self.count += 1
            stamp, payload = data["rgbd"]
            if self.policy.phase == "inspect" and self.fault == "lost_depth":
                payload = dict(payload, native_valid=np.zeros_like(payload["native_valid"]))
            if self.policy.phase == "inspect" and self.fault in ("edge_loss", "occluded"):
                # Persistent stereo holes on the near side of depth steps.
                # Apply on top of the normal independent pixel dropout.
                w = 3 if self.fault == "edge_loss" else 11
                z = payload["native_m"]
                missing = (cv2.dilate(z, np.ones((w, w), np.uint8))-z > .010) & (z < .45)
                payload = dict(payload, native_valid=payload["native_valid"] & ~missing,
                               native_m=np.where(missing, 0., z))
            if self.count == 2:
                self.samples[self.policy.phase+str(len(self.policy.fits))] = payload["rgb"]
            return {"rgbd": (stamp, payload)}
        return data


class VisionFixture:
    pan_away = .36

    def __init__(self, ref, nominal, xy, size, fault):
        self.policy = Align(load_fingertips(), ref, nominal)
        self.patches = [] if fault == "missing" else [(xy, size)]
        if fault == "ambiguous":
            self.patches.append((xy + [0, .035], size))
        self.fault = fault
        self.veto = None
        self.independent = []

    def camera(self, plant, profile):
        self.source = BurstCamera(plant, profile, self.policy, self.fault)
        return SensorDelivery(self.source, profile)

    def audit(self, data, plan):
        if len(self.policy.fits) > len(self.independent):
            rotation = data.site("left_tcp").xmat.reshape(3, 3)
            middle = (data.site("left_tip_a").xpos + data.site("left_tip_b").xpos)/2
            # Reference of the unloaded B fin. Physical contacts are scored
            # separately at every millisecond by the original AuditBus.
            xy = (middle+rotation @ plan.offset)[:2]
            self.independent.append((1000*(plan.xy-xy)).round(4).tolist())


def visual_trial(folder, nominal, ref, *, name, seed, level, dz_mm, offset_mm=(0., 0.),
                 tip_bias_mm=(0., 0., 0.), fault=None):
    xy = nominal.xy + np.array(offset_mm)*.001
    size = (.008, .013) if name == "tape-20" else (.019, .019)
    # Wrong tool transform in perception and its Jacobian only. Neither the
    # actual contact geometry nor the independent scoring point move with it.
    bias = np.array(tip_bias_mm)*.001
    estimated = replace(nominal, offset=nominal.offset+bias)
    vision = VisionFixture(replace(ref, probe=ref.probe+ref.rotation @ bias), estimated, xy, size, fault)
    row, timeline, force = trial(folder, replace(nominal, xy=xy), name=name,
                                 dz_mm=dz_mm, level=level, seed=seed, zero_sigma_deg=None,
                                 vision=vision)
    row.update(vision_fault=fault, offset_mm=offset_mm, tip_bias_mm=tip_bias_mm,
               error=vision.policy.error or vision.veto,
               fits=vision.policy.fits, independent_xy_mm=vision.independent)
    return row, timeline, force, vision.source.samples
