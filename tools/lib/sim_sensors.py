"""Synchronous simulated sensor captures for the upgraded mobile bench.

Both timestamps are virtual MCU milliseconds at exposure. Each call returns
only newly due frames as {name: (stamp, immutable_payload)}. RGB and optical-Z
depth in metres share one pinhole projection. Lidar ranges are radial metres
in the lidar_a XY plane, counterclockwise from +X. Invalid distances have
value zero and valid=False. By default, self returns use scene labels for
legacy fixtures. measured_lidar uses only the reviewed blind sector and
reported ranges, preserving other returns even inside the body footprint.
No IDs, true mount poses, contacts or labels leave the simulator. Timing is
a schedule, not a claim about Jetson throughput.

The camera uses the carried-over D415 site and half-resolution near profile.
The lidar uses the provisional CAD mount and LDS-01 driver's range limits.
Neither mount is qualified on the new hardware. Optional Realism errors
affect the physical viewpoints and observed signals. The policy receives
the original calibration. No rolling exposure or electrical model is used.
"""
from __future__ import annotations

import json
import math
from types import MappingProxyType

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from .physics_scene import ROOT
from .realism import Realism
from .upgrade_calibration import load_calibration


def _freeze(array):
    """A bytes owner prevents even setflags(write=True) on delivered arrays."""
    a = np.asarray(array)
    return np.frombuffer(a.tobytes(),dtype=a.dtype).reshape(a.shape)


def _mount(realism,stream):
    """Fixed translation and rotation-vector errors in robot base axes.

    Rotate at the sensor origin, without swinging its offset around the base.
    """
    rng = np.random.default_rng([realism.seed,stream])
    shift = rng.normal(0.,realism.mount_position_sigma_m,3)
    angle = rng.normal(0.,realism.mount_angle_sigma_rad,3)
    return shift,Rotation.from_rotvec(angle).as_matrix()


class LidarSelfMask:
    """Conservative offline approximation of the central mast shadow.

    Only the intersection of the reviewed angular shadow and a narrow
    central strip can be rejected. The nominal rear face is 130 mm from
    the sensor. Allow for noise and mount error around the projected mast
    (47 mm half-width) and its crossbar. This is an occlusion, never a
    free-space measurement. Survey again if the mount geometry changes.
    """

    def __init__(self, extrinsic):
        config = json.loads((ROOT/"config/home_assistant/lidar_visibility.review.json").read_text())
        yaw = config["yaw_rad"]
        rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        if (config["frame"] != "lidar_a" or
                not np.allclose(config["base_from_lidar_translation_m"], extrinsic[:3, 3]) or
                not np.allclose(extrinsic[:2, :2], rotation)):
            raise ValueError("unexpected lidar mount for self mask")
        self._blocked = np.zeros(360, dtype=bool)
        self._blocked[config["masked_ray_indices"]] = True
        self._xy = extrinsic[:2, 3].copy()
        angles = np.arange(360)*math.tau/360 + yaw
        self._directions = np.column_stack((np.cos(angles), np.sin(angles)))

    def __call__(self, ranges):
        x, y = (self._xy + ranges[:, None]*self._directions).T
        return self._blocked & (abs(x-.020) <= .045) & (abs(y) <= .095)


class SimSensors:
    PERIOD_MS = MappingProxyType({"rgbd":100,"lidar":200})
    WIDTH, HEIGHT = 320, 240
    MIN_M, MAX_M = .12, 3.5
    STEP_RAD = math.tau/360

    def __init__(self,plant,*,realism=None,measured_lidar=False):
        if realism is None:
            realism = Realism()
        if not isinstance(realism,Realism):
            raise TypeError("expected a validated Realism profile")
        self._errors = realism
        self._camera_shift,self._camera_turn = _mount(realism,10)
        # Separate generators keep a missing stream, a changed dropout rate,
        # or the addition of one noise term from shifting another's sequence.
        self._rgb_rng = np.random.default_rng([realism.seed,12])
        self._depth_rng = np.random.default_rng([realism.seed,13])
        self._depth_drop_rng = np.random.default_rng([realism.seed,14])
        self._lidar_rng = np.random.default_rng([realism.seed,15])
        self._lidar_drop_rng = np.random.default_rng([realism.seed,16])
        self._plant = plant
        self._model = plant.model
        # Solve derived transforms in a scratch state. Rendering between two
        # control ticks must not change integration, contacts or warm starts.
        self._data = mj.MjData(self._model)
        self._renderer = None
        self._closed = False
        self._last = None
        self._due = {}
        self._enabled = dict.fromkeys(self.PERIOD_MS,True)

        profile = load_calibration()
        camera = profile["camera"]
        self._optical = camera["frame"]
        self._extrinsic = _freeze(camera["base_from_optical"])
        site = self._model.site(self._optical)
        self._base_id = self._model.body("base").id
        rotation = np.empty(9)
        mj.mju_quat2Mat(rotation,site.quat)
        position = site.pos.copy()
        position[2] += profile["ground_z_m"]
        if (site.bodyid[0]!=self._base_id or
                not np.allclose(position,self._extrinsic[:3,3],rtol=0.,atol=1e-8) or
                not np.allclose(rotation.reshape(3,3),self._extrinsic[:3,:3],rtol=0.,atol=1e-8)):
            raise ValueError("camera site differs from the nominal fixed mount")
        intr = camera["streams"]["near"]["intrinsics"]
        sx,sy = self.WIDTH/intr["width"],self.HEIGHT/intr["height"]
        # MuJoCo's perspective renderer uses square pixels. Report exactly
        # the focal length used, with half-pixel-aware scaled principal point.
        focal = intr["fy"]*sy
        self._K = _freeze([[focal,0.,(intr["ppx"]+.5)*sx-.5],
                           [0.,focal,(intr["ppy"]+.5)*sy-.5],[0.,0.,1.]])
        mount = json.loads((ROOT/"config/home_assistant/lidar_mount.review.json").read_text())
        yaw = mount["yaw_rad"]
        c,s = math.cos(yaw),math.sin(yaw)
        extrinsic = np.eye(4)
        extrinsic[:3,3] = mount["base_from_lidar_translation_m"]
        extrinsic[:2,:2] = ((c,-s),(s,c))
        self._laser = _freeze(extrinsic)
        self._self_mask = LidarSelfMask(self._laser) if measured_lidar else None
        self._origin = extrinsic[:3,3].copy()
        self._origin[2] -= profile["ground_z_m"]
        angles = np.arange(360)*self.STEP_RAD+yaw
        self._directions = np.column_stack([np.cos(angles),np.sin(angles),np.zeros(360)])
        shift,turn = _mount(realism,11)
        if realism.mount_position_sigma_m:
            self._origin += shift
        if realism.mount_angle_sigma_rad:
            self._directions = self._directions@turn.T

    def set_enabled(self,name,enabled):
        """Suppress a stream without backfilling missed frames on resume."""
        if name not in self.PERIOD_MS or type(enabled) is not bool:
            raise ValueError("expected rgbd or lidar and a boolean")
        self._enabled[name] = enabled

    def __call__(self,now_ms):
        if self._closed:
            raise RuntimeError("closed simulation sensors")
        if type(now_ms) is not int or now_ms<0 or (self._last is not None and now_ms<self._last):
            raise ValueError("monotonic virtual milliseconds required")
        self._last = now_ms
        fresh = {}
        for name,period in self.PERIOD_MS.items():
            due = self._due.get(name,now_ms)
            if now_ms<due:
                continue
            self._due[name] = due+((now_ms-due)//period+1)*period
            if not self._enabled[name]:
                continue
            if not fresh:
                self._data.qpos[:] = self._plant.data.qpos
                mj.mj_fwdPosition(self._model,self._data)
            payload = self._rgbd() if name=="rgbd" else self._lidar()
            fresh[name] = (now_ms,payload)
        return fresh

    def _rgbd(self):
        if self._renderer is None:
            self._renderer = mj.Renderer(self._model,height=self.HEIGHT,width=self.WIDTH)
        renderer = self._renderer
        renderer.update_scene(self._data)
        renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        optical = self._data.site(self._optical)
        position = optical.xpos
        orientation = optical.xmat.reshape(3,3)
        errors = self._errors
        if errors.mount_position_sigma_m or errors.mount_angle_sigma_rad:
            base = self._data.body("base").xmat.reshape(3,3)
            position = position+base@self._camera_shift
            orientation = base@self._camera_turn@base.T@orientation
        # Optical +Y points down. MuJoCo's OpenGL up vector points up.
        for eye in renderer.scene.camera:
            eye.pos[:] = position
            eye.forward[:] = orientation[:,2]
            eye.up[:] = -orientation[:,1]
            scale = eye.frustum_near/self._K[1,1]
            eye.frustum_center = (self.WIDTH/2-.5-self._K[0,2])*scale
            eye.frustum_top = (self._K[1,2]+.5)*scale
            eye.frustum_bottom = eye.frustum_top-self.HEIGHT*scale
        rgb = renderer.render()
        renderer.enable_depth_rendering()
        try:
            depth = renderer.render()
        finally:
            renderer.disable_depth_rendering()
        if errors.rgb_sigma_dn:
            noisy = rgb+self._rgb_rng.normal(0.,errors.rgb_sigma_dn,rgb.shape)
            rgb = np.rint(noisy).clip(0.,255.).astype(np.uint8)
        far = renderer.scene.camera[0].frustum_far*.999
        valid = np.isfinite(depth) & (depth>0) & (depth<far)
        depth[~valid] = 0.
        if errors.depth_sigma_at_1m_m:
            # Stereo disparity error propagates approximately as z squared.
            noise = self._depth_rng.normal(0.,errors.depth_sigma_at_1m_m,depth.shape)
            depth += noise*np.square(depth)
        if errors.depth_quantum_m:
            depth[:] = np.rint(depth/errors.depth_quantum_m)*errors.depth_quantum_m
        if errors.depth_dropout:
            valid &= self._depth_drop_rng.random(depth.shape)>=errors.depth_dropout
        valid &= np.isfinite(depth) & (depth>0) & (depth<far)
        depth[~valid] = 0.
        return MappingProxyType(dict(frame_id=self._optical,rgb=_freeze(rgb),depth_m=_freeze(depth),
                                     valid=_freeze(valid),K=self._K,base_from_optical=self._extrinsic))

    def _lidar(self):
        base = self._data.body("base")
        rotation = base.xmat.reshape(3,3)
        origin = base.xpos+rotation@self._origin
        directions = self._directions@rotation.T
        ids = np.empty(360,dtype=np.int32)
        ranges = np.empty(360,dtype=np.float64)
        mj.mj_multiRay(self._model,self._data,origin,directions.ravel(),None,True,-1,
                       ids,ranges,360,self.MAX_M)
        valid = (ranges>=self.MIN_M) & (ranges<=self.MAX_M)
        if self._self_mask is None:
            # Legacy reference. No second cast through an occluded beam.
            bodies = self._model.geom_bodyid[ids[valid]]
            valid[valid] = self._model.body_rootid[bodies]!=self._base_id
        errors = self._errors
        if errors.lidar_sigma_m or errors.lidar_relative_sigma:
            sigma = np.where(ranges>=.5,np.maximum(errors.lidar_sigma_m,
                             errors.lidar_relative_sigma*ranges),errors.lidar_sigma_m)
            ranges += self._lidar_rng.standard_normal(ranges.shape)*sigma
            valid &= (ranges>=self.MIN_M) & (ranges<=self.MAX_M)
        if errors.lidar_dropout:
            valid &= self._lidar_drop_rng.random(ranges.shape)>=errors.lidar_dropout
        if self._self_mask is not None:
            valid &= ~self._self_mask(ranges)
        ranges[~valid] = 0.
        return MappingProxyType(dict(frame_id="lidar_a",ranges_m=_freeze(ranges.astype(np.float32)),
                                     valid=_freeze(valid),angle_min_rad=0.,angle_increment_rad=self.STEP_RAD,
                                     range_min_m=self.MIN_M,range_max_m=self.MAX_M,
                                     base_from_lidar=self._laser))

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        self._closed = True
