"""Kinematic preflight for the upgraded, offline MuJoCo scene.

Uses the fixture's collision shapes, not its decorative CAD meshes. The
payload and passive fin deformations are frozen at the latest simulated
positions. Chassis and mast serve as base proxies. Wheel visuals, cables,
unmodelled obstacles, dynamic overshoot and carried-object sweeps are not
covered. Sampling with a small clearance is not continuous certification.
"""
from __future__ import annotations

from copy import copy
import math

import mujoco as mj
import numpy as np

from so101_arm_bridge.policy_executor import MAX_AGE
from so101_arm_bridge.policy_runtime import _integer, _vector


class KinematicSweep:
    """Single-writer, callable admission check on canonical SI endpoints.

    Rebuild the pose for each call. Reuse private MuJoCo workspace and
    geometry indices, never cached approvals from a previous observation.
    Fin-to-payload contact and closure of the same tool are intentional.
    All other robot contacts reported by the proxy geometry are rejected.
    """
    CLEARANCE_M = .002
    SAMPLE_M = .002

    def __init__(self, model, arms, *, slow_lift):
        self._slow_lift = slow_lift
        # Additional masks expose left-vs-right fins and carriages that have
        # the same internal collision bits in the two stock gripper copies.
        self._model = model
        if model.nskin!=4 or model.opt.disableflags & mj.mjtDisableBit.mjDSBL_CONTACT:
            raise ValueError("expected the compliant, collision-enabled two-arm scene")
        self._names = [model.geom(i).name for i in range(model.ngeom)]
        self._allow = np.zeros((model.ngeom,model.ngeom),dtype=bool)
        payload = mj.mj_name2id(model, mj.mjtObj.mjOBJ_GEOM, "payload")
        static = np.flatnonzero(model.geom_bodyid==0)
        payloads = []
        if payload >= 0:
            # A single free payload may have several rigidly joined collision
            # shapes (e.g. two handles). Never exempt another body by name.
            body = model.body(model.geom_bodyid[payload])
            if (body.name != "block" or body.jntnum[0] != 1 or
                    model.jnt_type[body.jntadr[0]] != mj.mjtJoint.mjJNT_FREE):
                raise ValueError("expected a free block payload")
            payloads = [i for i, name in enumerate(self._names)
                        if (i == payload or name.startswith("payload_")) and model.geom_bodyid[i] == body.id]
            self._allow[np.ix_(static,payloads)] = self._allow[np.ix_(payloads,static)] = True
        for side,own,other in (("left",32,64),("right",64,32)):
            fins = [i for i,n in enumerate(self._names)
                    if n.startswith((side+"_a_fin_",side+"_b_fin_"))]
            if not fins:
                raise ValueError("missing finger collision shapes")
            if payloads:
                self._allow[np.ix_(fins,payloads)] = self._allow[np.ix_(payloads,fins)] = True
            self._allow[np.ix_(fins,fins)] = True
            for i,n in enumerate(self._names):
                if n.startswith(side+"_") and (model.geom_contype[i] or model.geom_conaffinity[i]):
                    body = model.geom_bodyid[i]
                    model.geom_contype[i] |= own
                    model.geom_conaffinity[i] |= other
                    model.body_contype[body] |= own
                    model.body_conaffinity[body] |= other
        model.geom_margin[:] = np.maximum(model.geom_margin,self.CLEARANCE_M)
        self._data = mj.MjData(model)
        names = ["base_x","base_y","base_heading","lift"]
        for side,offset in (("left",0),("right",7)):
            names.extend(arms[offset+i] for i in range(6))
            names.extend([side+"_jaw_a",side+"_jaw_b"])
        self._indices = np.array([model.joint(n).qposadr[0] for n in names])
        self._velocity = np.array([model.joint(n).dofadr[0] for n in names[:3]])

    def _permitted(self, contact):
        return self._allow[contact.geom1, contact.geom2]

    def _inspect(self, stamp):
        mj.mj_fwdPosition(self._model,self._data)
        for c in self._data.contact:
            a,b = c.geom1,c.geom2
            if not self._permitted(c):
                raise ValueError(f"collision at {stamp:.1f} ms: {self._names[a]} / "
                                 f"{self._names[b]} ({1000*c.dist:.2f} mm)")

    def _initial_twist(self, now_ms):
        """Populate private qpos and return the current twist in body coordinates."""
        raise NotImplementedError

    def _endpoint(self,row):
        q = _vector(row)
        return np.array((q[17],*q[:6],q[6]/2,q[6]/2,*q[7:13],q[13]/2,q[13]/2)),q[14:17]

    def check(self,anchor,points,*,now_ms,anchor_ms=None):
        """Inspect the measured-to-committed prefix and the unsent suffix.

        The caller supplies already rate- and range-checked executor points.
        anchor_ms is the last future commitment, or now_ms if none exists.
        Body twist is integrated in the moving frame, not used as a pose.
        """
        _integer(now_ms,"now_ms")
        anchor_ms = now_ms if anchor_ms is None else _integer(anchor_ms,"anchor_ms",now_ms)
        if anchor_ms>now_ms+MAX_AGE or not points:
            raise ValueError("invalid collision horizon")
        segments = [(anchor_ms,*self._endpoint(anchor))]
        for p in points:
            _integer(p.at,"point.at",segments[-1][0]+1)
            if p.at>now_ms+MAX_AGE:
                raise ValueError("collision horizon exceeds policy lifetime")
            segments.append((p.at,*self._endpoint(p.target)))

        data = self._data
        v0 = self._initial_twist(now_ms)
        pose = data.qpos[self._indices]
        x,y,yaw = pose[:3]
        joints = pose[3:].copy()
        actual_lift = joints[0]
        self._inspect(now_ms)
        start = now_ms
        for end,target,twist in segments:
            dt = end-start
            delta = target-joints
            v1 = np.asarray(twist)
            travel = np.abs(delta)
            # Per-arm angular travel times a generous reach, plus lift,
            # rack and planar travel. Subdivide even very short segments.
            arm = max(.55*sum(travel[i:i+6])+max(travel[i+6:i+8]) for i in (1,9))
            base = dt*.001*sum(np.maximum(abs(v0),abs(v1)))
            distance = arm+1.1*travel[0]+base
            if not math.isfinite(distance) or distance>2:
                raise ValueError("invalid preflight displacement")
            samples = max(math.ceil(dt/5),math.ceil(distance/self.SAMPLE_M))
            if distance>0:
                seconds = dt*.001/samples
                dv = v1-v0
                for k in range(1,samples+1):
                    u,v,w = v0+dv*((k-.5)/samples)
                    angle = yaw+.5*w*seconds
                    c,s = math.cos(angle),math.sin(angle)
                    x += seconds*(c*u-s*v)
                    y += seconds*(s*u+c*v)
                    yaw += seconds*w
                    pose[:3] = x,y,yaw
                    pose[3:] = joints+delta*(k/samples)
                    data.qpos[self._indices] = pose
                    self._inspect(start+dt*k/samples)
                    # The geared column may take seconds to travel. Also
                    # check the arm and base path at today's measured height.
                    if self._slow_lift and abs(pose[3]-actual_lift)>.0001:
                        data.qpos[self._indices[3]] = actual_lift
                        self._inspect(start+dt*k/samples)
            joints,v0,start = target,v1,end

    __call__ = check


class CollisionCheck(KinematicSweep):
    """Legacy simulation oracle, also useful as an offline audit reference."""

    def __init__(self, plant):
        self._plant = plant
        super().__init__(copy(plant.model), plant.arms,
                         slow_lift=getattr(plant, "parity_drive", None) is not None)

    def _endpoint(self, row):
        return super()._endpoint(self._plant.physical_target(_vector(row)))

    def _initial_twist(self, now_ms):
        data = self._data
        data.qpos[:] = self._plant.data.qpos
        pose = data.qpos[self._indices]
        vx,vy,wz = self._plant.data.qvel[self._velocity]
        if not np.isfinite(data.qpos).all() or not np.isfinite([vx,vy,wz]).all():
            raise ValueError("invalid simulated pose or twist")
        yaw = pose[2]
        c,s = math.cos(yaw),math.sin(yaw)
        return np.array([c*vx+s*vy,-s*vx+c*vy,wz])
