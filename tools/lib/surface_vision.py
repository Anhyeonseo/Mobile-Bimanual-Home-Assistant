"""Stationary D415 registration of the rigid ParaFlex housing, in optical metres.

The reference is an unloaded CAD depth template at a known *commanded*
posture. Only calibrated images and encoder readings enter the estimator.
Neither live segmentation nor projected simulator body coordinates are inputs.
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from so101_arm_bridge.parity_drive import ParityDrive
from .d415_near import MIN_Z, near_profile
from .tape_motion import Chain
from .tape_target import locate_tape


def _points(z, k, x0, y0):
    v, u = np.indices(z.shape)
    return np.stack([(u+x0-k[0, 2])*z/k[0, 0],
                     (v+y0-k[1, 2])*z/k[1, 1], z], axis=-1)


def _edges(z):
    # Near side of depth discontinuities. Do not use holes as artificial edges.
    smooth = cv2.medianBlur(z, 3)
    near = cv2.dilate(smooth, np.ones((3, 3), np.uint8)) - smooth > .005
    return near & (abs(smooth-z) < .002)


def _contour_depth(z, centre_z):
    """Infer a one-pixel silhouette gap only for contour correspondences.

    Require both sides of a step and two nearby foreground samples. A
    larger stereo shadow has no such support. Keep the ICP surface, all
    validity checks and the measured depths themselves unchanged.
    """
    kernel = np.ones((3, 3), np.uint8)
    lo = cv2.erode(np.where(z > 0, z, 4.), kernel)
    hi = cv2.dilate(z, kernel)
    close = (abs(z-centre_z) < .070).astype(np.float32)
    support = cv2.boxFilter(close, -1, (3, 3), normalize=False)
    return np.where((z == 0) & (hi-lo > .010) & (support >= 2), lo, z)


@dataclass(frozen=True)
class Template:
    depth: np.ndarray
    k: np.ndarray
    mount: np.ndarray
    color_from_depth: np.ndarray
    midpoint: np.ndarray
    rotation: np.ndarray
    probe: np.ndarray

    @classmethod
    def from_cad(cls, calibration, frame, q, lift, probe_offset):
        optical = np.linalg.inv(calibration.profile["camera"]["base_from_optical"])
        color_from_depth = frame["color_from_depth"]
        pose = np.linalg.inv(color_from_depth) @ optical @ calibration.midpoint_pose("left", q, lift)
        mid, rotation = pose[:3, 3], pose[:3, :3]
        return cls(np.asarray(frame["native_m"], dtype=np.float32), frame["depth_K"],
                   np.linalg.inv(optical), color_from_depth, mid, rotation, mid + rotation @ probe_offset)


def _recent(frames, now):
    if len(frames) != 3:
        raise ValueError("need three independent exposures")
    times = [f.captured_ms for f in frames]
    if (not all(60 <= b-a <= 140 for a, b in zip(times, times[1:]))
            or not 0 <= now-times[-1] <= 120 or now-times[0] > 360):
        raise ValueError("stale or repeated RGB-D")


def target(frames, now, hint):
    _recent(frames, now)
    # The historical wide profile is useful for archive replay only. Do not
    # combine a wide target observation with a near reference or wrist view.
    cfg = near_profile()[2]
    for f in frames:
        for name in ("K", "depth_K", "color_from_depth", "base_from_optical"):
            observed = np.asarray(f.payload.get(name))
            if (observed.shape != cfg[name].shape or observed.dtype.kind not in "fi"
                    or not np.allclose(observed, cfg[name])):
                raise ValueError("expected D415 near calibration")
    points, normals = zip(*(locate_tape(f.payload, hint, return_normal=True) for f in frames))
    centre = np.median(points, axis=0)
    normal = np.mean(normals, axis=0)
    normal /= np.linalg.norm(normal)
    if (np.linalg.norm(points-centre, axis=1).max() > .0015
            or np.min(normals @ normal) < .999):
        raise ValueError("moving tape or inconsistent plane")
    return centre, normal


class PartialDepth(ValueError):
    """The near view has depth but cannot support a wrist registration."""


def _observed_crop(frames, ref, x, y, *, near_clipping=False):
    # Compare the visible area against the nominal camera rays, excluding
    # self-occlusion at Min-Z. Never count missing returns as measured depth.
    visible = ref.depth[y, x] >= MIN_Z if near_clipping else np.ones_like(ref.depth[y, x], bool)
    required = .45*visible.size
    if near_clipping:
        required = max(6000, .60*visible.sum())
    depths = []
    for f in frames:
        try:
            k, mount, z, valid, transform = (np.asarray(f.payload[key]) for key in
                                  ("depth_K", "base_from_optical", "native_m", "native_valid", "color_from_depth"))
        except (KeyError, TypeError) as exc:
            raise ValueError("incomplete D415 stream") from exc
        if (any(a.dtype.kind not in "fi" for a in (transform, k, mount))
                or transform.shape != (4, 4) or not np.allclose(transform, ref.color_from_depth)
                or z.shape != ref.depth.shape or valid.shape != z.shape or valid.dtype != bool
                or z.dtype.kind != "f" or k.shape != (3, 3) or mount.shape != (4, 4)
                or not np.allclose(k, ref.k, rtol=.001) or not np.allclose(mount, ref.mount)):
            raise ValueError("D415 stream changed")
        crop = z[y, x]
        good = valid[y, x] & np.isfinite(crop) & (crop >= MIN_Z) & (crop <= 3.5)
        count = np.count_nonzero(good & visible)
        if near_clipping and 6000 <= count < required:
            raise PartialDepth("insufficient visible wrist depth")
        if count < required:
            raise ValueError("missing wrist depth")
        depths.append(np.where(good, crop, 0.).astype(np.float32))
    stack = np.stack(depths)
    # Use a median of three or a mean of the two present readings. Holes
    # must not bias the median toward the closest surface.
    lo, z, hi = np.sort(stack, axis=0)
    pair = (lo == 0) & (z > 0)
    z[pair] = (z[pair]+hi[pair])*.5
    # Reject movement during an exposure burst even if two views agree.
    for d in depths:
        good = (z > 0) & (d > 0)
        # The disparity error grows quadratically on the background plane.
        tolerance = np.maximum(.005, .036*z[good]**2)
        if (np.count_nonzero(good & visible) < required or (abs(d[good]-z[good]) > tolerance).mean() > .08):
            raise ValueError("inconsistent wrist exposures")
    return z


def _coarse(frames, ref, *, near_clipping=False):
    # The broad housing is proximal to the calibrated distal midpoint.
    origin = ref.midpoint + ref.rotation @ [-.094, -.018, 0.]
    k = ref.k
    u, v = np.rint((k @ origin)[:2]/origin[2]).astype(int)
    x0, y0 = u-82, v-65
    if x0 < 0 or y0 < 0 or x0+164 > ref.depth.shape[1] or y0+130 > ref.depth.shape[0]:
        raise ValueError("cropped reference housing")
    x, y = slice(max(0, x0-65), x0+229), slice(max(0, y0-65), y0+195)
    z = _observed_crop(frames, ref, x, y, near_clipping=near_clipping)
    model = ref.depth[y0:y0+130, x0:x0+164]

    def relief(d):
        # A slanted wrist crossing Min-Z has a persistent hole on its near
        # face. Let the coarse silhouette include it, never the depth fit.
        missing = origin[2]-.025 if near_clipping else 1.
        return cv2.GaussianBlur(np.clip(np.where(d > 0, d, missing),
                                        origin[2]-.025, origin[2]+.060), (5, 5), 1.5)

    scores = cv2.matchTemplate(relief(z), relief(model), cv2.TM_CCOEFF_NORMED)
    _, score, _, (dx, dy) = cv2.minMaxLoc(scores)
    aligned = z[dy:dy+130, dx:dx+164]
    overlap = (abs(aligned-model) < .035) & (abs(model-origin[2]) < .045)
    if not score >= .80 or overlap.sum() < 600:
        raise ValueError("unrecognizable gripper")
    depth = origin[2] + np.median((aligned-model)[overlap])
    uv = np.array([dx+x.start-x0, dy+y.start-y0])
    shifted = np.r_[(origin[:2]/origin[2] + uv/np.diag(k)[:2])*depth, depth]

    cad = _points(model, k, x0, y0)
    live = _points(z, k, x.start, y.start)
    # Use only the rigid housing and rail volume in the *reference*. Exclude
    # flexible distal geometry and the upstream links, which move separately.
    local = (cad-ref.midpoint) @ ref.rotation
    rigid = ((local[:, :, 0] > -.119) & (local[:, :, 0] < -.061)
             & (abs(local[:, :, 1]) < .055) & (abs(local[:, :, 2]) < .040))
    near = abs(z-origin[2]) < .070
    outlines = cad[_edges(model) & rigid]
    outline = _contour_depth(z, origin[2])
    contours = _points(outline, k, x.start, y.start)[_edges(outline) & (abs(outline-origin[2]) < .070)]
    if min(len(outlines), len(contours)) < 120 or rigid.sum() < 800 or near.sum() < 2000:
        raise ValueError("insufficient rigid housing support")
    return cad[rigid], live[near], outlines, contours, origin, shifted-origin, score


def register_tip(frames, now, ref, *, near_clipping=False):
    """Trimmed rigid ICP with extra weight on observed depth discontinuities."""
    _recent(frames, now)
    a, b, edge, contour, centre, translation, score = _coarse(frames, ref, near_clipping=near_clipping)
    surface_tree, edge_tree = cKDTree(b), cKDTree(contour)
    rotation = np.eye(3)
    for iteration in range(35):
        dist, i = surface_tree.query((a-centre) @ rotation.T + centre + translation)
        gap, j = edge_tree.query((edge-centre) @ rotation.T + centre + translation)
        threshold = max(.0014, .006*.82**iteration)
        p, q = dist < threshold, gap < 1.4*threshold
        if p.mean() < .45 or q.mean() < .25:
            raise ValueError("registration lost")
        source = np.concatenate([a[p], edge[q], edge[q]])
        dest = np.concatenate([b[i[p]], contour[j[q]], contour[j[q]]])
        x, y = source.mean(axis=0), dest.mean(axis=0)
        u, _, vt = np.linalg.svd((source-x).T @ (dest-y))
        rotation = vt.T @ u.T
        if np.linalg.det(rotation) < 0:
            raise ValueError("reflected gripper fit")
        translation = y-centre-rotation @ (x-centre)
    angle = float(np.linalg.norm(Rotation.from_matrix(rotation).as_rotvec()))
    if (p.mean() < .78 or q.mean() < .65 or np.linalg.norm(translation) > .055
            or angle > math.radians(10)):
        raise ValueError("untrusted gripper fit")
    tip = rotation @ (ref.probe-centre) + centre + translation
    tip = ref.color_from_depth[:3, :3] @ tip + ref.color_from_depth[:3, 3]
    return tip, dict(correlation=round(score, 4), surface=round(float(p.mean()), 4),
                     edges=round(float(q.mean()), 4), angle_deg=round(math.degrees(angle), 3))


def correction(ref, tape, tip):
    # Cancel common translation, then remove the *measured* plane normal
    # before rotating the in-plane displacement to the nominal base axes.
    centre, normal = tape
    delta = centre-tip
    gap = -float(delta @ normal)
    planar = ref.mount[:3, :3] @ (delta+gap*normal)
    if not .004 <= gap <= .034 or not np.linalg.norm(planar) <= .025:
        raise ValueError("outside guarded alignment window")
    return planar[:2], gap


def joint_step(calibration, offset, q, lift, xy):
    """Truncate weak directions and request zero vertical displacement to first order."""
    q = np.asarray(q)
    chain = Chain(calibration, "left")
    p, r, j, axes = chain.forward(q[None], lift)
    jacobian = (j[0] + np.cross(axes[0], r[0] @ offset)).T
    step = np.linalg.pinv(jacobian, rcond=.01) @ np.r_[xy, 0.]
    goal = q+step
    end, rot, _, _ = chain.forward(goal[None], lift)
    residual = (end[0]-p[0]) + (rot[0]-r[0]) @ offset - np.r_[xy, 0.]
    if (not np.isfinite(goal).all() or np.max(abs(step)) > .10
            or np.linalg.norm(residual) > .0015):
        raise ValueError("unsafe lateral step")
    return goal



class Align:
    """Keep the base stationary, acquire the target, approach and re-observe.

    Run before a fresh SurfaceProbe. No trajectory advances during image
    acquisition or the simulated perception delay. Failure requires STOP.
    """
    TOL_M = .0015
    MAX_STEPS = 3
    PROCESS_MS = 300

    def __init__(self, cal, ref, plan):
        self.cal, self.ref, self.plan = cal, ref, plan
        self.phase = "view"
        self.aligned = self.capture = False
        self.error = None
        self._start = self._wheels = self._last = None
        self._frames = []
        self.fits = []
        self.tape = None

    def _move(self, obs, q, ticks, phase):
        self.phase = phase
        self._since, self._ticks = obs.now_ms, ticks
        self._q0 = np.array(obs.anchor[:6])
        self._q1 = np.asarray(q)
        if not np.max(abs(self._q1-self._q0))*1.5 <= ticks*.02*.60:
            raise ValueError("unsafe vision trajectory")

    def update(self, obs):
        if self.error is not None or self.aligned:
            return None
        try:
            return self._step(obs)
        except ValueError as exc:
            self.phase, self.error, self.capture = "vision_fault", str(exc), False
            return None

    def _step(self, obs):
        now = obs.now_ms
        t = obs.ticket
        identity = t.session, t.boot, t.profile_crc32, t.generation
        if (not 0 <= now-t.observed_ms <= 40 or self._last is not None and
                (identity != self._session or not 10 <= t.observed_ms-self._last <= 30)):
            raise ValueError("invalid feedback or session")
        self._last = t.observed_ms
        if (len(obs.motors) != 18 or any(m.code or not m.plausible() or not 0 <= m.age_us <= 40000
                                        for m in (*obs.motors[:7], *obs.motors[14:]))):
            raise ValueError("invalid motor feedback")
        wheels = tuple(m.position for m in obs.motors[14:17])
        if self._start is None:
            self._start = self._since = now
            self._session = identity
            self._lift = obs.measured[17]
        # The calibrated vertex belongs to one fin, not the rack midpoint.
        # A 1 mm change in jaw spacing alone moves it by 0.5 mm.
        if any(not abs(row[6]-self.plan.width[0]) <= .001 for row in (obs.anchor, obs.measured)):
            raise ValueError("jaw width differs from reference")
        if (now-self._start > 10000 or not abs(obs.measured[17]-self._lift) <= .0002
                or any(obs.anchor[14:17])):
            raise ValueError("timeout or base/lift changed")
        if self._wheels is not None:
            counts = [(b-a+2048) % 4096-2048 for a, b in zip(self._wheels, wheels)]
            x, y, yaw = ParityDrive.to_twist(counts)
            # Bound displacement at the tape, including arm reaction on a
            # rolling base. Do not require zero wheel velocity during a slew.
            if math.hypot(x, y)+abs(yaw)*.50 > .001:
                raise ValueError("base drift invalidated target")
        if self.tape is not None and now-self._tape_ms > 8000:
            raise ValueError("expired stationary target")
        elapsed = now-self._since
        q = obs.anchor[:6]
        if self.phase in ("approach", "adjust"):
            u = min(1., elapsed/(20*self._ticks))
            q = self._q0 + u*u*(3-2*u)*(self._q1-self._q0)
            if u == 1:
                self.phase, self._since = "settle", now
        elif self.phase == "settle":
            # A position servo can stop several ticks short of its setpoint.
            # Hold the settled encoder pose instead of leaving a latent motion
            # command that could resume under load. Re-image *after* anchoring.
            if elapsed > 1000:
                raise ValueError("arm did not settle")
            if elapsed >= 240 and obs.at_rest:
                if not np.max(abs(np.subtract(q, obs.measured[:6]))) <= .008:
                    raise ValueError("unsettled joint error")
                q = obs.measured[:6]
                self.phase, self._since = "inspect", now
        elif self.phase in ("view", "inspect"):
            if elapsed > 1600:
                raise ValueError("no fresh stationary RGB-D burst")
            if elapsed >= 280 and obs.at_rest and not self.capture:
                if self._wheels is None:
                    self._wheels = wheels
                self.capture = True
                self._from = now
            if self.capture:
                if not obs.at_rest:
                    raise ValueError("motion during exposure")
                frame = obs.sensors.get("rgbd")
                if (frame and frame.captured_ms >= self._from and
                        (not self._frames or frame.captured_ms > self._frames[-1].captured_ms)):
                    self._frames.append(frame)
                if len(self._frames) == 3:
                    self.capture = False
                    if self.phase == "view":
                        hint = np.r_[self.plan.xy, self.plan.bounds[1, 2]]
                        self.tape = target(self._frames, now, hint)
                        self._tape_ms = frame.captured_ms
                    else:
                        tip, fit = register_tip(self._frames, now, self.ref)
                        xy, gap = correction(self.ref, self.tape, tip)
                        self.fits.append(dict(**fit, stamp_ms=frame.captured_ms,
                                              xy_mm=(xy*1000).round(4).tolist(),
                                              gap_mm=round(gap*1000, 4)))
                    self._frames.clear()
                    self._since, self.phase = now, "processing"
        elif self.phase == "processing":
            if not obs.at_rest:
                raise ValueError("moved since capture")
            if elapsed >= self.PROCESS_MS:
                if not self.fits:
                    self._move(obs, self.plan.q[0], 60, "approach")
                else:
                    delta = np.array(self.fits[-1]["xy_mm"])*.001
                    if np.linalg.norm(delta) <= self.TOL_M:
                        self.phase, self.aligned = "aligned", True
                    elif len(self.fits) > self.MAX_STEPS:
                        raise ValueError("XY did not converge")
                    else:
                        goal = joint_step(self.cal, self.plan.offset, obs.measured[:6], self._lift, delta)
                        self._move(obs, goal, 25, "adjust")
        return obs.action("left_arm", [[*q, obs.anchor[6]]], ttl_ms=120)
