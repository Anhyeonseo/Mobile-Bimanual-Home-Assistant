"""Stationary D415-guided eraser transfer. No simulator state or contacts as input."""
from dataclasses import dataclass, replace
import math

import numpy as np

from so101_arm_bridge.motion_limits import _JOINT_MAX
from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.surface_contact import PITCH
from .eraser_target import eraser_target
from .fingertip_calibration import load_fingertips
from .surface_vision import PartialDepth, register_tip
from .tape_motion import Chain, errors, fit_path, targets


@dataclass(frozen=True)
class Pick:
    name: str
    bounds: np.ndarray
    centre: np.ndarray
    size: np.ndarray
    yaw: float
    q: np.ndarray
    width: np.ndarray
    closed: float
    rotation: np.ndarray
    offset: np.ndarray
    pickup: np.ndarray
    hover: np.ndarray
    transfer: np.ndarray
    pan: float
    lift: float

    def inspection(self, chain, offset=None):
        goal = np.r_[self.centre[:2], self.bounds[1, 2]]+(self.hover if offset is None else offset)
        return replace(self, q=_pose(chain, goal, self.rotation, self.lift))

    @property
    def side_view(self):
        # For low targets we can look from beyond the projected footprint.
        # Raise to clear the object before moving laterally. A tall object
        # between the fins would obstruct the same move.
        if self.size[2] >= .030:
            return None
        return np.array([.035, .038, self.size[2]+.010])

    def entry(self, chain):
        # A negative pan can hide the eraser behind the forearm. When the
        # inspection side is across the object, pan high above it first.
        if self.transfer[1] > 0:
            return self
        high = chain.forward(self.q[:1], self.lift)[0][0]+[0., 0., .052]
        return replace(self, q=_pose(chain, high, self.rotation, self.lift))


def _pose(chain, point, orientation, lift):
    q, _, _ = fit_path(chain, point[None], orientation[None],
                       np.array([[0., .50, .2, 0., -.65, 0.]]), lift, np.zeros(1))
    p, r, _, _ = chain.forward(q, lift)
    if (np.linalg.norm(p[0]-point) > .0002 or np.linalg.norm(errors(r, orientation[None])) > .002
            or np.any(abs(q[0]) > np.array(_JOINT_MAX)-.03)):
        raise ValueError("unreachable eraser view")
    return np.vstack([q, [-.20, -.89, -.77, 0., -.12, 0.]])


def plan_pick(row, lift):
    if row["task"] != "grasp":
        raise ValueError("expected an archived eraser grasp")
    z = targets(row)
    centre, size, yaw = z["object_center_m"], z["object_size_m"], float(z["object_yaw_rad"])
    bounds = z["cabinet_bounds_m"]
    # Keep both jaws at equal height. Of the two footprint axes take the one
    # nearest +Y so neither the wrist nor the lifted elbow runs out of travel.
    axis = int(abs(math.cos(yaw)) > abs(math.sin(yaw)))
    angle = yaw + axis*math.pi/2
    y = np.array([math.cos(angle), math.sin(angle), 0.])
    if y[1] < 0:
        y = -y
    tall = size[2] > .030
    # Reserve reach for carrying at the high, far corner. A more vertical
    # approach can reach the pickup but hit an elbow singularity on lift.
    tilt = .58 if tall else .50
    x = np.array([y[1]*tilt, -y[0]*tilt, -math.sqrt(1-tilt**2)])
    rotation = np.column_stack([x, y, np.cross(x, y)])
    # The tilted fins meet an upright eraser partway up the pad, whereas
    # the flat eraser is grasped by the distal ends.
    pickup = np.array([.016, 0., .022] if tall else [0., 0., .008])
    hover = np.r_[pickup[:2], .029 if tall else .017]
    # The original recordings end with a closed hand. Place 50 mm towards
    # the middle of the working area, relative to the *observed* object.
    direction = 1 if centre[1] < .08 else -1
    transfer = np.array([0., direction*.050, 0.])
    foot = np.r_[centre[:2], bounds[1, 2]]
    # Initial registration beside the object avoids Min-Z clipping above
    # the tall cases and keeps a zero-biased wrist clear of the object.
    stage = foot + np.array([.014, direction*.070, .030])
    q = _pose(Chain(load_fingertips(), "left"), stage, rotation, lift)
    return Pick(row["name"], bounds, centre, size, yaw, q, np.array([.040, .04]),
                float(size[axis]-(.006 if tall else .008)), rotation, np.zeros(3),
                pickup, hover, transfer, .42, lift)


def translate(chain, start, delta, lift):
    """Fixed-orientation translation knots, solved in the encoder frame."""
    q = np.asarray(start, dtype=float).copy()
    p, r, _, _ = chain.forward(q[None], lift)
    n = max(1, math.ceil(np.linalg.norm(delta)/.005))
    points = [q.copy()]
    for step in range(1, n+1):
        target = p[0]+step/n*delta
        for _ in range(8):
            pos, rot, j, axes = chain.forward(q[None], lift)
            dx, dr = target-pos[0], errors(r, rot)[0]
            if np.linalg.norm(dx) < .000015 and np.linalg.norm(dr) < .0002:
                break
            jac = np.vstack((j[0].T, axes[0].T))
            dq = np.linalg.pinv(jac, rcond=1e-4) @ np.r_[dx, dr]
            if np.max(abs(dq)) > .17:
                raise ValueError("ill-conditioned translation")
            q += dq
        else:
            raise ValueError("unreachable translation")
        if not np.all(abs(q) <= np.asarray(_JOINT_MAX)-.01):
            raise ValueError("insufficient joint margin")
        points.append(q.copy())
    return np.array(points)


def relative(ref, support, tip):
    """Offset from the observed support point, removing common camera translation."""
    foot, up = support
    diff = np.asarray(tip)-foot
    height = float(up @ diff)
    horizontal = ref.mount[:3, :3] @ (diff-up*height)
    return np.r_[horizontal[:2], height]


def transport(chain, plan, start):
    """Resolve every remaining IK segment while the jaws are still open.

    All four paths share a local frame anchored to the measured pickup.
    The runtime still checks each command for collisions before admission.
    """
    rise = .042
    paths = []
    for displacement in ([0., 0., rise], plan.transfer, [0., 0., -rise], [0., 0., rise]):
        path = translate(chain, start, np.asarray(displacement), plan.lift)
        paths.append(path)
        start = path[-1]
    out = start+[plan.pan, 0., 0., 0., 0., 0.]
    if not np.all(abs(out) <= np.asarray(_JOINT_MAX)-.01):
        raise ValueError("withdrawal outside joint range")
    return (*paths, np.array([start, out]))


class EraserPick:
    """Single observation/action owner. A failed guard permanently ends the request."""
    def __init__(self, plan, refs, *, monitor=None):
        self.plan, self.refs = plan, refs
        self.worker = None
        self.source_registration = None
        self.chain = Chain(load_fingertips(), "left")
        self.phase = "view"
        self.capture = False
        self.error = None
        self.finished = False
        self.fits = []
        self.foot = None
        self.jaw_samples = []
        self.monitor = monitor
        self.placement = None
        self._last = None
        self._steps = self._program()
        next(self._steps)

    def _feedback(self, obs, timeout_ms):
        t = obs.ticket
        key = t.session, t.boot, t.profile_crc32, t.generation
        if (len(obs.motors) != 18 or not 0 <= obs.now_ms-t.observed_ms <= 40 or
                any(m.code or not m.plausible() or not 0 <= m.age_us <= 40000
                    for m in (*obs.motors[:7], *obs.motors[14:]))):
            raise ValueError("invalid feedback")
        wheels = tuple(m.position for m in obs.motors[14:17])
        if self._last is None:
            self._identity, self._since, self._wheels = key, obs.now_ms, wheels
        elif key != self._identity or not 10 <= t.observed_ms-self._last <= 30:
            raise ValueError("interrupted feedback")
        self._last = t.observed_ms
        if obs.now_ms-self._since > timeout_ms:
            raise ValueError("timed out")
        if self.phase in ("lift", "hold", "transfer", "lower"):
            if not abs(obs.measured[6]-self.plan.closed) <= .0015:
                raise ValueError("gripper tracking lost")
            self.jaw_samples.append(obs.motors[6].current)
        if self.monitor is not None:
            if self.phase in ("inspect", "descend"):
                self.monitor.tare(obs)
            elif self.phase in ("hold", "transfer"):
                self.monitor.observe(obs)

    def _guard(self, obs):
        self._feedback(obs, 35000)
        wheels = tuple(m.position for m in obs.motors[14:17])
        counts = [(b-a+2048) % 4096-2048 for a, b in zip(self._wheels, wheels)]
        vx, vy, yaw = ParityDrive.to_twist(counts)
        if (math.hypot(vx, vy)+.5*abs(yaw) > .0015 or any(obs.anchor[14:17])
                or not abs(obs.measured[17]-self.plan.lift) < .0003):
            raise ValueError("base or lift moved")

    def update(self, obs):
        if self.error or self.finished:
            return None
        try:
            self._guard(obs)
            row = self._steps.send(obs)
            return obs.action("whole_body" if len(row) == 18 else "left_arm", [row], ttl_ms=120)
        except StopIteration:
            self.finished = True
        except ValueError as exc:
            self.error = str(exc)
            self.capture = False
        return None

    def stationary(self, obs):
        return obs.at_rest

    def _hold(self, count, stationary=False):
        for _ in range(count):
            if stationary and not self.stationary(self.obs):
                raise ValueError("movement after observation")
            self.obs = yield self.obs.anchor[:7]

    def _burst(self, phase, *, width=None):
        self.phase = phase
        width = self.plan.width[0] if width is None else width
        if not self.obs.at_rest or abs(self.obs.measured[6]-width) > .001:
            raise ValueError("unsettled camera pose")
        start = self.obs.now_ms
        self.capture = True
        frames = []
        while len(frames) < 3:
            self.obs = yield self.obs.anchor[:7]
            if self.obs.now_ms-start > 900 or not self.stationary(self.obs):
                raise ValueError("no fresh stationary camera burst")
            f = self.obs.sensors.get("rgbd")
            if f and f.captured_ms >= start and (not frames or f.captured_ms > frames[-1].captured_ms):
                frames.append(f)
        self.capture = False
        return frames

    def _move(self, phase, points, width, ticks):
        self.phase = phase
        points = np.asarray(points)
        start = self.obs.anchor[6]
        # Slow down the whole segment, preserving the path under rate limits.
        segments = len(points)-1
        travel = np.max(abs(np.diff(points, axis=0)))*segments
        ticks = max(ticks, math.ceil(1.51*max(travel/.85, abs(width-start)/.023)/.020))
        for i in range(1, ticks+1):
            u = i/ticks
            w = u*u*(3-2*u)
            a = min(int(w*segments), segments-1)
            q = points[a]+(w*segments-a)*(points[a+1]-points[a])
            self.obs = yield (*q, start+w*(width-start))

    def _line(self, phase, delta, ticks):
        path = translate(self.chain, self.obs.anchor[:6], np.asarray(delta), self.plan.lift)
        yield from self._move(phase, path, self.obs.anchor[6], ticks)

    def _jaw(self, phase, width):
        q = self.obs.anchor[:6]
        yield from self._move(phase, [q, q], width, 50)

    def _anchor(self):
        # Cancel residual servo setpoints inside a deadband *before* imaging.
        yield from self._hold(14)
        for _ in range(24):
            if self.obs.at_rest:
                break
            yield from self._hold(1)
        q = self.obs.measured[:6]
        if not self.obs.at_rest or not np.max(abs(np.subtract(self.obs.anchor[:6], q))) <= .008:
            raise ValueError("arm did not settle")
        self.obs = yield (*q, self.obs.anchor[6])
        yield from self._hold(14)

    def _compute(self, func, *args, **kwargs):
        if self.worker is not None:
            return (yield from self.worker.compute(self, func, *args, **kwargs))
        # The original stationary benchmark replays its synchronous reference.
        value = func(*args, **kwargs)
        yield from self._hold(15, stationary=True)
        return value

    def _target(self, frames, now_ms):
        return eraser_target(frames, now_ms, self.plan.centre, self.plan.size, self.plan.yaw), None

    def _inspect(self, index):
        frames = yield from self._burst("inspect")
        ref = self.refs[index]
        tip, fit = yield from self._compute(register_tip, frames, self.obs.now_ms, ref, near_clipping=True)
        offset = relative(ref, self.foot, tip)
        self.fits.append(dict(**fit, stage=index, stamp_ms=frames[-1].captured_ms,
                              offset_mm=(offset*1000).round(4).tolist()))
        return offset

    def _approach(self):
        plan = self.plan
        yield from self._hold(18)
        frames = yield from self._burst("view")
        self.foot, self.source_registration = yield from self._compute(self._target, frames, self.obs.now_ms)
        self.target_stamp = frames[-1].captured_ms
        entry = plan.entry(self.chain)
        yield from self._move("stage", [self.obs.anchor[:6], entry.q[0]], plan.width[0], 45)
        if entry is not plan:
            yield from self._line("to_view", [0., 0., -.052], 60)
        yield from self._anchor()
        rel = yield from self._inspect(0)
        if (not .006 <= rel[2] <= .056 or not .036 <= abs(rel[1]) <= .108
                or not abs(rel[0]) < .052):
            raise ValueError("outside staging envelope")
        top = plan.size[2]+.019
        yield from self._line("clear", [0., 0., top-rel[2]], 38)
        yield from self._line("approach", [*(plan.hover[:2]-rel[:2]), 0.], 65)
        yield from self._line("straddle", [0., 0., plan.hover[2]-top], 44)
        view, index = plan.hover, 1
        for attempt in range(4):
            yield from self._anchor()
            try:
                rel = yield from self._inspect(index)
            except PartialDepth:
                if attempt or plan.side_view is None:
                    raise
                # Do not descend using an incomplete view. Move only up
                # and away from the object and require a fresh full fit.
                view, index = plan.side_view, 2
                yield from self._line("raise_view", [0., 0., view[2]-plan.hover[2]], 25)
                yield from self._line("side_view", [*view[:2], 0.], 52)
                yield from self._anchor()
                rel = yield from self._inspect(index)
            delta = view-rel
            if (np.linalg.norm(delta[:2]) > .009 or abs(delta[2]) > .008 or
                    self.obs.now_ms-self.target_stamp > 15000):
                raise ValueError("grasp outside correction window")
            if np.linalg.norm(delta[:2]) <= .0015 and abs(delta[2]) <= .0015:
                break
            if attempt == 3:
                raise ValueError("grasp correction did not converge")
            yield from self._line("adjust", delta, 16)
        if index == 2:
            yield from self._line("recenter", [*(plan.pickup[:2]-rel[:2]), 0.], 52)
            rel[:2] = plan.pickup[:2]
        yield from self._line("descend", plan.pickup-rel, 35)
        yield from self._anchor()

    def _take(self, lift):
        plan = self.plan
        if self.obs.now_ms-self.target_stamp > 15000:
            raise ValueError("expired eraser position")
        if self.monitor is not None:
            linear = self.chain.forward(lift[-1:], plan.lift)[2][0]
            self.monitor.begin(linear[list(PITCH), 2])
        yield from self._jaw("close", plan.closed)
        yield from self._hold(16)
        if not abs(self.obs.measured[6]-plan.closed) <= .0015:
            raise ValueError("gripper did not close")
        yield from self._move("lift", lift, self.obs.anchor[6], 62)
        self.phase = "hold"
        yield from self._hold(28)
        if self.monitor is not None:
            self.monitor.confirm(self.obs)

    def _place(self, lower, retreat, withdraw):
        plan = self.plan
        if self.monitor is not None:
            # Let even a loss at the end of the drive reach the observer
            # before changing arm geometry for the intentional set-down.
            yield from self._hold(self.monitor.WINDOW+3, stationary=True)
            for _ in range(90):
                if self.obs.at_rest:
                    break
                yield from self._hold(1, stationary=True)
            if not self.obs.at_rest:
                raise ValueError("unsettled loaded arm")
            self.monitor.before_lowering()
        yield from self._move("lower", lower, self.obs.anchor[6], 62)
        yield from self._hold(18)
        yield from self._jaw("open", plan.width[0])
        yield from self._hold(18)
        yield from self._move("retreat", retreat, self.obs.anchor[6], 60)
        yield from self._hold(20)
        # Leave the object visible. Rack feedback alone cannot establish
        # that it was transported or is now standing at its destination.
        yield from self._move("withdraw", withdraw, plan.width[0], 48)
        yield from self._anchor()

    def _program(self):
        self.obs = yield
        plan = self.plan
        yield from self._approach()
        lift, carry, lower, retreat, withdraw = transport(self.chain, plan, self.obs.anchor[:6])
        yield from self._take(lift)
        yield from self._move("transfer", carry, self.obs.anchor[6], 65)
        yield from self._hold(14)
        yield from self._place(lower, retreat, withdraw)
        frames = yield from self._burst("verify")
        placed, normal = eraser_target(frames, self.obs.now_ms, plan.centre+plan.transfer,
                                        plan.size, plan.yaw)
        self.placement = relative(self.refs[1], self.foot, placed)
        yield from self._hold(15, stationary=True)
        if (np.dot(normal, self.foot[1]) < .999 or abs(self.placement[2]) > .002
                or np.linalg.norm((self.placement-plan.transfer)[:2]) > .005):
            raise ValueError("unconfirmed placement")
        self.phase = "done"
