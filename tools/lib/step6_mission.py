"""Two-level cabinet transfer. Only the public observation and nominal task map enter here."""
import math

import numpy as np

from .bench_vision import _cloud
from .d415_near import near_profile
from .eraser_pick import EraserPick, relative, transport
from .eraser_target import eraser_target
from .step6_guard import Odometry
from .fingertip_calibration import load_fingertips
from .tape_motion import Chain
from .surface_vision import _recent

TRAVEL = .180
HOME = (0., TRAVEL/2, 0.)
START = .588
HIGH = .600
# Host mirror of config.tolerance_um - ARRIVAL_MARGIN_UM in parity_lift.c.
# The column stops on entering this band. Verify encoder height at both
# stations before authorizing any further descent.
LIFT_ARRIVAL = (2000-200)*1e-6
PICK = HIGH-LIFT_ARRIVAL
SEAM = .090
STOW_MAX_X = .230
CLEAR_POSE = (.23, -1.14, -.74, 0., -.12, 0.)
LIDAR_TTL_MS = 500


def supports(frames, now):
    """Fit a shared normal and two intercepts. No assumed step height.

    The two strips are either side of the mapped seam at the survey pose.
    A shared slope separates a camera pitch/roll error from the height step.
    """
    _recent(frames, now)
    estimates = []
    cfg = near_profile()[2]
    for frame in frames:
        f = frame.payload
        for key in ("base_from_optical", "K", "depth_K", "color_from_depth"):
            value = np.asarray(f.get(key))
            if value.shape != cfg[key].shape or value.dtype.kind != "f" or not np.allclose(value, cfg[key]):
                raise ValueError("unexpected survey calibration")
        cloud, good = _cloud(f)
        x, y, z = np.moveaxis(cloud, 2, 0)
        # Exclude the pickup and seam. Centre the fit to bound slope error.
        mask = (good & (x > .315) & (x < .52) & (abs(y) > .046) &
                (abs(y) < .140) & (abs(z-.73) < .055))
        a, b, h = (v[mask][::4] for v in (x, y, z))
        other = b > 0
        design = np.c_[a-.4, b, np.ones_like(a), other]
        valid = np.ones(len(h), bool)
        for band in (.008, .004, .003, .003):
            for side in (other, ~other):
                keep = valid & side
                if (keep.sum() < 800 or keep.sum() < side.sum()*.65 or
                        np.ptp(a[keep]) < .095 or np.ptp(b[keep]) < .045):
                    raise ValueError("inadequate support coverage")
            coeff, _, rank, _ = np.linalg.lstsq(design[valid], h[valid], rcond=None)
            if rank < 4 or np.linalg.norm(coeff[:2]) > .10:
                raise ValueError("unreliable support slope")
            valid = abs(h-design@coeff) < band
        scale = math.sqrt(1.+coeff[:2]@coeff[:2])
        estimates.append([coeff[2], coeff[3]/scale])
    if np.ptp(estimates, axis=0).max() > .001:
        raise ValueError("inconsistent support survey")
    z, dz = np.median(estimates, axis=0)
    if not -.020 <= dz <= -.004:
        raise ValueError("outside two-level transfer envelope")
    return float(z), float(dz)


def boxes(plan, z, dz):
    a, b = plan.bounds.copy(), plan.bounds.copy()
    a[1, 1] = b[0, 1] = SEAM
    a[1, 2], b[1, 2] = z, z+dz
    return a, b


class MobileTransfer(EraserPick):
    def __init__(self, plan, refs):
        self.odom = Odometry(HOME)
        self.right = Chain(load_fingertips(), "right")
        self.survey = None
        self.lock = None
        self.map_heights = []
        self.dock = {}
        super().__init__(plan, refs)
        self.phase = "survey"

    def _guard(self, obs):
        self._feedback(obs, 110000)
        # A 40 ms reservation and a 20 ms application receipt must still
        # fit before expiration, even when this is the last delivered scan.
        scan = obs.sensors.get("lidar")
        if scan is None or not 0 <= obs.now_ms-scan.captured_ms < LIDAR_TTL_MS-60:
            raise ValueError("lidar lease exhausted")
        pose = np.array(self.odom.update(obs))
        if abs(pose[0]) > .003 or abs(pose[2]) > .006 or not -.004 <= pose[1] <= TRAVEL+.004:
            raise ValueError("outside mapped corridor")
        if self.lock is not None:
            if (np.linalg.norm(pose[:2]-self.lock[:2]) > .001 or
                    abs(obs.measured[17]-self.lock[2]) > .0003 or any(obs.anchor[14:17])):
                raise ValueError("station moved")

    def _inspect(self, index):
        offset = yield from super()._inspect(index)
        # Fit the map in the guard's *encoder* frame. A common camera offset
        # cancels between wrist and support, including the unknown Z bias.
        pos = self.chain.forward(np.asarray(self.obs.measured[:6])[None], self.obs.measured[17])[0][0]
        z = float(pos[2]-offset[2])
        if abs(z-self.survey[0]) > .045 or (self.map_heights and abs(z-self.map_heights[-1]) > .008):
            raise ValueError("inconsistent wrist and support frames")
        self.map_heights.append(z)
        return offset

    def _check_stow(self):
        for chain, start in ((self.chain, 0), (self.right, 7)):
            q = np.asarray(self.obs.measured[start:start+6])[None]
            if not chain.forward(q, self.obs.measured[17])[0][0, 0] < STOW_MAX_X:
                raise ValueError("stow outside travel envelope")

    def _drive(self, phase, destination, target_lift):
        self.phase = phase
        self.lock = None
        y0 = self.odom.pose[1]
        for _ in range(1300):
            obs = self.obs
            if phase != "transfer":
                self._check_stow()
            remaining = destination-self.odom.pose[1]
            # A velocity servo with a bounded braking distance, including
            # an allowance for delivery, acceleration limits and motor lag.
            speed = min(.012, 1.9*abs(remaining), math.sqrt(.026*abs(remaining)))
            vy = math.copysign(speed, remaining) if abs(remaining) > .00018 else 0.
            # Keep the entire load above the upper table until it clears the seam.
            height = target_lift
            if phase == "transfer" and self.odom.pose[1]-y0 < SEAM+.035:
                height = HIGH
            z = obs.anchor[17]+float(np.clip(height-obs.anchor[17], -.001, .001))
            if vy == 0 and abs(obs.measured[17]-target_lift) <= .002 and obs.at_rest:
                self.lock = (*self.odom.pose[:2], obs.measured[17])
                self.dock[phase] = list(self.lock)
                return
            self.obs = yield (*obs.anchor[:14], 0., vy, 0., z)
        raise ValueError("dock timeout")

    def _program(self):
        self.obs = yield
        plan = self.plan
        self.home = self.obs.measured[:6]
        yield from self._hold(20)
        frames = yield from self._burst("survey")
        self.survey = supports(frames, self.obs.now_ms)
        _, dz = self.survey
        yield from self._hold(15, stationary=True)
        yield from self._drive("dock", 0., HIGH)
        start = np.asarray(self.odom.pose)
        height = self.obs.measured[17]
        if abs(height-plan.lift) > .00035:
            raise ValueError("pickup height outside capture range")
        view = plan.q[0]+[plan.pan, 0., 0., 0., 0., 0.]
        # Open the folded wrist above the cabinet edge before reaching out.
        yield from self._move("unfold", [self.obs.anchor[:6], CLEAR_POSE], plan.width[0], 80)
        yield from self._move("position", [self.obs.anchor[:6], view], plan.width[0], 80)
        yield from self._approach()
        # The base performs the entire lateral transport. Solve the lift and
        # approach at identical joint angles in the two local station frames.
        lift, _, lower, retreat, withdraw = transport(self.chain, plan, self.obs.anchor[:6])
        yield from self._take(lift)
        # Compensate the lift controller's arrival envelope using measured
        # starting height. Check the residual before allowing setdown.
        yield from self._drive("transfer", start[1]+TRAVEL, height+dz-LIFT_ARRIVAL)
        if abs(self.obs.measured[17]-height-dz) > .00035:
            raise ValueError("destination height not reached")
        yield from self._place(lower, retreat, withdraw)
        frames = yield from self._burst("verify")
        placed, normal = eraser_target(frames, self.obs.now_ms, plan.centre+[0., 0., dz],
                                        plan.size, plan.yaw)
        movement = relative(self.refs[1], self.foot, placed)
        movement[:2] += np.subtract(self.odom.pose[:2], start[:2])
        self.placement = movement
        yield from self._hold(15, stationary=True)
        if (np.dot(normal, self.foot[1]) < .999 or abs(movement[2]-dz) > .002 or
                np.linalg.norm(movement[:2]-[0., TRAVEL]) > .005):
            raise ValueError("unconfirmed mobile placement")
        yield from self._move("stow", [self.obs.anchor[:6], CLEAR_POSE], plan.width[0], 80)
        yield from self._move("fold", [self.obs.anchor[:6], self.home], plan.width[0], 80)
        yield from self._hold(28)
        yield from self._drive("return", HOME[1], START)
        yield from self._hold(18, stationary=True)
        if np.max(np.abs(np.subtract(self.obs.measured[:6], self.home))) > .010:
            raise ValueError("stow not reached")
        self.phase = "done"
