"""Two-level cabinet transfer. Only the public observation and nominal task map enter here."""
import math

import numpy as np

from .bench_vision import _cloud
from .d415_near import near_profile
from .eraser_pick import EraserPick, relative, transport
from .eraser_target import eraser_target
from .cabinet_registration import cabinet_position, cabinet_travel, cabinet_home
from .payload_monitor import PayloadMonitor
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
    def __init__(self, plan, refs, *, route=None):
        self.route = route
        self.approach = None
        self.revision = 0
        self.registrations = []
        self.origin = HOME if route is None else (route.target-.225, HOME[1], 0.)
        self.park_x = 0.
        self.front_limit = 0.
        self.odom = Odometry(self.origin)
        self.right = Chain(load_fingertips(), "right")
        self.survey = None
        self.lock = self.loaded_pose = None
        self.map_heights = []
        self.dock = {}
        super().__init__(plan, refs, monitor=PayloadMonitor())
        self.phase = "survey" if route is None else "localize"

    def _guard(self, obs):
        self._feedback(obs, 110000 if self.route is None else 150000)
        # A 40 ms reservation and a 20 ms application receipt must still
        # fit before expiration, even when this is the last delivered scan.
        scan = obs.sensors.get("lidar")
        if scan is None or not 0 <= obs.now_ms-scan.captured_ms < LIDAR_TTL_MS-60:
            raise ValueError("lidar lease exhausted")
        pose = np.array(self.odom.update(obs))
        approaching = self.phase in ("localize", "approach_front", "back_out")
        minimum = self.origin[0] if approaching else self.park_x
        maximum = self.front_limit if approaching else self.park_x
        if (not minimum-.003 <= pose[0] <= maximum+.003 or abs(pose[2]) > .006
                or not -.004 <= pose[1] <= TRAVEL+.004):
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

    def _drive(self, phase, destination, target_lift, *, correcting=False):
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
            if phase == "transfer" and not correcting and self.odom.pose[1]-y0 < SEAM+.035:
                height = HIGH
            z = obs.anchor[17]+float(np.clip(height-obs.anchor[17], -.001, .001))
            if vy == 0 and abs(obs.measured[17]-target_lift) <= .002 and obs.at_rest:
                self.lock = (*self.odom.pose[:2], obs.measured[17])
                self.dock[phase] = list(self.lock)
                return
            self.obs = yield (*obs.anchor[:14], 0., vy, 0., z)
        raise ValueError("dock timeout")

    def _target(self, frames, now_ms):
        foot, _ = super()._target(frames, now_ms)
        return foot, cabinet_position(frames, now_ms, foot, self.survey[1])

    def _verify(self, frames, now_ms, dz):
        plan = self.plan
        placed, normal = eraser_target(frames, now_ms, plan.centre+[0., 0., dz], plan.size, plan.yaw)
        movement = relative(self.refs[1], self.foot, placed)
        end = cabinet_position(frames, now_ms, (placed, normal), dz, destination=True)
        movement[:2] = end-self.source_registration
        if (np.dot(normal, self.foot[1]) < .999 or abs(movement[2]-dz) > .002 or
                np.linalg.norm(movement[:2]-[0., TRAVEL]) > .005):
            raise ValueError("unconfirmed mobile placement")
        return movement

    def _relocalize(self, x, y):
        # Both odometry consumers are updated on this stopped observation
        # before admitting the next point. No change to wheel feedback.
        if not self.obs.at_rest or any(self.obs.anchor[14:17]) or not np.isfinite([x, y]).all():
            raise ValueError("unsafe localization update")
        self.odom.pose = (float(x), float(y), self.odom.pose[2])
        self.lock = None
        self.revision += 1

    def _scans(self, expected):
        from .cabinet_route import IncompleteFace
        for attempt in range(3):
            try:
                return (yield from self._scan_batch(expected))
            except IncompleteFace:
                if attempt == 2:
                    raise

    def _scan_batch(self, expected):
        start = self.obs.now_ms
        scans = []
        while len(scans) < 6:
            self.obs = yield self.obs.anchor[:7]
            scan = self.obs.sensors["lidar"]
            if self.obs.now_ms-start > 1400 or not self.obs.at_rest:
                raise ValueError("no stationary cabinet scan")
            if scan.captured_ms >= start and (not scans or scan.captured_ms > scans[-1].captured_ms):
                scans.append(scan)
        return (yield from self._compute(self.route.locate, tuple(f.payload for f in scans), expected,
                                         parking=self.phase == "park"))

    def _front(self, phase, x):
        self.phase, self.lock = phase, None
        self.front_limit = max(self.odom.pose[0], x)
        for _ in range(1000):
            self._check_stow()
            remaining = x-self.odom.pose[0]
            vx = math.copysign(min(.015, 1.9*abs(remaining), math.sqrt(.026*abs(remaining))),
                               remaining) if abs(remaining) > .00018 else 0.
            if vx == 0. and self.obs.at_rest:
                return
            self.obs = yield (*self.obs.anchor[:14], vx, 0., 0., self.obs.anchor[17])
        raise ValueError("cabinet approach timeout")

    def _park(self):
        gap, angle = yield from self._scans(.225)
        self.approach = yield from self._compute(self.route.plan, gap)
        self.approach["start_angle_rad"] = angle
        self.origin = (-self.approach["distance_m"], HOME[1], 0.)
        self._relocalize(*self.origin[:2])
        # Correct longitudinal travel with the newly measured face. Accumulate
        # the actual wheel increments separately so the reverse leg can retrace
        # them even when there was a systematic scale error.
        wheel_distance = 0.
        for attempt in range(3):
            x0 = self.odom.pose[0]
            yield from self._front("approach_front", 0.)
            wheel_distance += self.odom.pose[0]-x0
            # Lock the new stop, not the previous scan's correction origin.
            # Until a new face fit is accepted this is still a wheel pose.
            self.park_x = self.odom.pose[0]
            self.lock = (*self.odom.pose[:2], self.obs.measured[17])
            self.phase = "park"
            gap, angle = yield from self._scans(self.route.target)
            self.approach.update(park_gap_m=gap, park_angle_rad=angle, corrections=attempt)
            self.park_x = self.route.target-gap
            self._relocalize(self.park_x, self.odom.pose[1])
            if abs(self.park_x) <= .003:
                self.origin = (self.park_x-wheel_distance, HOME[1], 0.)
                return
        raise ValueError("cabinet face registration did not converge")

    def stationary(self, obs):
        if self.phase != "transfer" or self.loaded_pose is None:
            return obs.at_rest
        # The D415 is fixed on the base. One STS velocity count on a loaded
        # arm can toggle MOVING without changing any encoder. Use an absolute
        # reference (never a rolling comparison), plus the ordinary wheel,
        # lift, heartbeat, effort and pose guards. STOP semantics are unchanged.
        anchor, positions = self.loaded_pose
        return (obs.base_at_rest and obs.anchor == anchor and not any(obs.anchor[14:17])
                and obs.motors[17].speed == 0 and not obs.motors[17].moving
                and all(abs(m.speed) <= 1 and abs(m.position-q) <= 1
                        for m, q in zip(obs.motors[:14], positions, strict=True)))

    def _settle_station(self):
        # A single settled sweep may be followed by the loaded arm relaxing.
        # Start a burst only after consecutive *whole arm* rest reports. Keep
        # polling the payload and lidar while the mechanics settle.
        stable = 0
        self.loaded_pose = None
        for _ in range(90):
            stable = stable+1 if self.obs.at_rest else 0
            if stable >= 3:
                self.loaded_pose = self.obs.anchor, tuple(m.position for m in self.obs.motors[:14])
                return
            yield from self._hold(1)
        raise ValueError("unstable pose at cabinet")

    def _align_transfer(self, start, dz):
        # Re-observe fixed geometry before lowering. Encoder drift cannot
        # become the sole basis for a successful placement or release.
        for attempt in range(3):
            yield from self._settle_station()
            frames = yield from self._burst("transfer", width=self.plan.closed)
            xy = yield from self._compute(cabinet_travel, frames, self.obs.now_ms,
                                          self.foot, dz, self.source_registration)
            residual = TRAVEL-xy[1]
            self.registrations.append(dict(phase="transfer", measured_m=xy.tolist(),
                                           wheel_m=self.odom.pose[1]-start[1]))
            if abs(xy[0]) > .003 or abs(xy[1]-(self.odom.pose[1]-start[1])) > .015:
                raise ValueError("outside transport correction window")
            if abs(residual) <= .00055:
                return
            if attempt == 2:
                raise ValueError("transport registration did not converge")
            for _ in range(90):
                if self.obs.at_rest:
                    break
                yield from self._hold(1, stationary=True)
            self._relocalize(self.odom.pose[0], start[1]+xy[1])
            yield from self._drive("transfer", start[1]+TRAVEL, self.obs.anchor[17], correcting=True)

    @staticmethod
    def _survey(frames, now_ms):
        survey = supports(frames, now_ms)
        return survey, cabinet_home(frames, now_ms, survey)

    def _align_empty(self, phase, target, lift):
        for attempt in range(3):
            frames = yield from self._burst(phase)
            current = yield from self._compute(cabinet_home, frames, self.obs.now_ms, self.survey,
                                               dock=phase == "dock")
            delta = current-self.survey_origin
            self.registrations.append(dict(phase=phase, measured_m=delta.tolist(),
                                           wheel_m=self.odom.pose[1]-HOME[1]))
            error = HOME[1]+delta[1]-target
            if abs(delta[0]) > .003 or abs(error) > .015:
                raise ValueError("outside empty travel correction window")
            if abs(error) <= .00055:
                return
            if attempt == 2:
                raise ValueError("empty travel registration did not converge")
            self._relocalize(self.odom.pose[0], target+error)
            yield from self._drive(phase, target, lift, correcting=True)

    def _program(self):
        self.obs = yield
        plan = self.plan
        self.home = self.obs.measured[:6]
        yield from self._hold(20)
        if self.route is not None:
            yield from self._park()
        frames = yield from self._burst("survey")
        self.survey, self.survey_origin = yield from self._compute(self._survey, frames, self.obs.now_ms)
        _, dz = self.survey
        yield from self._drive("dock", 0., HIGH)
        yield from self._align_empty("dock", 0., HIGH)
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
        # Reserve a 10 mm final approach so that a wheel under-reporting
        # travel cannot carry us beyond the surveyed corridor before vision.
        yield from self._drive("transfer", start[1]+TRAVEL-.010, height+dz-LIFT_ARRIVAL)
        yield from self._align_transfer(start, dz)
        if abs(self.obs.measured[17]-height-dz) > .00035:
            raise ValueError("destination height not reached")
        yield from self._place(lower, retreat, withdraw)
        frames = yield from self._burst("verify")
        self.placement = yield from self._compute(self._verify, frames, self.obs.now_ms, dz)
        yield from self._move("stow", [self.obs.anchor[:6], CLEAR_POSE], plan.width[0], 80)
        yield from self._move("fold", [self.obs.anchor[:6], self.home], plan.width[0], 80)
        yield from self._hold(28)
        yield from self._drive("return", HOME[1], START)
        yield from self._hold(18, stationary=True)
        yield from self._align_empty("return", HOME[1], START)
        if np.max(np.abs(np.subtract(self.obs.measured[:6], self.home))) > .010:
            raise ValueError("stow not reached")
        if self.route is not None:
            yield from self._front("back_out", self.origin[0])
            yield from self._hold(18, stationary=True)
            gap, _ = yield from self._scans(self.approach["start_gap_m"])
            self.approach["final_gap_m"] = gap
            if abs(gap-self.approach["start_gap_m"]) > .02:
                raise ValueError("cabinet departure not confirmed")
        self.phase = "done"
