"""Closed-loop nominal MuJoCo fixture behind the same virtual STS buses."""
from __future__ import annotations

import math
import numpy as np
import mujoco as mj

from so101_arm_bridge.whole_body_sil import (
    START, TICK_MS, WHEEL_SCALE, VirtualPlant, WholeBodyLab,
)
from so101_arm_bridge.policy_runtime import PolicyRuntime
from .physics_scene import LAYOUT, SIDES
from so101_arm_bridge.parity_lift import UM_PER_TURN, linear_velocity, speed_word

LIFT_START = .20
OPEN = .044
CLOSE = .026
BASIC = START[:6]+(OPEN,)+START[7:13]+(OPEN,)+START[14:]
DRIVES = ("base_x", "base_y", "base_heading")


class PhysicsPlant(VirtualPlant):
    """Independent motor feedback. The block is never attached or repositioned."""

    def __init__(self, profile, geometry, model, *, bench=True, realism=None, parity=False):
        from .motor_dynamics import MotorDynamics

        width = OPEN if bench else START[6]
        self.motor_dynamics = MotorDynamics.optional(realism, width)
        if parity:
            from copy import copy
            # The nominal fixture omits the servo's reflected output
            # inertia and uses a synthetic 1 mm/s per speed word. Reuse
            # the arm's shaft inertia, transformed through the actual lift
            # travel, and preserve the existing force authority at raw 100.
            # Both gains are fixture assumptions, not identified dynamics.
            model = copy(model)
            lever = UM_PER_TURN / (1e6 * math.tau)
            hinge = model.joint(profile.axes[0].name).dofadr[0]
            lift = model.joint("lift").dofadr[0]
            model.dof_armature[lift] = model.dof_armature[hinge] / lever**2
            actuator = model.actuator("lift")
            gain = actuator.forcerange[1] / abs(linear_velocity(100))
            actuator.gainprm[0] = gain
            actuator.biasprm[2] = -gain
            mj.mj_setConst(model, mj.MjData(model))
        self.model = model
        self.arms = {i:a.name for i,a in enumerate(profile.axes[:14]) if i not in (6,13)}
        self.maxima = {i:tuple(model.joint(name).range) for i,name in self.arms.items()}
        super().__init__(profile, geometry, parity=parity)
        self.data = d = mj.MjData(model)
        if not bench:
            # Move the robot back for the free-space sweep. The bench stays fixed.
            d.joint("base_x").qpos[0] = -.38
        if self.motor_dynamics is not None:
            # Both the real pose and the initial position controller setpoint
            # include the same assembly bias. The encoder still reads zero.
            for i, name in self.arms.items():
                zero = self.motor_dynamics.zero_rad[i]
                d.joint(name).qpos[0] = zero
                d.actuator(name).ctrl[0] = zero
        for side in SIDES:
            for suffix in ("a", "b"):
                d.joint(f"{side}_jaw_{suffix}").qpos[0] = width/2
            self.drive_jaw(side, width/2)
        d.joint("lift").qpos[0] = LIFT_START
        self.contacts = set()
        self.substeps = round(TICK_MS / (model.opt.timestep*1000))
        if not math.isclose(self.substeps*model.opt.timestep, TICK_MS/1000):
            raise ValueError("MuJoCo timestep must divide the MCU tick")
        if self.motor_dynamics is not None and self.substeps != TICK_MS:
            raise ValueError("actuator delay requires 1 ms integration steps")
        mj.mj_forward(model, d)
        self._sense()

    def physical_target(self, row):
        """Map logical SI targets to hinge angles for fixture limit and path checks."""
        if self.motor_dynamics is None:
            return tuple(row)
        return tuple(x + b for x, b in zip(row, self.motor_dynamics.zero_rad, strict=True))

    def logical_angle(self, i, angle):
        return angle if self.motor_dynamics is None else angle - self.motor_dynamics.zero_rad[i]

    def to_wire(self, row):
        values = super().to_wire(row)
        physical = self.physical_target(row)
        for i, (lo, hi) in self.maxima.items():
            if not lo <= physical[i] <= hi:
                raise ValueError(f"{self.arms[i]} outside fixture limits")
        return values

    def drive_jaw(self, side, half_gap):
        self.data.actuator(side+"_gripper").ctrl[0] = half_gap

    def _sense(self):
        d = self.data
        arms = [0.]*14
        for i,name in self.arms.items():
            arms[i] = self.logical_angle(i, d.joint(name).qpos[0])
        for side,i in zip(SIDES,(6,13)):
            width = sum(d.joint(f"{side}_jaw_{k}").qpos[0] for k in ("a","b"))
            if not -.0001 <= width <= .0501:
                raise RuntimeError(f"jaw penetration {width} m")
            arms[i] = min(.05, max(0., width))
        self.pose = tuple(float(d.joint(n).qpos[0]) for n in DRIVES)
        # Use measured body velocity to close the wheel loop, not the requested twist.
        vx,vy,wz = (d.joint(n).qvel[0] for n in DRIVES)
        s,c = math.sin(self.pose[2]),math.cos(self.pose[2])
        local = (c*vx+s*vy, -s*vx+c*vy, wz)
        row = (*arms, *map(float,local), d.joint("lift").qpos[0])
        self.values = list(super().to_wire(row))
        for i in range(14):
            self.values[i] = round(round(self.values[i]*4096/(math.tau*1e6))*math.tau*1e6/4096)

    def lift_drive_readback(self):
        """Sample the simulated drive after per-axis latency, independently of writes."""
        return int(self.lift_torque), speed_word(self.data.actuator("lift").ctrl[0])

    def _actuate(self, goals, positions):
        d = self.data
        if positions:
            for i,name in self.arms.items():
                target = goals[i]/1e6
                if self.motor_dynamics is not None:
                    target += self.motor_dynamics.zero_rad[i]
                d.actuator(name).ctrl[0] = target
            for side,i in zip(SIDES,(6,13)):
                # One motor, symmetric rack. Tendon length is the mean half-gap.
                self.drive_jaw(side, goals[i]/40_000_000)
        if self.parity_drive is None:
            rates = [goals[i]/WHEEL_SCALE for i in range(14,17)]
            vx,vy,wz = self.base.body_twist(rates)
        else:
            vx,vy,wz = self.parity_drive.to_twist(tuple(goals[i] for i in range(14,17)))
            rates = self.base.wheel_rates((vx,vy,wz))
        for i,rate in enumerate(rates):
            d.actuator(f"wheel_{i}").ctrl[0] = rate
        s,c = math.sin(self.pose[2]),math.cos(self.pose[2])
        for name,val in zip(DRIVES,(c*vx-s*vy,s*vx+c*vy,wz)):
            d.actuator(name).ctrl[0] = val
        if self.parity_drive is None:
            d.actuator("lift").ctrl[0] = goals[17]*.001
        else:
            d.actuator("lift").ctrl[0] = linear_velocity(goals[17]) if self.lift_torque else 0.

    def dispatch(self, packets):
        # Only the register protocol guarantees a distinct drive-only
        # STOP frame before sending its captured arm hold.
        if self.motor_dynamics is not None and not getattr(self, "pinion", False):
            raise ValueError("delayed actuation requires STS register polling")
        goals = self.decode_goals(packets)
        # Keep the commanded brake separate from the actuator response and
        # from measured speed. Wheel/lift registers still sample actual motion.
        self.last_speeds = tuple(goals[i] for i in range(14,18))
        self.writes += 1
        m,d = self.model,self.data
        motor = self.motor_dynamics
        if motor is None:
            self._actuate(goals, 0 in goals)
        else:
            motor.submit(goals)
        capture = getattr(self, "capture_registers", None)
        for step_index in range(self.substeps):
            if motor is not None and (motor.step_ms() or step_index == 0):
                self._actuate(motor.applied, True)
            mj.mj_step(m,d)
            if capture is not None:
                capture(step_index+1)
            self.contacts.update(pairs(m,d))
        if not np.isfinite(d.qpos).all() or any(w.number for w in d.warning):
            raise RuntimeError("MuJoCo solver warning or nonfinite state")
        self._sense()


def pairs(model, data):
    return {tuple(sorted((model.geom(c.geom1).name, model.geom(c.geom2).name)))
            for c in data.contact if c.dist <= 0}


def start(profile, library, model, *, bench, plant_type=PhysicsPlant):
    def factory(p, g):
        return plant_type(p, g, model, bench=bench)
    lab = WholeBodyLab(profile, library, LAYOUT, plant_factory=factory)
    initial = lab.plant.to_si(lab.arm().measured)
    return lab, PolicyRuntime(initial)


def step(lab, policy, row):
    policy.submit("whole_body", [row], dt_ms=20, observed_ms=lab.now, start_ms=lab.now,
                  now_ms=lab.now, sequence=lab.now//20+1, valid_until_ms=lab.now+20)
    return lab.step_policy(policy)[1]


def ramp(t):
    return (1 - math.cos(math.pi*min(1.,max(0.,t))))/2


def lift_program(t, grip):
    row = list(BASIC)
    rise = ramp((t-1.2)/1.5)-ramp((t-3.8)/1.5)
    row[17] += .06*rise
    # Move the load laterally by turning the left shoulder while it is raised.
    row[0] = .16*ramp((t-2.75)/.90)
    if grip:
        row[6] -= (OPEN-CLOSE)*(ramp((t-.30)/.78)-ramp((t-5.40)/.78))
    row[17] += .050*ramp((t-6.30)/1.2)
    return row


def run_grasp(profile, library, model, *, grip=True):
    lab, policy = start(profile, library, model, bench=True)
    p = lab.plant
    trace = []
    stages = [(300,"ready"),(1200,"close"),(2700,"lift"),(3800,"hold"),
              (5400,"lower"),(6300,"open"),(7800,"retreat")]
    for k in range(386):
        t = k*20
        if k:
            step(lab,policy,lift_program(t/1000,grip))
        d = p.data
        mj.mj_forward(model,d)
        active = pairs(model,d)
        pads = [(f"left_pad_{j}", "payload") in active for j in ("a","b")]
        obj = d.body("block").xpos
        if not k:
            z0 = obj[2]
        gap = sum(d.joint("left_jaw_"+j).qpos[0] for j in ("a","b"))
        trace.append(dict(t_ms=t, phase=next(s for end,s in stages if t<end),
                          qpos=d.qpos.tolist(), contact=pads, width_m=float(gap),
                          rise_m=float(obj[2]-z0), block_m=obj.tolist(),
                          supported=("bench","payload") in active,
                          rack_mismatch_m=abs(float(d.joint("left_jaw_a").qpos[0]-
                                                    d.joint("left_jaw_b").qpos[0]))))
    lab.stop().checked()
    lab.advance(100)
    return trace, p.contacts, lab.read()
