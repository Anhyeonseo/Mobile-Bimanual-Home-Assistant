"""Validate the register transport inside the compliant BOM simulation."""
from __future__ import annotations

import math

import mujoco as mj

from so101_arm_bridge.grasp_observer import GraspObserver
from so101_arm_bridge.policy_runtime import PolicyRuntime
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from .feedback_bus import ENTRY, RegisterBus, registers
from .grasp_replay import COUNTS_PER_NM
from .physics_runtime import step
from so101_arm_bridge.parity_lift import position_word, speed_word
from .physics_scene import LAYOUT
from .upgrade_trials import CompliantPlant, contact_loads, grasp_command
from .whole_body_validation import require


class PhysicsBus(RegisterBus):
    """Sample arm motors on the 1 ms integrator tick inside their 1 ms slot.

    The drive axes use the original end-of-tick wheel/lift fixture. Currents
    are illustrative, with the same conversion as the previous observer bench.
    """

    def prepare(self, plan, plant):
        self.sampled = {}
        self.by_slot = {}
        for bus,slot,_,request in ENTRY.iter_unpack(plan[4:]):
            i = plant.index[bus,request[2]]
            if i<14:
                self.by_slot.setdefault(slot+1,[]).append(i)

        def capture(substep):
            for i in self.by_slot.get(substep,()):
                self.sampled[i] = self.arm(plant,i)
        plant.capture_registers = capture

    @staticmethod
    def arm(plant,i):
        side = "left" if i<7 else "right"
        if i in (6,13):
            name = side+"_gripper"
            gear = plant.model.actuator(name).gear[0]
            rack = plant.data.joint(side+"_jaw_a")
            angle = (rack.qpos[0]+.0017)*gear
            velocity = rack.qvel[0]*gear
        else:
            name = plant.arms[i]
            arm = plant.data.joint(name)
            angle,velocity = plant.logical_angle(i, arm.qpos[0]),arm.qvel[0]
        pos = 2048+round(angle*4096/math.tau)
        speed = round(velocity*4096/math.tau)
        current = round(plant.data.actuator(name).force[0]*COUNTS_PER_NM)
        return registers(pos,speed,max(-1000,min(1000,current*2)),current)

    def raw(self,plant,i,now):
        if i==17 and plant.parity_drive is not None:
            # Read independent physical displacement and velocity. The model
            # has no calibrated motor current for the lift. EffortBus can
            # perturb the neutral sample and fault injection can override it.
            lift = plant.data.joint("lift")
            return registers(position_word(lift.qpos[0]*1e6),speed_word(lift.qvel[0]),0,0)
        if i>=14:
            return super().raw(plant,i,now)
        # Before arming no writes occur, so no integration is needed.
        if i in self.sampled:
            return self.sampled[i]
        return self.arm(plant,i)


def trial(profile, library, scene, drop, events):
    model = mj.MjModel.from_xml_path(str(scene))
    lab = WholeBodyLab(profile,library,LAYOUT,motor_bus=PhysicsBus(),events=events,
                       plant_factory=lambda p,g: CompliantPlant(p,g,model,bench=True))
    policy = PolicyRuntime(lab.plant.to_si(lab.arm().measured))
    observer = GraspObserver()
    start = lab.now
    data = lab.plant.data
    initial = data.body("block").xpos[2]
    peak,loss = 0.,None
    rows = []
    for k in range(1,236):
        if drop and k==153:
            for i in range(model.ngeom):
                if "_fin_" in model.geom(i).name and model.geom(i).group[0]==3:
                    model.geom_friction[i,0]=.045
        step(lab,policy,grasp_command(k*.02))
        snap = lab.last_snapshot
        frame = snap.grasp()
        observer.update(frame)
        # Label after inference. The physical block is never an input.
        height = (data.body("block").xpos[2]-initial)*1000
        peak = max(height,peak)
        loads,on_table = contact_loads(model,data)
        if peak>20 and (max(loads)<=.001 or on_table) and loss is None:
            loss = lab.now-start
        rows.append([lab.now-start,frame.t_ms-start,*frame.position,*frame.current,
                     observer.state,round(height,4),round(min(loads),5)])
    require(peak>30 and (loss is not None)==drop, "unexpected physical pickup or loss")
    require(observer.state==("alert" if drop else "held"),"motor-only inference failed")
    if not drop:
        require(height>45 and min(loads)>.001,"unloaded gripper")
    require(not lab.stop().checked().stop_confirmed,"premature stop")
    stopped = []
    diagnostics = []
    for tick in range(50):
        lab.advance(20)
        feedback = lab.fresh_snapshot()
        state = feedback.status
        if tick in (9,14,24,49):
            diagnostics.append(dict(after_stop_ms=20*(tick+1),confirmed=state.stop_confirmed,
                                    nonzero_speed={axis.name:a.speed for axis,a in zip(profile.axes,feedback.axes)
                                                   if a.speed or a.moving},
                                    measured=state.measured))
        require(state.queued==0 and not any(lab.plant.last_speeds),"nonzero drive at stop")
        stopped.append(state.stop_confirmed)
    return dict(dropped=drop,peak_mm=round(peak,3),first_loss_ms=loss,final=observer.state,
                first_alert_received_ms=next((r[0] for r in rows if r[10]=="alert"),None),
                stop_200ms=stopped[9],confirmed_200_to_1000ms=all(stopped[9:]),stop_checks=diagnostics,
                first_confirmed_ms=(stopped.index(True)+1)*20 if any(stopped) else None,
                read_requests=lab.motor_bus.reads,trace=rows)
