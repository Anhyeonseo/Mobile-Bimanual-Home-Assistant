"""Local, no-device tests of the SO-101 elbow roll + compliant ParaFlex assembly."""
from __future__ import annotations

import math
from copy import deepcopy
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from so101_arm_bridge.whole_body_sil import START
from .finray import Upgrade
from .physics_runtime import BASIC, OPEN, PhysicsPlant, pairs, ramp, start, step
from .physics_scene import LAYOUT, SIDES, build_scene
from .physics_urdf import export_urdf, verify_urdf
from .physics_validation import BENCH_ONLY, grasp_result, save
from .whole_body_validation import require


class CompliantPlant(PhysicsPlant):
    def drive_jaw(self,side,half_gap):
        # Virtual STS word -> requested unloaded half-gap -> source servo radians.
        # The physical rack and loaded finger surface can move independently.
        act=self.model.actuator(side+"_gripper")
        self.data.actuator(side+"_gripper").ctrl[0]=(half_gap+.0017)*act.gear[0]


def robot_description(scene,folder,model):
    """Export neutral rigid STL fingers for URDF; retain the full flexible MJCF."""
    robot=deepcopy(scene)
    asset=robot.find("asset")
    for mesh in list(asset.findall("mesh")):
        if mesh.get("name").startswith("paraflex_"):
            asset.remove(mesh)
    ET.SubElement(asset,"mesh",name="neutral_fin",scale=".001 .001 .001",
                  file="meshes/paraflex/simulation/assets/paraflex/soft_fin.stl",inertia="shell")
    robot.remove(robot.find("deformable"))
    eq=robot.find("equality")
    for constraint in list(eq):
        if constraint.tag!="joint":
            eq.remove(constraint)
    for side in SIDES:
        for k in "ab":
            name=f"{side}_{k}_jaw"
            root=robot.find(f".//body[@name='{name}']")
            for child in list(root):
                root.remove(child)
            ET.SubElement(root,"geom",type="mesh",mesh="neutral_fin",mass=".012",
                          rgba=".08 .56 .49 1")
    neutral=folder/"neutral.xml"
    ET.indent(robot)
    ET.ElementTree(robot).write(neutral,encoding="utf-8",xml_declaration=True)
    rigid=mj.MjModel.from_xml_path(str(neutral))
    path=folder/"robot.urdf"
    export_urdf(robot,path,rigid)
    error=verify_urdf(path,model)
    require(error<1e-8, "arm frames differ between URDF and MJCF")
    return error


def prepare_upgrade(profile,folder):
    scene=build_scene(folder,profile,upgrade=Upgrade())
    model=mj.MjModel.from_xml_path(str(folder/"scene.xml"))
    require(model.nskin==4 and model.neq==30 and model.nu==21 and
            model.joint("block_free").type[0]==mj.mjtJoint.mjJNT_FREE,"incomplete assembly")
    require(all(model.body(model.eq_obj1id[i]).name!="block"
                and model.body(model.eq_obj2id[i]).name!="block"
                for i in range(model.neq) if model.eq_type[i] in (mj.mjtEq.mjEQ_CONNECT,mj.mjtEq.mjEQ_WELD)),
            "object must be free")
    error=robot_description(scene,folder,model)
    nfin=sum("_fin_" in model.joint(i).name for i in range(model.njnt))
    require(nfin==116 and model.nq==146, "incomplete Fin Ray model")
    return model,dict(skins=model.nskin,passive_fin_dofs=nfin,coordinates=model.nq,
                      equality_constraints=model.neq, tcp_fk_error=error)


def tip_gap(d,side="left"):
    direction=d.site(side+"_tcp").xmat.reshape(3,3)[:,1]
    return float(np.dot(d.site(side+"_tip_a").xpos-d.site(side+"_tip_b").xpos,direction))


def contact_loads(model,data):
    """Total surface-normal contact load per fin, not motor-current estimates."""
    load=[0.,0.]
    supported=False
    buffer=np.zeros(6)
    for i,c in enumerate(data.contact):
        if c.dist>0:
            continue
        names=(model.geom(c.geom1).name,model.geom(c.geom2).name)
        if "payload" not in names:
            continue
        other=names[1] if names[0]=="payload" else names[0]
        if other=="bench":
            supported=True
        for j,letter in enumerate("ab"):
            if other.startswith(f"left_{letter}_fin_"):
                mj.mj_contactForce(model,data,i,buffer)
                load[j]+=float(buffer[0])
    return load,supported


def grasp_command(t,grip=True):
    """Smooth 1.5 s closure within the existing C tracking guard."""
    row=list(BASIC)
    row[0]=.205*ramp((t-3.65)/.9)
    row[17]=.20+.06*(ramp((t-2.1)/1.5)-ramp((t-4.7)/1.5))+.05*ramp((t-8.1)/1.2)
    if grip:
        row[6]=OPEN-(OPEN-.018)*(ramp((t-.30)/1.5)-ramp((t-6.30)/1.5))
    return row


def trial(profile,library,model,*,grip=True):
    lab,policy=start(profile,library,model,bench=True,plant_type=CompliantPlant)
    data=lab.plant.data
    phases=((300,"ready"),(2100,"close"),(3600,"lift"),(4700,"hold"),
            (6300,"lower"),(8100,"open"),(9700,"retreat"))
    z0=data.body("block").xpos[2]
    traces=[]
    for k in range(481):
        t=20*k
        cmd=grasp_command(t*.001,grip)
        if k:
            step(lab,policy,cmd)
        mj.mj_forward(model,data)
        load,supported=contact_loads(model,data)
        a,b=(float(data.joint("left_jaw_"+j).qpos[0]) for j in "ab")
        width=tip_gap(data)
        if not k:
            neutral_offset=width-a-b
        pos=data.body("block").xpos
        traces.append(dict(t_ms=t,phase=next(label for end,label in phases if t<end),
                           qpos=data.qpos.tolist(),contact=[v>.001 for v in load],force_n=load,
                           rack_m=a+b,command_m=cmd[6],width_m=width,
                           bending_delta_m=width-a-b-neutral_offset,
                           rise_m=float(pos[2]-z0),block_m=pos.tolist(),supported=supported,
                           rack_mismatch_m=abs(a-b)))
    lab.stop().checked()
    lab.advance(200)
    result=grasp_result(traces,shift_bounds=(.065,.09))
    hold=[r for r in traces if r["phase"]=="hold"]
    mean=lambda key: float(np.mean([r[key] for r in hold]))
    result.update(mean_rack_mm=1000*mean("rack_m"),mean_tip_gap_mm=1000*mean("width_m"),
                  mean_bending_delta_mm=1000*mean("bending_delta_m"),
                  mean_contact_per_fin_n=np.mean([r["force_n"] for r in hold],axis=0).tolist(),
                  bilateral_samples=sum(all(r["contact"]) for r in traces),
                  recovery_error_mm=abs(traces[-1]["bending_delta_m"])*1000,
                  stop_confirmed=lab.read().stop_confirmed,
                  contact_pairs=sorted(lab.plant.contacts))
    return result,traces


def wrist_trial(profile,library,model):
    lab,policy=start(profile,library,model,bench=False,plant_type=CompliantPlant)
    d=lab.plant.data
    rows=[]
    # All 18 action channels, including opposite shoulder rotations and low base speed.
    for k in range(401):
        t=k/50
        stage=min(3,k//100)
        u=(t-2*stage)/2
        f=math.sin(math.pi*u)**2
        cmd=list(START)
        if stage<3:
            cmd[3+stage]=(.46,.59,.82)[stage]*f
            cmd[10+stage]=-cmd[3+stage]
        else:
            cmd[:6]=[v*f for v in (.1,.17,.22,-.26,-.3,.48)]
            cmd[7:13]=[v*f for v in (-.1,.17,.22,-.26,.3,-.48)]
            cmd[6]=cmd[13]=.025+.007*f
            cmd[14:]=[.017*f,.012*f,.028*f,.2+.027*f]
        if k:
            step(lab,policy,cmd)
        mj.mj_forward(model,d)
        rows.append(dict(t_ms=k*20,qpos=d.qpos.tolist(),
                         phase=("elbow_roll","pitch","roll","combined")[stage],
                         angles_rad=[float(d.joint("left_"+s).qpos[0])
                                     for s in ("elbow_roll","wrist_pitch","wrist_roll")],
                         measured=lab.plant.to_si(lab.plant.values),width_m=tip_gap(d)))
    lab.stop().checked()
    lab.advance(200)
    motion=np.ptp(np.asarray([r["measured"] for r in rows]),axis=0)
    return dict(excited_channels=int(np.sum(motion>.001)),stop_confirmed=lab.read().stop_confirmed,
                wrist_peak_deg=np.rad2deg(np.max(np.abs([r["angles_rad"] for r in rows]),axis=0)).tolist(),
                contacts=sorted(lab.plant.contacts)),rows


def sweep(profile, model):
    """Only one arm joint moves at a time. A separate overlap must be detected."""
    d=CompliantPlant(profile,LAYOUT,model,bench=False).data
    for side in SIDES:
        name=side+"_elbow_roll"
        for rad in np.linspace(*model.joint(name).range,201):
            d.joint(name).qpos[0]=rad
            mj.mj_forward(model,d)
            unexpected=pairs(model,d)-BENCH_ONLY
            require(not unexpected,f"{name} interference at {rad}: {unexpected}")
        d.joint(name).qpos[0]=0
    d.joint("left_shoulder_pan").qpos[0]=-.35
    d.joint("right_shoulder_pan").qpos[0]=.35
    mj.mj_forward(model,d)
    overlap=sorted((a,b) for a,b in pairs(model,d)
                   if a.startswith("left_") and b.startswith("right_"))
    require(overlap, "missing inter-arm collision")
    return dict(poses_per_side=201,unexpected_contacts=0,deliberate_overlap=overlap)


def check_grasp(result, *, grip):
    require(result["stop_confirmed"],"stop not confirmed")
    require(result["max_jaw_mismatch_mm"]<.05,"racks out of sync")
    for pair in result["contact_pairs"]:
        if pair not in BENCH_ONLY:
            require("payload" in pair and pair[0].startswith(("left_a_fin_","left_b_fin_")),
                    f"unexpected contact {pair}")
    if grip:
        require(result["transfer"] and result["mean_bending_delta_mm"]>1.
                and result["recovery_error_mm"]<.3, f"compliant grasp failed {result}")
    else:
        require(set(result["contact_pairs"])==BENCH_ONLY and not result["transfer"]
                and result["peak_rise_mm"]<.5 and abs(result["shift_y_mm"])<.5,
                f"open control failed {result}")


def variants(profile, library, folder, nominal):
    """Change one material or contact condition at a time without editing the main model."""
    runs=[]
    for modulus,grams,mu in ((4.5,40,1.),(7.,40,1.),(10.,40,1.),
                             (7.,40,.1),(7.,40,.3),(7.,150,.1),(7.,150,.3),(7.,150,1.)):
        row=dict(effective_mpa=modulus,mass_g=grams,friction=mu)
        if (modulus,grams,mu)==(7.,40,1.):
            runs.append({**row,**nominal})
            continue
        model=mj.MjModel.from_xml_path(str(folder/"scene.xml"))
        fins=np.array(["_fin_" in model.joint(i).name for i in range(model.njnt)])
        model.jnt_stiffness[fins]*=modulus/7.
        model.dof_damping[model.jnt_dofadr[fins]]*=modulus/7.
        if grams!=40:
            block=model.body("block")
            block.inertia[:]*=(grams/1000)/block.mass[0]
            block.mass[0]=grams/1000
            mj.mj_setConst(model,mj.MjData(model))
        for i in range(model.ngeom):
            g=model.geom(i)
            if "_fin_" in g.name and g.group[0]==3:
                g.friction[0]=mu
        result,trace=trial(profile,library,model)
        # Slips and missed transfers are recorded, not excluded from the report.
        require(result["stop_confirmed"], f"unconfirmed stop in {row}")
        require(all(pair in BENCH_ONLY or ("payload" in pair and pair[0].startswith("left_")
                    and "_fin_" in pair[0]) for pair in result["contact_pairs"]),
                f"unexpected collision in {row}")
        runs.append({**row,**result})
        if grams==40 and mu in (.1,.3):
            save(folder/f"compare_{grams}g_mu{mu}.json",trace)
    return runs
