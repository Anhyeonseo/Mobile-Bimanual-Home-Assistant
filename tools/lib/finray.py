"""Local adaptation of ParaFlex's STL-derived Fin Ray model, revision 1f6a936.

Keep the manufacturer's XML as input data only. No external script execution.
The gripper world is re-rooted beneath the stock SO-101 wrist roll horn on each arm.
"""
from __future__ import annotations

from copy import deepcopy
import xml.etree.ElementTree as ET

import numpy as np

from .physics_scene import SIDES, vec, camera, add_arm_visuals, quat
from .elbow_assets import add_elbow_visuals
from . import paraflex_assets

JAW_FRAME = (.029725, -.0229303, -.035191)
MATERIAL = "finray_tpu"


def namespaced(node, side, suffix):
    copy = deepcopy(node)
    prefix = "paraflex_left_" if suffix=="a" else "paraflex_right_"
    for entry in copy.iter():
        for key in ("body","body1","body2","name"):
            if entry.get(key,"").startswith(prefix):
                entry.set(key, entry.get(key).replace(prefix, f"{side}_{suffix}_",1))
        if entry.get("material") == "paraflex_tpu":
            entry.set("material", MATERIAL)
    return copy


def add_fins(scene, folder, modulus, friction):
    if not (0 < modulus <= 30 and 0 < friction <= 3):
        raise ValueError("invalid effective stiffness or friction")
    src = ET.fromstring(paraflex_assets._read("simulation/paraflex_gripper_test.xml"))
    asset=scene.find("asset")
    ET.SubElement(asset,"material",name=MATERIAL,rgba=".08 .56 .49 1",specular=".2")
    for mesh in src.findall("asset/mesh"):
        if mesh.get("name").startswith("paraflex_fin_"):
            asset.append(deepcopy(mesh))
        elif mesh.get("name")=="paraflex_soft_fin_root":
            f="meshes/paraflex/simulation/assets/paraflex/soft_fin_root.stl"
            new=deepcopy(mesh)
            new.set("file",f)
            asset.append(new)
    deform=ET.SubElement(scene,"deformable")
    scale=modulus/7
    for side in SIDES:
        for suffix,hand,sgn in (("a","left",1),("b","right",-1)):
            jaw=scene.find(f".//body[@name='{side}_jaw_{suffix}_link']")
            old=src.find(f"worldbody/body/body[@name='paraflex_{hand}_jaw']")
            root=ET.SubElement(jaw,"body",name=f"{side}_{suffix}_jaw",
                               pos=vec(np.array(JAW_FRAME)*[1,sgn,sgn]),
                               quat="1 0 0 0" if sgn==1 else "0 1 0 0",gravcomp="1")
            for part in old:
                if part.tag=="body" or (part.tag=="geom" and "fin_" in part.get("mesh","")):
                    root.append(namespaced(part,side,suffix))
            for geom in root.iter("geom"):
                if geom.get("group")=="3":
                    # Use the specified TPU coefficient against the payload.
                    # The MJCF default max rule would silently hide low-friction trials.
                    geom.set("friction",vec([friction,.02,.001]))
                    geom.set("priority","1")
                    geom.set("rgba","0 0 0 0")
            for j in root.iter("joint"):
                for key in ("stiffness","damping"):
                    j.set(key,str(float(j.get(key))*scale))
            for eq in src.find("equality"):
                if eq.get("name","").startswith(f"paraflex_{hand}_fin_"):
                    scene.find("equality").append(namespaced(eq,side,suffix))
            skin=src.find(f"deformable/skin[@name='paraflex_{hand}_fin_skin']")
            deform.append(namespaced(skin,side,suffix))
            # Track the actual inner tip vertex, not the jaw encoder.
            tip=root.find(f".//body[@name='{side}_{suffix}_fin_tip']")
            vertices=np.fromstring(asset.find("mesh[@name='paraflex_fin_tip']").get("vertex"),
                                   sep=" ").reshape((-1,3))
            x=vertices[:,0].max()
            y=vertices[vertices[:,0]==x,1].min()
            ET.SubElement(tip,"site",name=f"{side}_tip_{suffix}",size=".0004",
                          rgba="0 0 0 0",pos=vec([x,y,0]))
            # Reflect the official armature, damping and friction onto the racks.
            slide=jaw.find("joint")
            for key,value in old.find("joint").attrib.items():
                if key not in ("name","axis"):
                    slide.set(key,value)
        # The command signal is an unloaded gap (0..50 mm). Servo zero is
        # 1.7 mm further in per jaw, a separate, unloaded preload reference.
        drives=scene.find("actuator")
        previous=drives.find(f"position[@name='{side}_gripper']")
        drives.remove(previous)
        tendon=scene.find("tendon")
        tendon.remove(tendon.find(f"fixed[@name='{side}_rack']"))
        drive=deepcopy(src.find("actuator/general[@name='gripper']"))
        drive.attrib.pop("input",None)  # Not a MuJoCo 3.3 field.
        drive.set("name",side+"_gripper")
        drive.set("joint",side+"_jaw_a")
        drives.append(drive)
    scene.find("option").set("impratio","10")
    # Balance only the known fin weight at the gross lift axis. Passive fin
    # links still sag and bend under gravity. The payload remains uncompensated.
    mass=sum(float(g.get("mass",0)) for b in scene.iter("body")
             if "_fin_" in b.get("name","") for g in b.findall("geom"))
    lift=scene.find("actuator/velocity[@name='lift']")
    z=float(scene.find(".//joint[@name='lift']").get("axis").split()[2])
    kv=float(lift.attrib.pop("kv"))
    lift.tag="general"
    lift.attrib.update(biastype="affine", gainprm=str(kv), biasprm=vec([9.81*z*mass,0,-kv]))


class Upgrade:
    # Constant world coordinates, independent of q or feedback.
    block_xyz=(.447,.158,.6852)

    def __init__(self, modulus=7., friction=1., *, flexible=True):
        self.modulus=modulus
        self.friction=friction
        self.flexible=flexible

    def attach(self, scene, folder, spec):
        asset=scene.find("asset")
        world=scene.find("worldbody")
        camera(world,"wrist_overview",[1.05,1.29,1.27],[-.22,0,.51],43)
        camera(world,"wrist_detail",[.16,.71,.965],[-.076,.154,.71],32)
        mounts={}
        for side in SIDES:
            root=scene.find(f".//body[@name='{side}_mount']")
            mounts[side]=[root]+[root.find(f".//body[@name='{side}_{r['joint']}_link']")
                                  for r in spec["arm"]]
            roll=mounts[side][-1]
            # Align the tool with the measured horn normal. Choose a lateral
            # opening direction at software zero, pending physical indexing.
            x=np.array(spec["arm"][-1]["axis"],dtype=float)
            x/=np.linalg.norm(x)
            z=np.cross(x,[0.,1.,0.])
            z/=np.linalg.norm(z)
            pos=x*spec["horn_offset_m"]
            rotation=quat(np.column_stack((x,np.cross(z,x),z)))
            tool=ET.Element("body",name=side+"_horn",pos=vec(pos),quat=rotation,gravcomp="1")
            for child in list(roll):
                if child.tag!="joint":
                    roll.remove(child)
                    tool.append(child)
            roll.append(tool)
            jaws=[tool.find(f"body[@name='{side}_jaw_{suffix}_link']") for suffix in ("a","b")]
            paraflex_assets.add_visuals(asset,tool,jaws,side,folder,0.)
            if self.flexible:
                for j,suffix in zip(jaws,"ab"):
                    j.remove(j.find(f"geom[@name='{side}_pad_{suffix}']"))
        stock = {side: {"base_link": b[0], "shoulder_link": b[1], "wrist_link": b[5]}
                 for side, b in mounts.items()}
        modified = {side: {"upper_arm_link": b[2], "lower_arm_link": b[3], "elbow_roll_link": b[4]}
                    for side, b in mounts.items()}
        for b in mounts.values():
            for body in b[4:6]:
                body.find("geom").attrib.update(group="3",rgba="0 0 0 0")
        add_arm_visuals(asset,folder,stock)
        add_elbow_visuals(asset,folder,modified)
        if self.flexible:
            add_fins(scene,folder,self.modulus,self.friction)
