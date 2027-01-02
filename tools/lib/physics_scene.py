"""Build the uncalibrated bimanual bench in metres. No ROS or device IO."""
from __future__ import annotations

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .mobile_visuals import add_mobile_visuals, save_obj

ROOT = Path(__file__).resolve().parents[2]
LAYOUT = ROOT / "config/home_assistant/s4_base.nominal.json"
MOUNTS = ROOT / "config/home_assistant/s2_coordinates.development.json"
FIXTURE = ROOT / "config/robot/physics_fixture.json"
PROFILE = ROOT / "config/robot/g474_orin.json"
SIDES = ("left", "right")
SLATE = ".115 .165 .22 1"
SNOW = ".83 .89 .94 1"
TEAL = ".07 .52 .55 1"
BLUE = ".18 .36 .73 1"


def vec(xs):
    return " ".join(f"{x:.12g}" for x in xs)


def quat(rotation):
    return vec(np.roll(Rotation.from_matrix(rotation).as_quat(), 1))


def camera(world, name, eye, aim, fovy):
    back = np.subtract(eye, aim)
    back /= np.linalg.norm(back)
    right = np.cross([0., 0., 1.], back)
    right /= np.linalg.norm(right)
    ET.SubElement(world, "camera", name=name, pos=vec(eye), fovy=str(fovy),
                  xyaxes=vec([*right, *np.cross(back, right)]))


def box(parent, name, center, half, *, color=None, mass=0, **extra):
    attrs = dict(name=name, type="box", pos=vec(center), size=vec(half), mass=str(mass))
    if color is None:
        attrs.update(rgba="0 0 0 0", group="3")
    else:
        attrs.update(rgba=color)
    return ET.SubElement(parent, "geom", **attrs, **extra)


def add_arm_visuals(asset, outdir, mounts):
    """Express the stock SO101 CAD visuals in the new X-forward zero frames."""
    bundle = json.loads((ROOT / "tools/diagnostics/s2_viewer/meshes.json").read_text())
    stock = ET.parse(ROOT / "config/home_assistant/official_sources/so101_new_calib.urdf")
    rotations = {"base_link": np.eye(3)}
    for name in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"):
        j = stock.find(f"joint[@name='{name}']")
        rot = Rotation.from_euler("xyz", np.fromstring(j.find("origin").get("rpy"), sep=" "))
        rotations[j.find("child").get("link")] = rotations[j.find("parent").get("link")] @ rot.as_matrix()
    seen = set()
    for index, item in enumerate(bundle["arm_visuals"]):
        link = item["link"]
        if link not in rotations or link not in mounts["left"]:
            continue
        filename = item["mesh"]
        mesh = Path(filename).stem
        if mesh not in seen:
            seen.add(mesh)
            obj = f"meshes/{mesh}.obj"
            save_obj(outdir / obj, bundle["meshes"][filename], "SO-101 (TheRobotStudio)")
            ET.SubElement(asset, "mesh", name=mesh, file=obj, inertia="shell")
        transform = rotations[link] @ np.array(item["origin"])[:3]
        for side, links in mounts.items():
            tint = TEAL if side == "left" else BLUE
            color = SLATE if mesh.startswith("sts") else tint if "holder" in mesh else SNOW
            ET.SubElement(links[link], "geom", name=f"{side}_detail_{index}", type="mesh",
                          mesh=mesh, pos=vec(transform[:, 3]), quat=quat(transform[:, :3]),
                          rgba=color, mass="0", group="2", contype="0", conaffinity="0")


def add_arm(scene, platform, side, mount, spec):
    actuators = scene.find("actuator")
    root = ET.SubElement(platform, "body", name=side+"_mount", pos=vec(mount[:3, 3]),
                         quat=quat(mount[:3, :3]), gravcomp="1")
    box(root, side+"_socket", [.032, 0, .031], [.033, .032, .03], mass=.147)
    bodies = [root]
    for i, row in enumerate(spec["arm"]):
        name = side+"_"+row["joint"]
        b = ET.SubElement(bodies[-1], "body", name=name+"_link",
                          pos=vec(row["offset_m"]), gravcomp="1")
        # Keep the new roll stop critically damped. A 2 ms time constant (two
        # solver ticks) restores the simulated joint inside one 20 ms cycle.
        stop_ref = ".002 1" if row["joint"] == "elbow_roll" else ".003 1"
        ET.SubElement(b, "joint", name=name, type="hinge", axis=vec(row["axis"]),
                      range=vec(row["range_rad"]), damping=".06", armature=".0012",
                      solreflimit=stop_ref)
        ET.SubElement(actuators, "position", name=name, joint=name, kp="65", kv="1.7",
                      ctrlrange=vec(row["range_rad"]), forcerange="-3.35 3.35")
        bodies.append(b)
        if i < 3:
            target = np.array(spec["arm"][i+1]["offset_m"])
            start = [0, 0, 0] if i == 0 else [0, .018, 0]
            if i == 1:
                target[1] += .018
            ET.SubElement(b, "geom", name=name+"_guard", type="capsule", size=".018",
                          fromto=vec([*start, *target]), mass=str(row["mass_kg"]),
                          rgba="0 0 0 0", group="3")
        else:
            center, half = [
                ([.025,0,0], [.025,.019,.019]),
                ([.029,.018,0], [.03,.019,.019]),
                ([.028,0,0], [.029,.033,.022]),
            ][i-3]
            box(b, name+"_housing", center, half, mass=row["mass_kg"],
                color=(TEAL if side=="left" else BLUE) if i == 3 else SLATE if i == 4 else SNOW)
    roll = bodies[-1]
    tool = spec["tool"]
    mount_x = tool["roll_to_mount_m"]
    ET.SubElement(roll, "site", name=side+"_tcp", size=".002", rgba="0 0 0 0",
                  pos=vec([mount_x + tool["mount_to_tcp_m"],0,0]))
    box(roll, side+"_rail", [.053,0,0], [.005,.049,.012], color=SLATE)
    tendon = ET.SubElement(scene.find("tendon"), "fixed", name=side+"_rack")
    # One drive on the mean travel, with an equal-travel rack constraint.
    for sign, suffix in ((1, "a"),(-1,"b")):
        name = side+"_jaw_"+suffix
        jaw = ET.SubElement(roll, "body", name=name+"_link", gravcomp="1")
        ET.SubElement(jaw, "joint", name=name, type="slide", axis=vec([0,sign,0]),
                      range=vec([0,tool["max_width_m"]/2]), damping="1.2")
        ET.SubElement(tendon, "joint", joint=name, coef=".5")
        box(jaw, name+"_carriage", [.065,sign*.010,0], [.008,.009,.011],
            color=TEAL if side == "left" else BLUE, mass=tool["jaw_mass_kg"]/2)
        center = mount_x+tool["mount_to_finger_start_m"]+tool["finger_length_m"]/2
        box(jaw, side+"_pad_"+suffix, [center,sign*.006,0], [tool["finger_length_m"]/2,.006,.009],
            color=".105 .195 .237 1", mass=tool["jaw_mass_kg"]/2,
            friction=vec([tool["friction"],.002,.0001]), condim="4", priority="1",
            solref=".004 1", solimp=".95 .99 .001")
    ET.SubElement(scene.find("equality"), "joint", joint1=side+"_jaw_a", joint2=side+"_jaw_b",
                  polycoef="0 1 0 0 0", solref=".003 1", solimp=".99 .999 .001")
    ET.SubElement(actuators,"position",name=side+"_gripper",tendon=side+"_rack",kp="5000",
                  kv="22", ctrlrange=vec([0,tool["max_width_m"]/2]),forcerange="-14.8 14.8")
    return dict(zip(("base_link","shoulder_link","upper_arm_link","lower_arm_link"), bodies[:4]))


def build_scene(folder: Path, profile, *, upgrade=None):
    folder.mkdir(parents=True, exist_ok=True)
    spec = json.loads(FIXTURE.read_text())
    if upgrade is not None:
        from .upgrade_calibration import load_calibration
        frames = load_calibration()
        if frames["hardware_crc32"] != profile.crc32:
            raise ValueError("calibration and motor map differ")
        # The compliant tool gets a separate, shaft-aligned fixed transform.
        spec["horn_offset_m"] = spec["tool"]["roll_to_mount_m"]
        spec["tool"]["roll_to_mount_m"] = 0.
    else:
        frames = json.loads(MOUNTS.read_text())
    layout = json.loads(LAYOUT.read_text())
    if spec["calibrated"] is not False or profile.motion_enabled or profile.calibrated:
        raise ValueError("offline uncalibrated fixture required")
    expected = [f"{s}_{j}" for s in SIDES for j in [r["joint"] for r in spec["arm"]]+["gripper"]]
    if expected != [a.name for a in profile.axes[:14]] or spec["tool"]["max_width_m"] != .05:
        raise ValueError("fixture and motor contract disagree")
    scene = ET.Element("mujoco", model="Mobile bimanual SI bench")
    ET.SubElement(scene, "compiler", angle="radian", autolimits="true", balanceinertia="true")
    ET.SubElement(scene,"option", timestep=".001", integrator="implicitfast", gravity="0 0 -9.81",
                  cone="elliptic", iterations="60", tolerance="1e-10", impratio="5")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", offwidth="1280", offheight="720")
    ET.SubElement(visual, "quality", shadowsize="1536", offsamples="2")
    ET.SubElement(visual, "headlight", ambient=".45 .45 .45", diffuse=".52 .52 .52",
                  specular=".18 .18 .18")
    asset = ET.SubElement(scene,"asset")
    world = ET.SubElement(scene,"worldbody")
    ET.SubElement(scene,"equality")
    ET.SubElement(scene,"tendon")
    actuators = ET.SubElement(scene,"actuator")
    ET.SubElement(world,"light", pos="1.4 .7 2.3",dir="-.45 -.3 -1",directional="true",
                  diffuse=".65 .65 .65",specular=".16 .16 .16")
    ET.SubElement(asset,"texture", type="skybox",builtin="gradient",width="256",height="256",
                  rgb1=".5 .62 .72",rgb2=".86 .91 .96")
    ET.SubElement(asset,"texture",name="tiles",type="2d",builtin="checker",width="256",
                  height="256",rgb1=".72 .78 .81",rgb2=".67 .74 .78")
    ET.SubElement(asset,"material",name="floor",texture="tiles",texrepeat="3 3",texuniform="true",
                  reflectance="0")
    ET.SubElement(world,"geom",name="floor",type="plane",size="0 0 .02",material="floor")
    base = ET.SubElement(world,"body",name="base")
    if upgrade is not None:
        # Mount the D415 optical frame on the stationary column. base_link
        # uses the wheel axle plane, while this body's local Z starts on the floor.
        pose = np.array(frames["camera"]["base_from_optical"])
        pose[2, 3] -= frames["ground_z_m"]
        ET.SubElement(base, "site", name=frames["camera"]["frame"], pos=vec(pose[:3, 3]),
                      quat=quat(pose[:3, :3]), size=".001", rgba="0 0 0 0")
    for name, typ, axis, gain, force in (
        ("base_x","slide","1 0 0",1100,120), ("base_y","slide","0 1 0",1100,120),
        ("base_heading","hinge","0 0 1",100,16)):
        ET.SubElement(base,"joint",name=name,type=typ,axis=axis)
        ET.SubElement(actuators,"velocity",name=name,joint=name,kv=str(gain),
                      forcerange=vec([-force,force]))
    box(base,"chassis",[.025,0,.089],[.175,.193,.061],mass=4)
    box(base,"mast",[-.034,0,.56],[.079,.047,.410],mass=1.098)
    wheels=[]
    for i,w in enumerate(layout["wheels"]):
        name = f"wheel_{i}"
        x,y,r,theta = (w[k] for k in ("x_m","y_m","radius_m","rolling_angle_rad"))
        b = ET.SubElement(base,"body",name=name+"_link",pos=vec([x,y,r]))
        wheels.append(b)
        ET.SubElement(b,"joint",name=name,type="hinge",axis=vec([-np.sin(theta),np.cos(theta),0]))
        ET.SubElement(b,"inertial",mass=".19482",pos="0 0 0",diaginertia=".00018 .00018 .00018")
        ET.SubElement(actuators,"velocity",name=name,joint=name,kv=".12",forcerange="-1 1")
    platform = ET.SubElement(base,"body",name="platform",gravcomp="1")
    ET.SubElement(platform,"joint",name="lift",type="slide",axis=vec(frames["lift"]["axis_base"]),
                  range="0 .6", damping="1.5")
    ET.SubElement(actuators,"velocity",name="lift",joint="lift",kv="900",forcerange="-80 80")
    box(platform,"crossbar",[.06,-.001,.23],[.036,.205,.024],mass=1.1335)
    add_mobile_visuals(asset,base,platform,wheels,root=ROOT,outdir=folder)
    mounts={}
    for side in SIDES:
        m = np.array(frames["arms"][side]["base_from_arm_at_lift_zero"])
        m[2,3] -= frames["ground_z_m"]
        mounts[side]=add_arm(scene,platform,side,m,spec)
    if upgrade is None:
        add_arm_visuals(asset,folder,mounts)
    else:
        upgrade.attach(scene,folder,spec)
    # Fixed bench coordinates. Do not spawn or attach the block from a measured TCP.
    box(world,"bench",[.555,.173,.635],[.133,.165,.020],color=".61 .43 .28 1")
    for x in (.46,.65):
        for y in (.04,.30):
            box(world,f"leg_{int(x*100)}_{int(y*100)}",[x,y,.3075],[.015,.015,.3075],color=SLATE)
    block = spec["block"]
    obj=ET.SubElement(world,"body",name="block",pos=".450 .158 .6852")
    ET.SubElement(obj,"freejoint",name="block_free")
    box(obj,"payload",[0,0,0],[block["width_m"]/2]*2+[block["height_m"]/2],
        color=".98 .40 .065 1",mass=block["mass_kg"],solref=".004 1")
    camera(world,"overview",[1.48,1.36,1.24],[.19,0,.51],42.5)
    camera(world,"detail",[.78,.33,.898],[.47,.180,.710],33)
    if upgrade is not None:
        obj.set("pos", vec(upgrade.block_xyz))
        world.find("camera[@name='detail']").set("fovy", "27")
    ET.indent(scene)
    ET.ElementTree(scene).write(folder/"scene.xml",encoding="utf-8",xml_declaration=True)
    return scene
