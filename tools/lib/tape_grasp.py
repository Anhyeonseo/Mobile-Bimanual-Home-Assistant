"""Free-body MuJoCo replay from the recorded pregrasp through lift and hold.

This isolates grasp physics. No weld, inferred grip, object teleport or forced
motion. Joint and rack commands are applied directly to the simulated servos.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj

from .fingertip_calibration import JOINTS, load_fingertips
from .physics_scene import vec
from .tape_motion import interpolate


def _scene(folder, z, mass, friction, *, source="scene.xml"):
    root = ET.parse(folder/source).getroot()
    root.find("compiler").set("meshdir", str(folder.resolve()))
    world = root.find("worldbody")
    floor = np.array([0., 0., -load_fingertips().profile["ground_z_m"]])
    for geom in list(world.findall("geom")):
        if geom.get("name","").startswith("leg_"):
            world.remove(geom)
    lo, hi = z["cabinet_bounds_m"]
    world.find("geom[@name='bench']").attrib.update(pos=vec((lo+hi)/2+floor), size=vec((hi-lo)/2))
    if "destination_m" in z:
        lo, hi = z["destination_m"]
        attributes = dict(world.find("geom[@name='bench']").attrib)
        attributes.update(name="destination", pos=vec((lo+hi)/2+floor), size=vec((hi-lo)/2),
                          rgba=".49 .39 .28 1")
        ET.SubElement(world, "geom", **attributes)
    for i, (xy, size) in enumerate(z.get("tape_patches", ())):
        # Matte visual only. Keep the original support and collision geometry.
        ET.SubElement(world, "geom", name=f"tape_{i}", type="box", group="2",
                      pos=vec(np.r_[xy, hi[2]+.000025]+floor),
                      size=vec(np.r_[np.asarray(size)/2, .000025]), rgba=".04 .04 .04 1",
                      contype="0", conaffinity="0", mass="0")
    box = world.find("body[@name='block']")
    if "object_center_m" not in z:
        world.remove(box)
        return mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    box.attrib.update(pos=vec(z["object_center_m"]+floor), euler=vec([0.,0.,float(z["object_yaw_rad"])]))
    box.find("geom").attrib.update(size=vec(z["object_size_m"]/2), mass=str(mass))
    for geom in root.iter("geom"):
        if "_fin_" in geom.get("name","") and geom.get("group") == "3":
            geom.set("friction", vec([friction,.02,.001]))
    model = mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    if model.joint("block_free").type[0] != mj.mjtJoint.mjJNT_FREE or model.opt.timestep != .001:
        raise ValueError("expected free object, 1 ms plant clock")
    return model


def _drive(m, z, start, hold_ms=0):
    d = mj.MjData(m)
    t = z["time_s"]
    # 0.5 s of stationary settling before replay begins. Commands sampled at 5 ms.
    times = np.arange(round(t[start]*1000)-500, round(t[-1]*1000)+hold_ms+1, 5)/1000
    q = interpolate(times, t[start:], z["q_rad"][start:].reshape(-1, 12))
    width = interpolate(times, t[start:], z["rack_width_m"][start:])
    names = [s+"_"+k for s in ("left","right") for k in JOINTS]
    motors = [m.actuator(n).id for n in names]
    jaws = [m.actuator(s+"_gripper").id for s in ("left","right")]
    d.joint("lift").qpos[0] = z["lift_m"][start]
    for k, v in zip(names, q[0], strict=True):
        d.joint(k).qpos[0] = v
    for i, s in enumerate(("left","right")):
        for k in "ab":
            d.joint(s+"_jaw_"+k).qpos[0] = width[0,i]/2
    mj.mj_forward(m,d)
    def advance():
        for j, timestamp in enumerate(times):
            d.ctrl[motors] = q[j]
            d.ctrl[jaws] = (width[j]/2+.0017)*m.actuator_gear[jaws,0]
            mj.mj_step(m,d,nstep=5)
            yield j, timestamp
    return d, times, advance()


def simulate_grasp(folder, name, mass=.012, friction=1.):
    with np.load(folder/(name+".npz"), allow_pickle=False) as archive:
        z = dict(archive)
    m = _scene(folder, z, mass, friction)
    close = float(z["close_start_s"])
    pts = z["target_xyz_m"][:, 0]
    t = z["time_s"]
    start = np.flatnonzero((np.linalg.norm(pts-pts[-1], axis=1)<.001) & (t<close))[0]
    d, times, steps = _drive(m, z, start)
    initial = d.body("block").xpos.copy()
    block = m.geom("payload").id
    table = m.geom("bench").id
    fingers = [{i for i in range(m.ngeom) if m.geom(i).name.startswith("left_"+a+"_fin_")}
               for a in "ab"]
    records, history = [], []
    for j, timestamp in steps:
        ids = d.contact.geom
        others = set(ids[ids[:,0]==block,1]) | set(ids[ids[:,1]==block,0])
        support = set(ids[ids[:,0]==table,1]) | set(ids[ids[:,1]==table,0])
        double = all(bool(side & others) for side in fingers)
        records.append([timestamp, *(d.body("block").xpos-initial), double, table in others,
                        bool((fingers[0]|fingers[1]) & support), d.joint("lift").qpos[0]])
        if j%5 == 0:
            history.append(d.qpos.copy())
    if not np.isfinite(records).all() or np.any(d.warning.number):
        raise RuntimeError("invalid free-body dynamics")
    rec = np.array(records)
    end = rec[rec[:,0]>=t[-1]-.5]
    held = (end[:,3]>.03) & (end[:,4]>0) & (end[:,5]==0)
    label = name+f"-{mass*1000:g}g-mu{friction:g}"
    np.savez_compressed(folder/(label+".npz"), time_s=times[::5], qpos=history, records=rec)
    return dict(name=name, mass_g=mass*1000, friction=friction, start_s=float(t[start]),
                retained=bool(held.all()), peak_rise_mm=float(rec[:,3].max()*1000),
                end_rise_mm=float(rec[-1,3]*1000), last_half_second_hold_fraction=float(held.mean()),
                double_contact_s=float(rec[:,4].sum()*.005), fin_table_contact=bool(rec[:,6].any()),
                max_lift_drift_mm=float(abs(rec[:,7]-z["lift_m"][start]).max()*1000))


def simulate_surface(folder, name, height_error_mm):
    """Last 3 s, then 0.5 s holding the endpoint. Change only the simulated surface."""
    with np.load(folder/(name+".npz"), allow_pickle=False) as archive:
        z = dict(archive)
    z["cabinet_bounds_m"][1, 2] += height_error_mm/1000
    m = _scene(folder, z, None, None)
    t = z["time_s"]
    d, _, steps = _drive(m, z, np.searchsorted(t, t[-1]-3), 500)
    table = m.geom("bench").id
    fins = {i for i in range(m.ngeom) if m.geom(i).name.startswith(("left_a_fin_", "left_b_fin_"))}
    load = np.empty(6)
    contacts, other = [], set()
    for _, stamp in steps:
        force = 0.
        for i, contact in enumerate(d.contact):
            if table not in contact.geom:
                continue
            touched = int(contact.geom.sum()-table)
            if touched in fins:
                mj.mj_contactForce(m,d,i,load)
                force += load[0]
            else:
                other.add(m.geom(touched).name)
        contacts.append((stamp, force))
    if not np.isfinite(contacts).all() or np.any(d.warning.number):
        raise RuntimeError("invalid cabinet replay")
    times, forces = np.asarray(contacts).T
    return dict(name=name, height_error_mm=height_error_mm, other_contacts=sorted(other),
                fin_touch=bool(np.any(forces>1e-6)), peak_normal_n=float(max(forces)),
                hold_contact_fraction=float(np.mean(forces[times>=t[-1]]>1e-6)))
