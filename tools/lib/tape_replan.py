"""Task-space alternative. Preserve the final approach, replace the folded start."""
from __future__ import annotations

import mujoco as mj
import numpy as np

from .tape_motion import Chain, fit_path, interpolate, targets


def lowest_vertex(sim, width, rotation):
    """One physical tape probe: the lowest undeformed fin vertex in the goal orientation."""
    mj.mj_resetData(sim.model, sim.data)
    sim.set_pose(np.zeros((2, 6)), .6, width)
    d, m = sim.data, sim.model
    center = d.site_xpos[sim.sites[0]].mean(axis=0)
    axes = d.site_xmat[sim.tcp[0]].reshape(3, 3)
    local = []
    for i in range(m.ngeom):
        if not m.geom(i).name.startswith(("left_a_fin_", "left_b_fin_")):
            continue
        mesh = m.geom_dataid[i]
        start = m.mesh_vertadr[mesh]
        v = m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
        world = v @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
        local.append((world-center) @ axes)
    vertices = np.concatenate(local)
    return vertices[np.argmin(vertices @ rotation[2])]


def replan(row, sim):
    """All trials use one new ready pose and the shared 600 mm lift.

    The old right hand was idle. Park it rather than track its old folded XYZ.
    The approach to the task is a new smooth joint-space segment. Compare only
    the active part against the corresponding old Cartesian request.
    """
    out = targets(row)
    t = out["time_s"]
    h = .60
    pos = out["target_xyz_m"][:, 0]
    rot = out["target_rotation"][:, 0]
    grasp = row["task"] == "grasp"
    if grasp:
        # First arrival above the object on the descent. The original return
        # to this point is recorded independently at the end of the command.
        k = np.flatnonzero((np.linalg.norm(pos-pos[-1], axis=1)<.001) & (t<row["close_start_s"]))
        if not len(k):
            raise ValueError("no archived pregrasp")
        begin = k[0]
    else:
        # Preserve the final 50 mm neighbourhood using the same physical point
        # for the entire approach. This avoids driving a corner through the top.
        far = np.flatnonzero(np.linalg.norm(pos-pos[-1], axis=1)>.05)
        begin = int(far[-1]+1)
        offset = lowest_vertex(sim, out["rack_width_m"][-1], rot[-1])
        out["probe_offset_m"] = offset
        pos -= rot @ offset
    out["task_start_s"] = float(t[begin])
    knots = np.arange(t[begin], t[-1], .20)
    indices = np.unique(np.searchsorted(t, np.minimum(np.r_[knots,t[-1]], t[-1])))
    chain = Chain(sim.cal, "left")
    # Swapping identical fins changes signed roll by pi, never mid-stroke.
    options = []
    for sign in ([1, -1] if grasp else [1]):
        for start in ([0., .7, .5, 0., -.9, 0.], [0., .35, -.35, 0., -.3, 0.]):
            q, cost, ok = fit_path(chain, pos[indices], rot[indices]*[1,sign,sign],
                                   np.tile(start, (len(indices), 1)), h, t[indices])
            options.append((cost, q, ok, sign))
    _, solution, ok, sign = min(options, key=lambda item:item[0])
    rot *= [1, sign, sign]
    out["swapped"] = sign == -1
    out["optimizer_converged"] = np.array([ok, True])
    start = np.array([.20, -.89, -.77, 0., -.12, 0.])
    parked = start * [-1, 1, 1, 1, 1, 1]
    q = interpolate(t, t[indices], solution)
    u = (t[:begin]/t[begin])[:, None]
    q[:begin] = start + (solution[0]-start) * (10*u**3-15*u**4+6*u**5)
    out["q_rad"] = np.stack([q, np.broadcast_to(parked, q.shape)], axis=1)
    out["lift_m"] = np.full_like(t, h)
    return out
