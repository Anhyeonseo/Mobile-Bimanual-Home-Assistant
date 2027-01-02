"""Offline signed clearances for sampled fingertip poses in base_link.

The dynamics scene has masked contacts and some shapes are only visual. Use a
private distance model built from its CAD parts, individual compliant fin
segments and wheel meshes. The base and moving lift are split into horizontal
slabs before convexification to avoid filling the whole space above the chassis.
Distances are between *convex envelopes* of these parts. A negative value is a
potential interference, not proof of physical contact. Wiring, fasteners absent
from the scene, flex between samples and swept volumes are not modelled.

Only same/adjacent arm links, intended internal gripper contacts, and the
socket bolted to the carriage are excluded. The supplied cabinet replaces the
demo bench, legs and payload. Neither query mutates the source model or data.
"""
from __future__ import annotations

from itertools import chain, combinations, product

import mujoco as mj
import numpy as np

from .upgrade_calibration import load_calibration

_GEOM = mj.mjtGeom
_LINKS = ("mount", "shoulder_pan_link", "shoulder_lift_link", "elbow_link",
          "elbow_roll_link", "wrist_pitch_link", "horn")
_SIDES = ("left", "right")


def _vector(value, shape):
    v = np.asarray(value)
    if v.shape != shape or v.dtype.kind not in "iuf" or not np.isfinite(v).all():
        raise ValueError(f"expected finite geometry with shape {shape}")
    return v.astype(float)


def _matrix(quat):
    out = np.empty(9)
    mj.mju_quat2Mat(out, quat)
    return out.reshape(3, 3)


def _array(model, mesh, part):
    start = getattr(model, "mesh_"+part+"adr")[mesh.id]
    count = getattr(model, "mesh_"+part+"num")[mesh.id]
    return getattr(model, "mesh_"+part)[start:start+count]


def _slabs(model, index, cuts):
    """Clip crossing edges too, so no long triangle disappears at a cut."""
    mesh = model.mesh(model.geom_dataid[index])
    vertices = _array(model, mesh, "vert").astype(float)
    z = vertices @ _matrix(model.geom_quat[index])[2] + model.geom_pos[index, 2]
    edges = _array(model, mesh, "face").reshape(-1, 3)
    a, b = edges.ravel(), np.roll(edges, -1, axis=1).ravel()
    bottom = vertices[:0]
    lo = -np.inf
    for hi in (*cuts, np.inf):
        crossing = (np.minimum(z[a], z[b]) < hi) & (np.maximum(z[a], z[b]) > hi)
        i, j = a[crossing], b[crossing]
        t = (hi-z[i])/(z[j]-z[i])
        top = vertices[i] + t[:, None]*(vertices[j]-vertices[i])
        yield np.vstack((bottom, vertices[(z >= lo) & (z <= hi)], top))
        bottom, lo = top, hi


class CollisionChecker:
    """Single-writer queries after mj_forward. Units are metres throughout."""

    def __init__(self, model):
        self._source = model
        self._base = model.body("base").id
        self._ground = load_calibration()["ground_z_m"]
        spec = mj.MjSpec()
        self._names = []
        sources, mobile, lift = [], [], []
        arms = {s: [] for s in _SIDES}
        link, fingers, tips = {}, {}, {}
        meshes = set()

        def add(i, name, key=None, vertices=None):
            k = len(sources)
            sources.append(i)
            self._names.append(name)
            if model.geom_type[i] == _GEOM.mjGEOM_CAPSULE:
                spec.worldbody.add_geom(type=_GEOM.mjGEOM_CAPSULE, size=model.geom_size[i])
            else:
                mesh = model.mesh(model.geom_dataid[i])
                key = key or mesh.name
                if key not in meshes:
                    verts = _array(model, mesh, "vert") if vertices is None else vertices
                    spec.add_mesh(name=key, uservert=verts.ravel(),
                                  inertia=mj.mjtMeshInertia.mjMESH_INERTIA_SHELL)
                    meshes.add(key)
                spec.worldbody.add_geom(type=_GEOM.mjGEOM_MESH, meshname=key)
            return k

        for i in range(model.ngeom):
            name = model.geom(i).name
            body = model.body(model.geom_bodyid[i]).name
            if name in ("mini_base_visual", "mini_lift_visual"):
                carriage = name == "mini_lift_visual"
                cuts = (.145, .19, .218) if carriage else (.16, .26, .46, .69, .92, 1.)
                for n, vertices in enumerate(_slabs(model, i, cuts)):
                    part = f"{name}_{n}"
                    (lift if carriage else mobile).append(add(i, part, part, vertices))
            elif name.startswith("mini_wheel_"):
                mobile.append(add(i, name))
            elif body.startswith(("left_", "right_")):
                side, part = body.split("_", 1)
                fin = name.startswith((side+"_a_fin_", side+"_b_fin_"))
                rib = "_fin_rib" in part
                if not (fin or rib or (name and model.geom_type[i] == _GEOM.mjGEOM_MESH)):
                    continue
                k = add(i, name or body)
                arms[side].append(k)
                if fin or rib:
                    fingers[k] = (name or body).split("_fin_")[0]
                    if name.endswith("_fin_tip"):
                        tips[k] = side
                # All sliders, holders and fins are one tool for self checks.
                link[k] = _LINKS.index(part) if part in _LINKS else len(_LINKS)

        if (len(lift) != 4 or len(mobile) != 10 or len(tips) != 4 or
                any(not set(range(8)) <= {link[k] for k in arm} for arm in arms.values())):
            raise ValueError("expected two complete elbow-roll / compliant ParaFlex assemblies")
        self._ids = np.array(sources)
        self._box, self._floor = len(sources), len(sources)+1
        self._names.extend(("box", "floor"))
        spec.worldbody.add_geom(type=_GEOM.mjGEOM_BOX, size=[.1, .1, .1])
        spec.worldbody.add_geom(type=_GEOM.mjGEOM_PLANE, size=[0., 0., .01])
        self._model = spec.compile()
        self._model.opt.ccd_tolerance = 1e-9
        self._model.opt.ccd_iterations = 100
        self._data = mj.MjData(self._model)
        # Compiling convex CAD pieces recentres each mesh in its inertial frame.
        self._offset = self._model.geom_pos[:-2]
        self._rotation = np.array([_matrix(q) for q in self._model.geom_quat[:-2]])
        self._pos = self._data.geom_xpos
        self._rot = self._data.geom_xmat.reshape(-1, 3, 3)
        self._pos[self._floor] = [0., 0., self._ground]
        self._rot[self._floor] = np.eye(3)
        self._segment = np.empty(6)
        self._shifts = np.random.default_rng(1001).uniform(-1., 1., (24, 3))

        both = arms["left"] + arms["right"]
        robot = both + mobile + lift
        self._groups = {
            "cabinet": [(i, self._box) for i in robot if i not in tips],
            **{s+"_tip": [(i, self._box) for i in tips if tips[i] == s] for s in _SIDES},
            "self": [(i, j) for arm in arms.values() for i, j in combinations(arm, 2)
                     if abs(link[i]-link[j]) > 1],
            "opposite": list(product(arms["left"], arms["right"])),
            "mobile": [(i, j) for i in both for j in mobile + lift if link[i] or j not in lift],
            "floor": [(i, self._floor) for i in both],
        }
        self._object = {key: [(i, self._box) for i in robot if fingers.get(i, "other") == key]
                        for key in ("left_a", "left_b", "other")}
        self._groups = self._prepare(self._groups)
        self._object = self._prepare(self._object)

    def _prepare(self, groups):
        # Keep the MuJoCo narrow phase in geom-type order. In particular the
        # box/mesh dispatcher can return box-first witnesses for either input.
        types = self._model.geom_type
        prepared = {}
        for name, pairs in groups.items():
            i, j = np.array(pairs, dtype=int).T
            prepared[name] = i, j, [(b, a, True) if types[a] > types[b] else (a, b, False)
                                    for a, b in pairs]
        return prepared

    def _place(self, data, center, half, rotation):
        if data.model is not self._source or not np.isfinite(data.qpos).all():
            raise ValueError("expected a finite state of this MuJoCo model")
        base = data.xmat[self._base].reshape(3, 3)
        src = data.geom_xmat[self._ids].reshape(-1, 3, 3)
        r = base.T @ src
        self._rot[:-2] = r @ self._rotation
        self._pos[:-2] = ((data.geom_xpos[self._ids] - data.xpos[self._base]) @ base
                          + np.einsum("ijk,ik->ij", r, self._offset))
        self._pos[:-2, 2] += self._ground
        self._pos[self._box] = center
        self._rot[self._box] = rotation
        if (not np.isfinite(self._pos).all() or not np.isfinite(self._rot).all()
                or not np.isclose(base[0] @ base[0], 1.)):
            raise ValueError("invalid geometry transforms, run mj_forward first")
        m = self._model
        m.geom_size[self._box] = half
        m.geom_rbound[self._box] = np.linalg.norm(half)
        m.geom_aabb[self._box, 3:] = half
        center = self._pos + np.einsum("ijk,ik->ij", self._rot, m.geom_aabb[:, :3])
        radius = np.einsum("ijk,ik->ij", abs(self._rot), m.geom_aabb[:, 3:])
        return center, radius

    def _box_face(self, box, mesh):
        """Exact signed face-to-support distance when its projection is valid.

        A separated extremal vertex whose projection is on the face realizes
        the separating-plane lower bound. For overlap, require a ball of the
        proposed penetration radius around the vertex to fit inside the box.
        No shorter translation can remove that vertex, and displacement along
        the face normal by this radius separates the *whole* convex piece.
        """
        model = self._model
        vertices = _array(model, model.mesh(model.geom_dataid[mesh]), "vert")
        frame, origin, half = self._rot[box], self._pos[box], model.geom_size[box]
        local = vertices @ (self._rot[mesh].T @ frame) + (self._pos[mesh]-origin) @ frame
        gaps = np.concatenate((local.min(0)-half, -local.max(0)-half))
        face = int(np.argmax(gaps))
        axis = face % 3
        sign = 1 if face < 3 else -1
        gap = float(gaps[face])
        vertex = local[np.argmin(sign*local[:, axis])]
        projection = vertex.copy()
        projection[axis] = sign*half[axis]
        if (np.any(abs(projection) > half+1e-10)
                or (gap < 0 and np.any(half-abs(vertex) < -gap-1e-10))):
            return None
        self._segment[:3] = origin + frame @ projection
        self._segment[3:] = origin + frame @ vertex
        return gap

    def _distance(self, a, b, bound):
        dist = mj.mj_geomDistance(self._model, self._data, a, b, 1e6, self._segment)
        if dist != 0. and (bound <= 0. or dist >= bound-1e-7):
            return dist
        # With nearly parallel support faces, MuJoCo 3.3 native GJK can
        # occasionally return 0 with disjoint witnesses, even when the AABBs
        # are separated. Changing the common origin leaves geometry invariant.
        if a == self._box and self._model.geom_type[b] == _GEOM.mjGEOM_MESH:
            exact = self._box_face(a, b)
            if exact is not None:
                return exact
        first, second = self._pos[a].copy(), self._pos[b].copy()
        try:
            contact = None
            origins = (-first, -second, -(first+second)/2)
            for shift in chain(origins, self._shifts):
                self._pos[a], self._pos[b] = first+shift, second+shift
                dist = mj.mj_geomDistance(self._model, self._data, a, b, 1e6, self._segment)
                if dist != 0. and (bound <= 0. or dist >= bound-1e-7):
                    self._segment.reshape(2, 3)[:] -= shift
                    return dist
                if (dist == 0. and bound <= 1e-7
                        and np.linalg.norm(self._segment[:3]-self._segment[3:]) <= 1e-7):
                    contact = self._segment.reshape(2, 3) - shift
            if contact is not None:
                self._segment[:] = contact.ravel()
                return 0.
        finally:
            self._pos[a], self._pos[b] = first, second
        raise ValueError(f"inconsistent collision witnesses for {self._names[a]} and {self._names[b]}")

    def _nearest(self, group, center, radius, label):
        i, j, pairs = group
        if j[0] == self._floor:
            lower = center[i, 2] - radius[i, 2] - self._ground
        else:
            gap = abs(center[i]-center[j]) - radius[i] - radius[j]
            np.maximum(gap, 0., out=gap)
            lower = np.sqrt(np.einsum("ij,ij->i", gap, gap))
        first = int(np.argmin(lower))
        best = float("inf")
        chosen = None
        def inspect(k):
            nonlocal best, chosen
            a, b, flip = pairs[k]
            distance = self._distance(a, b, lower[k])
            if not np.isfinite(distance) or distance >= 1e6:
                raise ValueError("invalid collision distance")
            if distance < best:
                best = distance
                witness = self._segment.reshape(2, 3)
                chosen = (k, (witness[::-1] if flip else witness).copy())
        inspect(first)
        # AABB separation is a lower bound. All overlapping boxes need exact
        # signed tests, even after a penetration has already been found.
        for k in np.flatnonzero(lower <= max(0., best)+1e-7):
            if k != first and lower[k] <= max(0., best)+1e-7:
                inspect(k)
        index, points = chosen
        names = [label if x == self._box else self._names[x] for x in (i[index], j[index])]
        return dict(distance_m=float(best), pair=names, points_m=points.tolist())

    def check(self, data, cabinet_bounds_m):
        """Return minima per category. Only *_tip can be intentional top contacts."""
        lo, hi = _vector(cabinet_bounds_m, (2, 3))
        if np.any(lo >= hi):
            raise ValueError("invalid cabinet bounds")
        state = self._place(data, (lo+hi)/2, (hi-lo)/2, np.eye(3))
        result = {name: self._nearest(group, *state, "cabinet") for name, group in self._groups.items()}
        for side in _SIDES:
            tip = result[side+"_tip"]
            a, b = tip["points_m"]
            tip["top"] = bool(abs(b[2]-hi[2]) < 1e-6 and
                              abs(a[0]-b[0])+abs(a[1]-b[1]) < 1e-6)
        return result

    def object_distances(self, data, center_xyz, size_xyz, yaw_rad):
        """Full box dimensions in metres. Left TPU fingers are reported separately."""
        center = _vector(center_xyz, (3,))
        size = _vector(size_xyz, (3,))
        yaw = _vector(yaw_rad, ())
        if np.any(size <= 0):
            raise ValueError("object dimensions must be positive")
        c, s = np.cos(yaw), np.sin(yaw)
        state = self._place(data, center, size/2, np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]))
        return {name: self._nearest(group, *state, "object") for name, group in self._object.items()}
