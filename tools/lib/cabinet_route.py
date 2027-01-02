"""Offline front approach using the recorded SLAM map, Nav2 NavFn and live LDS.

The robot starts facing the cabinet in the original staging lane. A matched
face supplies the longitudinal coordinate, never a simulated base pose.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import subprocess

import numpy as np
from scipy.ndimage import distance_transform_edt

from tools.run.cabinet_navigation import (
    CONFIG, ROOT, CABINET_PARK_GAP_M, CABINET_GAP_TOLERANCE_M, base_outline,
    cabinet_front, cabinet_gap, cabinet_gap_reached, recorded_file,
)
from tools.run.cabinet_path_review import body_route, rotation
from .parity_travel import scan_points


def _nav_env():
    ros = Path("/opt/ros/jazzy")
    nav = Path(os.environ.get("NAV2_PREFIX", ros)).resolve()
    lib = [nav/"lib", ros/"lib", nav/"../../../usr/lib/x86_64-linux-gnu"]
    env = dict(os.environ, LD_LIBRARY_PATH=os.pathsep.join(
        [str(p) for p in lib if p.exists()] + [p for p in os.getenv("LD_LIBRARY_PATH", "").split(":") if p]))
    return nav, env


def build_planner():
    """Build before arming. Missing Nav2 is an explicit error, never a mock plan."""
    nav, env = _nav_env()
    binary = ROOT/"build/step7/cabinet_navfn"
    binary.parent.mkdir(exist_ok=True, parents=True)
    if not (nav/"lib/libnav2_navfn_planner.so").is_file():
        raise FileNotFoundError("Set NAV2_PREFIX to the ROS Jazzy prefix containing nav2_navfn_planner")
    subprocess.run(["g++", "-std=c++17", "-O2", "-I"+str(nav/"include"),
                    "-L"+str(nav/"lib"), ROOT/"tools/run/cabinet_navfn.cpp",
                    "-lnav2_navfn_planner", "-o", binary], env=env, check=True)
    return binary


def _map_face(grid, origin, resolution, route):
    """Locate the occupied front bordering the free approach in the archived view."""
    anchor = np.asarray(route["support_anchor_xy_m"])
    rot = rotation(route["view_xy_yaw"][2])
    # Cast parallel rays from the original viewing side. Only known free
    # cells leading to an occupied cell support the fit. Unknowns are opaque.
    along = np.arange(-.32, .321, resolution/2)
    depth = np.arange(-.55, .2, resolution/5)
    xy = (anchor + along[:, None, None]*rot[:, 1] + depth[None, :, None]*rot[:, 0])
    cells = np.floor((xy-origin)/resolution).astype(int)
    if (cells < 0).any() or (cells >= grid.shape[::-1]).any():
        raise ValueError("cabinet outside recorded map")
    rays = grid[cells[..., 1], cells[..., 0]]
    hit = (rays != 0).argmax(axis=1)
    mask = (hit > 0) & (rays[np.arange(len(hit)), hit] >= 65)
    front = xy[np.arange(len(hit)), hit][mask]
    if len(front) < 10:
        raise ValueError("unobserved cabinet in saved map")
    center = np.median(front, axis=0)
    normal = np.linalg.svd(front-center, full_matrices=False)[2][-1]
    if normal@rot[:, 0] < 0:
        normal = -normal
    if normal@rot[:, 0] < math.cos(math.radians(25)) or np.median(abs((front-center)@normal)) > resolution:
        raise ValueError("ambiguous archived cabinet direction")
    return center, rotation(math.atan2(normal[1], normal[0]))


class IncompleteFace(ValueError):
    """No motion authorized. A new stationary scan batch may resolve gaps."""


class CabinetRoute:
    def __init__(self, plan, planner):
        self.binary = Path(planner)
        self.body = json.loads((CONFIG/"navigation_body.fixed.json").read_text())
        self.front = float(base_outline(self.body)[:, 0].max())
        self.target = float(plan.bounds[0, 0]-self.front)
        if abs(self.target-CABINET_PARK_GAP_M) > CABINET_GAP_TOLERANCE_M:
            raise ValueError("task outside recorded parking band")
        route = json.loads((CONFIG/"cabinet_navigation.json").read_text())
        saved = json.loads(recorded_file(route, "map", ROOT/"data/cabinet-map").read_text())
        self.res = saved["resolution"]
        self.origin = np.asarray(saved["origin"][:2])
        self.grid = grid = np.asarray(saved["data"]).reshape(saved["height"], saved["width"])
        self.center, self.rot = _map_face(grid, self.origin, self.res, route)
        # Cost is for the base centre. The 18-axis swept guard and live LDS
        # check all committed movement as well, including the final approach.
        self.free = distance_transform_edt(grid == 0)*self.res
        self.cost = np.where(self.free <= self.front+self.body["clearance_m"], 254,
                             np.clip(200.-300.*self.free, 0, 200)).astype(np.uint8)
        self.env = _nav_env()[1]

    def locate(self, scans, expected, *, parking=False):
        gaps, angles = [], []
        # Fuse two independent triples of stationary scans by angle.
        # Missing rays stay missing. The motion guard still sees every raw
        # return, including a transient object closer than this plane.
        if len(scans) != 6:
            raise ValueError("insufficient stationary scans")
        for scan in scans:
            scan_points(scan)
        for group in (scans[::2], scans[1::2]):
            scan = group[-1]
            valid = np.stack([s["valid"] for s in group])
            counts = valid.sum(axis=0)
            distance = np.stack([s["ranges_m"] for s in group])
            median = np.median(distance, axis=0)
            mean = np.where(valid, distance, 0.).sum(axis=0)/np.maximum(1, counts)
            xy = scan_points(dict(scan, valid=counts >= 2, ranges_m=np.where(counts == 3, median, mean)))
            face = cabinet_front(xy, (0., 0., 0.), (self.front+expected, 0.), 0.,
                                 lidar_xy=scan["base_from_lidar"][:2, 3], range_min=scan["range_min_m"])
            if face is None or abs(face["yaw"]) > .10:
                continue
            if parking and not cabinet_gap_reached((0., 0., 0.), face, self.body):
                raise ValueError("cabinet parking not confirmed")
            gap = cabinet_gap((0., 0., 0.), face, self.body)
            gaps.append(gap)
            angles.append(face["yaw"])
        if len(gaps) != 2 or np.ptp(gaps) > CABINET_GAP_TOLERANCE_M:
            raise IncompleteFace("unconfirmed cabinet face")
        return float(np.median(gaps)), float(np.median(angles))

    def plan(self, gap):
        """Certify the short normal lane against the NavFn polyline and costmap."""
        if not math.isfinite(gap) or gap <= self.target or gap > .65:
            raise ValueError("cabinet out of near approach range")
        start = self.center-(self.front+gap)*self.rot[:, 0]
        goal = self.center-(self.front+self.target)*self.rot[:, 0]
        cells = np.floor((np.array([start, goal])-self.origin)/self.res).astype(int)
        h, w = self.grid.shape
        header = " ".join(map(str, [w,h,*cells.ravel()]))
        data = header+"\n"+" ".join(map(str, self.cost.ravel()))
        try:
            job = subprocess.run([self.binary], input=data, capture_output=True, text=True,
                                 timeout=.75, env=self.env, check=True)
        except (OSError, subprocess.SubprocessError) as exc:
            raise ValueError("NavFn rejected cabinet approach") from exc
        raw = np.fromstring(job.stdout, sep=" ").reshape(-1, 2)
        xy = self.origin+(raw+.5)*self.res
        if (len(xy) < 2 or not np.isfinite(xy).all() or
                max(np.linalg.norm(xy[[0,-1]]-[start,goal], axis=1)) > self.res):
            raise ValueError("NavFn endpoints mismatch")
        # Restore subcell endpoints as in Nav2. Keep the exact normal on this
        # straight leg only when the shortcut stays in the planned grid corridor.
        xy[0], xy[-1] = start, goal
        route = np.asarray(body_route([*start, 0.], [*goal, 0.], np.c_[xy, np.zeros(len(xy))]))
        normal = np.linspace(start, goal, 101)
        check = np.floor((normal-self.origin)/self.res).astype(int)
        if (np.any(self.cost[check[:,1], check[:,0]] >= 253)
                or np.max(abs((route[:, :2]-start)@self.rot[:,1])) > self.res
                or np.min(np.linalg.norm(normal[:,None]-route[None,:,:2],axis=2),axis=1).max() > self.res):
            raise ValueError("cabinet lane outside reviewed path")
        return dict(planner="nav2_navfn_planner::NavFn/A*", points=route[:, :2].tolist(),
                    start_gap_m=gap, target_gap_m=self.target, distance_m=float((goal-start)@self.rot[:,0]))
