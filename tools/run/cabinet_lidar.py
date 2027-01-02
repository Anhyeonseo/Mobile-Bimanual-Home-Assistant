"""Localize the finite cabinet front with LDS and plan with the saved height layers."""
import math
import json
from pathlib import Path
import time
from dataclasses import dataclass

import numpy as np
from scipy.spatial import ConvexHull

from home_robot_tasks.navigation_trial import NearGoal
from home_robot_tasks.stationary_localization import fresh_stationary
from tools.run.cabinet_path_review import rotation, scene_bands


@dataclass
class LidarContact:
    world: np.ndarray
    first_scan: float
    last_scan: float
    corroborated: bool = False


class LidarObstacleReview:
    """Keep individual close returns until a measured ray clears them or a command avoids them."""

    def __init__(self, body):
        self.margin = body['clearance_m']
        def planes(polygons):
            return [ConvexHull(np.asarray(poly)).equations for poly in polygons]
        self.laser = planes(body['laser_footprints_xy_m'])
        self.body = planes(body['component_footprints'])
        self.bottoms = [lo for lo, _ in body['component_z_base_m']]
        self.contacts = []

    def _rays(self, scan, world):
        x,y,yaw = scan['lidar_xy_yaw']
        delta = world-[x,y]
        distance = np.linalg.norm(delta)
        bearing = math.remainder(math.atan2(delta[1],delta[0])-yaw-scan['angle_min'], math.tau)
        index = bearing/scan['angle_increment']
        i = round(index)
        ranges = scan['ranges']
        def value(j):
            r = ranges[j % len(ranges)]
            return r if r is not None and math.isfinite(r) and scan['range_min'] <= r <= 3.5 else math.nan
        # Include the original beam when a little localization jitter moves the
        # point across an angular bin. Missing and nearer returns cannot clear it.
        through = all(value(j) > distance+self.margin for j in range(math.floor(index),math.ceil(index)+1))
        neighbours = any(abs(value(j)-distance) <= self.margin for j in (i-1,i+1))
        observed = abs(value(i)-distance) <= self.margin
        return through, observed, observed and neighbours

    def evaluate(self, pose, sweep, scan, returns, dock=None):
        stamp = scan['observed_s']
        rot = rotation(pose[2])
        measured = np.asarray(returns, dtype=float).reshape(-1,2)
        for xy in measured @ rot.T + pose[:2]:
            # Keep distinct points in a scan. Match localization jitter across
            # scans without counting repeat IPC messages as observations.
            match = next((c for c in self.contacts if np.linalg.norm(c.world-xy) < .001), None)
            if match is None:
                near = next((c for c in self.contacts if c.last_scan < stamp
                             and np.linalg.norm(c.world-xy) <= self.margin),None)
                if near is None:
                    self.contacts.append(LidarContact(xy,stamp,stamp))
                else:
                    near.world,near.last_scan,near.corroborated = xy,stamp,True
            elif match.last_scan < stamp:
                match.world,match.last_scan,match.corroborated = xy,stamp,True

        path = np.asarray(sweep)
        moving = bool(np.any(path))
        c,s = np.cos(path[:,2]),np.sin(path[:,2])
        retained, waiting = [], []
        confirmed = False
        for contact in self.contacts:
            through, observed, adjacent = self._rays(scan,contact.world)
            if stamp > contact.last_scan and through:
                continue
            if observed and stamp > contact.last_scan:
                contact.last_scan,contact.corroborated = stamp,True
            contact.corroborated |= adjacent
            retained.append(contact)
            local = (contact.world - pose[:2]) @ rot
            dx,dy = (local-path[:,:2]).T
            positions = np.column_stack((c*dx+s*dy,-s*dx+c*dy))
            def gaps(section):
                return (positions @ section[:,:2].T + section[:,2]).max(axis=1)
            on_face = False
            if dock is not None:
                delta = contact.world - dock.point
                lo,hi = dock.face['lateral_m']
                on_face = abs(delta @ dock.normal) <= .025 and lo <= delta @ dock.side <= hi
            full = [gaps(section) for section,bottom in zip(self.body,self.bottoms,strict=True)
                    if not on_face or bottom <= dock.support_z+self.margin]
            if all(g.min() > self.margin for g in full):
                continue
            at_laser = any(gaps(section).min() <= self.margin for section in self.laser)
            solid = any(g.min() <= 0 for g in full)
            # A side echo may already lie in an elevated part's padded outline.
            # A new command can leave that margin only if it keeps all physical
            # sections clear and never reduces the clearance to that return.
            nonclosing = moving and all(g.min() + 1e-9 >= min(g[0], self.margin) for g in full)
            if stamp > contact.first_scan and nonclosing and not (at_laser or solid):
                continue
            waiting.append(local.tolist())
            confirmed |= contact.corroborated and observed and (at_laser or solid or (moving and not nonclosing))
        self.contacts = retained
        from home_robot_tasks import demo_mode
        if demo_mode.enabled():
            # Wheels stay stopped while any return remains in the path; it only
            # never escalates to an abort. A cleared ray or new path resumes.
            confirmed = False
        return waiting, ('confirmed' if confirmed else 'recheck') if waiting else None


class ObstacleBand:
    """Test original square map cells against a convex robot section at its true pose."""
    def __init__(self, cells, polygon, side, margin):
        self.cells = cells
        self.vertices = np.asarray(polygon)
        plane = ConvexHull(self.vertices).equations
        self.normal, self.bound = plane[:, :2], -plane[:, 2]
        self.half, self.margin = side/2, margin

    def blocked(self, xy, rot, extra):
        if not self.cells.size:
            return False
        margin = self.margin + extra
        delta = self.cells - xy
        vertices = self.vertices @ rot.T
        inside = ((delta >= vertices.min(0)-self.half-margin) &
                  (delta <= vertices.max(0)+self.half+margin)).all(1)
        if not inside.any():
            return False
        normal = self.normal @ rot.T
        bound = self.bound + margin + self.half*np.abs(normal).sum(1)
        return bool(((delta[inside] @ normal.T) <= bound).all(1).any())


class LidarDock:
    """One matched cabinet face, the measured body, and the unmodified saved 3-D returns."""
    def __init__(self, saved, body, scene, start, face, support_z):
        self.face, self.body, self.support_z = face, body, support_z
        self.start = np.asarray(start[:2])
        self.grid = np.asarray(saved['data']).reshape(saved['height'], saved['width'])
        self.origin, self.res = np.asarray(saved['origin'][:2]), saved['resolution']
        self.point = np.asarray(face['point'])
        self.normal = np.array([math.cos(face['yaw']), math.sin(face['yaw'])])
        self.side = np.array([-self.normal[1],self.normal[0]])
        margin = body['clearance_m']
        self.radius = np.linalg.norm(body['footprint_xy_m'],axis=1).max()
        self.range = .65
        radius = self.range+self.radius+margin+2*self.res
        y,x = np.nonzero((self.grid >= 65) | (self.grid < 0))
        xy = self.origin + (np.column_stack((x,y))+.5)*self.res
        nearby = np.linalg.norm(xy-self.start,axis=1) <= radius
        x,y,xy = x[nearby],y[nearby],xy[nearby]
        across = (xy-self.point) @ self.side
        normal = (xy-self.point) @ self.normal
        low, high = face['lateral_m']
        # Only associate known returns on the finite, freshly fitted face. Preserve
        # unknown space and every other object in the room. The measured plane is
        # enforced below, and the original height voxels are checked independently.
        cabinet = ((self.grid[y,x] >= 65) & (abs(normal) <= self.res*math.sqrt(2))
                   & (across >= low) & (across <= high))
        self.planner_grid = self.grid.copy()
        in_front = cabinet & (normal < self.res*(abs(self.normal).sum()/2))
        self.planner_grid[y[in_front],x[in_front]] = 0
        self.low_parts = np.vstack([p for p,(lo,_) in zip(body['component_footprints'],body['component_z_base_m'],strict=True)
                                    if lo <= support_z+margin])
        self.bands = [ObstacleBand(xy[~cabinet], body['footprint_xy_m'], self.res, margin)]
        with Path(scene).open() as f:
            native_margin = float(f.readline().split()[2])
        for _, parts, indices in scene_bands(scene):
            centers = (indices+.5)*.05
            centers = centers[np.linalg.norm(centers-self.start,axis=1) <= radius]
            if len(centers):
                self.bands.extend(ObstacleBand(centers, part, .05, native_margin) for part in parts)

    def free(self, pose, extra=0.):
        xy = np.asarray(pose[:2])
        if not np.isfinite(pose).all() or np.linalg.norm(xy-self.start) > self.range:
            return False
        cell = np.floor((xy-self.origin)/self.res).astype(int)
        if not (0 <= cell[0] < self.grid.shape[1] and 0 <= cell[1] < self.grid.shape[0]) or self.grid[cell[1],cell[0]] < 0:
            return False
        rot = rotation(pose[2])
        gap = (self.point-xy) @ self.normal - np.max(self.low_parts @ (rot.T @ self.normal))
        if gap < self.body['clearance_m'] + extra:
            return False
        return not any(band.blocked(xy, rot, extra) for band in self.bands)

    def sweep_free(self, pose, sweep):
        # Bound the body between samples as well as at their endpoints.
        points = np.asarray(sweep)
        xy = points[:,:2] @ rotation(pose[2]).T + pose[:2]
        yaw = points[:,2] + pose[2]
        for i in range(len(points)-1):
            extra = (np.linalg.norm(xy[i+1]-xy[i]) + self.radius*abs(yaw[i+1]-yaw[i]))/2
            midpoint = [*((xy[i]+xy[i+1])/2), (yaw[i]+yaw[i+1])/2]
            if not self.free(midpoint, extra):
                return False
        return bool(len(points)) and self.free([*xy[-1],yaw[-1]])

    def path_free(self, start, path, goal):
        """Test the entire NavFn polyline with a feasible heading for a holonomic base."""
        from home_robot_tasks.nav2_trial import alignment_goal_matches
        if not alignment_goal_matches(path, goal):
            return False
        route = np.asarray(path, dtype=float)
        if route.ndim != 2 or route.shape[1] != 3 or not np.isfinite(route).all():
            return False
        xy = np.vstack((start[:2], route[:,:2], goal[:2]))
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy,axis=0), axis=1))]
        turn = math.remainder(goal[2]-start[2], math.tau)
        fraction = distance/distance[-1] if distance[-1] else np.linspace(0.,1.,len(xy))
        # NavFn points along the path. The omni base can keep its starting
        # heading, turn en route, or turn at the start; DWB checks actual motion.
        schedules = [fraction]
        if abs(turn) > 1e-6:
            schedules += [np.r_[0.,np.ones(len(xy)-1)], np.r_[np.zeros(len(xy)-1),1.]]
        for progress in schedules:
            poses = np.column_stack((xy, start[2]+turn*progress))
            samples = [p for a,b in zip(poses,poses[1:]) for p in NearGoal.path(None,a,b)[:-1]]
            samples = np.asarray([*samples,poses[-1]])
            local = (samples[:,:2]-start[:2]) @ rotation(start[2])
            if self.sweep_free(start, np.column_stack((local,samples[:,2]-start[2]))):
                return True
        return False

    def parking_goals(self, trial, pose):
        """Yield clear Nav2 goal cells, ordered by base-front distance to the observed face."""
        from tools.run.cabinet_navigation import base_outline, cabinet_gap, CABINET_GAP_TOLERANCE_M
        yaw = self.face['yaw']
        if abs(math.remainder(yaw-pose[2], math.tau)) > trial.maximum_turn:
            return
        initial_gap = cabinet_gap(pose, self.face, self.body)
        margin = self.body['clearance_m']
        if initial_gap < margin:
            return
        # Sample at the resolution we can verify when parked. Include the exact
        # current gap and lateral position so a previously reached stop survives.
        step = min(self.res/2, CABINET_GAP_TOLERANCE_M/2)
        gaps = np.unique(np.r_[np.arange(margin, initial_gap, step), initial_gap])
        lo, hi = self.face['lateral_m']
        lateral = np.clip((pose[:2]-self.point) @ self.side, lo, hi)
        offsets = np.unique(np.r_[np.arange(lo, hi, step), hi, lateral])
        half_bin = min(trial.arrival_yaw, math.pi/len(trial.area['feasible_by_yaw']))
        headings = [yaw, yaw-half_bin, yaw+half_bin]
        if abs(math.remainder(pose[2]-yaw, math.tau)) <= trial.arrival_yaw:
            headings.append(pose[2])
        outline = base_outline(self.body)
        support = [(h, float(np.max(outline @ [math.cos(yaw-h), math.sin(yaw-h)])))
                   for h in dict.fromkeys(headings)]
        limit = min(trial.distance, self.range)
        seen = set()
        for gap in gaps:
            options = []
            for heading, front in support:
                xy = self.point - (front+gap)*self.normal + offsets[:,None]*self.side
                lengths = np.linalg.norm(xy-pose[:2], axis=1)
                for i in np.flatnonzero(lengths <= limit):
                    options.append((lengths[i], abs(math.remainder(heading-yaw, math.tau)),
                                    (float(xy[i,0]),float(xy[i,1]),heading)))
            for _, _, goal in sorted(options):
                cell = (*np.floor((goal[:2]-self.origin)/self.res).astype(int), goal[2])
                if cell not in seen and self.free(goal):
                    seen.add(cell)
                    yield list(goal)

    def planning_area(self, archived, start, goals):
        """Propose reachable reference cells to NavFn. DWB and each actual wheel sweep use continuous geometry."""
        area = dict(archived)
        mask = area['feasible_by_yaw'] = archived['feasible_by_yaw'].copy()
        for goal in goals:
            for x,y,yaw in NearGoal.path(None, start, goal):
                ix,iy = np.floor((np.array([x,y])-self.origin)/self.res).astype(int)
                if 0 <= iy < mask.shape[1] and 0 <= ix < mask.shape[2] and self.planner_grid[iy,ix] in range(65):
                    mask[round(yaw*mask.shape[0]/math.tau) % mask.shape[0],iy,ix] = True
        return area


def load_dock(args, pose, face):
    body = args.navigation_body
    return LidarDock(json.loads(Path(args.map).read_text()), body, Path(args.area).parent/body['saved_depth_scene'],
                     pose, face, args.cabinet_route['table_height_m']+body['ground_z_m'])


def review_worker(state, args, saved):
    """Runs outside the ROS callback and motor owner. One goal stays active while DWB steers."""
    from tools.run.cabinet_navigation import cabinet_gap, cabinet_gap_reached, parking_gap_target
    archived = state.trial.area
    candidates = []
    revision = None
    baseline = None
    previous = None
    rejected = set()
    def reject(report, reason):
        rejected.add(tuple(report['goal']))
        role,goal = next(((r,g) for r,g in candidates if tuple(g) not in rejected),('final',None))
        counts = dict(report['rejected'])
        counts[reason] = counts.get(reason,0)+1
        state.cabinet_review = dict(report,role=role,goal=goal,final_goal=goal if role=='final' else None,
            checked_path=None,goal_gap_m=cabinet_gap(goal,baseline,state.trial.navigation_body) if goal else None,
            rejected=counts)
    while not state.closed.wait(.04):
        with state.lock:
            control = state.nav2_control
            leg = control.get('cabinet_leg',0)
            if leg != state.cabinet_leg:
                if control.get('execute') or control.get('motion_active') or state.nav2_feedback.get('executing'):
                    continue
                state.begin_cabinet_leg(leg, control['cabinet_front_prior'])
                state.lidar_dock = None
                state.apply_navigation_update(dict(revision=f'cabinet-park-{leg}',area=archived,
                    map=dict(origin=saved['origin'],resolution=saved['resolution']),
                    fused=np.asarray(saved['data']).reshape(saved['height'],saved['width'])))
                candidates, revision, previous = [], None, None
                rejected.clear()
                state.record.write('cabinet_sensors_continued', leg=leg)
            if not control.get('review_cabinet') or control.get('execute') or control.get('motion_active'):
                continue
            sample = state.cabinet_face
            now = time.monotonic()
            if (not sample or sample['stamp'] != state.pose_stamp or state.pose_stamp != state.scan_stamp
                    or not state.sensors_ready(now) or not fresh_stationary(state.stationary_localization, now)):
                continue
            pose, face = list(state.pose), sample['face']
            if revision is not None:
                report = state.cabinet_review
                nav = state.nav2_feedback
                if (not report or not report['goal'] or nav.get('map_revision') != revision
                        or nav.get('goal') != report['goal']):
                    continue
                if nav.get('rejected_goal') == report['goal']:
                    reject(report,'Nav2 경로 없음')
                    continue
                path = nav.get('path')
                if not nav.get('ready') or not path or report.get('checked_path') == path:
                    continue
            else:
                old, previous = previous, sample
                if (not old or not 0 < sample['stamp']-old['stamp'] <= .5
                        or math.dist(old['face']['point'],face['point']) > .02
                        or abs(math.remainder(old['face']['yaw']-face['yaw'],math.tau)) > state.trial.arrival_yaw):
                    continue
        if revision is not None:
            clear = dock.path_free(pose,path,report['goal'])
            with state.lock:
                current = state.nav2_feedback
                if (state.cabinet_review is not report or state.nav2_control.get('cabinet_leg',0) != leg
                        or state.nav2_control.get('execute') or current.get('map_revision') != revision
                        or current.get('goal') != report['goal'] or current.get('path') != path):
                    continue
                if clear:
                    state.cabinet_review = dict(report,checked_path=path)
                    state.record.write('cabinet_path_checked',goal=report['goal'],goal_gap_m=report['goal_gap_m'],
                                       role=report['role'],path=path,rejected=report['rejected'])
                else:
                    reject(report,'경로와 저장 장애물 겹침')
                continue
        body = state.trial.navigation_body
        dock = LidarDock(saved,body,Path(args.area).parent/body['saved_depth_scene'],pose,face,
                         args.cabinet_route['table_height_m']+body['ground_z_m'])
        if getattr(args, 'follow_cabinet_face', False):
            goal = args.nav2_goal
            final = [goal] if cabinet_gap_reached(goal,face,body,parking_gap_target(args)) and dock.free(goal) else []
            intermediate = []
        else:
            final = list(dock.parking_goals(state.trial,pose))
            from tools.run.cabinet_path_review import intermediate_goals
            intermediate = [g for g in intermediate_goals(state.trial,pose,face) if dock.free(g)]
        candidates = [('final',g) for g in final] + [('waypoint',g) for g in intermediate]
        area = dock.planning_area(archived,pose,[g for _,g in candidates])
        with state.lock:
            current = state.cabinet_face
            if (state.nav2_control.get('cabinet_leg',0) != leg or state.nav2_control.get('execute')
                    or not current or current['stamp'] != state.pose_stamp or not state.sensors_ready(time.monotonic())
                    or math.dist(pose[:2],state.pose[:2])>.02
                    or abs(math.remainder(pose[2]-state.pose[2],math.tau)) > state.trial.arrival_yaw
                    or abs(cabinet_gap(pose,current['face'],body)-cabinet_gap(pose,face,body))>.02):
                continue
            revision = f'lidar-dock-{leg}-{sample["stamp"]:.6f}'
            baseline = face
            state.lidar_dock = dock
            state.apply_navigation_update(dict(revision=revision,area=area,fused=dock.planner_grid,
                map=dict(origin=saved['origin'],resolution=saved['resolution'])))
            role,goal = candidates[0] if candidates else ('final',None)
            state.cabinet_review = dict(goal=goal,role=role,pose=pose,final_goal=final[0] if final else None,
                goal_gap_m=cabinet_gap(goal,face,body) if goal else None,rejected={} if goal else {'저장 장애물·차체 간격':1})
            state.record.write('cabinet_lidar_route', **state.cabinet_review, final_candidates=len(final),
                               waypoint_candidates=len(intermediate),face=face,camera_used=False)
