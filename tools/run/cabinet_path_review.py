"""Stationary, request-local review of disputed cabinet approach cells."""
import math
import time
from pathlib import Path

import numpy as np

from home_robot_tasks.furniture_navigation import visible_free_boxes
from home_robot_tasks.navigation_trial import NearGoal, swept_path_obstacle


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def laser_sees_through(corners, scan):
    """The complete angular interval must see beyond the farthest corner."""
    x, y, yaw = scan['lidar_xy_yaw']
    local = (corners - [x, y]) @ rotation(yaw)
    bearing = np.arctan2(local[:, 1], local[:, 0])
    center = math.atan2(local[:, 1].mean(), local[:, 0].mean())
    angles = center + (bearing-center+math.pi) % math.tau - math.pi
    step = scan['angle_increment']
    ranges = np.asarray(scan['ranges'], float)
    if len(ranges) != 360 or not math.isclose(step, math.tau/360, abs_tol=1e-6):
        return False
    indices = (angles - scan['angle_min']) / step
    rays = ranges[np.arange(math.floor(indices.min()), math.ceil(indices.max())+1) % len(ranges)]
    far = np.linalg.norm(local, axis=1).max()
    minimum = max(.12, scan.get('range_min', .25))
    return bool(np.all(np.isfinite(rays) & (rays >= minimum) & (rays <= 3.5) & (rays > far + .01)))


def scene_bands(path):
    with Path(path).open() as stream:
        version, size, margin, count = stream.readline().split()
        if version != 'cabinet-depth-v1' or float(size) != .05:
            raise ValueError('지원하지 않는 상단 깊이 지도')
        for _ in range(int(count)):
            level, parts, cells = map(int, stream.readline().split())
            polygons = [np.fromstring(stream.readline(), sep=' ')[1:].reshape(-1, 2)
                        for _ in range(parts)]
            occupied = np.array([list(map(int, stream.readline().split())) for _ in range(cells)])
            yield level, polygons, occupied


def swept_polygon(poly, start, goal):
    """Bound linear translation and interpolated yaw, including between sample rotations."""
    import cv2
    poly = np.asarray(poly, dtype=float)
    turn = math.remainder(goal[2]-start[2], math.tau)
    samples = max(1, math.ceil(abs(turn)/math.radians(3)))
    cloud = [poly@rotation(start[2]+t*turn).T + (1-t)*np.array(start[:2])+t*np.array(goal[:2])
             for t in np.linspace(0., 1., samples+1)]
    return cv2.convexHull(np.vstack(cloud).astype('float32')).reshape(-1, 2)


def overlaps(centers, hull, radius, *, cell_size=0.):
    """Conservative cell-square/convex sweep test via separating edge normals."""
    from scipy.spatial import ConvexHull
    half = cell_size / 2
    if len(hull) < 3:
        edge = hull[-1]-hull[0]
        t = np.clip((centers-hull[0])@edge / max(float(edge@edge), 1e-20), 0., 1.)
        return np.linalg.norm(centers-hull[0]-t[:,None]*edge,axis=1) <= radius + math.sqrt(2)*half
    edges = ConvexHull(hull).equations
    # Project square map cells onto each separating axis. A diagonal radius
    # on every axis needlessly thickens an axis-aligned cabinet face.
    support = half * np.abs(edges[:, :2]).sum(axis=1)
    inside = (centers @ edges[:, :2].T + edges[:, 2] <= radius + support).all(axis=1)
    return inside & ((centers >= hull.min(axis=0)-radius-half) &
                     (centers <= hull.max(axis=0)+radius+half)).all(axis=1)


TRACK_XY = .012
TRACK_YAW = math.radians(2)


def in_reviewed_path(start, goal, pose, xy_tolerance=TRACK_XY):
    delta = np.subtract(goal[:2], start[:2])
    length2 = delta @ delta
    t = np.clip((np.subtract(pose[:2], start[:2]) @ delta)/length2, 0., 1.) if length2 else 0.
    turn = math.remainder(goal[2]-start[2], math.tau)
    if not length2 and turn:
        t = np.clip(math.remainder(pose[2]-start[2], math.tau) / turn, 0., 1.)
    xy = np.array(start[:2])+t*delta
    return (math.dist(xy, pose[:2]) <= xy_tolerance
            and abs(math.remainder(pose[2]-start[2]-t*turn, math.tau)) <= TRACK_YAW)


def body_route(start, goal, nav_path):
    """NavFn supplies XY. The omni platform interpolates body heading between the bound poses."""
    points = np.asarray(nav_path, float)
    if (points.ndim != 2 or points.shape[1] != 3 or len(points) < 2
            or not np.isfinite(points).all() or math.dist(points[-1,:2], goal[:2]) > .005):
        raise ValueError('Nav2 경로가 선택한 목표까지 이어지지 않습니다.')
    xy = np.vstack((start[:2], points[:, :2], goal[:2]))
    distances = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    turn = math.remainder(goal[2] - start[2], math.tau)
    if distances[-1] == 0:
        return [list(start), list(goal)]
    return [[*p, start[2] + turn * d / distances[-1]] for p, d in
            zip(xy[np.r_[True, np.diff(distances) > 0]], np.unique(distances), strict=True)]


def matches_plan(proof, nav, goal, revision):
    return bool(proof and nav.get('ready') and proof['goal'] == nav.get('goal') == list(goal)
                and proof['map_revision'] == nav.get('map_revision') == revision
                and proof['nav_path'] == nav.get('path'))


def command_in_path(review, pose, sweep, *, map_free=None):
    rot = rotation(pose[2])
    path = review['body_path']
    widths = review.get('segment_tracking_xy_m', [TRACK_XY] * (len(path)-1))
    segments = list(zip(path[:-1], path[1:], widths, strict=True))
    for x, y, yaw in sweep:
        p = [*(np.array(pose[:2]) + rot @ [x, y]), pose[2] + yaw]
        if any(in_reviewed_path(a, b, p) for a, b, _ in segments):
            continue
        if (map_free is None or not map_free(p)
                or not any(width > TRACK_XY and in_reviewed_path(a, b, p, width) for a, b, width in segments)):
            return False
    return True


class ReviewedSweepGate:
    """After a rejected sweep, hold zero until a new scan and command agree."""
    def __init__(self):
        self.since = None
        self.rejected_scan = None

    def expired(self, now):
        return self.since is not None and now - self.since >= 2.0

    def allows(self, now, proof, pose, sweep, proposal, scan_stamp, *, map_free=None):
        if self.expired(now):
            return False
        if self.since is not None and (proposal['scan_stamp'] != scan_stamp
                or scan_stamp <= self.rejected_scan or proposal['command_s'] <= self.since):
            return False
        if not command_in_path(proof, pose, sweep, map_free=map_free):
            if self.since is None:
                self.since = now
            self.rejected_scan = scan_stamp
            return False
        self.since = self.rejected_scan = None
        return True


class PathEvidence:
    """Evaluate disputed parts of original map cells in the stationary sensor frame."""
    def __init__(self, grid, origin, resolution, body, sections, saved_scene, pose, face):
        self.grid, self.origin, self.res = grid, np.asarray(origin), resolution
        self.body, self.sections, self.scene, self.pose = body, sections, saved_scene, pose
        self.reach = np.linalg.norm(body['padded_outline_xy_m'], axis=1).max()
        self.margin = body['clearance_m']+TRACK_XY+self.reach*(TRACK_YAW+.001)
        yy,xx = np.nonzero((grid>=65)|(grid<0))
        centers = self.origin + resolution*(np.column_stack((xx,yy))+.5)
        near = np.linalg.norm(centers-pose[:2],axis=1) < .65+self.reach+self.margin+2*resolution
        self.cells = np.column_stack((xx[near], yy[near]))
        self.centers = centers[near]
        self.face = face

    def requirements(self, goal, start=None, *, extra_margin=0.):
        start = self.pose if start is None else start
        body = self.body
        margin = self.margin + extra_margin
        hull = swept_polygon(body['footprint_xy_m'],start,goal)
        # Include off-centre overlap from the archived 5 cm / 5 degree admission lattice.
        coarse_margin = margin + self.res*math.sqrt(2) + self.reach*math.radians(2.5)
        near = overlaps(self.centers,hull,coarse_margin)
        cells = self.cells[near]
        # Only the measured portion intersecting the swept robot is disputed.
        # Unknown cells remain in Nav2; positive rays may correct occupied cells only.
        saved_boxes = set()
        for level, polygons, voxels in self.scene:
            centers = (voxels+.5)*.05
            nearby = voxels[np.linalg.norm(centers-self.pose[:2],axis=1)<.65+self.reach+.1]
            for poly in polygons:
                mask = overlaps((nearby+.5)*.05,swept_polygon(poly,start,goal),margin,cell_size=.05)
                # The native critic independently retains the original 3-D scene.
                saved_boxes.update((int(x),int(y),level) for x,y in nearby[mask])
        if not len(cells):
            return cells, set(), saved_boxes, False
        sub = self.res/4
        offsets = np.array([(x,y) for x in range(4) for y in range(4)])
        indices = (cells[:,None,:]*4+offsets).reshape(-1,2)
        centers = self.origin+(indices+.5)*sub
        needed = set()
        for level, polys in self.sections.items():
            hit = np.zeros(len(centers),bool)
            for poly in polys:
                hit |= overlaps(centers,swept_polygon(poly,start,goal),margin,cell_size=sub)
            needed.update((int(x),int(y),level) for x,y in indices[hit])
        unknown = {(int(x),int(y)) for x,y in cells if self.grid[y,x]<0}
        overlap_unknown = any((x//4,y//4) in unknown for x,y,_ in needed)
        cells = np.asarray([(x,y) for x,y in cells if self.grid[y,x]>=65],dtype=int).reshape(-1,2)
        return (cells, needed, saved_boxes, overlap_unknown)

    @staticmethod
    def depth_reason(point, depth, intr, cam):
        x,y,z = (np.asarray(point)-cam[:3,3])@cam[:3,:3]
        if z <= .1:
            return 'outside_depth_view'
        u,v = round(x*intr['fx']/z + intr['ppx']), round(y*intr['fy']/z + intr['ppy'])
        if not (0 <= v < depth.shape[0] and 0 <= u < depth.shape[1]):
            return 'outside_depth_view'
        measured = depth[v,u]
        if not math.isfinite(measured) or measured <= 0:
            return 'missing_depth'
        return 'nearer_surface' if measured < z-.025 else 'depth_box_unconfirmed'

    def visible(self, needed, saved_boxes, scan, depth, intr, cam, cache):
        """Require rays through disputed swept boxes. Missing pixels or occlusion remain unknown."""
        sub = self.res/4
        corners = np.array([[0,0],[0,1],[1,1],[1,0]])*sub
        floor = self.body['ground_z_m']
        lidar_z = scan['lidar_z_base_m']
        for key in sorted(needed):
            if key not in cache:
                x,y,level = key
                xy = self.origin+sub*np.array([x,y])
                lo,hi = floor+.05*level, floor+.05*(level+1)
                if lo-.01 <= lidar_z <= hi+.01 and not laser_sees_through(xy+corners,scan):
                    cache[key] = 'lidar'
                else:
                    clear = visible_free_boxes([(np.r_[xy,lo],np.r_[xy+sub,hi])],depth,intr,cam)
                    cache[key] = None if clear[0] else self.depth_reason((xy+[sub/2,sub/2]).tolist()+[(lo+hi)/2],depth,intr,cam)
            if cache[key]:
                return cache[key],key
        for x,y,level in saved_boxes:
            key = ('voxel',x,y,level)
            if key not in cache:
                lo = np.array([x*.05,y*.05,floor+.05*level])
                cache[key] = None if visible_free_boxes([(lo,lo+.05)],depth,intr,cam)[0] else 'saved_depth_unconfirmed'
            if cache[key]:
                return cache[key],key
        return None,None


def clear_approach(trial, start, goal, scan_points, depth_points):
    path = NearGoal.path(trial, start, goal)
    return clear_path(trial, start, path, scan_points, depth_points)


def clear_path(trial, start, path, scan_points, depth_points, *, extra_margin=0.):
    rot = rotation(start[2])
    local = [(*((np.asarray(p[:2])-start[:2])@rot), p[2]-start[2]) for p in path]
    body = trial.navigation_body
    points = np.asarray(depth_points, dtype=float).reshape(-1, 3)
    if not len(points) or not len(scan_points):
        return False
    # Cover the between-sample translation and rotation as well as the 2 cm depth voxels.
    reach = np.linalg.norm(body['padded_outline_xy_m'], axis=1).max()
    margin = body['clearance_m'] + .005 + reach*math.radians(1.5) + extra_margin
    for poly, (low, high) in zip(body['component_footprints'], body['component_z_base_m'], strict=True):
        heights = points[:, 2]
        band = points[(heights >= low-margin-.01) & (heights <= high+margin+.01)]
        for cloud, allowance in ((scan_points, margin), (band, margin+.015)):
            if swept_path_obstacle(cloud, local, footprint=poly, margin=allowance,
                                   self_mask=body['self_mask_xy_m']):
                return False
    return True


def intermediate_goals(trial, pose, face):
    """Propose map-free stops along the cabinet normal. Nav2 supplies the route."""
    from tools.run.cabinet_navigation import CABINET_PARK_GAP_M, CABINET_GAP_TOLERANCE_M, cabinet_gap
    step = float(trial.area['resolution_m'])
    gap = cabinet_gap(pose, face, trial.navigation_body)
    travel = min(.25, gap - CABINET_PARK_GAP_M - 2*CABINET_GAP_TOLERANCE_M)
    normal = np.array([math.cos(face['yaw']), math.sin(face['yaw'])])
    candidates = []
    for length in np.arange(step, travel + 1e-8, step):
        goal = [*(pose[:2] + length*normal).tolist(), pose[2]]
        if trial.map_free(goal):
            candidates.append(goal)
    return reversed(candidates)


class CabinetReview:
    """Review while parked. Reconfirm the selected change with a newer sensor pair."""
    def __init__(self):
        self.pending = None
        self.last_negative = None
        self.plan_geometry = None
        self.final_review = {}
        self.last_scan = self.last_depth = -math.inf
        self.plan_wait = None
        self.replanned = set()
        self.used_stops = set()
        self.prefix = []
        self.blocked_scan = None

    def wait_for_space(self, state, reason, **detail):
        if self.plan_wait != reason:
            state.record.write('cabinet_plan_wait', reason=reason, **detail)
        self.plan_wait = reason
        with state.lock:
            state.reviewed_plan = None
            state.cabinet_plan_wait = reason

    def change_route(self, state, report, nav, start, prefix, obstacle, reason):
        """Nominate a new plan only while parked. No nomination is a wheel approval."""
        from tools.run.cabinet_navigation import cabinet_gap, CABINET_PARK_GAP_M, CABINET_GAP_TOLERANCE_M
        evidence = self.pending[0]
        def cell(pose):
            return tuple(np.floor((np.asarray(pose[:2])-evidence.origin)/evidence.res).astype(int).tolist())
        goal = report['goal']
        target = cell(goal)
        with state.lock:
            if (state.nav2_control.get('execute') or state.cabinet_review is not report
                    or state.nav2_feedback.get('goal') != goal or state.nav2_feedback.get('path') != nav.get('path')
                    or state.nav2_feedback.get('map_revision') != nav.get('map_revision')
                    or nav.get('map_revision') != state.trial.required_map_revision):
                return
            state.reviewed_plan = None
            if prefix:
                # Leave the existing parking tolerance before the first bad pose:
                # an accepted stop must still allow for normal stopping error.
                self.prefix.extend(p for p in prefix if obstacle is None or
                                   math.dist(p[:2], obstacle[:2]) > CABINET_GAP_TOLERANCE_M)
            self.plan_geometry = None
            if obstacle is not None and target not in self.replanned:
                x, y = cell(obstacle)
                area = dict(state.trial.area)
                lattice = area['feasible_by_yaw']
                if ((x,y) not in (cell(start),target)
                        and 0 <= y < lattice.shape[1] and 0 <= x < lattice.shape[2]):
                    # A reference-position exclusion in this leg's planner grid.
                    # Keep physical occupancy and depth evidence intact.
                    area['feasible_by_yaw'] = lattice.copy()
                    area['feasible_by_yaw'][:,y,x] = False
                    update = state.navigation_update or dict(fused=evidence.grid,
                        map=dict(origin=evidence.origin.tolist(),resolution=evidence.res))
                    revision = 'detour-' + str(time.monotonic_ns())
                    state.apply_navigation_update(dict(update,area=area,revision=revision))
                    self.replanned.add(target)
                    self.wait_for_space(state, '막힌 칸을 피해 같은 목표로 재계획', goal=goal, cell=[x,y], source=reason)
                    return
            self.used_stops.add(target)
            face = evidence.face
            body = state.trial.navigation_body
            original_gap = cabinet_gap(start,face,body)
            from itertools import chain
            for point in chain(reversed(self.prefix), intermediate_goals(state.trial,start,face)):
                gap = cabinet_gap(point,face,body)
                if (cell(point) in self.used_stops or not state.trial.map_free(point)
                        or gap < CABINET_PARK_GAP_M-CABINET_GAP_TOLERANCE_M
                        or original_gap-gap < CABINET_GAP_TOLERANCE_M*2):
                    continue
                goal = list(point)
                state.cabinet_review = dict(report,goal=goal,role='waypoint',goal_gap_m=gap)
                self.prefix = []
                self.wait_for_space(state, '더 가까운 중간점까지 새 경로 검사', goal=goal, source=reason)
                return
            state.cabinet_review = dict(report, goal=None, rejected={**report.get('rejected',{}),reason:1})
            self.wait_for_space(state, '현재 관측에서 전진 가능한 경로 없음', source=reason)

    def verify_plan(self, state, depth, stamp, intr, camera_to_base):
        import time
        from home_robot_tasks.stationary_localization import fresh_stationary
        with state.lock:
            nav = state.nav2_feedback
            report = state.cabinet_review
            if (not report or not report['goal'] or nav.get('goal') != report['goal']
                    or state.nav2_control.get('execute') or state.nav2_control.get('motion_active')
                    or nav.get('map_revision') != state.trial.required_map_revision
                    or not state.scan_history or not state.sensors_ready(time.monotonic())
                    or not fresh_stationary(state.stationary_localization, time.monotonic())):
                return
            if nav.get('rejected_goal') == report['goal']:
                self.change_route(state, report, nav, list(state.pose), [], None, 'Nav2가 목표 경로를 찾지 못함')
                return
            if not nav.get('ready') or not nav.get('path'):
                return
            prior = state.reviewed_plan
            if matches_plan(prior, nav, report['goal'], nav.get('map_revision')) and time.monotonic()-prior['scan_stamp'] < .25:
                return
            scan = state.scan_history[-1]
            if scan['observed_s'] != state.scan_stamp or state.pose_stamp != state.scan_stamp or abs(stamp-state.scan_stamp) > .25:
                return
            state.reviewed_plan = None
            start, laser, cloud = list(state.pose), state.scan_points, state.depth_points
            path = body_route(start, report['goal'], nav['path'])
        evidence = self.pending[0]
        # PathEvidence retains map cells within the short local approach radius.
        if any(math.dist(p[:2], evidence.pose[:2]) > .65 for p in path):
            self.change_route(state, report, nav, start, [], None, '경로가 이번 근거리 관측 범위를 벗어남')
            return
        cam = np.eye(4)
        cam[:2,:2] = rotation(start[2])
        cam[:2,3] = start[:2]
        cached = self.plan_geometry
        if (cached is not None and cached['nav_path'] == nav['path'] and cached['revision'] == nav.get('map_revision')
                and in_reviewed_path(cached['body_path'][0], cached['body_path'][0], start)):
            path = cached['body_path']
        else:
            dense, needed, boxes, widths = [], set(), set(), []
            # One half-cell of tracking freedom is available only where the
            # entire enlarged body sweep avoids disputed occupancy and depth.
            wide_xy = max(TRACK_XY, min(.025, evidence.res / 2))
            for a, b in zip(path, path[1:]):
                segment = NearGoal.path(state.trial, a, b)
                for point in segment:
                    if not state.trial.map_free(point):
                        self.change_route(state,report,nav,start,dense,point,'경로의 차체 자세가 주행 지도와 겹침')
                        return
                    dense.append(point)
                _, required, saved, unknown = evidence.requirements(b, start=a, extra_margin=wide_xy-TRACK_XY)
                width = wide_xy
                if required or saved or unknown:
                    width = TRACK_XY
                    _, required, saved, unknown = evidence.requirements(b, start=a)
                if unknown:
                    self.change_route(state,report,nav,start,dense[:-len(segment)],b,'경로에 지도 미관측 공간이 있음')
                    return
                needed.update(required)
                boxes.update(saved)
                widths.append(width)
            cached = dict(body_path=path, nav_path=nav['path'], revision=nav.get('map_revision'),
                          dense=dense, needed=needed, boxes=boxes, widths=widths)
            self.plan_geometry = cached
        dense, needed, boxes = cached['dense'], cached['needed'], cached['boxes']
        reason, box = evidence.visible(needed, boxes, scan, depth, intr, cam @ camera_to_base, {})
        widths = cached['widths']
        extra = max(widths) - TRACK_XY
        # A close live return can remove optional freedom while the original
        # narrow route remains valid. Each wheel proposal is also checked live.
        wide_live = not reason and extra > 0 and clear_path(state.trial, start, dense, laser, cloud,
                                                            extra_margin=max(widths) + evidence.reach*TRACK_YAW)
        if reason or (not wide_live and not clear_path(state.trial, start, dense, laser, cloud)):
            cause = reason or '실측 경로에 장애물 관측'
            signature = (tuple(report['goal']), nav.get('map_revision'), cause)
            self.wait_for_space(state, cause, box=box)
            if self.blocked_scan is None or self.blocked_scan[0] != signature:
                self.blocked_scan = (signature, scan['observed_s'], stamp)
                return
            if scan['observed_s'] <= self.blocked_scan[1] or stamp <= self.blocked_scan[2]:
                return
            prefix = []
            for a, b in zip(path,path[1:]):
                segment = NearGoal.path(state.trial,a,b)
                _, req, voxels, unknown = evidence.requirements(b,start=a)
                rejected, _ = evidence.visible(req,voxels,scan,depth,intr,cam @ camera_to_base,{})
                if unknown or rejected or not clear_path(state.trial,start,segment,laser,cloud):
                    self.change_route(state,report,nav,start,prefix,b,cause)
                    break
                prefix.extend(segment)
            self.blocked_scan = None
            return
        self.blocked_scan = None
        proof = dict(goal=nav['goal'], map_revision=nav.get('map_revision'), nav_path=nav['path'],
                     body_path=path, segment_tracking_xy_m=widths if wide_live else [TRACK_XY]*len(widths),
                     scan_stamp=scan['observed_s'], depth_stamp=stamp)
        with state.lock:
            if (not matches_plan(proof, state.nav2_feedback, report['goal'], state.trial.required_map_revision)
                    or time.monotonic()-proof['scan_stamp'] > .35 or time.monotonic()-stamp > .8):
                return
            state.reviewed_plan = proof
            state.cabinet_plan_wait = self.plan_wait = None
        if not prior or prior['nav_path'] != proof['nav_path']:
            state.record.write('cabinet_nav2_path_checked', **proof)

    def observe(self, state, args, saved, depth, stamp, intr, camera_to_base):
        import time
        from home_robot_tasks.stationary_localization import fresh_stationary
        from tools.run.cabinet_navigation import front_view_goals, cabinet_gap, cabinet_gap_reached, CABINET_GAP_TOLERANCE_M

        now = time.monotonic()
        with state.lock:
            face_sample = state.cabinet_face
            if (not state.nav2_control.get('review_cabinet') or state.cabinet_review is not None
                    or state.nav2_control.get('motion_active') or not state.scan_history
                    or not fresh_stationary(state.stationary_localization, now)
                    or not face_sample or face_sample['stamp'] != state.pose_stamp
                    or state.scan_stamp != state.pose_stamp or not state.sensors_ready(now)):
                return
            scan = state.scan_history[-1]
            if (scan['observed_s'] != state.scan_stamp or scan['observed_s'] <= self.last_scan
                    or stamp <= self.last_depth or abs(scan['observed_s']-stamp) > .25):
                return
            self.last_scan, self.last_depth = scan['observed_s'], stamp
            pose = list(state.pose)
            face = face_sample['face']
            laser_points, depth_points = state.scan_points, state.depth_points
        cam = np.eye(4)
        cam[:2, :2] = rotation(pose[2])
        cam[:2, 3] = pose[:2]
        cam = cam @ camera_to_base
        grid = np.asarray(saved['data']).reshape(saved['height'], saved['width'])
        import json
        from collections import Counter
        folder = Path(args.area).parent
        if self.pending is None:
            sections = {int(k): v for k,v in json.loads((folder/'upper-sections.json').read_text()).items()}
            scene = list(scene_bands(folder/state.trial.navigation_body['saved_depth_scene']))
            evidence = PathEvidence(grid, saved['origin'][:2], saved['resolution'], state.trial.navigation_body,
                                    sections, scene, pose, face)
            goals = front_view_goals(state.trial,pose,face,args.cabinet_route,geometric_only=True)
            rejected = Counter()
            cache = {}
            examples = {}
            from itertools import chain
            waypoints = intermediate_goals(state.trial, pose, face) if getattr(args, 'staged_approach', False) else ()
            self.final_review = dict(final_goal=None, rejected=rejected, examples=examples)
            for role, goal in chain((('final', g) for g in goals), (('waypoint', g) for g in waypoints)):
                if role == 'final' and self.final_review['final_goal'] is None:
                    self.final_review['final_goal'] = goal
                if role == 'waypoint':
                    # This selects only a target. The actual path needs its own
                    # positive lidar, depth, and map evidence before wheel enable.
                    self.pending = evidence, goal, None, set(), set(), role
                    return
                cells, needed, saved_boxes, unknown = evidence.requirements(goal)
                reason, key = evidence.visible(needed,saved_boxes,scan,depth,intr,cam,cache)
                if not reason and unknown:
                    reason = 'unknown_map'
                if not reason and not clear_approach(state.trial,pose,goal,laser_points,depth_points):
                    reason = 'live_obstacle'
                if reason:
                    if reason not in examples:
                        example = dict(box=key, goal=goal)
                        if key:
                            level = int(key[-1])
                            example['height_above_floor_m'] = [level*.05, (level+1)*.05]
                        examples[reason] = example
                    rejected[reason] += 1
                    continue
                self.final_review['final_goal'] = goal
                self.pending = evidence, goal, cells, needed, saved_boxes, role
                return
            if self.last_negative is None:
                self.last_negative = dict(rejected)
                return
            result = dict(goal=None, pose=pose, rejected=dict(rejected), previous=self.last_negative, examples=examples,
                          scan_stamp=self.last_scan, depth_stamp=stamp)
        else:
            evidence, goal, cells, needed, saved_boxes, role = self.pending
            body = state.trial.navigation_body
            goal_gap = cabinet_gap(goal, face, body)
            consistent = (abs(goal_gap-cabinet_gap(goal, evidence.face, body)) <= CABINET_GAP_TOLERANCE_M
                          if role == 'waypoint' else cabinet_gap_reached(goal, face, body))
            if not in_reviewed_path(evidence.pose,goal,pose) or not consistent:
                self.pending = None
                return
            reason, key = evidence.visible(needed,saved_boxes,scan,depth,intr,cam,{})
            if role != 'waypoint' and not reason and not clear_approach(state.trial,pose,goal,laser_points,depth_points):
                reason = 'live_obstacle'
            result = dict(self.final_review, goal=None, pose=evidence.pose, scan_stamp=self.last_scan, depth_stamp=stamp)
            if reason:
                # One inconsistent follow-up frame invalidates this selection.
                # Compare final and intermediate options again while still parked.
                self.pending = None
                return
            elif role == 'waypoint':
                now = time.monotonic()
                if not state.sensors_ready(now) or now-stamp > .8 or now-scan['observed_s'] > .35:
                    return
                result.update(goal=goal, role=role, goal_gap_m=goal_gap, checked_boxes=len(needed))
            else:
                # Nav2 may propose a path on this local map. Only commands inside
                # the measured tube may reach the mobile controller.
                area = dict(state.trial.area)
                feasible = area['feasible_by_yaw'].copy()
                area['feasible_by_yaw'] = feasible
                for x,y,a in NearGoal.path(state.trial,evidence.pose,goal):
                    ix,iy = np.floor((np.array([x,y])-evidence.origin)/evidence.res).astype(int)
                    if not (0 <= ix < feasible.shape[2] and 0 <= iy < feasible.shape[1]):
                        raise ValueError('재검사 경로가 지도 밖입니다.')
                    feasible[round(a/math.tau*len(feasible)) % len(feasible),iy,ix] = True
                fused = grid.copy()
                if len(cells):
                    fused[cells[:,1],cells[:,0]] = 0
                result.update(goal=goal, role='final', checked_boxes=len(needed), planning_cells=cells.tolist())
                with state.lock:
                    now = time.monotonic()
                    if not state.sensors_ready(now) or now-stamp>.8 or now-scan['observed_s']>.35:
                        return
                    state.apply_navigation_update(dict(revision=f'cabinet-{stamp:.6f}', area=area,
                        map=dict(resolution=saved['resolution'],origin=saved['origin']),fused=fused))
        with state.lock:
            state.cabinet_review = result
        state.record.write('cabinet_live_path_review', **result)
