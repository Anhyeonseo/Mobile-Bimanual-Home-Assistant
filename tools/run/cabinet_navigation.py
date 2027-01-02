"""Drive to the archived cabinet view using the pick station's existing MCU lease."""
import multiprocessing
import hashlib
import json
import math
import time
import sys
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from home_robot_tasks.base_alignment import settle_wheels
from home_robot_tasks.carry_live_inputs import ObservationNotFresh
from home_robot_tasks.navigation_trial import NearGoal, validate_navigation_body
from home_robot_tasks.stationary_localization import fresh_stationary
from home_robot_tasks.platform_preparation import arm_observed_stationary, supported_lift_is_holding

from tools.run.navigation_trial_web import ROOT, SessionRecord, State, make_trial, sensor_bridge_worker

CONFIG = ROOT / 'config/home_assistant'
ARCHIVE = Path('/home/hyper/robot/shared/diagnostics')
DRIVER = Path('/home/hyper/robot/shared/runtime/s4-lidar-timing/install/hls_lfcd_lds_driver/lib/hls_lfcd_lds_driver/hlds_laser_publisher')


LDS_PORT = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'


def recorded_file(route, role, archive):
    source = route['files'][role]
    path = archive / source['path']
    if hashlib.sha256(path.read_bytes()).hexdigest() != source['sha256']:
        raise ValueError(f'수납장 관측 위치와 지도 파일이 일치하지 않습니다 ({role})')
    return path


def map_preview():
    route = json.loads((CONFIG / 'cabinet_navigation.json').read_text())
    saved = json.loads(recorded_file(route, 'map', ARCHIVE).read_text())
    return dict(grid={k:saved[k] for k in ('width','height','resolution','origin','data')},
                view=route['view_xy_yaw'], cabinet=route['support_anchor_xy_m'])


def localize_start(ctx, upper_scene=None):
    import signal
    route = json.loads((CONFIG/'cabinet_navigation.json').read_text())
    folder = ctx.folder/'navigation'
    folder.mkdir(parents=True, exist_ok=True)
    result = folder/'global-localization.json'
    ctx.progress('라이다 스캔으로 저장 지도에서 출발 위치·방향 추정 중')
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    env['PYTHONPATH'] = os.pathsep.join([str(ROOT), str(ROOT/'ros2_ws/src/home_robot_tasks'), env.get('PYTHONPATH','')])
    cmd = [sys.executable, '-m', 'tools.run.cabinet_localization',
           recorded_file(route, 'map', ARCHIVE), recorded_file(route, 'visibility', ARCHIVE),
           DRIVER, LDS_PORT, result.resolve()]
    if upper_scene is not None:
        cmd.append(upper_scene)
    with (folder/'global-localization.log').open('w') as log, subprocess.Popen(
            cmd, cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True) as process:
        try:
            while process.poll() is None:
                ctx.pause(.05)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
        if process.wait() or not result.exists():
            raise ValueError('라이다 출발 위치를 확정하지 못했습니다. '+str(log.name))
    return json.loads(result.read_text())['initial_pose']


def load_route(seed, output, archive=ARCHIVE):
    """Bind the recorded viewpoint to the exact occupancy, visibility and clearance grids."""
    route = json.loads((CONFIG / 'cabinet_navigation.json').read_text())
    files = {role: recorded_file(route, role, archive) for role in ('map', 'visibility', 'area')}
    args = SimpleNamespace(**files, initial_pose=seed, output=output, driver=DRIVER,
        lidar_port=LDS_PORT,
        station_navigation=True, nav2=True, nav2_distance=1.2, nav2_goal=route['view_xy_yaw'], camera_mode='wide',
        manipulation_alignment=False, fine_alignment=False, furniture_navigation=None)
    with np.load(args.area, allow_pickle=False) as saved:
        area = dict(saved)
    body = validate_navigation_body(json.loads((CONFIG/'navigation_body.fixed.json').read_text()), area, args.map)
    geometry = json.loads((CONFIG/'s4_base.nominal.json').read_text())
    trial = make_trial(args, geometry, area, body)
    if not trial.map_free(args.nav2_goal):
        raise ValueError('수납장 관측 위치에 차체를 정차할 공간이 없습니다.')
    return args, trial


def cabinet_front(points, pose, anchor, view_yaw, *, lidar_xy=None, range_min=.25):
    """Fit the observed cabinet plane, including collinear fragments of the same face."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or len(points) < 10:
        return None
    world = points @ np.array([[c, s], [-s, c]]) + pose[:2]
    direction = np.array([math.cos(view_yaw), math.sin(view_yaw)])
    tangent = np.array([-direction[1], direction[0]])
    # The historical anchor labels the cabinet, not a precise edge or a stop.
    anchor = np.asarray(anchor, dtype=float)
    relative = world - anchor
    indices = np.flatnonzero((abs(relative @ direction) <= .14) & (abs(relative @ tangent) <= .40))
    groups = []
    for run in np.split(indices, np.flatnonzero((np.diff(indices) != 1) |
                        (np.linalg.norm(np.diff(world[indices], axis=0), axis=1) > .055)) + 1):
        if len(run) < 10:
            continue
        cloud = world[run]
        center = cloud.mean(axis=0)
        _, _, axes = np.linalg.svd(cloud-center, full_matrices=False)
        residual = (cloud-center) @ axes[1]
        # A few mixed rays at a drawer edge should not tilt the whole face.
        inliers = abs(residual-np.median(residual)) <= .02
        if inliers.mean() < .85:
            continue
        cloud = cloud[inliers]
        center = cloud.mean(axis=0)
        _, _, axes = np.linalg.svd(cloud-center, full_matrices=False)
        normal = axes[1] if axes[1] @ direction > 0 else -axes[1]
        side = np.array([-normal[1], normal[0]])
        lateral = (cloud-anchor) @ side
        residual = np.abs((cloud-center) @ normal)
        if (normal @ direction < math.cos(math.radians(25)) or np.max(residual) > .025
                or np.ptp(lateral) < .055
                or np.dot(center-pose[:2], normal) <= 0):
            continue
        # One ray on a drawer edge can split a flat face. Near the cabinet
        # the LDS minimum range also leaves a geometrically bounded gap.
        max_gap = .055
        if lidar_xy is not None:
            sensor = np.asarray(lidar_xy) @ np.array([[c,s],[-s,c]]) + pose[:2]
            perpendicular = abs((center-sensor) @ normal)
            max_gap += 2 * math.sqrt(max(0.,range_min**2 - perpendicular**2))
        for group in groups:
            previous = np.vstack(group)
            previous_lateral = (previous-anchor) @ side
            gap = max(lateral.min()-previous_lateral.max(), previous_lateral.min()-lateral.max())
            if gap <= max_gap and np.max(np.abs((previous-center) @ normal)) <= .015:
                group.append(cloud)
                break
        else:
            groups.append([cloud])
    matches = []
    for group in groups:
        cloud = np.vstack(group)
        center = cloud.mean(axis=0)
        _, _, axes = np.linalg.svd(cloud-center, full_matrices=False)
        normal = axes[1] if axes[1] @ direction > 0 else -axes[1]
        side = np.array([-normal[1], normal[0]])
        lateral = (cloud-anchor) @ side
        if (sum(np.ptp(part @ side) for part in group) < .20 or lateral.min() > .05 or lateral.max() < -.05
                or np.max(np.abs((cloud-center) @ normal)) > .025):
            continue
        offset = float((center-anchor) @ normal)
        matches.append(dict(lateral_m=[float(lateral.min()), float(lateral.max())], point=(anchor+offset*normal).tolist(), yaw=math.atan2(normal[1], normal[0]),
                            span_m=float(np.ptp(lateral)), rays=len(cloud)))
    return matches[0] if len(matches) == 1 else None


CABINET_PARK_GAP_M = .06
CABINET_GAP_TOLERANCE_M = .02


def base_outline(body):
    if 'base_footprint_xy_m' in body:
        return np.asarray(body['base_footprint_xy_m'])
    # Earlier upper-travel captures stored the fixed body apart from the arms.
    if body.get('mode') == 'measured_upper_travel':
        return np.asarray(body['self_mask_xy_m'])
    return np.asarray(body['footprint_xy_m'])


def cabinet_gap(pose, face, body):
    """Normal distance from the front support of the unpadded base to the lidar face."""
    yaw = face['yaw']
    normal = np.array([math.cos(yaw), math.sin(yaw)])
    relative = yaw - pose[2]
    support = base_outline(body) @ [math.cos(relative), math.sin(relative)]
    return float((np.asarray(face['point'])-pose[:2]) @ normal - support.max())


def cabinet_gap_reached(pose, face, body, target_gap_m=CABINET_PARK_GAP_M):
    if target_gap_m is None or not math.isfinite(target_gap_m):
        return False
    gap = cabinet_gap(pose, face, body)
    return (gap + 1e-9 >= body.get('clearance_m', 0.)
            and abs(gap-target_gap_m) <= CABINET_GAP_TOLERANCE_M + 1e-9)


def parking_gap_target(args):
    if getattr(args, 'lidar_navigation', False):
        return getattr(args, 'park_gap_target_m', None)
    return CABINET_PARK_GAP_M


def obstacle_stop_is_arrival(args, trial_state, pose, face, body):
    """A final-leg lidar stop already inside the parking tolerance ends the approach.

    The wheels are already commanded to zero. This only replaces the abort with
    SETTLING; the stationary lidar check after park still has to re-measure the
    cabinet face and the gap before the object search starts.
    """
    # 12-01 record: a lidar recheck longer than 2 s set resume_required while the
    # state stayed WAITING_SENSOR. Browser loss is never treated as arrival.
    if (trial_state not in ('WAITING_SENSOR', 'WAITING_OBSTACLE') or pose is None or face is None
            or not getattr(args, 'lidar_navigation', False)
            or getattr(args, 'follow_cabinet_face', False)
            or getattr(args, 'replan_from_park', False)
            or getattr(args, 'waypoint_gap', None) is not None):
        return False
    return demo_gap_ok(pose, face, body, parking_gap_target(args))


def demo_gap_ok(pose, face, body, target_gap_m):
    """Normal mode: the strict 6 ± 2 cm park. Demo mode: within 5 cm of target."""
    from home_robot_tasks import demo_mode
    if not demo_mode.enabled():
        return cabinet_gap_reached(pose, face, body, target_gap_m)
    if target_gap_m is None or not math.isfinite(target_gap_m):
        return False
    gap = cabinet_gap(pose, face, body)
    return gap + 1e-9 >= body.get('clearance_m', 0.) and abs(gap-target_gap_m) <= demo_mode.PARK_GAP_TOLERANCE_M


def front_view_goals(trial, pose, face, route, *, geometric_only=False, lidar_dock=None):
    """Park where the near camera can see the top before choosing a pick pose."""
    from home_robot_tasks.camera_evidence import load_capture_profile
    if lidar_dock is not None:
        yield from lidar_dock.parking_goals(trial, pose)
        return
    profile, metadata = load_capture_profile(ROOT, 'near')
    tf = np.asarray(profile['base_from_optical'])
    intr = metadata['sdk_calibration']['color_intrinsics']
    yaw = face['yaw']
    normal = np.array([math.cos(yaw), math.sin(yaw)])
    side = np.array([-normal[1], normal[0]])
    point = np.asarray(face['point'])
    low, high = face['lateral_m']
    resolution = float(trial.area['resolution_m'])
    # Use the observed cabinet frontage to frame a patch just inside its edge.
    patch_offsets = np.array([-resolution, 0., resolution])
    body = trial.navigation_body
    z = route['table_height_m'] + profile['ground_z_m']
    outline = np.asarray(body['padded_outline_xy_m'])
    # The solid cabinet face ends at the tabletop. Keep lower components and
    # their clearance in this plane check; the map and live sweep still check
    # all components against obstacles along the actual route.
    if 'component_z_base_m' in body:
        low_parts = [poly for poly, (bottom, _) in zip(body['component_footprints'], body['component_z_base_m'], strict=True)
                     if bottom <= z + body['clearance_m']]
        if low_parts:
            from home_robot_tasks.nav2_trial import offset_convex_footprint
            outline = np.vstack([offset_convex_footprint(poly, body['clearance_m']) for poly in low_parts])
    def can_observe(goal):
        xy = np.asarray(goal[:2])
        distance = (point-xy) @ normal
        angle = goal[2]
        rot = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
        if (not low <= (xy-point) @ side <= high or not cabinet_gap_reached(goal, face, trial.navigation_body)
                or distance <= max(outline @ (rot.T @ normal))):
            return False
        if not geometric_only and not trial.map_free(goal):
            return False
        # A side slot observes the real top directly ahead of it. The
        # historical landmark names the cabinet, not the eraser position.
        center = np.clip((xy-point) @ side, low+resolution, high-resolution)
        patch = point + resolution*normal + (center+patch_offsets)[:, None]*side
        body_points = np.column_stack(((patch-xy) @ rot, np.full(len(patch), z)))
        optical = (body_points-tf[:3,3]) @ tf[:3,:3]
        if (optical[:,2] <= 0).any():
            return False
        u = intr['fx']*optical[:,0]/optical[:,2]+intr['ppx']
        v = intr['fy']*optical[:,1]/optical[:,2]+intr['ppy']
        return bool(((0 <= u) & (u < intr['width']) & (0 <= v) & (v < intr['height'])).all())

    if abs(math.remainder(yaw-pose[2], math.tau)) > trial.maximum_turn:
        return
    step = min(resolution/2, CABINET_GAP_TOLERANCE_M/2)
    hull = base_outline(trial.navigation_body)
    lateral = np.clip((np.asarray(pose[:2])-point) @ side, low, high)
    options = []
    headings = [yaw]
    offsets = (0., step, -step, CABINET_GAP_TOLERANCE_M, -CABINET_GAP_TOLERANCE_M)
    if abs(math.remainder(yaw-pose[2], math.tau)) <= trial.arrival_yaw:
        if can_observe(pose):
            yield list(pose)
        headings.append(pose[2])
    for heading in set(headings):
        relative = yaw-heading
        preferred = max(hull @ [math.cos(relative), math.sin(relative)]) + CABINET_PARK_GAP_M
        for offset_m in offsets:
            for offset in np.unique(np.r_[lateral, 0., np.arange(low,high+step/2,step)]):
                xy = point - (preferred+offset_m)*normal + offset*side
                travel = math.dist(pose[:2], xy)
                if travel <= trial.distance:
                    options.append((abs(offset_m), travel,[*xy.tolist(), heading]))
    seen = set()
    detours = []
    for _, _, goal in sorted(options):
        cell = tuple(np.floor((np.asarray(goal[:2])-trial.area['origin_xy_m'])/resolution).astype(int))
        cell = (*cell,goal[2])
        if cell in seen or not can_observe(goal):
            continue
        if geometric_only or all(trial.map_free(p) for p in NearGoal.path(trial, pose, goal)):
            seen.add(cell)
            yield goal
        else:
            detours.append((cell, goal))
    # A blocked straight segment can still have a Nav2 route around it.
    # These are planner goals only. The real path and every commanded
    # velocity still go through the normal lidar/depth checks.
    for cell, goal in detours:
        if cell not in seen:
            seen.add(cell)
            yield goal


def archived_front_goals(area_path, body, limits, pose, face, route):
    # Only map geometry crosses the process boundary. The Jetson serial owner
    # must continue refreshing interlocks even during Python/NumPy imports.
    with np.load(area_path, allow_pickle=False) as saved:
        trial = SimpleNamespace(area=dict(saved), navigation_body=body, **limits)
    trial.map_free = lambda candidate: NearGoal.map_free(trial, candidate)
    return list(front_view_goals(trial, pose, face, route))


def navigate_upper_front(ctx, hardware, args, trial):
    route = json.loads((CONFIG/'cabinet_navigation.json').read_text())
    origin = args.initial_pose
    if math.dist(origin[:2], route['view_xy_yaw'][:2]) > .35:
        origin = drive_to_view(ctx, hardware, args, trial)
    options = SimpleNamespace(**vars(args))
    options.output = args.output/'cabinet-front'
    options.output.mkdir()
    options.initial_pose = origin
    options.nav2_goal = origin
    options.manipulation_alignment = True
    options.cabinet_route = route
    options.cabinet_front_prior = [route['support_anchor_xy_m'], route['view_xy_yaw'][2]]
    options.nav2_distance = .65
    geometry = json.loads((CONFIG/'s4_base.nominal.json').read_text())
    ctx.progress('라이다로 수납장 앞면 확인 · 가장 가까운 정차점 탐색')
    options.staged_approach = True
    options.arrival_xy = CABINET_GAP_TOLERANCE_M
    align = make_trial(options, geometry, trial.area, trial.navigation_body)
    with navigation_workers(ctx, hardware, options, align) as workers:
        corrected = False
        previous_replan_pose = None
        for leg in range(1 + math.ceil(options.nav2_distance/.05) + 1):
            options.waypoint_gap = None
            options.park_gap_target_m = None
            options.allow_gap_correction = not corrected
            options.correct_park_gap = False
            options.replan_from_park = False
            options.approach_prior_face = None
            if leg:
                align = make_trial(options, geometry, trial.area, trial.navigation_body)
                state, _, _ = workers
                with state.lock:
                    state.trial = align
                    state.begin_cabinet_leg(leg, options.cabinet_front_prior)
                    state.record.write('cabinet_leg_started', leg=leg, pose=options.initial_pose)
            pose = drive_navigation_leg(ctx, hardware, options, align, *workers)
            if options.replan_from_park or options.waypoint_gap is not None:
                prior = options.approach_prior_face
                if options.replan_from_park:
                    gap = cabinet_gap(pose, prior, trial.navigation_body)
                    if (previous_replan_pose is not None and
                            cabinet_gap(previous_replan_pose, prior, trial.navigation_body)-gap < CABINET_GAP_TOLERANCE_M):
                        raise ValueError('재계획 후에도 같은 구간을 통과할 바퀴 명령을 확인하지 못했습니다.')
                    previous_replan_pose = pose
                options.initial_pose = options.nav2_goal = pose
                options.cabinet_front_prior = [prior['point'], prior['yaw']]
                options.leg_label = f'cabinet-waypoint-{leg+1}'
                ctx.progress('경유 정차 확인 · 수납장 앞 최종 정차점까지 경로 재계획')
                continue
            if not options.correct_park_gap:
                args.observed_cabinet_face = options.observed_cabinet_face
                gap = cabinet_gap(pose, args.observed_cabinet_face, trial.navigation_body)
                args.park_gap_target_m = parking_gap_target(options)
                if not demo_gap_ok(pose, args.observed_cabinet_face, trial.navigation_body, args.park_gap_target_m):
                    raise ValueError('물체 촬영 전 최종 정차 간격을 확인하지 못했습니다.')
                if getattr(args, 'lidar_navigation', False):
                    from tools.run.cabinet_lidar import load_dock
                    args.cabinet_route = route
                    trial.area = align.area
                    trial.cabinet_dock = ctx.wait(hardware.jobs.submit(load_dock,args,pose,args.observed_cabinet_face))
                ctx.progress(f'수납장 앞 최종 정차 확인 · 베이스 앞끝 {100*gap:.1f}cm · 물체 탐색 시작')
                return pose
            options.initial_pose = options.nav2_goal = pose
            corrected = True
            options.leg_label = 'cabinet-gap-correction'
            options.cabinet_front_prior = [options.observed_cabinet_face['point'], options.observed_cabinet_face['yaw']]
            ctx.progress('정차 후 측정한 수납장 간격으로 접근 위치 보정')
    raise RuntimeError('수납장 앞 최종 정차 간격 확인 실패')


@contextmanager
def navigation_workers(ctx, hardware, args, trial):
    """Keep localization, Nav2 and the geometry worker alive across parked approach legs."""
    record = SessionRecord(args.output)
    state = State(trial, record)
    state.record = record
    state.async_corridor = state.controller_ready = True
    with ThreadPoolExecutor(max_workers=1) as pool:
        geometry = ProcessPoolExecutor(max_workers=1, mp_context=multiprocessing.get_context('spawn'))
        bridge = pool.submit(sensor_bridge_worker, state, args)
        def close_workers():
            # Queued behind the sensor bridge. Process join and log fsync can each block.
            try:
                bridge.result()
            finally:
                try:
                    geometry.shutdown(wait=True, cancel_futures=True)
                finally:
                    record.close()
        try:
            yield state, bridge, geometry
        except BaseException:
            hardware.abort()
            raise
        finally:
            failed = sys.exc_info()[0] is not None
            state.closed.set()
            hardware.base_moving = False
            closed = pool.submit(close_workers)
            if failed or hardware.stopped:
                closed.result()
            else:
                try:
                    ctx.wait(closed)
                except BaseException:
                    hardware.abort()
                    raise


def drive_to_view(ctx, hardware, args, trial):
    with navigation_workers(ctx, hardware, args, trial) as workers:
        return drive_navigation_leg(ctx, hardware, args, trial, *workers)


def drive_navigation_leg(ctx, hardware, args, trial, state, bridge, geometry_pool):
    """LDS/D415/Nav2 run in the original sensor process. Only this thread writes wheels."""
    from tools.run.cabinet_path_review import matches_plan, ReviewedSweepGate
    mobile = hardware.mobile
    upper = getattr(args, 'navigation_body', None) is not None
    if hardware.guard.supported_top != upper or (not upper and abs(hardware.guard.current_height) > .003):
        raise ValueError('현재 리프트 기준과 경로를 검사한 자세가 다릅니다.')
    capabilities = mobile.status().capabilities
    if not capabilities & 8:
        raise ValueError('주행 후 같은 세션에서 주차를 확인할 수 없는 제어기입니다.')
    scales = json.loads((CONFIG/'s4_commissioning.pending.json').read_text())[
        'measurement_inputs']['wheel_geometry_and_raw_speed_scale']['candidate_raw_per_encoder_rad_s']
    if len(scales) != 3 or not all(math.isfinite(v) and v > 0 for v in scales):
        raise ValueError('바퀴 속도 환산값을 확인할 수 없습니다.')
    record = state.record
    state.front_goal_selected = not (getattr(args, 'cabinet_route', None)
                                         and not getattr(args, 'follow_cabinet_face', False))
    def publish_navigation(update):
        if getattr(args, 'waypoint_gap', None) is not None:
            kind = '중간 정차점'
        elif getattr(args, 'follow_cabinet_face', False):
            kind = '물체 정렬점'
        elif getattr(args, 'cabinet_route', None):
            kind = '수납장 최종 정차점'
        else:
            kind = '수납장 관측점'
        face = update.pop('face')
        if upper and update['pose']:
            update['base_outline'] = base_outline(trial.navigation_body).tolist()
        if face and update['pose'] and upper:
            update['face'] = face['face']
            update['gap_m'] = cabinet_gap(update['pose'], face['face'], trial.navigation_body)
        if not state.front_goal_selected:
            update.update(goal=[], path=[], waiting='정차 후보와 접근 공간 검사 중')
        report = state.cabinet_review or {}
        if report.get('final_goal'):
            update['final_goal'] = report['final_goal']
            update['final_rejections'] = report.get('rejected', {})
            if report.get('role') == 'final':
                update['goal_gap_m'] = report.get('goal_gap_m')
        elif state.front_goal_selected and kind == '수납장 최종 정차점':
            update['final_goal'] = update.get('goal')
        update.update(kind=kind, leg=getattr(args, 'leg_label', args.output.name))
        with ctx.station.lock:
            ctx.station.data['current']['navigation'] = update

    state.navigation_observer = publish_navigation
    def observe():
        ctx.check()
        lift = hardware.observe_preparation()
        target = hardware.guard.top_reference['target_um'] if upper else 0
        if not supported_lift_is_holding(lift) or abs(lift.height_um-target) > 2000:
            raise RuntimeError('주행 중 리프트 높이 유지 확인 실패')
        if upper:
            from home_robot_tasks.pick_calibration import check_top_sample
            ref = hardware.guard.top_reference
            if lift.boot_id != ref['boot_id'] or lift.session != ref['lift_session'] or lift.target_um != target:
                raise RuntimeError('주행 중 상단 등록 세션이 바뀌었습니다.')
            check_top_sample(lift, anchor_raw=ref['position_raw'], board=hardware.guard.board)
        return lift

    zero_since = None
    motion_since = None
    last_encoder_s = -math.inf
    previous_positions = None
    displacement = [0, 0, 0]
    def record_wheels(reply, sent, command):
        nonlocal motion_since, last_encoder_s, previous_positions
        if any(command) and motion_since is None:
            motion_since = sent
        elapsed = None if motion_since is None else round((sent - motion_since) * 1000)
        if not any(command):
            motion_since = None
        starting = any(command) and sent == motion_since
        stopping = not any(command) and elapsed is not None
        if sent - last_encoder_s < .10 and not (starting or stopping):
            return
        last_encoder_s = sent
        positions = None
        if capabilities & 16:
            snapshot = hardware.transport.stationary_platform()
            if snapshot['present_mask'] & 7 == 7 and max(snapshot['sample_age_ms'][:3]) <= 250:
                positions = snapshot['positions_raw'][:3]
                if previous_positions is not None:
                    for i, position in enumerate(positions):
                        displacement[i] += (position - previous_positions[i] + 2048) % 4096 - 2048
            previous_positions = positions
        record.write('wheel_sample', command=command, feedback=reply.velocity_raw[:3],
                     sample_tick_ms=reply.feedback_tick_ms, continuous_command_ms=elapsed,
                     positions_raw=positions, displacement_raw=displacement if positions is not None else None,
                     encoder_tick_ms=snapshot['firmware_tick_ms'] if positions is not None else None,
                     encoder_sample_age_ms=snapshot['sample_age_ms'][:3] if positions is not None else None)

        return snapshot if positions is not None else None

    def wheels(reply, sent, command=None):
        nonlocal zero_since
        if not reply.feedback_is_fresh(250):
            return
        # A fresh disabled mobile session cannot issue a wheel target. Its
        # quiet interval lets the lidar collect raw scan matches even when a
        # servo speed byte flickers. Final park admission still requires all flags.
        unarmed = (upper and command is None and reply.state == 0 and reply.session == 0
                   and reply.reason == 0 and reply.feedback_is_fresh(200)
                   and max(map(abs, reply.velocity_raw[:3])) <= 50)
        zero_target = unarmed or (command is not None and not any(command))
        zero_since = (zero_since or sent) if zero_target else None
        age = ((reply.mcu_tick_ms - reply.feedback_tick_ms) & 0xffffffff) / 1000
        twist = trial.geometry.body_twist(tuple(v / s for v, s in zip(reply.velocity_raw[:3], scales)))
        with state.lock:
            state.wheel_observation = dict(observed_s=sent-age, twist=twist,
                zero_command_elapsed_s=sent-zero_since if zero_since else 0.,
                feedback_tick_ms=reply.feedback_tick_ms, boot_id=reply.boot_id)

    def wait_at_zero(now):
        ctx.check()
        zero = (0, 0, 0, 0)
        reply = mobile.velocity(zero, lifetime_ms=150)
        if not reply.ready_for_motion(mobile.session, 250):
            raise RuntimeError('관측 재확인 중 바퀴 정지 명령 거부')
        wheels(reply, now, zero)
        record_wheels(reply, now, zero)
        return reply

    deadline = time.monotonic() + 90
    recovery_deadline = deadline + 90
    reviewed_revision = None
    recheck_start = False
    checking_arrival = False
    measure_front = bool(getattr(args, 'cabinet_front_prior', None))
    front_required = measure_front and not getattr(args, 'follow_cabinet_face', False)
    lidar_dock = bool(getattr(args,'lidar_navigation',False) and measure_front)
    if lidar_dock:
        state.review_cabinet = True
    face = getattr(args, 'observed_cabinet_face', None)
    front_bound = False
    last_face = None
    goals = None
    goal_search = None
    candidate_count = 0
    while True:
        ctx.service()
        if bridge.done():
            bridge.result()
            raise RuntimeError('지도 주행 센서가 종료됐습니다.')
        sent = time.monotonic()
        parked_status = mobile.status()
        wheels(parked_status, sent)
        with state.lock:
            # A single boundary-cell match can change between stationary
            # scans. Use the existing preparation window for a new fix.
            blocked_start = (upper and state.pose is not None and
                             not trial.map_free(state.pose))
            recheck_start |= blocked_start
            stable = not recheck_start or fresh_stationary(state.stationary_localization, sent,
                revision=trial.required_map_revision)
            stationary = fresh_stationary(state.stationary_localization, sent, revision=trial.required_map_revision)
            if goal_search is not None and goal_search.done():
                goals = iter(goal_search.result())
                goal_search = None
            if (front_required and not front_bound and not state.review_cabinet
                    and goals is None and goal_search is None):
                sample = state.cabinet_face
                if (stationary and sample and sample['stamp'] == state.pose_stamp == state.scan_stamp
                        and 0 <= sent-sample['stamp'] <= .35 and state.sensors_ready(sent)):
                    face = sample['face']
                    if (last_face and sample['stamp'] > last_face['stamp']
                            and sample['stamp']-last_face['stamp'] <= .5
                            and math.dist(face['point'], last_face['face']['point']) <= trial.arrival_xy
                            and abs(math.remainder(face['yaw']-last_face['face']['yaw'], math.tau)) <= trial.arrival_yaw):
                        record.write('cabinet_front_observed', scan=sample, pose=state.pose,
                                     gap_m=cabinet_gap(state.pose, face, trial.navigation_body))
                        # Exhausting even an empty generator can exceed the MCU service period.
                        limits = {key: getattr(trial, key) for key in ('distance','maximum_turn','arrival_yaw')}
                        goal_search = geometry_pool.submit(archived_front_goals, args.area,
                            trial.navigation_body, limits, tuple(state.pose), face, args.cabinet_route)
                    last_face = sample
                if goals is None and sent >= deadline:
                    raise ValueError('정지 라이다 관측에서 수납장 앞면을 구분하지 못했습니다.')
            if goal_search is not None and sent >= deadline:
                raise TimeoutError('수납장 정차 후보 계산 시간 초과')
            if state.review_cabinet and trial.required_map_revision != reviewed_revision:
                reviewed_revision = trial.required_map_revision
                deadline = min(recovery_deadline, sent + 90)
            if state.review_cabinet and front_bound and state.cabinet_review and state.cabinet_review['goal'] != args.nav2_goal:
                deadline = min(recovery_deadline, sent + 90)
                # The stationary reviewer nominated a shorter or different stop.
                state.front_goal_selected = front_bound = False
                goals = None
                checking_arrival = False
            if state.review_cabinet and not front_bound:
                report = state.cabinet_review
                if report is None or not stationary:
                    if sent >= deadline:
                        raise ValueError('정차 중 수납장 접근 경로를 확인하지 못했습니다.')
                elif report['goal'] is None:
                    raise ValueError('수납장 접근 경로 재검사 · 통과 후보 없음 · '+str(report['rejected']))
                elif state.sensors_ready(sent) and (report.get('role') == 'waypoint' or state.navigation_update):
                    sample = state.cabinet_face
                    if (sample and sample['stamp'] == state.pose_stamp == state.scan_stamp
                            and (abs(cabinet_gap(report['goal'], sample['face'], trial.navigation_body)
                                     - report['goal_gap_m']) <= CABINET_GAP_TOLERANCE_M
                                 if report.get('role') == 'waypoint' or lidar_dock else
                                 cabinet_gap_reached(report['goal'], sample['face'], trial.navigation_body))):
                        last_face = sample
                        face = sample['face']
                        if report.get('role') == 'waypoint':
                            args.waypoint_gap = report['goal_gap_m']
                            ctx.progress('최종점 접근 중 · 경유점까지 주행')
                        elif lidar_dock:
                            args.waypoint_gap = None
                            if not getattr(args,'follow_cabinet_face',False):
                                args.park_gap_target_m = report['goal_gap_m']
                            ctx.progress(f'정차 후보 간격 {args.park_gap_target_m*100:.1f}cm · Nav2 경로 검사')
                        goals = iter([report['goal']])
            rejected = state.nav2_feedback.get('rejected_goal')
            if goals is not None and (not front_bound or (not state.review_cabinet and rejected == args.nav2_goal)):
                if front_bound:
                    record.write('cabinet_front_unreachable', goal=rejected,
                                 reason=state.nav2_feedback.get('wait_reason'))
                goal = next(goals, None)
                if goal is None:
                    if not state.review_cabinet:
                        state.review_cabinet = True
                        state.front_goal_selected = front_bound = False
                        ctx.progress('최종 접근 경로 대기 · 중간 정차점과 통과 공간 검사')
                        goals = None
                        record.write('cabinet_live_path_review_requested', pose=state.pose)
                        continue
                    raise ValueError(f'수납장 앞에서 통과 경로를 찾지 못했습니다 (검토 후보 {candidate_count}곳).')
                candidate_count += 1
                trial.target_pose = tuple(goal)
                state.path = trial.plan(state.pose)
                args.nav2_goal = goal
                checking_arrival = False
                state.front_goal_selected = front_bound = True
                record.write('cabinet_front_goal', scan=last_face, goal=goal, pose=state.pose,
                             candidate=candidate_count)
            at_view = (upper and (not args.manipulation_alignment or front_bound) and state.pose is not None
                       and math.dist(state.pose[:2], args.nav2_goal[:2]) <= trial.arrival_xy
                       and abs(math.remainder(state.pose[2]-args.nav2_goal[2], math.tau)) <= trial.arrival_yaw)
            if at_view and measure_front:
                live = state.cabinet_face
                at_view = bool(getattr(args,'waypoint_gap',None) is None
                               and live and live['stamp'] == state.pose_stamp == state.scan_stamp
                               and state.sensors_ready(sent)
                               and demo_gap_ok(state.pose, live['face'], trial.navigation_body, parking_gap_target(args)))
            if at_view and not checking_arrival:
                record.write('checking_observation_pose', pose=list(state.pose), goal=args.nav2_goal)
                checking_arrival = True
            if checking_arrival and stationary and not at_view:
                checking_arrival = False
            if (at_view and not blocked_start and stationary and parked_status.state == 0
                    and parked_status.session == 0 and parked_status.reason == 0
                    and parked_status.flags == 31 and parked_status.feedback_is_fresh(200)):
                hardware.guard.require_fresh(sent)
                parked_pose = list(state.pose)
                if measure_front:
                    args.observed_cabinet_face = live['face']
                    if lidar_dock:
                        args.waypoint_gap = None
                        args.replan_from_park = False
                    record.write('cabinet_gap_confirmed', gap_m=cabinet_gap(parked_pose, live['face'], trial.navigation_body))
                record.write('already_parked', pose=parked_pose, goal=args.nav2_goal,
                             boot_id=parked_status.boot_id, nonzero_commands=0)
                return parked_pose
            approved = state.reviewed_plan
            path_ready = not state.review_cabinet
            if state.review_cabinet:
                if lidar_dock:
                    report = state.cabinet_review or {}
                    path_ready = (report.get('goal') == args.nav2_goal and bool(report.get('checked_path'))
                                  and state.nav2_feedback.get('goal') == args.nav2_goal
                                  and state.nav2_feedback.get('map_revision') == trial.required_map_revision
                                  and report['checked_path'] == state.nav2_feedback.get('path'))
                else:
                    path_ready = (matches_plan(approved,state.nav2_feedback,args.nav2_goal,trial.required_map_revision)
                                  and 0 <= sent-approved['scan_stamp'] < .35 and 0 <= sent-approved['depth_stamp'] < .8)
            if path_ready and (not front_required or front_bound) and not checking_arrival and not blocked_start and stable and state.snapshot()['ready']:
                if getattr(args, 'manipulation_alignment', False) and not front_required and (
                        math.dist(state.pose[:2], args.initial_pose[:2]) > trial.arrival_xy or
                        abs(math.remainder(state.pose[2]-args.initial_pose[2], math.tau)) > trial.arrival_yaw):
                    raise ValueError('재측정한 출발 자세와 물체를 촬영한 자세가 일치하지 않습니다.')
                trial.start(sent, state.pose, operator_confirmed=True)
                record.write('started', pose=state.pose, goal=trial.goal)
                if lidar_dock and getattr(args,'waypoint_gap',None) is None:
                    label = '지우개 좌우 정렬' if getattr(args,'follow_cabinet_face',False) else '수납장 최종 정차점까지 주행'
                    ctx.progress(f'{label} · 목표 간격 {args.park_gap_target_m*100:.1f}cm')
                break
            if sent >= deadline:
                if checking_arrival:
                    raise ValueError('관측점 부근에서 정지 위치를 확인하지 못했습니다. 바퀴 명령 0회.')
                if blocked_start or not stable:
                    raise ValueError('현재 라이다 위치에서 상단 양팔 주행 여유가 지도와 겹칩니다.')
                depth_error = None if getattr(args,'lidar_navigation',False) else state.depth_error
                raise RuntimeError('지도 주행 준비 실패 · ' + str(state.error or state.scan_error or depth_error or state.nav2_feedback.get('error') or state.cabinet_plan_wait or state.nav2_feedback.get('wait_reason') or 'Nav2 경로 대기'))
        ctx.pause(.03)
    hardware.base_moving = True
    arm_observed_stationary(observe, mobile, session=mobile.sequence+1, timeout_s=15.,
        on_sample=lambda **row: record.write('departure_sample', **row),
        on_deferred=lambda reply: record.write('departure_arm_deferred', reply=reply))
    record.write('departure_armed', session=mobile.session)
    previous = time.monotonic()
    nonzero_commands = 0
    previous_command = None
    hold_wait = None
    sweep_gate = ReviewedSweepGate()
    while True:
        try:
            observe()
        except ObservationNotFresh as error:
            now = time.monotonic()
            # Only a timing rejection can enter this branch. A rejected
            # zero, a posture change or a controller fault still aborts.
            if hold_wait is None:
                hold_wait = now
                record.write('arm_observation_wait', reason=str(error))
                with state.lock:
                    if trial.resume_required or trial.state not in ('RUNNING', 'WAITING_SENSOR'):
                        raise
                    trial.pause(now, 'WAITING_SENSOR')
                    trial.sensor_wait_scan = state.scan_stamp
            elif now-hold_wait >= .25:
                raise
            wait_at_zero(now)
            previous_command = (0, 0, 0, 0)
            previous = now
            continue
        if hold_wait is not None:
            now = time.monotonic()
            if now-hold_wait >= .25:
                raise TimeoutError('주행 재개 전 팔·바퀴 정지 관측 시간 초과')
            reply = wait_at_zero(now)
            previous = now
            age = ((reply.mcu_tick_ms-reply.feedback_tick_ms) & 0xffffffff)/1000
            if now-age <= hold_wait or any(reply.velocity_raw):
                continue
            record.write('arm_observation_recovered', elapsed_ms=(now-hold_wait)*1000)
            hold_wait = None
        if bridge.done():
            bridge.result()
            raise RuntimeError('주행 센서 연결 종료')
        ctx.check()
        with state.lock:
            now = time.monotonic()
            if now-previous > .2:
                raise RuntimeError('바퀴 명령 주기 지연')
            previous = now
            previous_state = trial.state
            hits = state.corridor_hits()
            corridor = state.corridor_observation or {}
            checked_twist = corridor.get('nav_twist')
            proposal = corridor.get('proposal')
            command = trial.command(now, state.pose, state.pose_stamp, scan_stamp=state.scan_stamp,
                sensors_fresh=hits is not None, corridor_clear=hits is not None and not any(hits.values()),
                checked_twist=checked_twist, checked_proposal=proposal,
                lidar_preview_only=corridor.get('lidar_preview_only', False),lidar_review=corridor.get('lidar_review'))
            if previous_state != trial.state and 'WAITING_SENSOR' in (previous_state, trial.state):
                record.write('sensor_wait_transition', previous=previous_state, state=trial.state,
                             scan_age_s=now-state.scan_stamp, depth_age_s=now-state.depth_stamp,
                             nav_depth_age_s=now-trial.nav.get('depth_s', -1),
                             nav_scan_age_s=now-trial.nav.get('scan_s', -1), phase=trial.phase,
                             nav_odom_age_s=now-trial.nav.get('odom_s', -1),
                             command_age_s=now-trial.nav.get('command_s', -1),
                             corridor=hits, checked_twist=checked_twist)
            if trial.state == 'SETTLING':
                break
            from home_robot_tasks import demo_mode
            if (demo_mode.enabled() and trial.state in trial.WAITING and trial.bad_since is not None
                    and not trial.resume_required):
                waited = now-trial.bad_since
                # 12-02: parked within 7 mm of the goal, the cabinet front kept
                # a lidar recheck open for 3 min with zero wheel commands.
                if (waited >= 2. and lidar_dock
                        and obstacle_stop_is_arrival(args, trial.state, state.pose, face, trial.navigation_body)):
                    record.write('demo_wait_arrival', pose=state.pose, waited_s=waited,
                                 gap_m=cabinet_gap(state.pose, face, trial.navigation_body))
                    trial.state = 'SETTLING'
                    break
                if waited >= demo_mode.WAIT_LIMIT_S:
                    trial.resume_required = True  # a stalled wait ends instead of hanging
            if trial.resume_required or trial.state not in ('RUNNING', *trial.WAITING):
                record.write('motion_interrupted', state=trial.state, pose=state.pose,
                             pose_age_s=now-state.pose_stamp, scan_age_s=now-state.scan_stamp,
                             depth_age_s=now-state.depth_stamp, corridor=state.corridor_hits(),
                             nav_wait=state.nav2_feedback.get('wait_reason'),
                             nonzero_commands=nonzero_commands)
                if lidar_dock and obstacle_stop_is_arrival(args, trial.state, state.pose, face, trial.navigation_body):
                    # 12-01: a repeated return on the cabinet front stopped the
                    # base at 8.0 cm (target 6 ± 2 cm) before PARKED.
                    record.write('cabinet_obstacle_stop_within_tolerance', pose=state.pose,
                                 gap_m=cabinet_gap(state.pose, face, trial.navigation_body),
                                 target_m=parking_gap_target(args), review=corridor.get('lidar_review'))
                    trial.state = 'SETTLING'
                    break
                if corridor.get('lidar_review') == 'confirmed':
                    raise RuntimeError('진행 공간에 근접 장애물이 반복 또는 인접 라이다 광선에서 확인됐습니다. 바퀴 정지.')
                raise RuntimeError('수납장 주행 중단 · '+trial.state)
            sent = time.monotonic()
            if sweep_gate.expired(sent):
                if (not getattr(args, 'staged_approach', False) or hits is None or any(hits.values())
                        or not matches_plan(approved, state.nav2_feedback, trial.goal, trial.required_map_revision)):
                    raise ValueError('정지 후 현재 경로와 통과 공간을 다시 확인하지 못했습니다.')
                # This is an intermediate park, not arrival at the goal.
                # SETTLING cancels FollowPath; measured wheel rest and a
                # new stationary cabinet observation precede replanning.
                args.replan_from_park = True
                trial.state = 'SETTLING'
                record.write('reviewed_sweep_replan', pose=state.pose, goal=trial.goal)
                break
            if any(command) and state.review_cabinet and not lidar_dock:
                if (not proposal or not matches_plan(approved, state.nav2_feedback, trial.goal, trial.required_map_revision)
                        or proposal.get('nav_path') != approved['nav_path']
                        or proposal['map_revision'] != approved['map_revision']):
                    record.write('reviewed_plan_changed', pose=state.pose, goal=trial.goal,
                                 revision=trial.required_map_revision)
                    raise ValueError('바퀴 명령의 목표·지도·경로와 실측 승인 경로가 일치하지 않습니다.')
                waiting = sweep_gate.since is not None
                sweep = trial.sweep(proposal['twist'])
                if not sweep_gate.allows(sent, approved, state.pose, sweep, proposal, state.scan_stamp,
                                         map_free=trial.map_free):
                    command = (0, 0, 0, 0)
                    if not waiting:
                        record.write('reviewed_sweep_wait', pose=state.pose, twist=proposal['twist'],
                                     scan_stamp=state.scan_stamp, command_s=proposal['command_s'],
                                     sweep=np.asarray(sweep).tolist(), body_path=approved['body_path'])
                elif waiting:
                    record.write('reviewed_sweep_recovered', pose=state.pose, scan_stamp=state.scan_stamp)
            wanted = any(command)
            if any(command) and proposal is not None:
                command, reply = mobile.velocity_checked(command, math.floor(proposal['valid_until_s'] * 1000))
            else:
                command = (0, 0, 0, 0)
                reply = mobile.velocity(command, lifetime_ms=150)
            if demo_mode.enabled() and trial.state == 'RUNNING':
                # Logging only: why a RUNNING tick sent zero (stutter diagnosis).
                if any(command):
                    reason = 'moving'
                elif wanted:
                    reason = 'no_proposal' if proposal is None else 'controller_clamped'
                elif not corridor:
                    reason = 'no_corridor'
                elif hits and any(hits.values()):
                    reason = 'corridor_hit'
                elif not 0 <= now-trial.nav.get('command_s', -1) <= .25:
                    reason = 'nav_command_old'
                elif proposal is None:
                    reason = 'no_proposal_' + ('twist_changed' if trial.nav.get('twist') != corridor.get('nav_twist') else 'other')
                elif now >= proposal['valid_until_s']:
                    reason = 'proposal_expired'
                elif trial.nav.get('sequence', 0) - proposal['sequence'] > 3:
                    reason = 'sequence_gap'
                else:
                    reason = 'trial_zero'
                tally = getattr(args, '_zero_tally', None)
                if tally is None:
                    tally = args._zero_tally = dict(counts={}, since=now)
                tally['counts'][reason] = tally['counts'].get(reason, 0) + 1
                if now-tally['since'] >= 5:
                    record.write('demo_command_reasons', counts=tally['counts'], pose=state.pose)
                    args._zero_tally = None
        if not reply.ready_for_motion(mobile.session, 250):
            raise RuntimeError('바퀴 명령 상태 확인 실패')
        wheels(reply, sent, command)
        record_wheels(reply, sent, command)
        nonzero_commands += bool(any(command))
        if command != previous_command:
            record.write('wheel_command_accepted', command=command, feedback=reply.velocity_raw,
                         nonzero_commands=nonzero_commands)
            previous_command = command
        time.sleep(.02)
    from home_robot_tasks.base_alignment import WheelRestWindow
    rest = WheelRestWindow()
    def settling_sample(event, *, raw, reply):
        sent = time.monotonic()
        wheels(reply, sent, raw)
        snapshot = record_wheels(reply, sent, raw)
        rest.observe(reply, snapshot)
    settle_wheels(mobile, observe, check=ctx.check, log=settling_sample, encoder_rest=rest)
    observe()
    parked = mobile.park()
    hardware.history.clear()
    hardware.base_moving = False
    if measure_front:
        # Park acknowledgment is wheel evidence. Localize again before
        # handing a camera-relative object to the placement planner.
        parked_at = time.monotonic()
        while True:
            ctx.service()
            now = time.monotonic()
            wheels(mobile.status(), now)
            with state.lock:
                replanning = getattr(args, 'replan_from_park', False)
                waypoint = getattr(args, 'waypoint_gap', None) is not None
                settled_pose = (parked_at < state.pose_stamp == state.scan_stamp
                    and fresh_stationary(state.stationary_localization, now, revision=trial.required_map_revision))
                at_goal = (state.pose is not None and math.dist(state.pose[:2], args.nav2_goal[:2]) <= trial.arrival_xy
                           and abs(math.remainder(state.pose[2]-args.nav2_goal[2], math.tau)) <= trial.arrival_yaw)
                sample = state.cabinet_face
                if settled_pose and (replanning or waypoint):
                    gap = cabinet_gap(state.pose, face, trial.navigation_body)
                    progress = cabinet_gap(state.cabinet_review['pose'],face,trial.navigation_body)-gap
                    if replanning or progress >= CABINET_GAP_TOLERANCE_M:
                        # This plane only seeds the NEXT stationary measurement.
                        # Object search requires a new face and actual final gap.
                        args.approach_prior_face = face
                        record.write('cabinet_replan_parked' if replanning else 'cabinet_waypoint_parked',
                                     pose=state.pose, progress_m=progress, goal_error_m=math.dist(state.pose[:2],args.nav2_goal[:2]))
                        break
                final_arrival = at_goal
                if lidar_dock and not getattr(args,'follow_cabinet_face',False) and settled_pose and sample:
                    live_face = sample['face']
                    side = np.array([-math.sin(live_face['yaw']),math.cos(live_face['yaw'])])
                    across = (np.asarray(state.pose[:2])-live_face['point']) @ side
                    lo,hi = live_face['lateral_m']
                    final_arrival = lo <= across <= hi and abs(math.remainder(state.pose[2]-live_face['yaw'], math.tau)) <= trial.arrival_yaw
                # Logging only: which post-park condition is still unmet.
                check = dict(settled_pose=bool(settled_pose), final_arrival=bool(final_arrival),
                             face_sample=bool(sample), sensors_ready=bool(state.sensors_ready(now)),
                             stamp_match=bool(sample and sample['stamp'] == state.pose_stamp))
                if sample:
                    check.update(face_point_m=round(math.dist(sample['face']['point'], face['point']), 4),
                                 face_yaw_rad=round(abs(math.remainder(sample['face']['yaw']-face['yaw'], math.tau)), 4),
                                 live_lateral_m=sample['face']['lateral_m'],
                                 live_gap_m=round(cabinet_gap(state.pose, sample['face'], trial.navigation_body), 4))
                if state.pose is not None:
                    check.update(goal_xy_m=round(math.dist(state.pose[:2], args.nav2_goal[:2]), 4),
                                 planned_gap_m=round(cabinet_gap(state.pose, face, trial.navigation_body), 4))
                key = tuple(v for k, v in check.items() if isinstance(v, bool))
                if key != getattr(args, '_park_check_key', None) or now-getattr(args, '_park_check_s', 0) >= 1:
                    args._park_check_key, args._park_check_s = key, now
                    record.write('cabinet_park_check', elapsed_s=round(now-parked_at, 3), pose=state.pose, **check)
                from home_robot_tasks import demo_mode
                if (demo_mode.enabled() and not (replanning or waypoint) and now-parked_at >= 1.
                        and state.pose is not None and parked_at < state.pose_stamp):
                    # Demo: wheels are parked and a scan arrived after parking.
                    # Use the live face when it was found, else the planned one.
                    demo_face = sample['face'] if sample else face
                    if demo_gap_ok(state.pose, demo_face, trial.navigation_body, parking_gap_target(args)):
                        args.observed_cabinet_face = demo_face
                        record.write('demo_park_accepted', pose=state.pose, live_face=bool(sample),
                                     gap_m=cabinet_gap(state.pose, demo_face, trial.navigation_body))
                        break
                if (not (replanning or waypoint) and settled_pose and final_arrival and sample
                        and sample['stamp'] == state.pose_stamp and state.sensors_ready(now)
                        and math.dist(sample['face']['point'], face['point']) <= float(trial.area['resolution_m'])
                        and abs(math.remainder(sample['face']['yaw']-face['yaw'], math.tau)) <= trial.arrival_yaw):
                    gap = cabinet_gap(state.pose, sample['face'], trial.navigation_body)
                    target_gap = parking_gap_target(args)
                    record.write('cabinet_gap_observed', gap_m=gap, target_m=target_gap)
                    if cabinet_gap_reached(state.pose, sample['face'], trial.navigation_body, target_gap):
                        args.observed_cabinet_face = sample['face']
                        record.write('cabinet_front_parked', scan=sample, pose=state.pose, gap_m=gap)
                        break
                    if getattr(args, 'allow_gap_correction', False) and now-parked_at >= .6:
                        args.correct_park_gap = True
                        args.observed_cabinet_face = sample['face']
                        record.write('cabinet_gap_correction', gap_m=gap, pose=state.pose)
                        break
                    if now-parked_at >= 7.9:
                        raise ValueError(f'수납장 실측 간격 {gap*100:.1f}cm · 선택한 정차 간격을 확인하지 못했습니다.')
            if now-parked_at >= 8 or bridge.done():
                if replanning or waypoint:
                    raise ValueError('경유 정차 후 라이다로 현재 위치와 전진 거리를 확인하지 못했습니다.')
                raise ValueError('최종 정차 후 라이다로 수납장 앞면과 목표 간격을 재확인하지 못했습니다.')
            ctx.pause(.04)
    with state.lock:
        trial.finish(True)
        parked_pose = list(state.pose)
        record.write('parked', pose=parked_pose, goal=trial.goal, boot_id=parked.boot_id,
                     nonzero_commands=nonzero_commands)
    ctx.service()
    hardware.guard.require_fresh(time.monotonic())
    return parked_pose


def raw_arms(inventory):
    if not inventory['all_snapshots_complete']:
        raise ValueError('양팔의 전체 엔코더 관측이 필요합니다.')
    devices = {(d['bus'], d['requested_id']): d['feedback']['position_raw'] for d in inventory['devices']}
    return {side: [devices[side, motor] for motor in range(1, 7)] for side in ('left', 'right')}


def measure_upper_travel(ctx, serial_port):
    """Build the current arm and chassis sections before choosing a map location."""
    import serial
    from home_robot_tasks.camera_evidence import load_capture_profile
    from home_robot_tasks.pick_calibration import top_reference_um
    from home_robot_tasks.unified_carry_inputs import controller_lift_height_m
    from so101_arm_bridge.backend_lease import acquire_backend_lease
    from so101_arm_bridge.device_inventory import collect_inventory
    from so101_arm_bridge.serial_port import open_exclusive_serial
    from so101_arm_bridge.stream_transport_v2 import StreamValidationTransportV2
    from so101_arm_bridge.unified_commissioning import query_pick_controller

    profile, _ = load_capture_profile(ROOT, 'near')
    with acquire_backend_lease('stm32', 189), open_exclusive_serial(serial, serial_port, 921600, .02) as port:
        transport = StreamValidationTransportV2(port, response_timeout_s=3)
        board, _ = query_pick_controller(transport, profile)
        raw = raw_arms(collect_inventory(transport))
    height = controller_lift_height_m(top_reference_um(profile, board), profile, board=board)
    output = ctx.folder/'navigation'
    output.mkdir(parents=True, exist_ok=True)
    observation = dict(raw=raw, height=height, calibration_id=profile['calibration_id'])
    (output/'upper-posture.json').write_text(json.dumps(observation))
    ctx.progress('최상단 고정 · 현재 양팔 자세로 지도 주행 공간 검사')
    # Geometry compilation cannot delay the serial owner or compete with camera capture.
    env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    env['PYTHONPATH'] = os.pathsep.join([str(ROOT), str(ROOT/'ros2_ws/src/home_robot_tasks'),
                                         str(ROOT/'ros2_ws/src/so101_arm_bridge'), env.get('PYTHONPATH','')])
    with subprocess.Popen([sys.executable, '-m', 'tools.run.cabinet_upper_body', str(output.resolve()),
                           str(ARCHIVE)], cwd=ROOT, env=env) as process:
        try:
            while process.poll() is None:
                ctx.pause(.05)
        finally:
            if process.poll() is None:
                process.terminate()
        if process.wait() != 0:
            raise ValueError('상단 차체·팔 주행 공간 계산에 실패했습니다.')
    body = json.loads((output/'upper-body.json').read_text())
    ctx.artifact(output/'upper-body.json', '출발 양팔·리프트 주행 형상')
    return body


def prepare_upper_route(args, trial, body):
    from home_robot_tasks.pick_service import Rejected
    args.area = args.output/'upper-area.npz'
    with np.load(args.area, allow_pickle=False) as data:
        trial.area = dict(data)
    args.navigation_body = trial.navigation_body = body
    args.lidar_navigation = trial.lidar_navigation = True
    args.depth_ceiling_m = max(1.12, body['height_above_floor_m'] + body['clearance_m'])
    if not trial.map_free(args.initial_pose) and math.dist(args.initial_pose[:2], args.nav2_goal[:2]) > .35:
        raise Rejected('상단 양팔을 포함하면 입력한 출발 위치의 지도 여유가 부족합니다. 바퀴 명령 0회.')
    if math.dist(args.initial_pose[:2], args.nav2_goal[:2]) > .35 and not trial.map_free(args.nav2_goal):
        raise Rejected('상단 양팔을 포함하면 수납장 관측 지점에 정차할 공간이 부족합니다.')
    return args, trial


def bind_upper_start(hardware, body):
    raw = raw_arms(hardware.travel_inventory)
    if (not hardware.guard.supported_top or hardware.profile['calibration_id'] != body['calibration_id']
            or abs(hardware.guard.current_height-body['lift_position_m']) > .002):
        raise ValueError('상단 실제 높이와 경로를 계산한 기준이 다릅니다.')
    for side in raw:
        for current, previous in zip(raw[side], body['raw'][side], strict=True):
            if abs((current-previous+2048)%4096-2048) > 3:
                raise ValueError('준비 중 팔 자세가 바뀌어 상단 주행 공간을 다시 계산해야 합니다.')


def placement_candidates(trial, pose, object_xyz, reference_xy, face_yaw):
    """Rank swept, map-clear placements by error from the measured grasp reference."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    desired = np.asarray(object_xyz[:2]) - reference_xy
    if not np.isfinite(desired).all():
        raise ValueError('invalid cabinet object position')
    normal = np.array([math.cos(face_yaw-yaw), math.sin(face_yaw-yaw)])
    side = np.array([-normal[1], normal[0]])
    forward, lateral = desired @ normal, desired @ side
    steps = np.arange(-30, 31, 5) / 100.
    # Keep the measured object offset, including offsets between grid samples.
    lateral_steps = np.unique(np.r_[np.clip(lateral, -.30, .30), steps])
    rows = []
    pose_free = trial.cabinet_dock.free if getattr(trial,'cabinet_dock', None) is not None else trial.map_free
    for along in lateral_steps:
        for depth in np.unique(np.r_[forward, steps]):
            dx, dy = along*side + depth*normal
            length = math.hypot(dx, dy)
            if not .03 < length <= .30:
                continue
            wx, wy = c*dx - s*dy, s*dx + c*dy
            if all(pose_free((x+t*wx, y+t*wy, yaw))
                   for t in np.linspace(0, 1, math.ceil(length/.01)+1)):
                # A pure strafe should reduce the error to the observed target.
                if depth == 0 and abs(lateral-along) >= abs(lateral):
                    continue
                rows.append(dict(delta=[float(dx),float(dy)], goal=[x+wx,y+wy,yaw],
                                 lateral_only=bool(depth == 0)))
    rows.sort(key=lambda row: (math.dist(row['delta'], desired), not row['lateral_only'],
                              math.hypot(*row['delta'])))
    return rows


def search_views(face, pose):
    """Sample the observed cabinet frontage on either side of the first view."""
    side = np.array([-math.sin(face['yaw']), math.cos(face['yaw'])])
    origin = np.asarray(pose[:2])
    offset = (origin - face['point']) @ side
    views = []
    for limit in sorted(face['lateral_m'], key=lambda limit: -abs(limit-offset)):
        # Two distinct views within a single checked 30 cm transfer of each other.
        shift = float(np.clip((limit-offset)*.7, -.14, .14))
        if abs(shift) >= .08:
            views.append([*(origin + side*shift).tolist(), pose[2]])
    return views


def reviewed_view_shift(trial, pose, goal):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    wx, wy = goal[0]-pose[0], goal[1]-pose[1]
    pose_free = trial.cabinet_dock.free if getattr(trial,'cabinet_dock', None) is not None else trial.map_free
    if (.03 < math.hypot(wx, wy) <= .30 and
            all(pose_free(p) for p in NearGoal.path(trial, pose, goal))):
        return dict(goal=goal, delta=[c*wx+s*wy, -s*wx+c*wy])
    return None


def drive_to_pick_pose(ctx, hardware, navigation, selected):
    args, previous, pose = navigation
    delta = selected['delta']
    if not all(math.isfinite(v) for v in delta) or not .03 < math.hypot(*delta) <= .30:
        raise ValueError('invalid reviewed cabinet offset')
    folder = ctx.folder/'pick-navigation'
    folder.mkdir()
    options = SimpleNamespace(**vars(args))
    options.initial_pose, options.nav2_goal, options.output = pose, selected['goal'], folder
    options.manipulation_alignment = True
    options.nav2_distance = .35
    options.cabinet_front_prior = [args.observed_cabinet_face['point'], args.observed_cabinet_face['yaw']]
    options.follow_cabinet_face = True
    options.arrival_xy = CABINET_GAP_TOLERANCE_M
    geometry = json.loads((CONFIG/'s4_base.nominal.json').read_text())
    trial = make_trial(options, geometry, previous.area, previous.navigation_body)
    trial.arrival_xy = min(trial.arrival_xy, CABINET_GAP_TOLERANCE_M)
    if not cabinet_gap_reached(options.nav2_goal, args.observed_cabinet_face, previous.navigation_body, parking_gap_target(args)):
        raise ValueError('정렬 후보가 선택한 수납장 정차 간격을 벗어납니다.')
    pose_free = previous.cabinet_dock.free if getattr(previous,'cabinet_dock',None) is not None else trial.map_free
    if not pose_free(options.nav2_goal):
        raise ValueError('정렬 위치가 상단 차체 주행 가능 영역 밖입니다.')
    camera = hardware.camera
    hardware.camera = None
    ctx.wait(hardware.jobs.submit(camera.__exit__, None, None, None))
    with hardware.lock:
        hardware.latest = None
    arrived = drive_to_view(ctx, hardware, options, trial)
    args.observed_cabinet_face = options.observed_cabinet_face
    if getattr(args,'lidar_navigation',False):
        from tools.run.cabinet_lidar import load_dock
        previous.area = trial.area
        previous.cabinet_dock = ctx.wait(hardware.jobs.submit(load_dock,args,arrived,args.observed_cabinet_face))
    hardware.start_camera(ctx)
    return dict(parked=True, pose=arrived, goal=options.nav2_goal, delta=delta)
