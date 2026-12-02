"""Acquire a stationary LDS burst and localize globally on the archived cabinet map."""
import json
import math
import signal
import subprocess
import sys
import time
from pathlib import Path


def consensus(results, resolution, *, repeat_ray_spread=None):
    winners = []
    clear = []
    for result in results:
        if not result['candidates']:
            return None
        best, *others = result['candidates']
        pose = best['xy_yaw']
        if best['within_10cm_fraction'] < .8:
            return None
        marginal = False
        for rival in others:
            alternative = rival['xy_yaw']
            if (math.dist(pose[:2], alternative[:2]) <= resolution
                    and abs(math.remainder(pose[2]-alternative[2], math.tau)) <= math.radians(3)):
                continue
            if rival['combined_error_m'] - best['combined_error_m'] < .1 * resolution:
                # A single close score can arise within the same local ICP basin.
                # A competing room location or substantially different heading vetoes the seed.
                if (math.dist(pose[:2], alternative[:2]) > .15 or
                        abs(math.remainder(pose[2]-alternative[2], math.tau)) > math.radians(10)):
                    return None
                if repeat_ray_spread is not None:
                    # First occupied returns must prefer the same pose by more
                    # than their observed spread within this stationary burst.
                    if (rival['combined_error_m'] <= best['combined_error_m'] or
                            rival['ray_error_m']-best['ray_error_m'] <= repeat_ray_spread[result['source_scan_observed_s']]):
                        marginal = True
                else:
                    marginal = True
        clear.append(not marginal)
        for previous in winners:
            if (math.dist(pose[:2], previous[:2]) > 2 * resolution
                    or abs(math.remainder(pose[2] - previous[2], math.tau)) > math.radians(6)):
                return None
        winners.append(pose)
    stamps = {r['source_scan_observed_s'] for r in results}
    if len(stamps) != len(results) or len(stamps) < 2 or sum(clear) < 2:
        return None
    if repeat_ray_spread is not None and any(sum(clear[i:i+3]) < 2 for i in range(0,len(clear),3)):
        return None
    if repeat_ray_spread is not None or not all(clear):
        max_separation = resolution if repeat_ray_spread is None else resolution / 2
        for a in winners:
            if any(math.dist(a[:2], b[:2]) > max_separation or
                   abs(math.remainder(a[2]-b[2], math.tau)) > math.radians(3) for b in winners):
                return None
    return winners[-1]


def repeated_consensus(bursts, resolution):
    """Combine three separately acquired and globally searched stationary bursts."""
    if len(bursts) != 3 or any(len(scans) != 3 for scans in bursts):
        return None
    scans = [sample for burst in bursts for sample in burst]
    stamps = [s['source_scan_observed_s'] for s in scans]
    if any(b <= a for a,b in zip(stamps, stamps[1:])):
        return None
    scatter = {}
    for burst in bursts:
        errors = [s['candidates'][0]['ray_error_m'] for s in burst]
        scatter.update((s['source_scan_observed_s'],max(errors)-min(errors)) for s in burst)
    return consensus(scans, resolution, repeat_ray_spread=scatter)


def compare_rays(scan, mount, saved, hypotheses):
    """Compare predicted first occupied returns on the known portion of each measured beam."""
    import numpy as np
    from scipy.spatial import cKDTree
    from home_robot_tasks.s4_recorded_mapping import transform
    grid = np.asarray(saved['data']).reshape(saved['height'], saved['width'])
    res = saved['resolution']
    distances = np.arange(.10, 3.51, res / 2)
    ranges = np.asarray(scan['ranges'])
    valid = np.flatnonzero(np.isfinite(ranges) & (ranges >= .25) & (ranges <= 3.5))
    if len(valid) < 60:
        raise ValueError('위치 추정에 사용할 라이다 관측점이 부족합니다.')
    angles = scan['angle_min'] + valid * scan['angle_increment']
    beams = np.stack((np.cos(angles), np.sin(angles)), axis=1)
    yy, xx = np.nonzero(grid >= 65)
    walls = cKDTree(saved['origin'][:2] + (np.column_stack((xx, yy)) + .5) * res)
    candidates = []
    for pose in hypotheses:
        candidate = dict(xy_yaw=pose)
        lidar = transform(pose) @ mount
        endpoints = lidar[:2,2] + (beams @ lidar[:2,:2].T) * ranges[valid,None]
        residual = walls.query(endpoints)[0]
        candidate['clipped_mean_distance_m'] = float(np.minimum(residual, .20).mean())
        candidate['within_10cm_fraction'] = float(np.mean(residual <= .1))
        candidates.append(candidate)
        world = lidar[:2,2] + (beams @ lidar[:2,:2].T)[:,None,:] * distances[None,:,None]
        ix, iy = np.floor((world - saved['origin'][:2]) / res).astype(int).transpose(2,0,1)
        inside = (ix >= 0) & (iy >= 0) & (ix < saved['width']) & (iy < saved['height'])
        cells = np.full(ix.shape, -1)
        cells[inside] = grid[iy[inside], ix[inside]]
        hits = cells >= 65
        first = hits.argmax(axis=1)
        # A map edge or unknown cell before the predicted wall gives no range evidence.
        known = hits.any(axis=1) & ~np.any((cells < 0) & (distances <= distances[first,None]), axis=1)
        error = np.minimum(abs(distances[first] - ranges[valid]), .20)
        # Give unsupported beams neutral weight instead of favoring sparsely mapped poses.
        candidate['ray_error_m'] = float(np.where(known, error, .10).mean())
        candidate['combined_error_m'] = (candidate['ray_error_m'] + candidate['clipped_mean_distance_m']) / 2
    candidates.sort(key=lambda c: c['combined_error_m'])
    return dict(source_scan_observed_s=scan['observed_s'], candidates=candidates)


def basin_best(candidates, radius=.15, yaw=math.radians(10)):
    kept = []
    for c in candidates:  # already sorted best first
        if all(math.dist(c['xy_yaw'][:2], k['xy_yaw'][:2]) > radius
               or abs(math.remainder(c['xy_yaw'][2]-k['xy_yaw'][2], math.tau)) > yaw for k in kept):
            kept.append(c)
    return kept


def locate(map_path, visibility, driver, device, out):
    import rclpy
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from home_robot_tasks.s4_recorded_mapping import map_initial_pose_candidates, transform

    saved = json.loads(map_path.read_text())
    calibration = json.loads(visibility.read_text())['visibility']
    mount = transform([*calibration['base_from_lidar_translation_m'][:2], calibration['yaw_rad']])
    rclpy.init()
    node = rclpy.create_node('cabinet_global_localizer')
    scans = []
    def receive(message):
        stamp = message.header.stamp
        seconds = stamp.sec + stamp.nanosec * 1e-9
        age = node.get_clock().now().nanoseconds * 1e-9 - seconds
        if (len(message.ranges) == 360 and abs(message.angle_min) < 1e-6
                and abs(message.angle_increment - math.pi/180) < 1e-6 and message.time_increment < 0
                and 0 <= age <= .35 and (not scans or seconds > scans[-1]['observed_s'])):
            ranges = list(message.ranges)
            for index in calibration['masked_ray_indices']:
                ranges[index] = math.nan
            scans.append(dict(observed_s=seconds, ranges=ranges,
                              angle_min=message.angle_min, angle_increment=message.angle_increment))
    node.create_subscription(LaserScan, '/cabinet_initial/scan', receive, qos_profile_sensor_data)
    with subprocess.Popen([str(driver), '--ros-args', '-r', '__ns:=/cabinet_initial',
                           '-p', 'port:='+str(device), '-p', 'frame_id:=lidar_a']) as process:
        try:
            deadline = time.monotonic() + 12
            while len(scans) < 5 and process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.2)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(3)
                except subprocess.TimeoutExpired:
                    process.kill()
            node.destroy_node()
            rclpy.shutdown()
    if len(scans) < 5:
        raise ValueError('새 라이다 스캔 수신 시간 초과')
    hypotheses = [c['xy_yaw'] for scan in (scans[0], scans[-1])
                  for c in map_initial_pose_candidates(scan, None, mount, saved)['candidates']]
    from home_robot_tasks import demo_mode
    coarse = demo_mode.start_area_hypotheses(step_m=.06, step_rad=.07)
    if coarse:
        # Two stages keep this ~10 s on the Jetson: a coarse start-area grid on
        # one scan, then a fine neighbourhood of its best poses on all scans.
        ranked = compare_rays(scans[len(scans)//2], mount, saved, coarse)['candidates'][:8]
        hypotheses += [[c['xy_yaw'][0]+dx, c['xy_yaw'][1]+dy, c['xy_yaw'][2]+dt]
                       for c in ranked for dx in (-.03, -.015, 0, .015, .03)
                       for dy in (-.03, -.015, 0, .015, .03) for dt in (-.035, 0, .035)]
    # A cell can drop out of one coarse search. Score the same hypotheses on
    # independent center and end scans before choosing the navigation seed.
    results = [compare_rays(scan, mount, saved, hypotheses) for scan in (scans[0], scans[len(scans)//2], scans[-1])]
    if coarse:
        # The dense start-area grid creates near-twin poses in one basin; keep
        # each basin's best so consensus still compares distinct places only.
        results = [dict(r, candidates=basin_best(r['candidates'])) for r in results]
    pose = consensus(results, saved['resolution'])
    out.write_text(json.dumps(dict(initial_pose=pose, scans=results, map_resolution_m=saved['resolution']), allow_nan=False))
    return pose


def body_consistent_scans(scans, scene):
    """Compare occupied voxel centres with the measured sections, without a clearance margin."""
    import numpy as np
    from tools.run.cabinet_path_review import overlaps, rotation, scene_bands

    bands = [(parts, (indices+.5)*.05) for _,parts,indices in scene_bands(scene) if len(indices)]
    conflicts = {}
    filtered = []
    replaced_winner = False
    for scan in scans:
        remaining = []
        for candidate in scan['candidates']:
            pose = tuple(candidate['xy_yaw'])
            if pose not in conflicts:
                # Multiple height slices of the same noisy column count once.
                columns = set()
                rot = rotation(pose[2])
                for parts, centres in bands:
                    for part in parts:
                        hull = part @ rot.T + pose[:2]
                        for xy in centres[overlaps(centres,hull,0.)]:
                            columns.add(tuple(xy))
                conflicts[pose] = len(columns)
            if conflicts[pose] < 2:
                remaining.append(candidate)
        if scan['candidates'] and (not remaining or remaining[0] != scan['candidates'][0]):
            replaced_winner = True
            best = scan['candidates'][0]
            # A historical obstacle alone cannot relocate the robot. The new
            # winner must also explain the observed laser endpoints at least as well.
            if remaining and (remaining[0]['within_10cm_fraction'] < best['within_10cm_fraction']
                              or remaining[0]['clipped_mean_distance_m'] > best['clipped_mean_distance_m']):
                remaining = []
        filtered.append(dict(scan,candidates=remaining))
    rejected = [dict(xy_yaw=list(p),occupied_columns=n) for p,n in conflicts.items() if n >= 2]
    return filtered, rejected, replaced_winner


def locate_stationary(map_path, visibility, driver, device, out, scene=None):
    bursts = []
    corroborate = False
    previous = None
    previous_stamp = None
    for attempt in range(1, 4):
        raw = locate(map_path, visibility, driver, device, out)
        if scene is None and raw is not None:
            return raw
        result = json.loads(out.read_text())
        scans = result.get('scans', [])
        if scene is not None:
            scans, conflicts, replaced = body_consistent_scans(scans, scene)
            resolution = result['map_resolution_m']
            pose = consensus(scans,resolution)
            corroborate |= replaced or (raw is None and pose is not None and bool(conflicts))
            confirmed = (previous is not None and pose is not None
                         and scans[0]['source_scan_observed_s'] > previous_stamp
                         and math.dist(previous[:2],pose[:2]) <= resolution
                         and abs(math.remainder(previous[2]-pose[2],math.tau)) <= math.radians(3))
            accepted = pose is not None and (not corroborate or confirmed)
            result.update(initial_pose=pose if accepted else None, lidar_only_pose=raw,
                          body_conflicts=conflicts, verified_by_new_burst=confirmed)
            out.write_text(json.dumps(result,allow_nan=False))
            if accepted:
                return pose
            previous,previous_stamp = pose,scans[-1]['source_scan_observed_s']
        bursts.append(scans)
        if attempt == 3 and all(bursts) and not corroborate and all(s['candidates'] for b in bursts for s in b):
            pose = repeated_consensus(bursts, result['map_resolution_m'])
            if pose is not None:
                result.update(initial_pose=pose, localization_method='three_independent_bursts', bursts=bursts)
                out.write_text(json.dumps(result, allow_nan=False))
                return pose
        if attempt < 3:
            out.replace(out.with_name(f'{out.stem}-ambiguous-{attempt}.json'))
            print('출발 위치 후보가 비슷해 정지 상태에서 새 라이다 스캔을 받습니다.', flush=True)
    raise ValueError('새로 측정한 세 묶음에서도 출발 위치를 구분하지 못했습니다.')


if __name__ == '__main__':
    locate_stationary(*(Path(arg) for arg in sys.argv[1:]))
