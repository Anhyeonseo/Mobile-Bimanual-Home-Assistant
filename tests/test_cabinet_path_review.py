import math
import pytest
import numpy as np
from tools.run.cabinet_path_review import PathEvidence, ReviewedSweepGate, command_in_path, laser_sees_through, overlaps


def test_laser_requires_bracketing_rays_even_across_zero():
    scan = dict(angle_min=0.,angle_increment=math.pi/180,lidar_xy_yaw=[0.,0.,0.],ranges=[1.]*360)
    corners = np.array([[.49,-.013],[.51,-.013],[.51,.013],[.49,.013]])
    assert laser_sees_through(corners,scan)
    for missing in (None,.50):
        scan['ranges'][359] = missing
        assert not laser_sees_through(corners,scan)


def test_line_segment_intersects_between_vertices():
    assert overlaps(np.array([[.5,.01]]),np.array([[0.,0.],[1.,0.]]),.02)[0]


def test_only_measured_wheel_sweep_is_admissible():
    review = dict(body_path=[[0.,0.,0.],[.25,0.,0.]])
    assert command_in_path(review,[.10,0.,0.],[(0.,0.,0.),(.05,.001,0.)])
    assert not command_in_path(review,[.10,0.,0.],[(.04,.03,0.)])
    assert not command_in_path(review,[.25,0.,0.],[(.04,0.,0.)])
    assert not command_in_path(review,[.10,0.,0.],[(.01,0.,.1)])


def test_extra_tracking_space_only_applies_to_the_checked_segment_and_free_cell():
    proof = dict(body_path=[[0,0,0],[.10,0,0],[.20,0,0]], segment_tracking_xy_m=[.025,.012])
    def permits(x, y, free=True):
        return command_in_path(proof,[x,0.,0.],[(0.,y,0.)],map_free=lambda p: free)
    assert permits(.05,.02)
    assert not permits(.05,.02,False)
    assert not permits(.05,.03)
    assert not permits(.15,.02)


def test_sweep_retry_requires_new_scan_new_command_and_in_path_motion():
    gate = ReviewedSweepGate()
    proof = dict(body_path=[[0.,0.,0.],[.25,0.,0.]])
    def attempt(now, scan, command, y, observed=None):
        return gate.allows(now, proof, [.10,0.,0.], [(.02,y,0.)],
                           dict(scan_stamp=scan, command_s=command), scan if observed is None else observed)
    assert not attempt(1., .9, .99, .02)
    assert not attempt(1.1, .9, 1.05, 0.)
    assert not attempt(1.2, 1.1, .99, 0.)
    assert not attempt(1.3, 1.1, 1.2, 0., observed=1.2)
    assert not attempt(1.4, 1.3, 1.35, .02)
    assert not attempt(1.45, 1.3, 1.42, 0.)
    assert attempt(1.6, 1.5, 1.55, 0.)
    assert gate.since is None
    assert not attempt(2., 1.9, 1.95, .02)
    assert not attempt(3.9, 3.8, 3.85, .02)
    assert gate.expired(4.)
    assert not attempt(4.1, 4., 4.05, 0.)


def test_foreground_or_missing_depth_blocks_middle_of_path():
    setup = PathEvidence(np.zeros((4,4)),[0.,0.],.05,dict(padded_outline_xy_m=[[.2,0]],clearance_m=.03,
                         ground_z_m=.5),{},[],[0.,0.,0.],{})
    depth = np.ones((51,51))
    intr = dict(fx=100.,fy=100.,ppx=25.,ppy=25.)
    args = ({(0,0,0)},set(),dict(lidar_z_base_m=.2),depth,intr,np.eye(4))
    assert setup.visible(*args,{}) == (None,None)
    depth[26,26]=0.
    assert setup.visible(*args,{})[0]
    depth[:]=.3
    assert setup.visible(*args,{})[0]=='nearer_surface'


@pytest.mark.parametrize('staged,blocked', [(False,False), (True,False), (True,True)])
def test_disputed_midroute_cell_requires_two_separate_sensor_pairs(tmp_path,monkeypatch,staged,blocked):
    import json
    import threading
    import time
    from types import SimpleNamespace
    from tools.run import cabinet_navigation
    from tools.run.cabinet_path_review import CabinetReview

    poly = [[-.03,-.03],[.03,-.03],[.03,.03],[-.03,.03]]
    (tmp_path/'upper-sections.json').write_text(json.dumps({10:[poly]}))
    (tmp_path/'saved-depth.scene').write_text('cabinet-depth-v1 .05 .03 1\n10 1 1\n4 -.03 -.03 .03 -.03 .03 .03 -.03 .03\n40 40\n')
    body = dict(footprint_xy_m=poly,base_footprint_xy_m=poly,padded_outline_xy_m=poly,
                component_footprints=[poly],component_z_base_m=[[.5,.55]],self_mask_xy_m=poly,
                clearance_m=.01,ground_z_m=0.,saved_depth_scene='saved-depth.scene')
    grid = np.zeros((40,40),int)
    grid[20,23] = 100
    area = dict(origin_xy_m=[-1.,-1.],resolution_m=.05,feasible_by_yaw=np.zeros((72,40,40),bool))
    saved = dict(width=40,height=40,resolution=.05,origin=[-1.,-1.],data=grid.ravel().tolist())
    goal = [.25,0.,0.]
    monkeypatch.setattr(cabinet_navigation,'front_view_goals',lambda *a,**kw: iter([goal]))
    updates = []
    state = SimpleNamespace(trial=SimpleNamespace(area=area,navigation_body=body),lock=threading.RLock(),
        nav2_control={'review_cabinet':True},cabinet_review=None,pose=[0.,0.,0.],
        sensors_ready=lambda now: True,scan_points=[[2.,0.]],depth_points=[[2.,0.,.52]],
        record=SimpleNamespace(write=lambda *a,**kw:None),apply_navigation_update=updates.append)
    camera = np.eye(4)
    camera[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
    camera[:3,3]=[-.5,0.,.52]
    args=SimpleNamespace(area=tmp_path/'upper-area.npz',cabinet_route={})
    args.staged_approach = staged
    if staged:
        state.trial.map_free = lambda p: p[0] <= .201
    review = CabinetReview()
    for expected in [False,True]:
        stamp=time.monotonic()
        state.scan_stamp=state.pose_stamp=stamp
        state.stationary_localization=dict(ready=True,observed_s=stamp)
        state.scan_history=[dict(ranges=[2.]*360,angle_min=0.,angle_increment=math.pi/180,
                            lidar_xy_yaw=[-.1,0.,0.],lidar_z_base_m=.52,observed_s=stamp)]
        state.cabinet_face=dict(stamp=stamp,face=dict(yaw=0.,point=[.34,0.]))
        review.observe(state,args,saved,np.full((240,320),.3 if blocked else 2.),stamp,
                       dict(fx=250.,fy=250.,ppx=160.,ppy=120.),camera)
        assert bool(state.cabinet_review) == expected
        assert bool(updates) == (expected and not blocked)
    assert state.cabinet_review['final_goal'] == goal
    if blocked:
        assert state.cabinet_review['rejected']
        assert state.cabinet_review['role'] == 'waypoint'
        assert state.cabinet_review['goal'] == pytest.approx([.2,0.,0.])
        assert grid[20,23] == 100
        return
    assert state.cabinet_review['checked_boxes']>0 and state.cabinet_review['goal']==goal
    assert grid[20,23]==100 and updates[0]['fused'][20,23]==0
    assert updates[0]['area']['feasible_by_yaw'][0,20,25]


def test_field_stop_tracks_nav2_curve_and_binds_the_plan():
    from tools.run.cabinet_path_review import body_route, in_reviewed_path, matches_plan
    # Dec 1 cabinet-front stop. The omni base retained its heading through NavFn's XY poses.
    start = [.77944247,-.61655442,1.06710563]
    stop = [.77812871,-.59606685,1.07095268]
    goal = [.89633598,-.45427100,start[2]]
    raw = [[.76607028,-.61644363,0], [.79738284,-.58893890,0], [.81572963,-.57195663,0],
           [.83343440,-.55430640,0], [.85018779,-.53575057,0], [.86607028,-.51644363,0], goal]
    proof = dict(body_path=body_route(start,goal,raw), nav_path=raw, goal=goal, map_revision='field')
    assert not in_reviewed_path(start,goal,stop)
    assert command_in_path(proof,stop,[(0,0,0)])
    nav = dict(ready=True,goal=goal,path=raw,map_revision='field')
    assert matches_plan(proof,nav,goal,'field')
    assert not matches_plan(proof,dict(nav,path=[start,goal]),goal,'field')
    assert not matches_plan(proof,nav,goal,'new')


def test_global_pose_requires_distinct_consistent_unambiguous_scans():
    from tools.run.cabinet_localization import consensus
    def scan(t, x, other=.09):
        def candidate(dx, error):
            return dict(xy_yaw=[dx,0,0], combined_error_m=error, within_10cm_fraction=.9)
        return dict(source_scan_observed_s=t,candidates=[candidate(x,.04),candidate(x+2.,other)])
    assert consensus([scan(1,1),scan(2,1.02)],.05) == [1.02,0,0]
    assert consensus([scan(1,1),scan(1,1)],.05) is None
    assert consensus([scan(1,1),scan(2,3)],.05) is None
    assert consensus([scan(1,1),scan(2,1,.042)],.05) is None


def test_obstacle_on_bend_prevents_approval_before_wheel_execution(monkeypatch):
    from time import monotonic
    from threading import Lock
    from types import SimpleNamespace
    from unittest.mock import Mock
    from tools.run.cabinet_path_review import CabinetReview, clear_approach

    now = monotonic()
    start, goal = [0.,0.,0.], [.24,0.,0.]
    nav = dict(ready=True, goal=goal, path=[start,[.12,.12,0.],goal], map_revision=None)
    polygon = [[-.012,-.012],[.012,-.012],[.012,.012],[-.012,.012]]
    body = dict(clearance_m=.005,padded_outline_xy_m=polygon,component_footprints=[polygon],
                component_z_base_m=[(.1,.2)],self_mask_xy_m=polygon)
    trial = SimpleNamespace(navigation_body=body, required_map_revision=None, map_free=lambda _:True)
    evidence = Mock(pose=start, res=.05, reach=.02)
    evidence.requirements.return_value = ([], set(), set(), False)
    evidence.visible.return_value = (None,None)
    checker = CabinetReview()
    checker.pending = (evidence,)
    state = SimpleNamespace(lock=Lock(),nav2_feedback=nav,cabinet_review=dict(goal=goal),
                            nav2_control={},trial=trial,scan_history=[dict(observed_s=now)],
                            sensors_ready=lambda _:True,stationary_localization=dict(ready=True,observed_s=now),
                            reviewed_plan=None, scan_stamp=now, pose_stamp=now, pose=start, record=Mock(),
                            scan_points=[[1.,1.]], depth_points=[[.12,.12,.15]])
    assert clear_approach(trial,start,goal,state.scan_points,state.depth_points)
    checker.verify_plan(state,np.ones((2,2)),now,{},np.eye(4))
    assert state.reviewed_plan is None
    state.depth_points=[[1.,1.,.15]]
    checker.verify_plan(state,np.ones((2,2)),now,{},np.eye(4))
    assert state.reviewed_plan['nav_path'] == nav['path']


def test_square_cell_clearance_uses_projected_width():
    hull = np.array([[0.,0.],[.20,0.],[.20,.20],[0.,.20]])
    assert overlaps(np.array([[.254,.1],[.256,.1]]), hull, .03, cell_size=.05).tolist() == [True, False]


@pytest.mark.parametrize('outcomes', [[None,[1.,2.,0.]], [None,None,None]])
def test_ambiguous_burst_reacquires_before_returning_pose(tmp_path,monkeypatch,outcomes):
    import json
    from tools.run import cabinet_localization as loc
    out = tmp_path/'global-localization.json'
    calls = []
    def sample(*args):
        pose = outcomes[len(calls)]
        calls.append(pose)
        out.write_text(json.dumps(dict(initial_pose=pose)))
        return pose
    monkeypatch.setattr(loc,'locate',sample)
    if outcomes[-1] is None:
        with pytest.raises(ValueError):
            loc.locate_stationary(None,None,None,None,out)
    else:
        assert loc.locate_stationary(None,None,None,None,out) == outcomes[-1]
    assert calls == outcomes
    assert len(list(tmp_path.glob('*ambiguous*.json'))) == len(calls)-1


@pytest.mark.parametrize('evidence,accepted', [('distinct',True),('same_burst',False),('weaker_scan',False)])
def test_upper_location_needs_laser_corroboration_to_resolve_a_body_conflict(tmp_path,monkeypatch,evidence,accepted):
    import json
    from tools.run import cabinet_localization as loc

    scene = tmp_path/'saved.scene'
    scene.write_text('cabinet-depth-v1 .05 .03 1\n10 1 2\n4 -.09 -.09 .09 -.09 .09 .09 -.09 .09\n0 0\n1 0\n')
    blocked, alternative = [0.,0.,0.], [.6,1.,0.]
    output = tmp_path/'pose.json'
    calls = []
    def sample(*args):
        first = 0 if evidence=='same_burst' else 5*len(calls)
        scans = [dict(source_scan_observed_s=first+i,candidates=[
            dict(xy_yaw=blocked,within_10cm_fraction=.89,clipped_mean_distance_m=.038,combined_error_m=.06),
            dict(xy_yaw=alternative,within_10cm_fraction=.85 if evidence=='weaker_scan' else .93,
                 clipped_mean_distance_m=.032,combined_error_m=.07)]) for i in range(3)]
        output.write_text(json.dumps(dict(scans=scans,initial_pose=blocked,map_resolution_m=.05)))
        calls.append(first)
        return blocked
    monkeypatch.setattr(loc,'locate',sample)
    if accepted:
        assert loc.locate_stationary(None,None,None,None,output,scene) == alternative
        assert len(calls) == 2 and json.loads(output.read_text())['verified_by_new_burst']
    else:
        with pytest.raises(ValueError):
            loc.locate_stationary(None,None,None,None,output,scene)


def test_close_score_needs_two_clear_scans_and_one_consistent_winner():
    from tools.run.cabinet_localization import consensus
    def scan(t, gap, rival_x=.095):
        return dict(source_scan_observed_s=t, candidates=[
            dict(xy_yaw=[0,0,0], within_10cm_fraction=.92,combined_error_m=.05),
            dict(xy_yaw=[rival_x,0,.15], within_10cm_fraction=.91,combined_error_m=.05+gap)])
    assert consensus([scan(1,.0049),scan(2,.0073),scan(3,.0076)],.05)==[0,0,0]
    assert consensus([scan(1,.0049,2.),scan(2,.0073),scan(3,.0076)],.05) is None
    assert consensus([scan(1,.0049),scan(2,.004),scan(3,.0076)],.05) is None


def test_independent_searches_confirm_nearby_winner_but_not_aliases_or_duplicate_scans():
    from copy import deepcopy
    from tools.run.cabinet_localization import consensus, repeated_consensus
    bursts = []
    for group, x in enumerate([.792, .787, .789]):
        scans = []
        for index in range(3):
            baseline = .087 - index*.00065
            best = dict(xy_yaw=[x,-.62,1.05],within_10cm_fraction=.91,combined_error_m=.06,ray_error_m=baseline)
            alternative = dict(best,xy_yaw=[x+.075,-.62,1.20],combined_error_m=.063,ray_error_m=baseline+.004)
            scans.append(dict(source_scan_observed_s=group*15+index*.2,candidates=[best,alternative]))
        assert consensus(scans,.05) is None
        bursts.append(scans)
    assert repeated_consensus(bursts,.05)==[.789,-.62,1.05]
    assert repeated_consensus([bursts[0]]*3,.05) is None
    alias = deepcopy(bursts)
    alias[-1][0]['candidates'][1]['xy_yaw'][0] += 1.
    assert repeated_consensus(alias,.05) is None
    for scan in bursts[1]:
        scan['candidates'][1]['ray_error_m'] = scan['candidates'][0]['ray_error_m']
    assert repeated_consensus(bursts,.05) is None


def test_blocked_end_replans_same_goal_then_checks_shorter_stop():
    import time
    from threading import RLock
    from types import SimpleNamespace
    from unittest.mock import Mock
    from tools.run.cabinet_path_review import CabinetReview
    from home_robot_tasks.navigation_trial import NearGoal

    poly = [[-.01,-.01],[.01,-.01],[.01,.01],[-.01,.01]]
    area = dict(origin_xy_m=np.array([0.,0.]), resolution_m=.05, feasible_by_yaw=np.ones((72,14,16),bool))
    area['feasible_by_yaw'][0,4,5] = False
    trial = SimpleNamespace(area=area,required_map_revision=None,
                            navigation_body=dict(footprint_xy_m=poly,padded_outline_xy_m=poly,clearance_m=.01,
                                                 base_footprint_xy_m=poly,component_footprints=[poly],component_z_base_m=[[0,.1]],self_mask_xy_m=poly))
    trial.map_free = lambda p: NearGoal.map_free(trial,p)
    start,goal = [.075,.225,0.],[.375,.225,0.]
    original = dict(final_goal=goal,goal=goal,role='final',pose=start)
    nav=dict(ready=True,path=[start,goal],goal=goal,map_revision=None)
    t=time.monotonic()
    state=SimpleNamespace(lock=RLock(),nav2_control={'execute':False},nav2_feedback=nav,trial=trial,
        cabinet_review=original,reviewed_plan=None,scan_history=[{'observed_s':t}],pose_stamp=t,
        scan_stamp=t,pose=start,stationary_localization=dict(ready=True,observed_s=t),
        sensors_ready=lambda _:True,record=Mock(),scan_points=[[1.,1.]],depth_points=[[1.,1.,.1]],navigation_update=None)
    def apply(update):
        state.navigation_update=update
        trial.area=update['area']
        trial.required_map_revision=update['revision']
    state.apply_navigation_update=apply
    evidence=Mock(origin=np.array([0.,0.]),res=.05,reach=.02,grid=np.zeros((14,16)),pose=start,face=dict(point=[.50,.225],yaw=0))
    evidence.requirements.return_value=([],set(),set(),False)
    evidence.visible.return_value=(None,None)
    review=CabinetReview()
    review.pending=(evidence,)
    def check():
        review.verify_plan(state,np.ones((2,2)),t,{},np.eye(4))
    check()
    assert trial.required_map_revision and state.cabinet_review is original
    assert not trial.area['feasible_by_yaw'][:,4,5].any() and area['feasible_by_yaw'][1,4,5]
    assert state.reviewed_plan is None
    check()  # stale pre-reroute path
    assert state.cabinet_review is original
    nav['map_revision']=trial.required_map_revision
    nav.update(path=None,ready=False,rejected_goal=goal)
    check()
    report=state.cabinet_review
    assert report['role']=='waypoint' and report['final_goal']==goal
    assert .15 < report['goal'][0] < .25 and state.reviewed_plan is None
    # The shorter stop is only a candidate until its own path has passed.
    nav.update(ready=True,goal=report['goal'],path=[start,report['goal']],rejected_goal=None)
    check()
    assert state.reviewed_plan['goal']==report['goal']
