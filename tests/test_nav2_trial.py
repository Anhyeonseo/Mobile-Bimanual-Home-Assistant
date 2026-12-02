import json,math,time
from pathlib import Path
import numpy as np
import pytest

from home_robot_tasks.nav2_trial import Nav2Trial,obstacle_grid,nav2_trial_config

ROOT=Path(__file__).resolve().parents[1]


def trial():
    from pulse_mobile_base import PATTERNS
    read=lambda name:json.loads((ROOT/'config/home_assistant'/name).read_text())
    area=dict(feasible_by_yaw=np.ones((72,100,100),bool),resolution_m=.05,origin_xy_m=np.array([-2.5,-2.5]))
    t=Nav2Trial(read('s4_base.nominal.json'),area,patterns=PATTERNS,
        navigation_body=read('navigation_body.fixed.json'),command_profile=read('s4_base.command-candidate.json'),
        controller_maximum_raw=read('s4_unified.policy.json')['maximum_wheel_speed_raw'])
    t.plan((0,0,0));return t


def feedback(t,at,**changes):
    result=dict(ready=True,observed_s=at,goal=list(t.goal),odom_s=at,depth_s=at,
        executing=True,command_s=at,twist=[.016,0,0],result=None,error=None)
    result.update(changes);return result


@pytest.mark.parametrize('remaining',[0.,.05,.14])
def test_explicit_map_goal_can_resume_near_destination_without_extending_target(remaining):
    t=trial();t.target_pose=(remaining,0,.4);t.state='PREVIEW'
    t.plan((0,0,0))
    assert t.goal==t.target_pose
    assert not any(t.command(1,(0,0,0),1,sensors_fresh=True,corridor_clear=True))
    t.target_pose=(t.distance+.01,0,.4);t.state='PREVIEW'
    with pytest.raises(ValueError,match='distance'):t.plan((0,0,0))


def test_nav2_cannot_move_before_operator_start_even_with_valid_command():
    t=trial();t.nav=feedback(t,1)
    assert not any(t.command(1,(0,0,0),1,sensors_fresh=True,corridor_clear=True))
    with pytest.raises(ValueError):t.start(1,(0,0,0),operator_confirmed=False)
    t.start(1,(0,0,0),operator_confirmed=True);t.nav=feedback(t,1.1)
    raw=t.command(1.1,(0,0,0),1.1,sensors_fresh=True,corridor_clear=True)
    assert raw[0]<0 and raw[1]==-raw[0] and raw[2:]==(0,0)
    assert max(map(abs,raw))<=100


@pytest.mark.parametrize('twist',[(.016,0,0),(-.016,.013,.09),(0,-.013,-.09),(.016,.013,.09)])
def test_installed_limit_preserves_combined_three_wheel_direction(twist):
    from home_robot_tasks.base_motion import TeleopCommandModel
    t=trial();original=TeleopCommandModel(json.loads((ROOT/'config/home_assistant/s4_base.command-candidate.json').read_text()))
    original_raw=original.raw_command(twist);limited=t.model.raw_command(twist)
    assert max(map(abs,limited))<=100
    factor=max(map(abs,limited))/max(map(abs,original_raw))
    assert limited==pytest.approx(tuple(v*factor for v in original_raw))


@pytest.mark.parametrize('kind',['expired','wrong_goal','old_epoch','no_action','no_sensor','obstacle','backend_not_ready'])
def test_nav2_gate_never_replays_invalid_movement(kind):
    t=trial();t.start(1,(0,0,0),operator_confirmed=True);t.nav=feedback(t,2)
    if kind=='expired':t.nav['command_s']=1.5
    if kind=='wrong_goal':t.nav['goal']=[99,99,0]
    if kind=='old_epoch':t.nav['command_s']=.99
    if kind=='no_action':t.nav['executing']=False
    if kind=='backend_not_ready':t.nav['ready']=False
    assert not any(t.command(2,(0,0,0),2,sensors_fresh=kind!='no_sensor',corridor_clear=kind!='obstacle'))


def test_nav2_done_requires_pose_agreement_and_then_measured_stop():
    t=trial();t.start(1,(0,0,0),operator_confirmed=True);t.nav=feedback(t,2,result='SUCCEEDED')
    with pytest.raises(ValueError,match='disagrees'):t.command(2,(0,0,0),2,sensors_fresh=True,corridor_clear=True)
    assert not any(t.command(2,t.goal,2,sensors_fresh=True,corridor_clear=False))
    assert t.state=='SETTLING'
    with pytest.raises(ValueError):t.finish(False)
    t.finish(True);assert t.state=='SUCCEEDED'


def test_readiness_requires_fresh_ros_observations():
    t=trial();now=time.monotonic();t.nav=feedback(t,now);assert t.backend_ready()
    t.nav['odom_s']=now-1;assert not t.backend_ready()


def test_depth_grid_excludes_robot_but_keeps_upper_obstacles_and_unknown():
    body=[[-.2,-.2],[.2,-.2],[.2,.2],[-.2,.2]]
    grid=obstacle_grid([[0,0,.5],[.5,0,1]],body,pose=(1.,2.,math.pi/2),origin=(-.25,.75))
    assert np.count_nonzero(grid==100)==1 and grid[70,50]==100
    assert np.count_nonzero(grid==-1)==9999
    assert np.all(obstacle_grid([],body)==-1)
    rectangular=obstacle_grid([[.5,0,1],[8,0,1]],body,shape=(40,80),resolution=.05,origin=(-1.,-1.))
    assert rectangular.shape==(40,80) and rectangular[20,30]==100
    assert np.count_nonzero(rectangular==100)==1


def test_config_reuses_lift_footprint_and_depth_without_amcl_or_differential_model():
    import yaml
    template=yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    cfg=nav2_trial_config(template,ROOT)
    assert '/s4_nav2_trial/amcl' not in cfg
    assert cfg['/s4_nav2_trial/controller_server']['ros__parameters']['enable_stamped_cmd_vel']
    dwb=cfg['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']
    assert dwb['max_vel_x']==.008 and dwb['max_vel_theta']==.045
    assert dwb['sim_time']==8.
    local=cfg['/s4_nav2_trial/local_costmap/local_costmap']['ros__parameters']
    assert local['use_maximum'] and 'depth_layer' in local['plugins']
    assert not local['depth_layer']['footprint_clearing_enabled']
    global_map=cfg['/s4_nav2_trial/global_costmap/global_costmap']['ros__parameters']
    assert 'depth_layer' in global_map['plugins'] and global_map['use_maximum']
    assert global_map['depth_layer']['map_topic']=='/s4_nav2_trial/global_depth_grid'
    assert local['footprint_padding']==0.
    body=json.loads((ROOT/'config/home_assistant/navigation_body.fixed.json').read_text())
    poly=np.array(body['footprint_xy_m']);edges=np.roll(poly,-1,axis=0)-poly
    normals=np.column_stack((edges[:,1],-edges[:,0]))/np.linalg.norm(edges,axis=1)[:,None]
    bounds=np.sum(normals*poly,axis=1)
    for costmap in (local,global_map):
        padded=np.array(json.loads(costmap['footprint']))
        assert np.max(padded@normals.T-bounds,axis=0)==pytest.approx(
            np.full(len(poly),body['clearance_m']),abs=1e-8)
    assert local['footprint']!=template['/offline_nav2/local_costmap/local_costmap']['ros__parameters']['footprint']
    for name in ('global_costmap','local_costmap'):
        layer=cfg[f'/s4_nav2_trial/{name}/{name}']['ros__parameters']['obstacle_layer']['scan']
        assert layer['min_obstacle_height']==0. and layer['max_obstacle_height']==1.12
    target=nav2_trial_config(template,ROOT,map_target=True)
    omni=target['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']
    assert omni['min_vel_x']==-.008 and omni['max_vel_x']==.008
    assert omni['PathAlign.scale']==omni['GoalAlign.scale']==0
    assert omni['ObstacleFootprint.scale']==dwb['ObstacleFootprint.scale']
    assert omni['RotateToGoal.scale']==dwb['RotateToGoal.scale']
    assert 0<omni['prune_distance']<omni['forward_prune_distance']


def test_nav2_route_wait_is_not_a_controller_fault_and_keeps_goal():
    t=trial();now=time.monotonic();t.start(now,(0,0,0),operator_confirmed=True)
    t.nav=feedback(t,now+.1,wait_reason='blocked route')
    assert not any(t.command(now+.1,(0,0,0),now+.1,sensors_fresh=True,corridor_clear=True))
    assert t.state=='WAITING_OBSTACLE' and t.goal is not None
    from home_robot_tasks.nav2_trial import recoverable_nav2_result
    assert all(recoverable_nav2_result('follow',n) for n in (102,103,104,105,106,107))
    assert not recoverable_nav2_result('follow',101)
    assert recoverable_nav2_result('plan',208) and not recoverable_nav2_result('plan',204)


def test_terminal_nav2_failure_cannot_launch_another_action():
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    from types import SimpleNamespace
    import threading
    b=Nav2SensorBridge.__new__(Nav2SensorBridge)
    b.error='Nav2 follow path 101: invalid controller';b.goal=[1,0,0]
    b.state=SimpleNamespace(lock=threading.RLock(),nav2_feedback={})
    # The rest of the live bridge is intentionally absent: neither planning,
    # publishing nor action startup is permitted after terminal failure.
    b.tick();b.tick()
    assert b.state.nav2_feedback['error']==b.error
    assert not b.state.nav2_feedback['ready'] and not b.state.nav2_feedback['executing']


def test_invalid_path_discards_old_commands_and_requests_fresh_plan():
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    from types import SimpleNamespace as NS
    import threading
    b=Nav2SensorBridge.__new__(Nav2SensorBridge)
    b.error=None;b.processes=[];b.publish_pose_depth=lambda:None;b.activate=lambda:None
    b.goal=[1,0,0];b.result=None;b.active='old';b.cancelling=False
    b.command_s=time.monotonic();b.twist=(.008,0,0);b.activated=True
    b.plan_future=None;b.planned_goal=b.goal;b.path=[[0,0,0],[1,0,0]]
    b.retry_after=0;b.wait_reason=None;b.last_pose=b.last_depth=time.monotonic();b.sequence=1
    b.follow=NS(poll=lambda _:NS(state='FAILED',reason='nav2_failed'),
                entries={'old':{'error_code':103,'error_message':'Resulting plan has 0 poses in it.'}},ready=lambda:True)
    b.planner=NS(server_is_ready=lambda:False)
    b.state=NS(lock=threading.RLock(),nav2_control={'goal':b.goal,'execute':True},
               nav2_feedback={},sensors_ready=lambda _:True)
    b.tick()
    assert b.error is None and b.active is None and b.path is None and b.planned_goal is None
    assert b.twist==(0,0,0) and b.command_s<0
    assert b.goal==[1,0,0] and b.state.nav2_feedback['wait_reason']
    assert not b.state.nav2_feedback['ready'] and not b.state.nav2_feedback['executing']


def test_immediate_obstacle_stops_and_cannot_resume_when_it_disappears(monkeypatch):
    t=trial();now=time.monotonic();t.start(now,(0,0,0),operator_confirmed=True)
    clock=[now];monkeypatch.setattr(time,'monotonic',lambda:clock[0])
    t.nav=feedback(t,now+.05)
    assert any(t.command(now+.05,(0,0,0),now+.05,sensors_fresh=True,corridor_clear=True))
    t.nav=feedback(t,now+.1)
    assert not any(t.command(now+.1,(0,0,0),now+.1,sensors_fresh=True,corridor_clear=False))
    assert t.collision_hold and t.resume_required and t.state=='WAITING_OBSTACLE'
    for delay in (.2,.4,.6):
        clock[0]=now+delay
        t.nav=feedback(t,now+delay)
        assert not any(t.command(now+delay,(0,0,0),now+delay,sensors_fresh=True,corridor_clear=True))
    assert t.recovery_ready and t.state=='WAITING_OBSTACLE'
    t.resume(now+.7,(0,0,0),now+.7,operator_confirmed=True,sensors_fresh=True,corridor_clear=True)
    assert not t.collision_hold and t.state=='RUNNING'
    # Old pre-stop output may not be replayed after the explicit resume.
    t.nav=feedback(t,now+.71,command_s=now+.05)
    assert not any(t.command(now+.71,(0,0,0),now+.71,sensors_fresh=True,corridor_clear=True))


def test_planner_wait_is_distinct_from_immediate_collision_hold():
    t=trial();now=time.monotonic();t.start(now,(0,0,0),operator_confirmed=True)
    t.nav=feedback(t,now+.1,wait_reason='replanning',ready=False)
    assert not any(t.command(now+.1,(0,0,0),now+.1,sensors_fresh=True,corridor_clear=True))
    assert not t.collision_hold and not t.resume_required


def test_early_stop_zone_extends_slow_motion_but_not_side_or_rear():
    from navigation_trial_web import State
    t=trial();s=State(t,None);s.pose=[0,0,0]
    s.nav2_feedback={'collision_twist':[.008,0,0]}
    front=max(p[0] for p in t.navigation_body['footprint_xy_m'])
    assert s.compute_corridor_hits(s.pose,t.goal,[[front+.17,0]],[])['lidar']
    assert not s.compute_corridor_hits(s.pose,t.goal,[[front+.30,0],[0,.6],[-.5,0]],[])['lidar']
    assert math.hypot(*t.obstacle_sweep((.008,0,0))[-1][:2])==pytest.approx(.15)
    assert math.hypot(*t.sweep((.008,0,0))[-1][:2])<.02


def test_nav2_zero_retains_only_collision_direction_for_bounded_interval():
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    b=Nav2SensorBridge.__new__(Nav2SensorBridge)
    b.twist=(0,0,0);b.last_motion_s=10.;b.last_motion_twist=(.008,0,0)
    assert b.collision_twist(10.3)==(.008,0,0)
    assert b.twist==(0,0,0)
    assert b.collision_twist(10.51)==(0,0,0)


def test_longer_obstacle_trial_keeps_speed_and_requires_explicit_start():
    t=trial();old_limit=t.model.limit
    from navigation_trial_web import make_trial
    from types import SimpleNamespace
    read=lambda n:json.loads((ROOT/'config/home_assistant'/n).read_text())
    t=make_trial(SimpleNamespace(nav2=True,nav2_distance=1.2,nav2_goal=(1.19,0,0)),
        read('s4_base.nominal.json'),t.area,read('navigation_body.fixed.json'))
    t.plan((0,0,0));assert t.model.limit==old_limit and t.active_timeout_s==540
    t.nav=feedback(t,1)
    assert not any(t.command(1,(0,0,0),1,sensors_fresh=True,corridor_clear=True))
    assert not t.route_valid((1.5,0,0))


def test_stale_ros_tf_or_depth_also_stops_otherwise_fresh_sensor_input():
    t=trial();t.start(1,(0,0,0),operator_confirmed=True);t.nav=feedback(t,2,odom_s=1.)
    assert not any(t.command(2,(0,0,0),2,sensors_fresh=True,corridor_clear=True))
    assert t.state=='WAITING_SENSOR'


def test_shorter_preview_uses_same_nav2_gates_and_displays_actual_distance():
    from types import SimpleNamespace
    from navigation_trial_web import make_trial,State
    source=trial()
    read=lambda n:json.loads((ROOT/'config/home_assistant'/n).read_text())
    t=make_trial(SimpleNamespace(nav2=True,nav2_distance=.3),read('s4_base.nominal.json'),
                 source.area,read('navigation_body.fixed.json'))
    t.plan((0,0,0));assert math.dist(t.goal[:2],(0,0))==pytest.approx(.3)
    assert '30cm' in State(t,None).snapshot()['scope']
    t.nav=feedback(t,1)
    assert not any(t.command(1,(0,0,0),1,sensors_fresh=True,corridor_clear=True))


def fixed_target(goal):
    from types import SimpleNamespace
    from navigation_trial_web import make_trial
    read=lambda n:json.loads((ROOT/'config/home_assistant'/n).read_text())
    return make_trial(SimpleNamespace(nav2=True,nav2_distance=.4,nav2_goal=goal),
        read('s4_base.nominal.json'),trial().area,read('navigation_body.fixed.json'))


def test_fixed_map_goal_returns_without_turning_body_to_reverse_heading():
    from navigation_trial_web import State
    t=fixed_target((-.3,0,-math.pi/6));path=t.plan((0,0,0))
    assert path==[]  # no invented straight preview before the Nav2 response
    t.nav=feedback(t,1,path=[[0,0,0],[-.3,0,-math.pi/6]])
    assert t.path((0,0,0),t.goal)==t.nav['path']
    assert '오른쪽 30°' in State(t,None).snapshot()['scope']
    t.nav=feedback(t,1,twist=[-.008,0,-.02])
    assert not any(t.command(1,(0,0,0),1,sensors_fresh=True,corridor_clear=True))
    t.start(1,(0,0,0),operator_confirmed=True)
    t.nav=feedback(t,1.1,twist=[-.008,0,-.02])
    assert any(t.command(1.1,(0,0,0),1.1,sensors_fresh=True,corridor_clear=True))
    assert not any(t.command(1.2,(0,0,0),1.2,sensors_fresh=True,corridor_clear=False))


@pytest.mark.parametrize('goal',[(.41,0,0),(-.41,0,0),(-.3,0,math.pi/2)])
def test_fixed_map_goal_retains_distance_and_turn_bounds(goal):
    with pytest.raises(ValueError,match='bounded trial'):fixed_target(goal).plan((0,0,0))


def test_fixed_map_goal_allows_planner_detour_but_rejects_occupied_endpoints():
    t=fixed_target((-.3,0,-math.pi/6));t.area['feasible_by_yaw'][:,:,47]=False
    assert t.plan((0,0,0))==[] and t.goal==(-.3,0,-math.pi/6)
    # The wall blocks the direct segment; actual Nav2 still has to find a path.
    assert not t.backend_ready()
    t.area['feasible_by_yaw'][:,:,44]=False
    with pytest.raises(ValueError,match='지도 장애물'):t.plan((0,0,0))
    t.area['feasible_by_yaw'][:]=True;t.plan((0,0,0));t.state='SUCCEEDED'
    with pytest.raises(ValueError,match='consumed'):t.plan((0,0,0))


def test_nav2_live_pose_cell_boundary_is_not_a_second_collision_authority():
    t=fixed_target((-.3,0,-math.pi/6))
    # A parked pose snaps to an offline blocked centre, while the destination
    # is valid. No output exists until actual Nav2 planning and explicit start.
    t.area['feasible_by_yaw'][:,:,50]=False
    t.plan((.01,0,0));assert not t.backend_ready()
    t.start(1,(.01,0,0),operator_confirmed=True)
    t.nav=feedback(t,1.1,twist=[-.008,0,0])
    assert any(t.command(1.1,(.009,0,0),1.1,sensors_fresh=True,corridor_clear=True))
    # Real obstacle evidence remains independent and latches user resumption.
    assert not any(t.command(1.2,(.009,0,0),1.2,sensors_fresh=True,corridor_clear=False))
    assert t.collision_hold and t.resume_required


def test_nav2_retains_trial_envelope_without_offline_cell_veto():
    t=trial();t.start(1,(0,0,0),operator_confirmed=True);t.nav=feedback(t,1.1)
    with pytest.raises(ValueError,match='envelope'):
        t.command(1.1,(1,0,0),1.1,sensors_fresh=True,corridor_clear=True)


def test_changed_map_does_not_admit_old_revision_velocity():
    t=trial();now=time.monotonic();t.start(now,(0,0,0),operator_confirmed=True)
    t.required_map_revision='new';t.nav=feedback(t,now+.1,map_revision='old')
    assert not t.backend_ready()
    assert not any(t.command(now+.1,(0,0,0),now+.1,sensors_fresh=True,corridor_clear=True))
    t.nav=feedback(t,time.monotonic(),map_revision='new')
    assert t.backend_ready()


def test_normal_offset_keeps_physical_clearance_without_axis_corner_overgrowth():
    from home_robot_tasks.nav2_trial import offset_convex_footprint
    import json
    body=json.loads((ROOT/'config/home_assistant/navigation_body.fixed.json').read_text())
    poly=np.array(body['footprint_xy_m']);gap=.03+math.sqrt(2)*.05/2
    padded=np.array(offset_convex_footprint(poly,gap))
    edges=np.roll(poly,-1,axis=0)-poly
    normals=np.column_stack((edges[:,1],-edges[:,0]))/np.linalg.norm(edges,axis=1)[:,None]
    bounds=np.sum(normals*poly,axis=1)
    assert np.max(padded@normals.T-bounds,axis=0)==pytest.approx(np.full(len(poly),gap),abs=1e-8)
    # Previous sign padding inflated diagonal sides more than the specified gap.
    previous=poly+np.sign(poly)*gap
    assert np.max(previous@normals.T-bounds)>gap*1.35
    # The independent 3 cm body clearance remains fully enclosed.
    physical=np.array(offset_convex_footprint(poly,.03))
    assert np.all(physical@normals.T<=bounds+gap+1e-9)


def test_explicit_alignment_turn_and_arrival_do_not_change_transit():
    from pulse_mobile_base import PATTERNS
    t=trial();t.target_pose=(.2,0,math.radians(67));t.state='PREVIEW'
    with pytest.raises(ValueError,match='turn'):t.plan((0,0,0))
    read=lambda n:json.loads((ROOT/'config/home_assistant'/n).read_text())
    a=Nav2Trial(read('s4_base.nominal.json'),t.area,patterns=PATTERNS,navigation_body=t.navigation_body,
        command_profile=read('s4_base.command-candidate.json'),controller_maximum_raw=100,
        target_pose=t.target_pose,manipulation_alignment=True)
    a.plan((0,0,0));a.start(1,(0,0,0),operator_confirmed=True);a.nav=feedback(a,2,result='SUCCEEDED')
    with pytest.raises(ValueError,match='disagrees'):a.command(2,(.15,0,a.goal[2]),2,sensors_fresh=True,corridor_clear=True)
    assert not any(a.command(2,(.18,0,a.goal[2]-.05),2,sensors_fresh=True,corridor_clear=True))
    assert a.state=='SETTLING'
    a.state='PREVIEW';a.target_pose=(.2,0,math.radians(91))
    with pytest.raises(ValueError,match='turn'):a.plan((0,0,0))


def test_alignment_changes_goal_tolerance_and_planned_speed_floor_only():
    import yaml
    template=yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    normal=nav2_trial_config(template,ROOT,map_target=True)
    aligned=nav2_trial_config(template,ROOT,map_target=True,manipulation_alignment=True)
    c=aligned['/s4_nav2_trial/controller_server']['ros__parameters']
    assert c['goal_checker']['xy_goal_tolerance']==.025
    assert c['goal_checker']['yaw_goal_tolerance']==.07
    tighter=nav2_trial_config(template,ROOT,map_target=True,manipulation_alignment=True,arrival_xy=.02)
    close=tighter['/s4_nav2_trial/controller_server']['ros__parameters']
    assert close['FollowPath']['xy_goal_tolerance']==close['goal_checker']['xy_goal_tolerance']==.02
    c['goal_checker'].update(xy_goal_tolerance=.1,yaw_goal_tolerance=.17)
    assert c['FollowPath']['min_speed_xy']==.0045
    assert c['FollowPath']['min_speed_theta']==.025
    c['FollowPath'].update(xy_goal_tolerance=.1,min_speed_xy=0.,min_speed_theta=0.)
    assert aligned['/s4_nav2_trial/planner_server']['ros__parameters']['GridBased']['tolerance']==0.
    aligned['/s4_nav2_trial/planner_server']['ros__parameters']['GridBased']['tolerance']=.1
    assert aligned==normal


def test_alignment_cannot_follow_a_nearby_substitute_goal():
    from home_robot_tasks.nav2_trial import alignment_goal_matches
    assert alignment_goal_matches([[0,0,0],[.1,.2,.3]],[.1,.2,.3])
    assert not alignment_goal_matches([[0,0,0],[.05,.15,.3]],[.1,.2,.3])
    assert not alignment_goal_matches([], [.1,.2,.3])
    assert not alignment_goal_matches([[float('nan'),.2,.3]], [.1,.2,.3])


def test_alignment_speed_floor_rejects_observed_stall_without_post_scaling():
    import yaml
    from home_robot_tasks.base_motion import TeleopCommandModel
    template=yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    cfg=nav2_trial_config(template,ROOT,map_target=True,manipulation_alignment=True)
    dwb=cfg['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']
    model=TeleopCommandModel(json.loads((ROOT/'config/home_assistant/s4_base.command-candidate.json').read_text()))
    model.limit=100
    # Match Jazzy KinematicParameters::isValidSpeed (including float epsilon).
    def accepted(twist):
        x,y,w=twist;v2=x*x+y*y;eps=1.1920929e-7
        return v2<=dwb['max_speed_xy']**2+eps and not (
            v2+eps<dwb['min_speed_xy']**2 and abs(w)+eps<dwb['min_speed_theta']) and any(twist)
    for raw in ((12,12,-23),(-16,16,0),(4,-28,23)):
        assert not accepted(model.expected_twist(raw))
    for twist in ((.0045,0,0),(-.0045,0,0),(0,.0045,0),(0,-.0045,0),(0,0,.025),(0,0,-.025)):
        assert accepted(twist)
        assert max(abs(v) for v in model.raw_command(twist))<=100
    assert not accepted((0,0,0))
    assert model.raw_command((0,0,0))==(0,0,0)  # Explicit STOP stays zero.


def fine_trial():
    t=trial();t.manipulation_alignment=True;t.fine_alignment=True
    t.target_pose=(.05,0,0);t.state='PREVIEW';t.arrival_xy=.01;t.arrival_yaw=math.radians(1)
    t.plan((0,0,0));return t


def test_fine_alignment_requires_stationary_start_and_bounded_goal():
    t=fine_trial()
    with pytest.raises(ValueError,match='정지'):t.start(1,(0,0,0),operator_confirmed=True)
    t.stationary_report=dict(ready=True,observed_s=1)
    t.start(1,(0,0,0),operator_confirmed=True)
    t=fine_trial();t.state='PREVIEW';t.target_pose=(.16,0,0)
    with pytest.raises(ValueError,match='15cm'):t.plan((0,0,0))


def fine_window(t,now,pose,span=1.5):
    t.nav=feedback(t,now,executing=False)
    t.stationary_report=dict(ready=True,observed_s=now,span_s=span,pose=list(pose))


def test_fine_alignment_requires_post_motion_window_not_single_nav2_success():
    t=fine_trial();t._fine_observe(2);t.nav=feedback(t,2,result='SUCCEEDED')
    assert not any(t.command(2,(.05,0,0),2,sensors_fresh=True,corridor_clear=True))
    assert t.state=='VERIFYING_ALIGNMENT'
    fine_window(t,2.1,(.05,0,0))
    t.command(2.1,(.05,0,0),2.1,sensors_fresh=True,corridor_clear=True)
    assert t.state=='VERIFYING_ALIGNMENT'
    fine_window(t,4,(.055,0,.01))
    t.command(4,(.055,0,.01),4,sensors_fresh=True,corridor_clear=True)
    assert t.state=='SETTLING' and t.fine_verified
    t.finish(True);assert t.state=='SUCCEEDED'


def test_fine_alignment_unstable_or_no_progress_stops_for_review():
    for unstable in (True,False):
        t=fine_trial();t._fine_observe(1);t.fine_steps=12
        if not unstable:fine_window(t,4,(.075,0,0))
        now=10 if unstable else 4
        assert not any(t.command(now,(.075,0,0),now,sensors_fresh=True,corridor_clear=True))
        assert t.state=='SETTLING' and not t.fine_verified
        t.finish(True);assert t.state=='ALIGNMENT_REVIEW'


@pytest.mark.parametrize('pose,axis,sign',[( (.0,0,0),0,1),((.08,0,0),0,-1),
    ((.05,.03,0),1,-1),((.05,-.03,0),1,1),((.05,0,-.05),2,1),((.05,0,.05),2,-1)])
def test_fine_steps_use_verified_single_axis_and_measure_between_outputs(pose,axis,sign):
    t=fine_trial();t.started=1;t._fine_observe(1);fine_window(t,3,pose)
    assert not any(t.command(3,pose,3,sensors_fresh=True,corridor_clear=True))
    assert t.state=='RUNNING' and t.phase=='FINE_CHECK'
    assert t.fine_twist[axis]*sign>0 and sum(abs(v)>1e-9 for v in t.fine_twist)==1
    # No output until the exact candidate's independent swept-body result arrives.
    assert not any(t.command(3.05,pose,3,sensors_fresh=False,corridor_clear=False))
    t.nav=feedback(t,3.1,executing=False)
    raw=t.command(3.1,pose,3.1,sensors_fresh=True,corridor_clear=True)
    assert any(raw) and max(map(abs,raw))<=100 and raw[3]==0
    assert 0<t.fine_duration<=.8
    t.nav=feedback(t,4.0,executing=False)
    assert not any(t.command(4.,pose,4.,sensors_fresh=True,corridor_clear=True))
    assert t.state=='VERIFYING_ALIGNMENT' and not any(t.fine_twist)


def test_fine_browser_loss_during_observation_cannot_launch_next_step():
    t=fine_trial();t._fine_observe(1);t.started=1;t.pause(2,'WAITING_BROWSER')
    fine_window(t,3,(0,0,0))
    assert not any(t.command(3,(0,0,0),3,sensors_fresh=True,corridor_clear=True))
    assert t.state=='WAITING_BROWSER' and t.resume_required


def test_fine_step_obstacle_stops_and_requires_new_observation_after_resume():
    t=fine_trial();t.started=1;t._fine_observe(1);fine_window(t,3,(0,0,0))
    t.command(3,(0,0,0),3,sensors_fresh=True,corridor_clear=True)
    t.nav=feedback(t,3.1,executing=False)
    assert any(t.command(3.1,(0,0,0),3.1,sensors_fresh=True,corridor_clear=True))
    t.nav=feedback(t,3.2,executing=False)
    assert not any(t.command(3.2,(0,0,0),3.2,sensors_fresh=True,corridor_clear=False))
    assert t.state=='WAITING_OBSTACLE' and t.resume_required and not any(t.fine_twist)


def test_fine_nav2_config_changes_only_final_checker_not_collision_or_velocity():
    import yaml
    template=yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    regular=nav2_trial_config(template,ROOT,map_target=True,manipulation_alignment=True)
    fine=nav2_trial_config(template,ROOT,map_target=True,manipulation_alignment=True,fine_alignment=True)
    c=fine['/s4_nav2_trial/controller_server']['ros__parameters']
    assert c['goal_checker']['xy_goal_tolerance']==.008 and c['goal_checker']['stateful'] is False
    c['goal_checker']=regular['/s4_nav2_trial/controller_server']['ros__parameters']['goal_checker']
    c['FollowPath']['xy_goal_tolerance']=.025
    assert fine==regular


def test_fine_alignment_rejects_stationary_window_from_replaced_map():
    t=fine_trial();t.required_map_revision='new'
    t.stationary_report=dict(ready=True,observed_s=1,map_revision='old')
    with pytest.raises(ValueError,match='정지'):t.start(1,(0,0,0),operator_confirmed=True)
    t.state='VERIFYING_ALIGNMENT';t.verification_started=1
    t.stationary_report.update(observed_s=4,span_s=1.5,pose=list(t.goal))
    t.nav=feedback(t,4,map_revision='new')
    assert not any(t.command(4,t.goal,4,sensors_fresh=True,corridor_clear=True))
    assert t.state=='VERIFYING_ALIGNMENT' and not t.fine_verified


def relative_web_state():
    from navigation_trial_web import State
    t=trial();t.fine_alignment=True;t.manipulation_alignment=True;t.state='PREVIEW'
    t.required_map_revision='reviewed-map';t.target_pose=(0,0,0)
    s=State(t,None);now=time.monotonic();s.controller_ready=True
    s.pose=[.1,.2,math.pi/2];s.pose_stamp=s.scan_stamp=s.depth_stamp=now
    s.scan_error=s.depth_error=None;s.navigation_required=True;s.navigation_revision='reviewed-map'
    s.stationary_localization=dict(ready=True,observed_s=now,map_revision='reviewed-map',pose=s.pose.copy())
    return s,now


def test_relative_fine_goal_binds_after_preparation_in_body_coordinates_once():
    s,now=relative_web_state();s.bind_relative_target([.01,-.025,0.],now)
    assert s.trial.goal==pytest.approx((.125,.21,math.pi/2))
    assert s.trial.state=='READY' and s.request is None and s.nonzero==0
    s.pose=[2,2,0]
    with pytest.raises(ValueError):s.bind_relative_target([.01,-.025,0.],now)
    assert s.trial.goal==pytest.approx((.125,.21,math.pi/2))


@pytest.mark.parametrize('fault',['unprepared','stale','revision','moving','pending','large','nan'])
def test_relative_fine_goal_requires_prepared_fresh_unused_bounded_observation(fault):
    s,now=relative_web_state();delta=[.01,-.025,0.]
    if fault=='unprepared':s.controller_ready=False
    elif fault=='stale':s.stationary_localization['observed_s']=now-1
    elif fault=='revision':s.stationary_localization['map_revision']='old'
    elif fault=='moving':s.nonzero=1
    elif fault=='pending':s.request='start'
    elif fault=='large':delta=[.16,0,0]
    elif fault=='nan':delta=[float('nan'),0,0]
    with pytest.raises(ValueError):s.bind_relative_target(delta,now)
    assert s.relative_target_binding is None


def test_blocked_relative_goal_stays_frozen_and_does_not_authorize_start():
    s,now=relative_web_state();s.trial.area['feasible_by_yaw'][:]=False
    with pytest.raises(ValueError,match='장애물'):s.bind_relative_target([.01,-.025,0.],now)
    assert s.relative_target_binding is not None and s.trial.state=='PREVIEW'
    assert s.trial.goal is not s.trial.target_pose
    assert s.request is None and s.nonzero==0
    with pytest.raises(ValueError):s.bind_relative_target([0,0,0],now)


@pytest.mark.parametrize('blocked',[False,True])
def test_station_waits_for_new_scan_and_matching_corridor(blocked):
    t=trial()
    p=(0,0,0)
    t.start(10,p,operator_confirmed=True)
    def step(at,scan,fresh,clear,**changes):
        t.nav=feedback(t,at,**changes)
        return t.command(at,p,at,scan_stamp=scan,sensors_fresh=fresh,corridor_clear=clear)
    assert not any(step(10.4,10.026,False,False))
    assert not any(step(13.,12.96,False,False))
    assert t.state=='WAITING_SENSOR' and not t.resume_required
    assert not any(step(13.1,10.026,True,True))
    assert t.state=='WAITING_SENSOR'
    assert not any(step(13.2,13.18,True,not blocked))
    if blocked:
        assert t.state=='WAITING_OBSTACLE' and t.collision_hold and t.resume_required
    else:
        assert t.state=='RUNNING'
        assert not any(step(13.21,13.18,True,True,command_s=13.19))
        assert any(step(13.25,13.21,True,True))


def test_checked_command_moves_on_recovery_cycle_and_new_obstacle_stops():
    t = trial()
    pose = (0, 0, 0)
    t.start(10, pose, operator_confirmed=True)
    twist = [.016, 0, 0]

    def step(at, stamp, fresh, clear, checked, **changes):
        t.nav = feedback(t, at, **changes)
        return t.command(at, pose, at, scan_stamp=stamp, sensors_fresh=fresh,
                         corridor_clear=clear, checked_twist=checked)

    assert not any(step(10.4, 10., False, False, None))
    assert any(step(10.63, 10.61, True, True, twist, command_s=10.57))
    assert not any(step(10.65, 10.61, True, True, [-.016, 0, 0]))
    assert not any(step(10.67, 10.66, True, False, twist, odom_s=9.))
    assert t.collision_hold and t.resume_required


def test_nav2_projects_newest_bracketed_depth_without_starving_on_faster_camera():
    from collections import deque
    from types import SimpleNamespace
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    bridge = SimpleNamespace(depth_frames=deque(), last_depth=0)
    project = lambda stamp, end, now: Nav2SensorBridge.depth_at_known_pose(
        bridge, stamp, str(stamp), [(10., (0, 0, 0)), (end, (0, 0, 0))], now)
    assert project(10.10, 10.0, 10.12) is None
    assert project(10.17, 10.0, 10.18) is None
    assert project(10.25, 10.20, 10.27) == (10.17, '10.17')
    bridge.last_depth = 10.17
    assert project(10.25, 10.20, 10.28) is None
    assert project(11.2, 10.30, 11.23) is None


def test_station_sweep_binds_sensor_expiry_action_and_nav_zero():
    from tools.run.navigation_trial_web import checked_wheel_proposal

    t = trial()
    t.start(10., (0,0,0), operator_confirmed=True)
    t.nav = feedback(t, 10.5, sequence=3)
    corridor = dict(goal=list(t.goal), nav_twist=t.nav['twist'], pose_stamp=10.4, scan_stamp=10.25,
                    depth_stamp=9.9, hits={'depth': [], 'lidar': []})
    checked = checked_wheel_proposal(corridor, t.nav, 10.5)
    assert checked['valid_until_s'] == pytest.approx(10.60)
    def step(at):
        return t.command(at, (0,0,0), at, sensors_fresh=True, corridor_clear=True, scan_stamp=10.25,
                         checked_twist=corridor['nav_twist'], checked_proposal=checked)
    assert any(step(10.52))
    assert not any(step(10.61))
    t.nav['twist'] = [0., 0., 0.]
    assert not any(step(10.55))
    assert checked_wheel_proposal(corridor, t.nav, 10.55) is None
    t.nav.update(twist=corridor['nav_twist'], sequence=4)
    assert not any(step(10.55))
    corridor['hits']['depth'] = [[.2,0.,.3]]
    assert checked_wheel_proposal(corridor, t.nav, 10.55) is None


def test_upper_parking_screens_to_goal_plus_tolerance_and_keeps_detour_preview():
    from navigation_trial_web import State
    t = trial()
    t.manipulation_alignment = True
    t.arrival_xy = .03
    t.navigation_body = dict(t.navigation_body, mode='measured_upper_travel')
    state = State(t, None)
    origin = [.3, .4, math.pi/2]
    goal = [.3, .46, math.pi/2]
    front = max(p[0] for p in t.navigation_body['footprint_xy_m'])
    hit = [[front+.105,0]]
    beyond = [[front+.16,0]]
    twist = (.008,0,0)
    assert state.compute_corridor_hits(origin, goal, hit, hit, twist)['depth']
    assert not any(state.compute_corridor_hits(origin, goal, beyond, beyond, twist).values())
    for other in ([.36,.4,0], [.3,.34,0]):
        assert state.compute_corridor_hits(origin, other, beyond, [], twist)['lidar']
    t.manipulation_alignment = False
    assert state.compute_corridor_hits(origin, goal, beyond, [], twist)['lidar']


def test_cabinet_drive_uses_the_laser_clock_and_the_checked_saved_scene():
    from navigation_trial_web import State, checked_wheel_proposal

    t = trial()
    t.lidar_navigation = True
    revision = t.required_map_revision = 'lidar-dock-1-10'
    state = State(t, None)
    state.pose, state.pose_stamp, state.scan_stamp, state.scan_error = [0,0,0], 10., 10., None
    assert state.sensors_ready(10.1)
    assert not state.sensors_ready(10.36)
    nav = feedback(t, 10., depth_s=-1., scan_s=10., sequence=4, map_revision=revision)
    clear = dict(goal=list(t.goal), nav_twist=nav['twist'], pose_stamp=10., scan_stamp=10.,
                 depth_stamp=-1., hits={'lidar': [], 'saved_map': False}, geometry_revision=revision)
    def checked(corridor, source):
        return checked_wheel_proposal(corridor, source, 10.1, lidar_navigation=True)
    approved = checked(clear, nav)
    assert approved and approved['depth_stamp'] is None and approved['valid_until_s'] == 10.25
    assert checked_wheel_proposal(clear,nav,10.1) is None
    assert checked(clear, dict(nav, scan_s=9.7)) is None
    assert checked(dict(clear, geometry_revision='old'), nav) is None
    for hits in ({'lidar':[]}, {'lidar':[[.25,0]],'saved_map':False}, {'lidar':[],'saved_map':True}):
        assert checked(dict(clear,hits=hits),nav) is None


def test_lidar_costmaps_keep_live_laser_and_saved_height_critic_without_depth_camera(tmp_path):
    import yaml
    template = yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    cfg = nav2_trial_config(template, ROOT, lidar_navigation=True, saved_scene=tmp_path/'saved.scene')
    for name in ('local_costmap','global_costmap'):
        params = cfg[f'/s4_nav2_trial/{name}/{name}']['ros__parameters']
        assert 'depth_layer' not in params and 'depth_layer' not in params['plugins']
        assert 'obstacle_layer' in params['plugins']
    assert 'saved_centres' in params['plugins']
    dwb = cfg['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']
    assert 'SavedDepth' in dwb['critics'] and 'ObstacleFootprint' in dwb['critics']


def test_lidar_tracking_replans_from_two_distinct_displaced_fixes():
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    bridge = Nav2SensorBridge.__new__(Nav2SensorBridge)
    bridge.global_grid_geometry = {'resolution':.05}
    bridge.path = [[0,0,0],[1,0,0]]
    assert not bridge.lidar_replan_needed((.2,.025,0),1.)
    assert not bridge.lidar_replan_needed((.2,.08,0),2.)
    assert not bridge.lidar_replan_needed((.2,.08,0),2.)
    assert bridge.lidar_replan_needed((.22,.075,0),3.)
    assert not bridge.lidar_replan_needed((.22,.012,0),4.)


def contact_review():
    from tools.run.cabinet_lidar import LidarObstacleReview
    def rect(x,y):
        return [[-x,-y],[x,-y],[x,y],[-x,y]]
    low, upper = rect(.10,.08),rect(.10,.12)
    return LidarObstacleReview(dict(clearance_m=.03,component_footprints=[low,upper],
        component_z_base_m=[[0.,.30],[.7,.9]],laser_footprints_xy_m=[low]))


def beam_sample(stamp, readings):
    ranges = [None]*360
    for ray,distance in readings.items():
        ranges[ray] = distance
    return dict(observed_s=stamp,lidar_xy_yaw=[0,0,0],angle_min=0.,
                angle_increment=math.tau/360,range_min=.05,ranges=ranges)


def test_thin_obstacle_is_held_on_one_ray_and_only_finite_clearance_removes_it():
    review = contact_review()
    pose, path, hit = [0,0,0],[[0,0,0],[.015,0,0]],[[.12,0]]
    def step(stamp,readings,hits):
        return review.evaluate(pose,path,beam_sample(stamp,readings),hits)[1]
    assert step(1.,{0:.12},hit) == 'recheck'
    assert step(1.,{0:.12},hit) == 'recheck'       # repeat IPC, identical scan
    assert step(2.,{},[]) == 'recheck'             # missing is not free
    assert step(3.,{0:.12},hit) == 'confirmed'     # thin obstacle on one beam
    assert step(4.,{0:.11},[]) == 'confirmed'      # a nearer return cannot clear it
    assert step(5.,{0:.6},[]) is None
    assert not review.contacts


def test_already_close_side_return_allows_checked_motion_away_after_another_scan():
    review = contact_review()
    pose, start = [0,0,0], [0,0,0]
    pt = [[0,.14]]
    assert review.evaluate(pose,[start],beam_sample(1.,{90:.14}),pt)[1] == 'recheck'
    assert review.evaluate(pose,[start,[0,-.01,0]],beam_sample(2.,{}),[])[1] is None
    assert review.contacts                     # the unchecked bearing remains remembered
    assert review.evaluate(pose,[start,[0,.01,0]],beam_sample(3.,{90:.14}),pt)[1] == 'confirmed'


def test_adjacent_measured_returns_confirm_even_on_first_scan():
    review = contact_review()
    sweep = [[0,0,0],[.01,0,0]]
    assert review.evaluate([0,0,0],sweep,beam_sample(1.,{0:.12,1:.121}),[[.12,0]])[1] == 'confirmed'


def test_cabinet_single_echo_pauses_wheels_without_latching_or_reusing_a_proposal():
    from navigation_trial_web import checked_wheel_proposal
    t=trial()
    t.lidar_navigation=True
    pose=(0,0,0)
    t.start(10,pose,operator_confirmed=True)
    t.nav=feedback(t,10.1,scan_s=10.08)
    assert not any(t.command(10.1,pose,10.1,sensors_fresh=True,corridor_clear=False,scan_stamp=10.08,lidar_review='recheck'))
    assert t.state=='WAITING_SENSOR' and not t.resume_required
    for at,stamp,command,allowed in [(10.15,10.08,10.14,False),(10.2,10.18,10.09,False),(10.25,10.23,10.24,True)]:
        t.nav=feedback(t,at,scan_s=stamp,depth_s=-1.,command_s=command,sequence=8)
        twist=t.nav['twist']
        corridor=dict(goal=list(t.goal),nav_twist=twist,hits={'lidar':[]},scan_stamp=stamp,pose_stamp=stamp)
        proposal=checked_wheel_proposal(corridor,t.nav,at,lidar_navigation=True)
        assert any(t.command(at,pose,stamp,sensors_fresh=True,corridor_clear=True,scan_stamp=stamp,
                             checked_twist=twist,checked_proposal=proposal)) == allowed
    t.observe_obstacle(10.3,10.3,lidar_review='confirmed')
    assert t.resume_required and t.state=='WAITING_OBSTACLE'


def test_cabinet_follow_replan_keeps_wheels_stopped_until_a_fresh_checked_new_action():
    from navigation_trial_web import State, checked_wheel_proposal
    t=trial();t.lidar_navigation=True
    pose=(0,0,0);t.start(10,pose,operator_confirmed=True)
    state=State(t,None)
    revision=t.required_map_revision='lidar-dock-0-test'
    def step(at, stamp, seq, *, ready=True, wait=None):
        t.nav=feedback(t,at,scan_s=stamp,odom_s=stamp,sequence=seq,map_revision=revision,
                       ready=ready,executing=ready,wait_reason=wait)
        twist=t.nav['twist']
        clear=dict(goal=list(t.goal),nav_twist=twist,scan_stamp=stamp,pose_stamp=stamp,
                   hits={'lidar':[],'saved_map':False},geometry_revision=revision)
        proof=checked_wheel_proposal(clear,t.nav,at,lidar_navigation=True)
        return t.command(at,pose,stamp,scan_stamp=stamp,sensors_fresh=0<=at-stamp<=.35,
                         corridor_clear=True,checked_twist=twist,checked_proposal=proof)
    assert not any(step(10.1,10.08,4,ready=False,wait='Nav2 경로 재계산 대기'))
    assert state.sensor_control()['execute'] and not t.resume_required
    assert not any(step(12.5,12.13,4,ready=False))
    assert not any(step(12.8,12.75,4))
    assert not any(step(13.1,12.73,5))
    assert t.state=='WAITING_SENSOR' and not t.resume_required
    assert any(step(13.3,13.25,5)) and t.state=='RUNNING'
    t.observe_obstacle(13.4,13.39,lidar_review='confirmed')
    assert t.collision_hold and t.resume_required and not state.sensor_control()['execute']


@pytest.mark.parametrize('blocked', [True,False])
def test_cabinet_parks_at_nearest_clear_gap_across_the_face(tmp_path,blocked):
    from types import SimpleNamespace
    from tools.run.cabinet_lidar import LidarDock
    from tools.run.cabinet_navigation import cabinet_gap, cabinet_gap_reached, parking_gap_target
    grid=np.zeros((30,30),int)
    square=[[-.03,-.03],[.03,-.03],[.03,.03],[-.03,.03]]
    body=dict(clearance_m=.03,base_footprint_xy_m=square,footprint_xy_m=square,
              component_footprints=[square],component_z_base_m=[[0.,.12]])
    face=dict(point=[.8,.7],yaw=0.,lateral_m=[-.15,.15])
    if blocked:
        grid[6:22,13]=100  # A second obstacle across the full frontage at x=.65.
        grid[6:22,14:17]=100
    scene=tmp_path/'saved.scene';scene.write_text('cabinet-depth-v1 .05 .03 0\n')
    start=[.45,.70,0.]
    dock=LidarDock(dict(data=grid,origin=[0.,0.],resolution=.05,width=30,height=30),
                   body,scene,start,face,.8)
    t=SimpleNamespace(maximum_turn=.5,arrival_yaw=.07,distance=.65,area={'feasible_by_yaw':np.ones((72,1,1))})
    goals=list(dock.parking_goals(t,start))
    gaps=[cabinet_gap(q,face,body) for q in goals]
    assert gaps and all(dock.free(q) for q in goals)
    assert np.all(np.diff(gaps)>=-1e-9) and max(gaps)<=cabinet_gap(start,face,body)+1e-9
    target=parking_gap_target(SimpleNamespace(lidar_navigation=True,park_gap_target_m=gaps[0]))
    assert cabinet_gap_reached(goals[0],face,body,target)
    assert not cabinet_gap_reached(start,face,body,target)
    assert not cabinet_gap_reached(goals[0],face,body,None)
    if blocked:
        assert gaps[0]>.12
    else:
        assert .03-1e-9<=gaps[0]<.05


def test_lidar_dock_uses_finite_front_and_height_matched_original_voxels(tmp_path):
    from tools.run.cabinet_lidar import LidarDock

    grid = np.zeros((20,20),int)
    grid[5:16,10] = 100
    grid[3,5] = -1
    grid[16,7] = 100
    saved = dict(data=grid,origin=[0.,0.],resolution=.05,width=20,height=20)
    square = [[-.04,-.04],[.04,-.04],[.04,.04],[-.04,.04]]
    body = dict(clearance_m=.015,footprint_xy_m=square,component_footprints=[square],
                component_z_base_m=[[0.,.12]])
    scene = tmp_path/'saved.scene'
    scene.write_text('cabinet-depth-v1 .05 .015 1\n18 1 1\n4 -.02 -.02 .02 -.02 .02 .02 -.02 .02\n6 6\n')
    dock = LidarDock(saved,body,scene,[.25,.45,0],dict(point=[.52,.5],yaw=0.,lateral_m=[-.22,.22]),.8)
    assert dock.free([.42,.45,0])
    assert not dock.free([.49,.45,0])       # physical front
    assert not dock.free([.325,.325,0])     # original height-matched return
    assert not dock.free([.275,.175,0])     # unknown map cell
    assert not dock.free([.375,.825,0])     # separate obstacle
    assert not dock.sweep_free([.25,.325,0],[(0,0,0),(.15,0,0)])
    start=[.20,.325,0.];goal=[.42,.325,0.]
    assert dock.free(start) and dock.free(goal)
    assert not dock.path_free(start,[start,goal],goal)
    detour=[start,[.20,.55,0.],[.42,.55,0.],goal]
    assert dock.path_free(start,detour,goal)
    assert not dock.path_free(start,detour,[.42,.38,0.])


def test_station_tries_closer_nav2_goals_until_a_whole_route_is_clear(monkeypatch,tmp_path):
    from types import SimpleNamespace as NS
    from threading import RLock
    from unittest.mock import Mock
    from tools.run import cabinet_lidar, cabinet_path_review
    goals=[[.48,0.,0.],[.44,0.,0.],[.40,0.,0.]]
    face=dict(point=[.60,0.],yaw=0.,lateral_m=[-.20,.20])
    area=dict(feasible_by_yaw=np.ones((4,1,1)))
    body=dict(saved_depth_scene='saved.scene',ground_z_m=0.,base_footprint_xy_m=[[.06,0.]])
    seen=[]
    def check(start,path,goal):
        seen.append(goal)
        return goal==goals[2]
    dock=NS(parking_goals=lambda *_:goals,planning_area=lambda *_:area,
            planner_grid=np.zeros((1,1)),path_free=check,free=lambda _:True)
    monkeypatch.setattr(cabinet_lidar,'LidarDock',lambda *_:dock)
    monkeypatch.setattr(cabinet_path_review,'intermediate_goals',lambda *_:[])
    state=NS(trial=NS(area=area,navigation_body=body,arrival_yaw=.1),closed=Mock(),lock=RLock(),cabinet_leg=0,
             nav2_control=dict(review_cabinet=True),nav2_feedback={},cabinet_review=None,
             pose=[0.,0.,0.],record=Mock(),sensors_ready=lambda _:True)
    revision=[]
    state.apply_navigation_update=lambda update:revision.append(update['revision'])
    scans=iter(range(12))
    def tick(_):
        next(scans)
        stamp=time.monotonic()-.1
        state.pose_stamp=state.scan_stamp=stamp
        state.stationary_localization=dict(ready=True,observed_s=stamp)
        state.cabinet_face=dict(stamp=stamp,face=face)
        if not state.cabinet_review:
            return False
        report=state.cabinet_review
        if report.get('checked_path'):
            return True
        goal=report['goal']
        assert goal is not None
        state.nav2_feedback=dict(map_revision=revision[-1],goal=goal,ready=goal!=goals[0],
                                 rejected_goal=goal if goal==goals[0] else None,path=[state.pose,goal])
        return False
    state.closed.wait.side_effect=tick
    cabinet_lidar.review_worker(state,NS(area=tmp_path/'area',cabinet_route={'table_height_m':.8}),
                                dict(origin=[0.,0.],resolution=.05))
    report=state.cabinet_review
    assert seen==goals[1:] and report['final_goal']==goals[2] and report['role']=='final'
    assert report['goal_gap_m']==pytest.approx(.14) and report['checked_path']==[state.pose,goals[2]]
    assert report['rejected']=={'Nav2 경로 없음':1,'경로와 저장 장애물 겹침':1}


@pytest.mark.parametrize('code,stale,rejected', [(208,False,True),(206,False,True),(205,False,False),
                                                 (207,False,False),(208,True,False)])
def test_parked_candidate_rejection_belongs_to_requested_goal(code, stale, rejected):
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    from types import SimpleNamespace as NS
    from threading import RLock
    b=Nav2SensorBridge.__new__(Nav2SensorBridge)
    goal=[1.,2.,0.]
    b.goal=goal; b.planned_goal=[.8,2.,0.] if stale else goal
    b.state=NS(lock=RLock(), nav2_control={'goal':goal}, nav2_feedback={})
    b.processes=[]; b.error=b.active=b.result=b.wait_reason=b.path=None
    b.apply_navigation_update=b.publish_pose_depth=b.activate=lambda:None
    b.plan_revision=b.map_revision=None; b.activated=b.plan_accepted=True
    b.last_depth=b.last_pose=b.command_s=0.; b.twist=(0.,0.,0.); b.sequence=0
    b.collision_twist=lambda now:b.twist
    b.plan_future=NS(done=lambda:True,result=lambda:NS(status=6,result=NS(error_code=code)))
    b.tick()
    feedback=b.state.nav2_feedback
    assert feedback['error'] is None and feedback['ready'] is False
    assert feedback['rejected_goal'] == (goal if rejected else None)


def test_raised_arm_depth_is_checked_at_component_height():
    from navigation_trial_web import State
    t = trial()
    def rectangle(front):
        return [[-.12,-.20],[front,-.20],[front,.20],[-.12,.20]]
    body = dict(footprint_xy_m=rectangle(.25), self_mask_xy_m=rectangle(.20),
                component_footprints=[rectangle(.20),rectangle(.25)],
                component_z_base_m=[[-.05,1.04],[.833,1.10]], clearance_m=.03)
    t.navigation_body=body
    state=State(t,None)
    pose,goal,twist = [0,0,0],[.3,0,0],[.008,0,0]
    def hits(points):
        return state.compute_corridor_hits(pose,goal,[[.425,-.13]],points,twist)
    assert hits([[.425,-.13,.73]]) == dict(lidar=[[.425,-.13]],depth=[])
    assert hits([[.425,-.13,.80]])['depth']  # voxel and arm clearance overlap
    assert hits([[.425,-.13,.95]])['depth']
    assert hits([[.36,-.13,.73]])['depth']  # fixed chassis still blocks
    del body['component_z_base_m']
    assert hits([[.425,-.13,.73]])['depth']


def test_saved_depth_critic_only_enabled_with_height_scene(tmp_path):
    import yaml
    from home_robot_tasks.nav2_trial import nav2_trial_config
    from tools.run.navigation_trial_web import ROOT
    template = yaml.safe_load((ROOT/'config/nav2.alohamini.candidate.yaml').read_text())
    scene = tmp_path/'saved-depth.scene'
    cfg = nav2_trial_config(template, ROOT, saved_scene=scene)
    dwb = cfg['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']
    assert dwb['critics'][0] == 'SavedDepth'
    assert dwb['SavedDepth.scene'] == str(scene)
    assert 'ObstacleFootprint' in dwb['critics']
    layers = cfg['/s4_nav2_trial/global_costmap/global_costmap']['ros__parameters']['plugins']
    assert layers.index('saved_centres') > layers.index('inflation_layer')
    old = nav2_trial_config(template, ROOT)
    assert 'SavedDepth' not in old['/s4_nav2_trial/controller_server']['ros__parameters']['FollowPath']['critics']


def test_extended_lidar_hold_requires_new_clear_scan_and_command():
    from navigation_trial_web import checked_wheel_proposal
    t=trial()
    pose=(0,0,0)
    t.start(10,pose,operator_confirmed=True)
    t.nav=feedback(t,10.1)
    assert not any(t.command(10.1,pose,10.1,sensors_fresh=True,corridor_clear=False,
                             scan_stamp=10.08,lidar_preview_only=True))
    assert t.state=='WAITING_SENSOR' and not t.resume_required
    for at,scan,command,move in [(10.15,10.08,10.14,False),(10.2,10.18,10.09,False),
                                 (10.25,10.23,10.24,True)]:
        t.nav=feedback(t,at,command_s=command,sequence=5)
        twist=t.nav['twist']
        corridor=dict(goal=list(t.goal),nav_twist=twist,hits={'lidar':[],'depth':[]},
                      scan_stamp=scan,depth_stamp=at,pose_stamp=at)
        checked=checked_wheel_proposal(corridor,t.nav,at)
        raw=t.command(at,pose,at,sensors_fresh=True,corridor_clear=True,scan_stamp=scan,
                      checked_twist=twist,checked_proposal=checked)
        assert any(raw)==move
    assert t.first_preview_scan is None
    t.observe_obstacle(11,11,preview_only=True)
    t.observe_obstacle(13,13,preview_only=True)
    assert t.resume_required and t.state=='WAITING_OBSTACLE'


def test_missing_lifecycle_ack_requires_matching_state_on_same_server(monkeypatch):
    import sys
    from concurrent.futures import Future
    from types import SimpleNamespace
    from unittest.mock import Mock
    from home_robot_tasks.nav2_trial import Nav2SensorBridge
    msg = SimpleNamespace(State=SimpleNamespace(PRIMARY_STATE_INACTIVE=2, PRIMARY_STATE_ACTIVE=3),
                          Transition=SimpleNamespace(TRANSITION_CONFIGURE=1, TRANSITION_ACTIVATE=3))
    srv = SimpleNamespace(ChangeState=SimpleNamespace(Request=lambda: SimpleNamespace(transition=SimpleNamespace())),
                          GetState=SimpleNamespace(Request=lambda: SimpleNamespace()))
    monkeypatch.setitem(sys.modules, 'lifecycle_msgs.msg', msg)
    monkeypatch.setitem(sys.modules, 'lifecycle_msgs.srv', srv)
    bridge = Nav2SensorBridge.__new__(Nav2SensorBridge)
    bridge.activated = False
    bridge.life_index = 0
    bridge.life_started = time.monotonic()
    bridge.lifecycle = bridge.life_future = bridge.state_client = bridge.state_query = None
    bridge.namespace = '/demo'
    bridge.node = Mock()
    change, probe = Mock(), Mock()
    change.call_async.return_value = Future()
    probe.call_async.side_effect = [Future(), Future()]
    bridge.node.create_client.side_effect = [change, probe]
    bridge.activate()
    for state in (1, 2):
        bridge.probe_at = 0
        bridge.activate()
        bridge.state_query.set_result(SimpleNamespace(current_state=SimpleNamespace(id=state)))
        bridge.activate()
        assert bridge.life_index == (1 if state == 2 else 0)
    assert change.call_async.call_count == 1 and not bridge.activated
    assert [call.args[1] for call in bridge.node.create_client.call_args_list] == [
        '/demo/planner_server/change_state', '/demo/planner_server/get_state']


def test_demo_proposal_keeps_checked_twist_while_next_is_checked(monkeypatch):
    from tools.run.navigation_trial_web import checked_wheel_proposal
    from home_robot_tasks.nav2_trial import Nav2Trial
    now = 100.
    corridor = dict(goal=[1., 0., 0.], nav_twist=[.006, 0., 0.], hits={'lidar': [], 'saved_map': False},
                    scan_stamp=now-.4, pose_stamp=now-.1, depth_stamp=now-.1, geometry_revision=None)
    nav = dict(executing=True, ready=True, goal=[1., 0., 0.], twist=[.007, .001, 0.], odom_s=now-.1,
               observed_s=now-.1, command_s=now-.05, sequence=12, scan_s=now-.1, map_revision=None, path=[])
    monkeypatch.delenv('HOME_ROBOT_DEMO', raising=False)
    assert checked_wheel_proposal(corridor, nav, now, lidar_navigation=True) is None
    monkeypatch.setenv('HOME_ROBOT_DEMO', '1')
    proposal = checked_wheel_proposal(corridor, nav, now, lidar_navigation=True)
    assert proposal['twist'] == [.006, 0., 0.]
    # Never a twist from a corridor with hits, and never a stale scan.
    assert checked_wheel_proposal(dict(corridor, hits={'lidar': [[.3, 0.]]}), nav, now, lidar_navigation=True) is None
    assert checked_wheel_proposal(dict(corridor, scan_stamp=now-.7), nav, now, lidar_navigation=True) is None
    assert Nav2Trial._proposal_sequence_ok(dict(sequence=10), dict(sequence=12))
    assert not Nav2Trial._proposal_sequence_ok(dict(sequence=5), dict(sequence=12))
    monkeypatch.delenv('HOME_ROBOT_DEMO')
    assert not Nav2Trial._proposal_sequence_ok(dict(sequence=10), dict(sequence=12))
