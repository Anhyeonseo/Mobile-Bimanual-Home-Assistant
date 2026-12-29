"""STEP 6 sensor-only preflight and independent collision reference."""
from dataclasses import replace
import math
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

mj = pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.motor_feedback import MotorFeedback
from so101_arm_bridge.parity_drive import ParityDrive
from so101_arm_bridge.policy_executor import Point
from so101_arm_bridge.robot_runtime import Ticket
from so101_arm_bridge.wire import ProtocolError
from tools.lib import elbow_assets, paraflex_assets
from tools.lib.parity_travel import TravelCheck, scan_points
from tools.lib.physics_runtime import BASIC
from tools.lib.physics_scene import PROFILE, LAYOUT
from tools.lib.sim_collision import CollisionCheck
from tools.lib.sim_runtime import create_simulator
from tools.lib.sim_sensors import SimSensors
from tools.lib.step6_guard import MeasuredCollision, Odometry, free_space_guard
from tools.lib.upgrade_trials import CompliantPlant, prepare_upgrade
from test_parity_runtime import binary  # host build of parity C controller

PROFILE_DATA = load_profile(PROFILE)
TABLE = [[.422, .008, .5448], [.688, .338, .5848]]


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    if not (elbow_assets.SRC/elbow_assets.ASSEMBLY).is_file() or not (
            paraflex_assets.SRC/"simulation/paraflex_gripper_test.xml").is_file():
        pytest.skip("cache the pinned upgrade CAD before running this test")
    root = tmp_path_factory.mktemp("step6-collision")
    prepare_upgrade(PROFILE_DATA, root)
    return root/"scene.xml"


def observation(stamp=20, wheels=(2048, 2048, 2048), q=BASIC):
    ticket = Ticket("session", 1, PROFILE_DATA.crc32, 0, 1, stamp, stamp+500)
    motors = []
    for i, axis in enumerate(PROFILE_DATA.axes):
        data = bytearray(15)
        if 14 <= i < 17:
            data[:2] = wheels[i-14].to_bytes(2, "little")
        data[6] = 120
        motors.append(MotorFeedback(axis.bus, axis.motor_id, 0, 0, 1000, bytes(data)))
    return SimpleNamespace(ticket=ticket, motors=tuple(motors), measured=tuple(q), now_ms=stamp)


def motion(obs, **updates):
    q = list(obs.measured)
    for i, x in updates.items():
        q[int(i[1:])] = x
    return (Point(obs.now_ms+100, tuple(q), (), 1, "whole_body"),)


def test_odometry_wraparound_motion_and_repeat_after_switch():
    odo = Odometry((.12, -.16, math.pi/2))
    odo.update(observation(20, (1, 4095, 4095)))
    obs = observation(40, (4094, 2, 0))
    dx, dy, w = ParityDrive.to_twist((-3, 3, 1))
    angle = math.pi/2+w/2
    expected = (.12+dx*math.cos(angle)-dy*math.sin(angle),
                -.16+dx*math.sin(angle)+dy*math.cos(angle), math.pi/2+w)
    assert odo.update(obs) == pytest.approx(expected)
    obs.ticket = replace(obs.ticket, generation=1, sample=2)
    assert odo.update(obs) == pytest.approx(expected)


@pytest.mark.parametrize("bad", ["stale", "session", "gap", "reordered", "same_stamp", "jump", "missing"])
def test_odometry_refuses_discontinuities(bad):
    odo = Odometry()
    before = odo.update(observation())
    obs = observation(40)
    if bad == "stale":
        obs.now_ms += 41
    elif bad == "session":
        obs.ticket = replace(obs.ticket, session="new")
    elif bad == "gap":
        obs = observation(65)
    elif bad == "reordered":
        obs = observation(18)
    elif bad == "same_stamp":
        obs = observation(20, (2048, 2049, 2048))
    elif bad == "jump":
        obs = observation(40, (500, 2050, 2048))
    elif bad == "missing":
        obs.motors = obs.motors[:-1]
    with pytest.raises(ValueError):
        odo.update(obs)
    assert odo.pose == before


def test_policy_runner_reserves_the_full_bench_from_nominal_start(scene):
    guard = free_space_guard(scene)
    obs = observation()
    assert guard.observe(obs) == (-.38, 0., 0.)
    guard(obs.measured, motion(obs), now_ms=20)
    assert {"bench", "payload"}.isdisjoint(guard._names)
    # Move the estimated base toward the reserved bench. The same rest
    # posture now intersects its no-entry zone, even with no simulated prop.
    guard.odometry.pose = (0., 0., 0.)
    guard.observe(observation(stamp=40))
    with pytest.raises(ValueError, match="obstacle_0"):
        guard(obs.measured, motion(obs), now_ms=40)


def test_no_implicit_world_or_moving_payload_and_refresh_map(scene):
    guard = MeasuredCollision(scene)
    assert not hasattr(guard, "_plant")
    assert {"bench", "payload"}.isdisjoint(guard._names)
    obs = observation()
    guard.observe(obs)
    # The arm sweep crosses the nominal bench but no such bench was supplied.
    through = motion(obs, q17=.11)
    guard(obs.measured, through, now_ms=20)
    guard.set_boxes([TABLE])
    assert guard.odometry.pose == (0., 0., 0.)
    guard(obs.measured, motion(obs), now_ms=20)
    with pytest.raises(ValueError, match="collision.*obstacle_0.*left_"):
        guard(obs.measured, through, now_ms=20)
    with pytest.raises(ValueError, match="invalid world obstacle"):
        guard.set_boxes([[[0., 0., 0.], [1., 2., math.nan]]])
    with pytest.raises(ValueError, match="obstacle_0"):
        guard(obs.measured, through, now_ms=20)
    guard.set_boxes([])
    guard(obs.measured, through, now_ms=20)


def test_cross_arm_and_committed_endpoint_sweeps_still_checked(scene):
    guard = MeasuredCollision(scene, boxes=[TABLE])
    obs = observation()
    guard.observe(obs)
    with pytest.raises(ValueError, match="left_.*right_"):
        guard(obs.measured, motion(obs, q0=-.35, q7=.35), now_ms=20)
    with pytest.raises(ValueError, match="obstacle_0"):
        guard(motion(obs, q17=.18)[0].target, motion(obs), now_ms=20, anchor_ms=40)
    guard(obs.measured, motion(obs), now_ms=20)


def test_uninitialized_stale_or_bad_feedback_cannot_reuse_old_pose(scene):
    guard = MeasuredCollision(scene)
    obs = observation()
    with pytest.raises(ValueError, match="missing"):
        guard(obs.measured, motion(obs), now_ms=20)
    guard.observe(obs)
    with pytest.raises(ValueError, match="stale"):
        guard(obs.measured, motion(obs), now_ms=61)
    obs.motors = (*obs.motors[:-1], replace(obs.motors[-1], code=1))
    with pytest.raises(ValueError, match="unusable"):
        guard.observe(obs)
    with pytest.raises(ValueError, match="missing"):
        guard(obs.measured, motion(obs), now_ms=20)


def test_wheel_and_map_coordinates_checked_even_without_motion_request(scene):
    box = ((.218, -.05, -.04), (.250, .05, .075))
    obs = observation()
    clear = MeasuredCollision(scene, boxes=[box])
    clear.observe(obs)
    clear(obs.measured, motion(obs), now_ms=20)
    nearer = MeasuredCollision(scene, boxes=[box], base_pose=(.023, 0., 0.))
    nearer.observe(obs)
    with pytest.raises(ValueError, match="obstacle_0.*chassis"):
        nearer(obs.measured, motion(obs), now_ms=20)


def test_multi_handle_exemption_requires_membership_in_same_free_body(scene):
    xml = ET.parse(scene).getroot()
    xml.find("compiler").set("meshdir", str(scene.parent))
    world = xml.find("worldbody")
    block = world.find("body[@name='block']")
    ET.SubElement(block, "geom", name="payload_bridge", size=".005", pos="0 0 .04")
    ET.SubElement(world, "geom", name="payload_decoy", size=".005", pos="0 0 2")
    model = mj.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    oracle = CollisionCheck(CompliantPlant(PROFILE_DATA, LAYOUT, model, bench=True))
    allowed = oracle._allow
    def idx(name):
        return model.geom(name).id
    assert allowed[idx("payload_bridge"), idx("right_a_fin_root")]
    assert not allowed[idx("payload_decoy"), idx("right_a_fin_root")]
    assert not allowed[idx("payload_bridge"), idx("left_wrist_pitch_housing")]


def test_lidar_does_not_look_up_labels_and_keeps_nearby_obstacle(scene, monkeypatch):
    model = mj.MjModel.from_xml_path(str(scene))
    plant = CompliantPlant(PROFILE_DATA, LAYOUT, model, bench=True)
    sensor = SimSensors(plant, measured_lidar=True)
    sensor.set_enabled("rgbd", False)

    def inject(model, data, origin, directions, groups, static, exclude, ids, ranges, count, distance):
        # Poison every hit with a robot ID. The three bearings correspond to
        # the central mast, an in-footprint obstacle and a more distant wall.
        ids[:] = model.geom("chassis").id
        ranges[:] = -1.
        ranges[[0, 60, 359]] = [.13, .125, .55]

    monkeypatch.setattr(mj, "mj_multiRay", inject)
    scan = sensor(0)["lidar"][1]
    sensor.close()
    assert np.flatnonzero(scan["valid"]).tolist() == [60, 359]
    travel = TravelCheck(None, None, 500)
    travel.points, travel.stamp = scan_points(scan), 0
    obs = observation()
    with pytest.raises(ProtocolError, match="lidar obstacle"):
        travel.guard(obs.measured, motion(obs, q14=.01), 20)


@pytest.mark.parametrize("delayed", [False, True])
def test_no_private_offsets_in_limits_encoding_or_stale_motion(scene, binary, monkeypatch, delayed):
    guard = MeasuredCollision(scene, base_pose=(-.38, 0., 0.))
    with create_simulator("mujoco", scene=scene, controller="parity", measured_guard=guard,
                          library=binary, delayed=delayed) as robot:
        plant = robot._lab.plant

        def forbidden(*args):
            raise AssertionError("controller requested hidden zero offsets")

        monkeypatch.setattr(plant, "physical_target", forbidden)
        robot.initialize()
        obs = robot.arm()
        for k in range(38):
            if k == 15:
                obs = robot.switch_policy()
            if k % 4 == 0:
                robot.submit_action(obs.action("base_velocity", [[.01, 0., 0.]]*4))
            obs = robot.step()
        assert guard.odometry.pose[0] > -.378
        assert np.linalg.norm(np.subtract(guard.odometry.pose[:2], plant.pose[:2])) < .0007
        row = list(obs.anchor)
        row[3] = 1.34
        with pytest.raises(ValueError, match="nominal joint reserve"):
            plant.to_wire(row)
        robot.stop()
        for _ in range(25):
            robot.poll_stop()
        assert robot.state == "STOPPED"


def test_invalid_preflight_feedback_stops_prior_queue(scene, binary):
    class Broken(MeasuredCollision):
        def observe(self, obs):
            if obs.ticket.sample >= 3:
                raise ValueError("malformed observation")
            return super().observe(obs)

    with create_simulator("mujoco", scene=scene, controller="parity", measured_guard=Broken(scene),
                          library=binary) as robot:
        robot.initialize()
        obs = robot.arm()
        robot.submit_action(obs.action("base_velocity", [[.01, 0., 0.]]*7))
        robot.step()
        with pytest.raises(ValueError, match="malformed"):
            robot.step()
        assert not robot.is_running() and robot._lab.read().queued == 0 and not robot.remaining
        with pytest.raises(ProtocolError):
            robot.get_observation()
