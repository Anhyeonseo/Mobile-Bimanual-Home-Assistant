"""Native G474 control, decoded STS writes, delayed actuators and real MuJoCo state."""
from __future__ import annotations

import math

import numpy as np
import pytest

mj = pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from so101_arm_bridge.whole_body_sil import WholeBodyLab
from tools.lib.feedback_physics import PhysicsBus
from tools.lib.motor_dynamics import JOINTS, MotorDynamics
from tools.lib.physics_scene import PROFILE, LAYOUT
from tools.lib.realism import Realism
from tools.lib.upgrade_trials import CompliantPlant, prepare_upgrade
from test_robot_runtime import library  # native C build fixture


@pytest.fixture(scope="module")
def model(tmp_path_factory):
    return prepare_upgrade(load_profile(PROFILE), tmp_path_factory.mktemp("motor-delay"))[0]


@pytest.fixture
def setup_lab(model, library):
    profile = load_profile(PROFILE)

    def make(realism=None, events=None):
        return WholeBodyLab(profile, library, LAYOUT, motor_bus=PhysicsBus(), events=events,
                            plant_factory=lambda p, g: CompliantPlant(p, g, model, bench=False,
                                                                    realism=realism))
    return make


def move(lab):
    target = list(lab.plant.to_si(lab.arm().checked().measured))
    for i in JOINTS:
        target[i] = .02 if i < 7 else -.02
    target[6], target[13] = .026, .024
    target[14:18] = .008, -.004, .015, .201
    lab.batch([(lab.now+20, target)], lab.now+95).checked()
    return target


def test_zero_motor_settings_keep_original_wire_and_scene(setup_lab):
    runs = []
    for realism in (None, Realism(), Realism(seed=13, lidar_dropout=.5, rgb_sigma_dn=10)):
        events = []
        lab = setup_lab(realism, events)
        assert lab.plant.motor_dynamics is None
        move(lab)
        lab.advance(60)
        lab.stop().checked()
        lab.advance(100)
        data = lab.plant.data
        runs.append((events, data.qpos.tobytes(), data.qvel.tobytes(), data.ctrl.tobytes()))
    assert runs[0] == runs[1] == runs[2]


def test_legacy_unpolled_packets_have_no_cancellation_marker(model, library):
    cfg = Realism(motor_delay_ms=5)
    lab = WholeBodyLab(load_profile(PROFILE), library, LAYOUT,
                       plant_factory=lambda p,g: CompliantPlant(p,g,model,bench=False,realism=cfg))
    move(lab)
    with pytest.raises(ValueError, match="requires STS register polling"):
        lab.advance(5)
    assert lab.plant.motor_dynamics.pending == 0 and not lab.plant.writes


def test_non_grid_delay_is_after_packet_and_before_motion_for_all_18_servos(setup_lab):
    lab = setup_lab(Realism(motor_delay_ms=17))
    p = lab.plant
    m = p.motor_dynamics
    move(lab)
    initial = m.applied
    assert not m.stopped and m.elapsed_ms == 0
    lab.advance(15)
    assert any(p.last_speeds) and m.pending > 0 and m.applied == initial
    assert p.data.actuator(p.arms[0]).ctrl[0] == 0
    assert p.data.actuator("lift").ctrl[0] == 0
    assert not any(p.to_si(p.values)[14:17])
    lab.advance(5)
    assert lab.read().checked().applied == lab.now
    assert p.data.actuator(p.arms[0]).ctrl[0] == m.applied[0] / 1e6 > 0
    assert 0 < p.data.joint(p.arms[0]).qpos[0] < p.data.actuator(p.arms[0]).ctrl[0]
    assert p.data.actuator("lift").ctrl[0] == m.applied[17]*.001 > 0
    for side, i in (("left", 6), ("right", 13)):
        gear = p.model.actuator(side+"_gripper").gear[0]
        expected = (m.applied[i] / 40_000_000 + .0017) * gear
        assert p.data.actuator(side+"_gripper").ctrl[0] == pytest.approx(expected)
    lab.advance(25)
    assert m.delay_min_ms == m.delay_max_ms == 17
    assert {i for _, _, i, _ in m.history} == set(range(18))
    assert all(t1-t0 == 17 for t0, t1, _, _ in m.history)
    assert p.to_si(p.values)[14] > .001


def test_joint_zero_bias_is_invisible_at_start_and_consistent_on_feedback(setup_lab):
    cfg = Realism(seed=314, joint_zero_sigma_rad=.01)
    lab = setup_lab(cfg)
    p = lab.plant
    biases = p.motor_dynamics.zero_rad
    start = lab.snapshot().checked()
    logical = p.to_si(start.status.measured)
    real = p.physical_target(logical)
    for i in JOINTS:
        name = p.arms[i]
        assert logical[i] == 0 and start.axes[i].position == 2048
        assert real[i] == p.data.joint(name).qpos[0] == p.data.actuator(name).ctrl[0] == biases[i]
    assert np.std([biases[i] for i in JOINTS]) > .002
    assert all(biases[i] == 0 for i in (6, 13, 14, 15, 16, 17))
    move(lab)
    lab.advance(30)
    for i in JOINTS:
        name = p.arms[i]
        assert p.data.actuator(name).ctrl[0] == pytest.approx(p.motor_dynamics.applied[i]/1e6 + biases[i])
        physical = p.data.joint(name).qpos[0]
        raw_position = int.from_bytes(PhysicsBus.arm(p, i)[:2], "little")
        assert raw_position == 2048 + round((physical-biases[i])*4096/math.tau)
        assert p.to_si(p.values)[i] == pytest.approx(physical-biases[i], abs=math.tau/8192 + 1e-6)
    assert biases == p.motor_dynamics.zero_rad


def test_logical_endpoint_must_fit_actual_hinge_travel(setup_lab):
    p = setup_lab(Realism(seed=32, joint_zero_sigma_rad=.012)).plant
    row = list(p.to_si(p.values))
    bias = p.motor_dynamics.zero_rad[0]
    row[0] = p.maxima[0][int(bias > 0)] - bias/2
    assert p.maxima[0][0] < row[0] < p.maxima[0][1]
    with pytest.raises(ValueError, match="outside fixture limits"):
        p.to_wire(row)


@pytest.mark.parametrize("source", ["stop", "feedback", "watchdog"])
def test_cancel_even_on_due_boundary_and_never_replay_pre_stop_setpoints(setup_lab, source):
    delay = 20 if source == "stop" else 130
    lab = setup_lab(Realism(motor_delay_ms=delay))
    m = lab.plant.motor_dynamics
    move(lab)
    if source == "feedback":
        lab.motor_bus.inject[0, 1] = "drop"
    lab.advance(20)
    if source == "stop":
        assert m.pending > 0 and m.elapsed_ms == delay
        lab.stop().checked()
    lab.advance(240)
    status = lab.read()
    expected = {"stop":"OK", "feedback":"FEEDBACK", "watchdog":"WATCHDOG"}
    assert status.fault == expected[source] and not status.queued
    assert m.stopped and m.cancelled > 0 and not m.pending and not m.braking
    assert not any(m.applied[14:]) and not any(lab.plant.last_speeds)
    assert all(t0 >= m.stop_ms for t0, _, _, _ in m.history)
    assert not any(i >= 14 for _, _, i, _ in m.history)


def test_stop_while_moving_brakes_after_lag_then_coasts_without_restart(setup_lab):
    lab = setup_lab(Realism(motor_delay_ms=17))
    p = lab.plant
    m = p.motor_dynamics
    target = move(lab)
    lab.advance(45)
    target[14:17] = [-.005, .003, -.01]
    lab.batch([(lab.now+20, target)], lab.now+90).checked()
    lab.advance(10)
    assert m.pending
    before = m.applied[14:]
    lab.stop().checked()
    lab.advance(5)
    assert m.stopped and not m.pending and m.cancelled > 0
    assert not any(p.last_speeds) and m.braking and m.applied[14:] == before
    lab.advance(15)
    assert not m.braking and not any(m.applied[14:])
    assert p.to_si(p.values)[14] > .001 and not lab.read().stop_confirmed
    lab.advance(120)
    assert all(t0 >= m.stop_ms and not value
               for t0, t1, i, value in m.history if t1 >= m.stop_ms and i >= 14)
    assert not any(p.to_si(p.values)[14:17])


def test_independent_reproducible_jitter_is_bounded_without_packet_reordering():
    def run(seed, sigma):
        cfg = Realism(seed=seed, motor_delay_ms=32, motor_jitter_ms=8, joint_zero_sigma_rad=sigma)
        m = MotorDynamics(cfg, .025)
        for j in range(1, 21):
            m.submit({i: j*100 for i in range(18)})
            for _ in range(5):
                m.step_ms()
        for _ in range(41):
            m.step_ms()
        assert m.coalesced > 0 and m.pending == 0 and m.applied == (2000,)*18
        assert all(24 <= t1-t0 <= 40 for t0, t1, _, _ in m.history)
        for i in range(18):
            trace = [(t0,t1) for t0,t1,index,_ in m.history if index == i]
            assert all(a < c and b < d for (a,b),(c,d) in zip(trace, trace[1:]))
        return m.zero_rad, list(m.history)

    offsets, history = run(15, .01)
    assert (offsets, history) == run(15, .01)
    assert offsets != run(16, .01)[0] and history != run(16, .01)[1]
    assert history == run(15, 0.)[1]


def test_joint_deadband_accumulates_changes_and_never_filters_drive_brakes():
    m = MotorDynamics(Realism(joint_deadband_rad=.002), .025)
    for x in (500, 1000, 2000, 2500):
        goals = dict(enumerate(m.applied))
        goals[0] = goals[6] = goals[14] = x
        m.submit(goals)
        m.step_ms()
        assert m.applied[0] == (0 if x <= 2000 else 2500)
        assert m.applied[6] == m.applied[14] == x
    assert m.suppressed == 3
    m.submit(dict.fromkeys(range(14,18), 0))
    m.step_ms()
    assert m.stopped and m.applied[14] == 0
    with pytest.raises(RuntimeError, match="restart"):
        m.submit(goals)
