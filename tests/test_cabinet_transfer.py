"""The NavFn leg, stationary handoff and evidence needed for a complete route."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("cv2")
pytest.importorskip("scipy")
from tools.lib.cabinet_route import CabinetRoute, IncompleteFace
from tools.lib.step6_bench import task
from tools.lib.step6_mission import MobileTransfer
from tools.run.verify_cabinet_transfer import scenarios


def _scan(distance):
    theta = np.arange(360)*np.pi/180
    x = np.cos(theta)
    ranges = distance/np.where(x > .1, x, 1.)
    valid = (x > .1) & (abs(ranges*np.sin(theta)) < .34)
    return dict(frame_id="lidar_a", ranges_m=ranges, valid=valid, angle_min_rad=0.,
                angle_increment_rad=np.pi/180, range_min_m=.12, range_max_m=3.5, base_from_lidar=np.eye(4))


def test_recorded_map_navfn_and_park_require_observations(tmp_path):
    route = CabinetRoute(task(36), tmp_path/"missing-navfn")
    scans = [_scan(route.front+.22) for _ in range(6)]
    assert route.locate(scans, .225)[0] == pytest.approx(.22)
    with pytest.raises(ValueError, match="parking"):
        route.locate(scans, .22, parking=True)
    with pytest.raises(ValueError, match="NavFn"):
        route.plan(.22)
    with pytest.raises(ValueError, match="approach range"):
        route.plan(float("nan"))
    scans[0]["valid"][:] = False
    scans[2]["valid"][:] = False
    with pytest.raises(IncompleteFace):
        route.locate(scans, .22)


def test_obstructed_access_cannot_use_a_cached_straight_line(monkeypatch):
    route = CabinetRoute(task(36), "not-executed")
    def mock_path(*args, **kwargs):
        _, _, x, y, u, v = map(int, kwargs["input"].splitlines()[0].split())
        return NS(stdout="\n".join(f"{a} {b}" for a,b in np.linspace((x,y),(u,v),20)))
    monkeypatch.setattr("tools.lib.cabinet_route.subprocess.run", mock_path)
    assert route.plan(.225)["distance_m"] == pytest.approx(.225-route.target)
    route.cost[:] = 254
    with pytest.raises(ValueError, match="outside reviewed path"):
        route.plan(.225)


def test_stopped_loaded_camera_rejects_creep_and_stale_commands():
    policy = object.__new__(MobileTransfer)
    obs = NS(anchor=(0.,)*18, motors=[NS(position=2048, speed=0, moving=0) for _ in range(18)],
             base_at_rest=True, at_rest=False)
    policy.phase = "transfer"
    policy.loaded_pose = obs.anchor, (2048,)*14
    obs.motors[4].speed = obs.motors[4].moving = 1
    assert policy.stationary(obs)
    obs.motors[4].position += 1
    assert policy.stationary(obs)
    obs.motors[4].position += 1
    assert not policy.stationary(obs)
    obs.motors[4].position = 2048
    obs.base_at_rest = False
    assert not policy.stationary(obs)
    obs.base_at_rest = True
    obs.anchor = (.001,)+(0.,)*17
    assert not policy.stationary(obs)
    obs.anchor = (0.,)*18
    obs.motors[17].moving = 1
    assert not policy.stationary(obs)
    obs.motors[17].moving = 0
    policy.phase = "inspect"
    assert not policy.stationary(obs)


def test_coverage_and_detection_trials_are_distinct_from_transfers():
    specs = list(scenarios())
    assert len(specs) == len(dict(specs))
    assert {s["encoder_gain"] for _, s in specs if "encoder_gain" in s} == {.96, 1.04}
    assert {s["approach_gap"] for _, s in specs if "approach_gap" in s} == {.2, .225, .25}
    assert sum(s.get("fault") == "payload_loss" for _, s in specs) == 4
    assert all(s.get("fault") is None for name, s in specs if name.startswith("paired-"))



@pytest.mark.parametrize("bias", [-.007, .007])
def test_reparking_checks_the_new_stationary_pose(bias):
    p = object.__new__(MobileTransfer)
    p.obs = NS(at_rest=True, anchor=(0.,)*18, measured=(0.,)*18)
    p.odom = NS(pose=(-.16, .09, 0.))
    p.revision = 0
    p.route = NS(target=.06, plan=lambda gap: dict(distance_m=gap-.06))
    p.phase = "localize"
    measurements = iter((.22, .06+bias, .06))
    checks = []

    def scans(expected):
        if p.phase == "park":
            assert p.lock == (*p.odom.pose[:2], 0.)
            assert p.park_x == p.odom.pose[0]
            checks.append(p.park_x)
        yield from ()
        return next(measurements), 0.

    def drive(phase, x):
        p.odom.pose = (x, .09, 0.)
        yield from ()

    def compute(f, arg):
        yield from ()
        return f(arg)

    p._scans, p._front, p._compute = scans, drive, compute
    assert not list(p._park())
    assert checks == [0., 0.]
    assert p.approach["corrections"] == 1
    assert p.origin[0] == pytest.approx(-.16 - bias)


def test_post_brake_record_survives_repeated_motor_read_plans(monkeypatch):
    from tools.lib.eraser_bench import Audit
    from tools.lib.realism import Realism
    from tools.lib.step6_bench import MissionAudit

    def prepare(bus, plan, plant):
        plant.capture_registers = lambda substep: None

    monkeypatch.setattr(Audit, "prepare", prepare)
    model = NS(joint=lambda name: NS(qposadr=[int(name) if name.isdecimal() else 0]))
    data = NS(qpos=np.zeros(16), joint=lambda name: None)
    plant = NS(model=model, data=data, arms={i: str(i+4) for i in range(12)})
    bus = MissionAudit(Realism.preset("typical", 36), None, 1., "all", 1000)
    bus.phase = "stop"
    for slot in range(240):
        bus.prepare(None, plant)
        for substep in range(5):
            data.qpos[5] = slot*5+substep
            plant.capture_registers(substep)
    assert np.array_equal(np.asarray(bus.stop_history)[:, 5], np.arange(1200))
