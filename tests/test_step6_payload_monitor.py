"""Exercise only STS-visible observations. No plant truth is passed to the monitor."""
from types import SimpleNamespace

import pytest

from tools.lib.payload_monitor import PayloadMonitor


def sample(tick, *, carrying, relaxed=False, shift=0, bias=0):
    arm = [-5, 4, 1, 0]
    change = [-5, 3, 1, -3] if carrying else [0, 0, 0, 0]
    motors = [None]*7
    for i, zero, delta in zip((1, 2, 4, 6), arm, change, strict=True):
        reading = zero+delta+bias
        motors[i] = SimpleNamespace(position=2048-int(relaxed and i == 1),
                                    current=reading, load=2*reading)
    return SimpleNamespace(motors=motors, ticket=SimpleNamespace(observed_ms=tick*20),
                           anchor=(shift, 0., 0., 0., 0., 0., .0095, 0., 0.), at_rest=True)


def acquire(*, carrying=True, bias=0):
    guard = PayloadMonitor()
    for i in range(30):
        guard.tare(sample(i, carrying=False, bias=bias))
    guard.begin((-.3, .21, .08))
    for i in range(30, 58):
        obs = sample(i, carrying=carrying, bias=bias)
        guard.observe(obs)
    guard.confirm(obs)
    return guard


@pytest.mark.parametrize("bias", [-7, 0, 5])
def test_zeroed_when_empty_and_open_before_lift(bias):
    with pytest.raises(ValueError, match="unconfirmed"):
        acquire(carrying=False, bias=bias)
    guard = acquire(bias=bias)
    for t in range(58, 200):
        guard.observe(sample(t, carrying=True, bias=bias))
    guard.before_lowering()
    assert guard.report()["state"] == "handover"


@pytest.mark.parametrize("relaxed", [False, True])
def test_stops_on_sustained_loss_even_without_rack_or_shaft_motion(relaxed):
    guard = acquire()
    for t in range(58, 100):
        guard.observe(sample(t, carrying=t != 61, relaxed=t == 61))
    assert guard.state == "carrying"
    with pytest.raises(ValueError, match="payload support lost"):
        for t in range(100, 100+guard.WINDOW+3):
            guard.observe(sample(t, carrying=False, relaxed=relaxed))
    assert guard.state == "alert"
    if relaxed:
        assert guard.alert_ms <= (100+guard.FAST_WINDOW+2)*20
    with pytest.raises(ValueError):
        guard.observe(sample(140, carrying=True))
    with pytest.raises(ValueError):
        guard.before_lowering()


@pytest.mark.parametrize("change", ["duplicate", "gap", "posture"])
def test_duplicate_stale_or_changed_arm_command_cannot_reuse_holding_reference(change):
    guard = acquire()
    tick = {"duplicate": 57, "gap": 61, "posture": 58}[change]
    with pytest.raises(ValueError):
        guard.observe(sample(tick, carrying=True, shift=int(change=="posture")))
    assert guard.state == "alert"


def test_unobservable_zero_or_posture_is_rejected():
    guard = PayloadMonitor()
    with pytest.raises(ValueError, match="unloaded"):
        guard.begin((-.3, .21, .08))
    for i in range(15):
        guard.tare(sample(i, carrying=False))
    with pytest.raises(ValueError, match="posture"):
        guard.begin((.3, .21, .08))


def test_stress_register_noise_and_rack_without_load_deflection():
    from random import Random

    from so101_arm_bridge.motor_feedback import MotorFeedback
    from tools.lib.feedback_bus import registers

    rng = Random(31201)
    guard = PayloadMonitor()

    def sweep(tick, loaded):
        obs = sample(tick, carrying=loaded)
        for axis, motor_id in ((1, 2), (2, 3), (4, 4), (6, 6)):
            m = obs.motors[axis]
            raw = registers(m.position, 0, m.load+round(rng.gauss(0., 12.)),
                            m.current+round(rng.gauss(0., 6.)))
            obs.motors[axis] = MotorFeedback(0, motor_id, 0, 0, 2000, raw)
        return obs

    for i in range(48):
        guard.tare(sweep(i, False))
    guard.begin((-.3, .22, .07))
    for i in range(48, 76):
        obs = sweep(i, True)
        guard.observe(obs)
    guard.confirm(obs)
    for i in range(76, 1076):
        guard.observe(sweep(i, True))
    assert guard.state == "carrying"
    with pytest.raises(ValueError, match="payload support lost"):
        for i in range(1076, 1126):
            guard.observe(sweep(i, False))
