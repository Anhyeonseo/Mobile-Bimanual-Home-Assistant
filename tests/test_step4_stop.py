"""No hardware. Distinguish bounded resistance, quantization and STOP proof."""
import math
from types import SimpleNamespace

import pytest

from so101_arm_bridge.parity_drive import ParityDrive
from tools.lib.feedback_bus import RegisterBus
from tools.lib.realism import Realism
from tools.lib.step4_stop import HoldProbe, StopProbe, verify_stops


@pytest.mark.parametrize("force", [-.01, 1.1, float("nan"), float("inf"), True])
def test_invalid_resistance(force):
    with pytest.raises(ValueError, match="base_resistance_n"):
        Realism(base_resistance_n=force)


def test_subword_motion_advances_independent_encoder():
    drive = ParityDrive()
    speed = .00003  # 30 um/s is below a single speed word.
    assert drive.to_raw([speed, 0., 0.]) == (0, 0, 0)
    # World +Y equals base forward at 90 degrees. Simulate five seconds.
    start = (0., 0., math.pi / 2)
    fine = drive.encoder_delta(start, (0., speed * .005, start[2]))
    full = drive.encoder_delta(start, (0., speed * 5, start[2]))
    assert [v * 1000 for v in fine] == pytest.approx(full)
    plant = SimpleNamespace(parity_drive=drive, values=[0] * 18,
                            wheel_counts=[(2048 + v) % 4096 for v in full])
    bus = RegisterBus()
    for t in (20, 20, 40):
        assert [int.from_bytes(bus.raw(plant, i, t)[:2], "little")
                for i in (14, 15, 16)] == [2046, 2050, 2048]


def test_audit_rejects_missing_scenarios():
    with pytest.raises(RuntimeError, match="incomplete load"):
        verify_stops([])


def test_hold_records_first_support_even_if_stop_stays_confirmed(monkeypatch):
    monkeypatch.setattr(StopProbe, "observe", lambda *args: None)
    opt = SimpleNamespace(impratio=10.)
    data = SimpleNamespace(joint=lambda _: SimpleNamespace(qpos=[.01]))
    plant = SimpleNamespace(model=SimpleNamespace(opt=opt), data=data)
    robot = SimpleNamespace(_lab=SimpleNamespace(plant=plant), state="STOPPED")
    probe = HoldProbe(5)
    probe.before_poll(plant, 0)
    probe.before_poll(plant, 20)
    assert probe.initial_ratio == 10. and opt.impratio == 50.
    for dt, supported, suspended in [(20, False, True), (40, False, False),
                                     (60, True, False), (80, True, False)]:
        probe.observe(robot, None, dict(after_stop_ms=dt),
                      dict(on_table=supported, suspended=suspended))
    assert probe.first_loss == 40
    assert probe.first_table == dict(ms=60, state="STOPPED")
    assert [r["ms"] for r in probe.snapshots] == [20, 60]


def test_audit_rejects_a_moving_axis_with_stopped_status():
    plant = SimpleNamespace(last_speeds=[0] * 4)
    lab = SimpleNamespace(plant=plant, profile=SimpleNamespace(axes=[SimpleNamespace(name="wheel_0")]))
    robot = SimpleNamespace(_lab=lab, remaining=0, state="STOPPED")
    snap = SimpleNamespace(status=SimpleNamespace(queued=0, stop_confirmed=True),
                           axes=[SimpleNamespace(position=2048, speed=1, moving=True)])
    with pytest.raises(RuntimeError, match="confirmed against motion"):
        StopProbe(None).observe(robot, snap, {"after_stop_ms": 20}, {})
