"""Exercise the actual parity C guards with synthetic STS register replies."""
from pathlib import Path
import subprocess

import pytest

from tools.lib.feedback_bus import signed
from tools.lib.sim_runtime import create_simulator


@pytest.fixture(scope="module")
def library(tmp_path_factory):
    root = Path(__file__).resolve().parents[1]
    directory = tmp_path_factory.mktemp("rest-guard")
    subprocess.run(["cmake", "-S", root/"firmware/whole_body_sil", "-B", directory,
                    "-DWB_PARITY=ON"], check=True)
    subprocess.run(["cmake", "--build", directory, "--parallel", "2"], check=True)
    return directory/"libwhole_body_sil.so"


@pytest.fixture
def robot(library):
    with create_simulator(controller="parity", library=library, delayed=False) as r:
        r.initialize()
        r.arm()
        yield r


def inject(robot, axis, signal):
    """signal(sample_number) returns relative position and raw speed."""
    bus = robot._lab.motor_bus
    n = 0

    def source(plant, i, now):
        nonlocal n
        raw = bytearray(bus.raw(plant, i, now))
        if i == axis:
            displacement, speed = signal(n)
            n += 1
            position = int.from_bytes(raw[:2], "little")
            raw[:2] = ((position + displacement) % 4096).to_bytes(2, "little")
            raw[2:4] = signed(speed).to_bytes(2, "little")
            raw[10] = int(speed != 0)
        return bytes(raw)

    bus.source = source


@pytest.mark.parametrize("axis,offset", [(0, 0), (6, 0), (14, 0), (16, 2047)])
def test_bounded_jitter_needs_long_proof_and_revokes(robot, axis, offset):
    robot.stop("test")
    # The last case straddles the 4095→0 wheel wrap.
    inject(robot, axis, lambda i: (offset + i % 2, 0))
    for _ in range(20):
        assert not robot.poll_stop().status.stop_confirmed
    for _ in range(10):
        robot.poll_stop()
    assert robot.state == "STOPPED"
    for _ in range(15):
        assert robot.poll_stop().status.stop_confirmed and robot.state == "STOPPED"
    inject(robot, axis, lambda i: (offset + 2, 0))
    assert not robot.poll_stop().status.stop_confirmed and robot.state == "UNCONFIRMED"


@pytest.mark.parametrize("axis,signal", [
    (14, lambda i: (i // 2, 0)),               # slow one-direction drift
    (0, lambda i: (-i // 4, 0)),               # a slower joint drift
    (15, lambda i: (1 if i % 2 else -1, 0)),  # two counts peak-to-peak
    (16, lambda i: (0, 1)),                    # no position change, nonzero speed
    (14, lambda i: (i % 2, 50 if i % 2 else -50)),
    (17, lambda i: (i % 2, 0)),               # no lift exception
])
def test_no_false_rest(robot, axis, signal):
    robot.stop("test")
    inject(robot, axis, signal)
    for _ in range(100):
        assert not robot.poll_stop().status.stop_confirmed
    assert robot.state == "UNCONFIRMED"


def test_stationary_proof_revoked_before_full_sweep(robot):
    robot.stop("test")
    inject(robot, 14, lambda i: (i % 2, 0))
    for _ in range(30):
        robot.poll_stop()
    lab = robot._lab
    assert lab.read().stop_confirmed
    inject(robot, 14, lambda i: (2, 0))
    lab.advance(5)  # wheel zero is in the first of the four bus phases
    assert not lab.read().stop_confirmed


@pytest.mark.parametrize("signal,failure_at", [
    ([(1, 50), (0, -50)], None),
    ([(0, -50), (0, 50)], None),
    ([(1, 50), (0, -50), (1, 50)], 3),
    ([(1, 50), (1, -50)], 2),
    ([(2, 50), (0, -50)], 2),
    ([(0, 50), (0, 50)], 2),
    ([(0, 31), (0, -31)], 2),
    ([(0, 51), (0, -51)], 2),
])
def test_only_one_isolated_quantized_pair_at_zero_goal(robot, signal, failure_at):
    lab = robot._lab
    inject(robot, 16, lambda i: signal[i] if i < len(signal) else (0, 0))
    for n in range(1, 5):
        lab.advance(20)
        status = lab.read()
        if n == failure_at:
            assert status.state == "FAULT" and status.fault == "TRACKING"
            assert lab.first_failure()["name"] == "wheel_2"
            return
        assert status.state == "ACTIVE"
    assert not lab.first_failure()
