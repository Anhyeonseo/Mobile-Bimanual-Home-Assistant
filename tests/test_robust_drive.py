"""Isolation, actuator saturation and independent post-STOP evidence."""
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest

from tools.lib.robust_drive import DriveProbe, _check_drive, drive_scene


@pytest.fixture
def source(tmp_path):
    source = tmp_path / "origin.xml"
    source.write_text("""<mujoco><option timestep=".001"/>
        <worldbody><body name="base">
            <joint name="base_x" type="slide"/><joint name="base_y" type="slide"/>
            <joint name="base_heading"/><geom type="sphere" size=".1"/>
            <body name="wheel_0_link" pos=".1 0 0"/>
            <body name="wheel_1_link" pos="0 .2 0"/>
            <body name="wheel_2_link" pos="0 -.3 0"/>
            <body name="platform"><joint name="lift" type="slide"/>
                <geom type="sphere" size=".01"/>
            </body>
        </body></worldbody>
        <actuator><velocity name="base_x" joint="base_x" kv="1100" forcerange="-120 120"/>
            <velocity name="lift" joint="lift" kv="100" forcerange="-80 80"/></actuator>
        </mujoco>""")
    return source


def test_passive_losses_do_not_change_source_or_legacy_mode(source):
    mj = pytest.importorskip("mujoco")
    from tools.lib.physics_runtime import ServoSpeedLoop

    old = source.read_bytes()
    path = drive_scene(source, source.with_name("drive.xml"))
    assert source.read_bytes() == old
    model = mj.MjModel.from_xml_path(str(path))
    assert model.dof_frictionloss.tolist() == pytest.approx([.5, .5, .1, 1.])
    assert list(model.actuator("lift").forcerange) == [-80., 80.]
    assert ServoSpeedLoop.from_model(model, "lift").reserve == pytest.approx(4.)
    assert ServoSpeedLoop.from_model(model, "base_x").reserve == pytest.approx(6.)
    no_loss = drive_scene(path, path.with_name("free.xml"), base_n=0, lift_n=0, speed_loop=False)
    free = mj.MjModel.from_xml_path(str(no_loss))
    assert not free.dof_frictionloss.any()
    assert ServoSpeedLoop.from_model(free, "lift") is None
    assert ET.parse(source).find("custom") is None


@pytest.mark.parametrize("bad", [-.1, float("inf"), float("nan"), True, "1"])
def test_invalid_resistance(source, bad):
    with pytest.raises(ValueError, match="resistance"):
        drive_scene(source, source.with_name("bad.xml"), lift_n=bad)


def test_source_and_relative_assets_protected(source):
    for other in (source, source.parent / "sub" / "other.xml"):
        with pytest.raises(ValueError, match="sibling"):
            drive_scene(source, other)


@pytest.fixture
def loop():
    pytest.importorskip("mujoco")
    from tools.lib.physics_runtime import ServoSpeedLoop

    actuator = SimpleNamespace(biasprm=[.25], gainprm=[100.], forcerange=[-80., 80.])
    return ServoSpeedLoop(actuator, dt=.001, tau=.05, fraction=.05)


@pytest.mark.parametrize("sign", [-1, 1])
def test_integral_bounded_reset_and_reversal(loop, sign):
    for _ in range(100):
        loop.update(.1 * sign, 0, True)
    assert loop.integral == sign * 4.
    assert loop.update(-.1 * sign, 0, True) == pytest.approx(.25 - .2 * sign)
    assert loop.update(0, .35, True) == .25
    assert loop.integral == 0.
    loop.update(.1 * sign, 0, True)
    assert loop.update(.1 * sign, 0, False) == .25
    assert loop.integral == 0.


def test_saturated_actuator_cannot_wind_up(loop):
    for _ in range(1000):
        assert loop.update(1., 0., True) == .25
    assert loop.integral == 0.


def test_last_sample_cannot_hide_drift_or_late_reconfirmation():
    p = DriveProbe("none", 5000)
    p.heights = [210., 210.]
    p.transitions = [dict(ms=440, state="STOPPED"), dict(ms=4800, state="UNCONFIRMED"),
                     dict(ms=4960, state="STOPPED")]
    with pytest.raises(RuntimeError, match="sustained"):
        _check_drive(p)
    p.transitions = p.transitions[:1]
    p.heights[1] -= .02
    with pytest.raises(RuntimeError, match="displacement"):
        _check_drive(p)


def test_overload_requires_observed_descent_and_prompt_revocation():
    p = DriveProbe("lift", 5000)
    p.heights = [210., 210.]
    p.transitions = [dict(ms=440, state="STOPPED"), dict(ms=1020, state="UNCONFIRMED", moving=["lift"])]
    with pytest.raises(RuntimeError, match="descent"):
        _check_drive(p)
    p.heights[1] -= .2
    assert _check_drive(p)["revoked_after_load_ms"] == 20
    p.transitions[-1]["ms"] = 1100
    with pytest.raises(RuntimeError, match="revoke"):
        _check_drive(p)
