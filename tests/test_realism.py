from dataclasses import replace
import math

import pytest

from so101_arm_bridge.motion_limits import MotionLimits
from so101_arm_bridge.whole_body_sil import START
from tools.lib.realism import Realism
from tools.lib.sim_runtime import create_simulator
from test_motion_limits import PLANT, wheels
from test_robot_runtime import library


@pytest.mark.parametrize("changes", [
    {"seed":-1},{"seed":True},{"seed":2**32},{"motor_delay_ms":1.5},
    {"joint_zero_sigma_rad":math.inf},{"depth_dropout":1.01},{"lidar_dropout":-1.},
    {"load_sigma_counts":math.nan},{"motor_jitter_ms":1},{"sensor_jitter_ms":1},
    {"rgb_sigma_dn":"1"},{"joint_deadband_rad":False},{"lidar_delay_ms":-2},
])
def test_invalid_realism_parameters_rejected(changes):
    with pytest.raises(ValueError):
        Realism(**changes)


def test_no_silently_ignored_noise_or_unknown_controller():
    with pytest.raises(ValueError):
        create_simulator(realism=Realism.preset("typical"))
    with pytest.raises(ValueError):
        create_simulator(controller="invalid")
    with pytest.raises(ValueError):
        Realism.preset("real")
    with pytest.raises(ValueError):
        create_simulator(realism="stress")


def test_preset_repeatability_and_selective_override():
    a = Realism.preset("stress",24)
    b = replace(a,motor_delay_ms=50)
    assert b.seed==a.seed and b.motor_jitter_ms==a.motor_jitter_ms and b!=a
    assert Realism.preset("ideal")==Realism()
    assert Realism.preset("stress",24)==a


def test_ramp_limits_each_wheel_even_after_quantization():
    limiter = MotionLimits(PLANT.to_wire,damped_drive=True)
    previous = START
    for sign in (1,-1,0):
        target = wheels((75*sign,-45*sign,51*sign))
        for _ in range(32):
            row,changes = limiter.condition(previous,target)
            a,b = PLANT.to_wire(previous),PLANT.to_wire(row)
            assert all(abs(a[i]-b[i])<=8 for i in range(14,17))
            if row!=target:
                assert "drive_ramp" in changes
            previous = row
        assert row==target
    with pytest.raises(ValueError):
        limiter.condition(START,wheels((500,0,0)))
    with pytest.raises(ValueError):
        limiter.condition(START,(.24,*START[1:]))


def test_stop_bypasses_slew_and_controller_must_acknowledge(library):
    # Use the ordinary C fixture to isolate the host acceleration option.
    with create_simulator(controller="damped",library=library) as robot:
        robot.initialize()
        obs = robot.arm()
        plan = robot.submit_action(obs.action("base_velocity",[[.03,-.01,.025]]*10))
        assert "drive_ramp" in plan[0].corrections
        for _ in range(7):
            robot.step()
        assert any(robot._lab.plant.last_speeds)
        robot.stop("cancel")
        assert robot.state=="STOPPING" and robot._lab.read().queued==0
        robot.poll_stop()
        assert not any(robot._lab.plant.last_speeds)
        assert not robot.post_action(obs.action("lift",[[.2]]))
