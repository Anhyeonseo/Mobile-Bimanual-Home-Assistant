"""Bench controls and scoring rules, without the large physics models."""
import pytest

pytest.importorskip("mujoco")
from tools.lib.executor_physics import CARRY_END, SCRIPT_END, _command, _stop_summary
from tools.lib.grasp_bench import plan


def test_stop_confirmation_requires_every_sample_in_window():
    flags = [False]*9+[True]*41
    result = _stop_summary(flags)
    assert result["first_confirmed_ms"] == 200 and result["sustained_200_to_1000ms"]
    flags[10] = False
    result = _stop_summary(flags)
    assert result["confirmed_200ms"] and result["confirmed_1000ms"]
    assert not result["sustained_200_to_1000ms"] and result["revocations_in_first_second"] == 1
    with pytest.raises(RuntimeError, match="observation ended"):
        _stop_summary(flags[:49])


def test_unconfirmed_stop_is_preserved():
    result = _stop_summary([False]*50+[True]*80)
    assert not result["confirmed_200ms"] and not result["confirmed_1000ms"]
    assert not result["sustained_200_to_1000ms"]
    assert result["first_confirmed_ms"] == 1020


@pytest.mark.parametrize("trial", [0,44,51,72,73,101,102,107,128,130])
def test_script_uses_original_gripper_lift_and_pan(trial):
    c = list(plan())[trial]
    carry = _command(c,CARRY_END)
    assert carry[0] == pytest.approx(c.pan_rad)
    assert carry[6] == pytest.approx(c.close_mm/1000)
    assert carry[17] == pytest.approx(.20+c.rise_m)
    assert _command(c,CARRY_END+20)[17] < carry[17]
    assert _command(c,SCRIPT_END)[6] == pytest.approx(.044)
    assert _command(c,SCRIPT_END)[17] == pytest.approx(.25)
