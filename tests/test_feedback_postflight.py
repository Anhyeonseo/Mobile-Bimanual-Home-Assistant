"""Small deterministic checks for diagnostics. The full replay runs via run()."""
from types import SimpleNamespace

import pytest

mj = pytest.importorskip("mujoco")
from so101_arm_bridge.whole_body_sil import FULL, TICK_MS
from tools.lib.feedback_postflight import _isolate_payload, _stop_summary
from tools.lib.physics_runtime import pairs


NAMES = tuple([f"arm_{i}" for i in range(14)] + ["wheel_0", "wheel_1", "wheel_2", "lift"])


def samples():
    return [SimpleNamespace(now=9600+t, state="STOP_LATCHED", queued=0, present=FULL,
                            age=0, measured=[0]*18, stop_confirmed=t>=10)
            for t in range(0, 1001, TICK_MS)]


def test_a_temporary_confirmation_is_not_recovery():
    rows = samples()
    for row in rows[41:]:
        row.measured[17] = -1
    rows[41].stop_confirmed = rows[42].stop_confirmed = False
    result = _stop_summary(rows, NAMES)
    assert result["confirmed_200ms"] and result["confirmed_1000ms"]
    assert not result["confirmed_continuously_200_to_1000ms"]
    assert result["revocations"] == 1 and result["lift_drift_um_at_1000ms"] == -1


@pytest.mark.parametrize("axis,values", [(17,[1,1,2]), (14,[1,1,1]), (16,[0,-1,0])])
def test_stable_nonzero_wheels_and_one_count_changes_block_confirmation(axis, values):
    rows = samples()
    for row, value in zip(rows[38:41], values):
        row.measured[axis] = value
        row.stop_confirmed = False
    assert _stop_summary(rows, NAMES)["blockers_190_195_200ms"] == {NAMES[axis]:values}
    rows[40].stop_confirmed = True
    with pytest.raises(RuntimeError, match="quiet window"):
        _stop_summary(rows, NAMES)


@pytest.mark.parametrize("field,value", [("age",1), ("state","ACTIVE"), ("queued",1),
                                         ("now",9801), ("present",FULL-1)])
def test_diagnostics_reject_stale_data_restart_or_an_incomplete_stop(field, value):
    rows = samples()
    setattr(rows[40], field, value)
    with pytest.raises(RuntimeError, match="latch"):
        _stop_summary(rows, NAMES)


def test_counterfactual_removes_robot_contact_but_retains_table_support():
    model = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <geom type="box" name="bench" size=".5 .5 .05"/>
          <geom type="box" name="carriage" size=".1 .1 .1" pos=".19 0 .15"/>
          <body name="block" pos="0 0 .145">
            <freejoint/><geom type="box" name="payload" size=".1 .1 .1"/>
          </body>
        </worldbody></mujoco>""")
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    assert pairs(model,data) == {("bench","payload"), ("carriage","payload")}
    _isolate_payload(model)
    mj.mj_forward(model, data)
    assert pairs(model,data) == {("bench","payload")}
    with pytest.raises(RuntimeError, match="collision bit"):
        _isolate_payload(model)
