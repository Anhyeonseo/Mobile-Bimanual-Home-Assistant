"""Contact regularization is independent of task phase, mass and friction."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from tools.lib.robust_contact import _fork, contact_scene, contact_trial


@pytest.fixture
def fixture(tmp_path):
    xml = tmp_path / "scene.xml"
    xml.write_text("""<mujoco>
  <option cone="elliptic" timestep=".001" impratio="10" tolerance="1e-10"/>
  <worldbody>
    <geom name="table" type="plane" size="1 1 .01"/>
    <body name="block" pos="0 0 .1">
      <freejoint name="object"/>
      <geom name="payload" type="sphere" size=".01" mass=".04" friction=".045 .02 .001"/>
    </body>
  </worldbody>
</mujoco>""")
    return xml


def test_solver_scene_preserves_every_physical_setting(fixture):
    text = fixture.read_bytes()
    out = contact_scene(fixture, fixture.with_name("solver.xml"))
    assert isinstance(out, Path) and fixture.read_bytes() == text
    old, new = (ET.parse(path).getroot() for path in (fixture, out))
    assert new.find("option").get("impratio") == "1000.0"
    assert new.find("option").get("noslip_iterations") == "0"
    for root in old, new:
        for name in "impratio", "noslip_iterations":
            root.find("option").attrib.pop(name, None)
    assert ET.tostring(old) == ET.tostring(new)
    other = contact_scene(fixture, out, impratio=10, noslip_iterations=4)
    opt = ET.parse(other).find("option")
    assert opt.get("noslip_tolerance") == "1e-10" and opt.get("impratio") == "10"


@pytest.mark.parametrize("kw", [{"impratio": v} for v in [0, -1, True, float("nan"), float("inf")]]
                         + [{"noslip_iterations": v} for v in [-1, True, .1]])
def test_invalid_options_never_emit_fixture(fixture, kw):
    out = fixture.with_name("solver.xml")
    with pytest.raises(ValueError):
        contact_scene(fixture, out, **kw)
    assert not out.exists()


def test_contact_scene_requires_own_sibling_and_elliptic_solver(fixture):
    with pytest.raises(ValueError, match="sibling"):
        contact_scene(fixture, fixture)
    with pytest.raises(ValueError, match="sibling"):
        contact_scene(fixture, fixture.parent / "elsewhere" / "new.xml")
    fixture.write_text(fixture.read_text().replace("elliptic", "pyramidal"))
    with pytest.raises(ValueError, match="elliptic"):
        contact_scene(fixture, fixture.with_name("solver.xml"))


def test_half_step_copy_independent_and_synchronized(fixture):
    from types import SimpleNamespace
    mj = pytest.importorskip("mujoco")
    np = pytest.importorskip("numpy")
    model = mj.MjModel.from_xml_path(str(fixture))
    data = mj.MjData(model)
    data.qvel[0] = .1
    mj.mj_step(model, data, nstep=20)
    original = data.qpos.copy()
    sub, fine = _fork(SimpleNamespace(model=model, data=data))
    assert sub.opt.timestep == .0005 and model.opt.timestep == .001
    assert np.array_equal(fine.qpos, data.qpos) and fine.time == data.time
    mj.mj_step(sub, fine, nstep=40)
    assert np.array_equal(data.qpos, original)
    mj.mj_step(model, data, nstep=20)
    assert data.time == pytest.approx(fine.time)
    assert data.qpos[0] == pytest.approx(fine.qpos[0])


@pytest.mark.parametrize("ms", [True, 1500, 1601])
def test_contact_horizon_requires_complete_observation(ms):
    with pytest.raises(ValueError, match="horizon_ms"):
        contact_trial("unused.xml", horizon_ms=ms)


def _matrix():
    from tools.lib.robust_contact import CONTACT_VARIANTS
    rows = []
    for name, (ratio, noslip) in CONTACT_VARIANTS.items():
        for slip in (False, True):
            horizon = 5000 if slip else 30_000
            refined = name == "primary" and not slip
            rows.append(dict(impratio=ratio, noslip_iterations=noslip, slip=slip, horizon_ms=horizon,
                             polls=horizon // 20, samples=[dict(ms=horizon, rise_mm=0. if slip else 12.)],
                             mass_g=40., timestep_ms=1., at_stop=dict(suspended=not slip),
                             injection_ms=8000 if slip else None, alert_ms=8060 if slip else None,
                             observer_at_stop="alert" if slip else "held",
                             observer_after_stop="alert" if slip else "held",
                             stop_ms=8060 if slip else 11000, first_gap_after_stop_ms=20 if slip else None,
                             first_table_after_stop_ms=20 if slip else None, min_fin_n=.4, min_rise_mm=12.,
                             first_confirmed_ms=440, final_state="STOPPED",
                             transitions=[dict(ms=200, state="UNCONFIRMED"), dict(ms=440, state="STOPPED")],
                             max_lift_drift_after_1500ms_mm=.001, max_xy_mm=.001,
                             before_injection=dict(suspended=True) if slip else None,
                             table_after_injection_ms=8060 if slip else None,
                             refinement=dict(start_ms=1500, first_gap_ms=None,
                                             timestep_ms=.5, max_z_delta_mm=.005) if refined else None))
    return rows


def test_induced_motion_revocation_is_explicit_even_if_final_sample_quiet():
    from tools.lib.robust_contact import verify_contacts
    rows = _matrix()
    assert not verify_contacts(rows)["warnings"]
    rows[1]["transitions"].extend([dict(ms=640, state="UNCONFIRMED"), dict(ms=800, state="STOPPED")])
    result = verify_contacts(reversed(rows))
    assert result["warnings"] == ["primary_slip_stop_revoked"]
    assert result["summary"]["primary"]["slip_stop_revocations"] == 1


@pytest.mark.parametrize("index,field,value,error", [
    (0, "refinement", None, "half-step"),
    (0, "first_gap_after_stop_ms", 2000, "retention"),
    (2, "max_lift_drift_after_1500ms_mm", .1, "did not settle"),
    (4, "alert_ms", 8000, "retention"),
    (2, "observer_after_stop", "alert", "retention"),
    (5, "alert_ms", None, "grip alert"),
    (5, "observer_after_stop", "held", "grip alert"),
    (3, "table_after_injection_ms", None, "did not lose"),
    (1, "polls", 5, "incomplete"),
    (0, "noslip_iterations", 20, "matrix"),
])
def test_contact_regression_guards(index, field, value, error):
    from tools.lib.robust_contact import verify_contacts
    rows = _matrix()
    rows[index][field] = value
    with pytest.raises(RuntimeError, match=error):
        verify_contacts(rows)


def test_inconclusive_observer_cannot_claim_measured_hold():
    from tools.lib.robust_contact import verify_contacts
    rows = _matrix()
    rows[4]["observer_after_stop"] = "unknown"
    result = verify_contacts(rows)
    assert result["warnings"] == ["postprocess_hold_evidence_inconclusive"]
    assert result["summary"]["postprocess"]["hold_evidence"] == "unknown"
