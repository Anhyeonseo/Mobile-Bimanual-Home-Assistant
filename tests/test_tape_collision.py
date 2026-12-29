"""Counterexamples on the pinned upgrade, including masked and false contacts."""
import json

import numpy as np
import pytest

mj = pytest.importorskip("mujoco")

from so101_arm_bridge.hardware_profile import load_profile
from tools.lib import elbow_assets, paraflex_assets
from tools.lib.finray import Upgrade
from tools.lib.physics_scene import PROFILE, build_scene
from tools.lib.tape_collision import CollisionChecker
from tools.lib.upgrade_calibration import JOINTS, load_calibration


FAR = [[.72, -.25, -.07], [.92, .25, .48]]


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    if not (elbow_assets.SRC/elbow_assets.ASSEMBLY).is_file() or not (
            paraflex_assets.SRC/"simulation/paraflex_gripper_test.xml").is_file():
        pytest.skip("cache the pinned upgrade CAD before running this test")
    folder = tmp_path_factory.mktemp("tape-collision")
    build_scene(folder, load_profile(PROFILE), upgrade=Upgrade())
    model = mj.MjModel.from_xml_path(str(folder/"scene.xml"))
    return model, CollisionChecker(model)


def pose(model, **joints):
    data = mj.MjData(model)
    for key, angle in joints.items():
        data.joint(key).qpos[0] = angle
    mj.mj_forward(model, data)
    return data


def witnesses(result):
    json.dumps(result, allow_nan=False)
    for row in result.values():
        p, q = np.asarray(row["points_m"])
        assert np.linalg.norm(p-q) == pytest.approx(abs(row["distance_m"]), abs=1e-7)


def test_masks_private_state_and_base_frame(scene):
    model, guard = scene
    data = pose(model, lift=.15)
    arrays = (data.qpos, data.geom_xpos, data.geom_xmat, model.geom_contype,
              model.geom_conaffinity, model.geom_size)
    before = [a.tobytes() for a in arrays]
    result = guard.check(data, FAR)
    witnesses(result)
    assert result.keys() == {"cabinet", "left_tip", "right_tip", "self",
                             "opposite", "mobile", "floor"}
    assert all(v["distance_m"] > .01 for v in result.values())
    assert [a.tobytes() for a in arrays] == before
    moved = pose(model, lift=.15, base_x=.45, base_y=-.33, base_heading=1.33)
    translated = guard.check(moved, FAR)
    witnesses(translated)
    for name in result:
        assert translated[name]["distance_m"] == pytest.approx(result[name]["distance_m"], abs=1e-7)
    # The virtual cabinet is expressed in base_link, not the simulated world.
    assert translated["left_tip"]["points_m"][1][0] == pytest.approx(FAR[0][0])


@pytest.mark.parametrize("gap", [.005, 0., -.002])
def test_terminal_tip_signed_top_clearance_from_vertices(scene, gap):
    model, guard = scene
    data = pose(model, lift=.22)
    # Independent support-plane projection of the original compiled tip meshes.
    low_z = []
    for suffix in "ab":
        geom = model.geom("left_"+suffix+"_fin_tip").id
        mesh = model.geom_dataid[geom]
        start = model.mesh_vertadr[mesh]
        vertices = model.mesh_vert[start:start+model.mesh_vertnum[mesh]]
        low_z.append((vertices @ data.geom_xmat[geom].reshape(3, 3)[2]).min()
                     + data.geom_xpos[geom, 2])
    top = min(low_z) + load_calibration()["ground_z_m"] - gap
    result = guard.check(data, [[.446, .09, -.07], [.56, .22, top]])
    witnesses(result)
    tip = result["left_tip"]
    assert tip["top"] is True
    assert tip["distance_m"] == pytest.approx(gap, abs=1e-7)
    assert tip["points_m"][1][2] == pytest.approx(top)
    assert result["right_tip"]["top"] is False
    assert not result["cabinet"]["pair"][0].endswith("_fin_tip")


@pytest.mark.parametrize("angles, category, name", [
    ((0, 0, -1.67, -.3, 0, 0), "self", "left_"),
    ((0, 0, -1.67, -.3, 0, 0), "mobile", "mini_lift"),
    ((1.1, -1.6, .42, -.675, -.211, .87), "mobile", "mini_base"),
    ((0, 1.75, .18, 0, 0, 0), "floor", "floor"),
])
def test_cad_interferences_and_clear_reuse(scene, angles, category, name):
    model, guard = scene
    data = pose(model, **{"left_"+key: a for key, a in zip(JOINTS, angles, strict=True)})
    result = guard.check(data, FAR)
    witnesses(result)
    assert result[category]["distance_m"] < -.002
    assert result[category]["pair"][1].startswith(name)
    assert guard.check(pose(model), FAR)[category]["distance_m"] > .01


def test_opposite_arms_ignore_disabled_visual_masks(scene):
    model, guard = scene
    data = pose(model, left_shoulder_pan=-.4, right_shoulder_pan=.4)
    result = guard.check(data, FAR)
    witnesses(result)
    pair = result["opposite"]["pair"]
    assert pair == ["left_pf_body", "right_pf_body"]
    assert all(model.geom(name).contype[0] == 0 for name in pair)
    assert result["opposite"]["distance_m"] < -.01


def test_yawed_object_separates_two_fins_and_body(scene):
    model, guard = scene
    data = pose(model)
    center = data.site("left_tcp").xpos + [0., 0., load_calibration()["ground_z_m"]]
    size = [.015, .02, .03]
    closed = guard.object_distances(data, center, size, .1)
    opened = guard.object_distances(pose(model, left_jaw_a=.025, left_jaw_b=.025), center, size, .1)
    for report in (closed, opened):
        witnesses(report)
        assert report["other"]["distance_m"] > .03
    for key in ("left_a", "left_b"):
        assert closed[key]["distance_m"] < -.009
        assert opened[key]["distance_m"] > .013
        assert opened[key]["pair"] == [key+"_fin_tip", "object"]
    assert guard.check(data, FAR)["cabinet"]["distance_m"] > .2


def test_invalid_world_and_geometry(scene):
    model, guard = scene
    with pytest.raises(ValueError):
        guard.check(mj.MjData(model), FAR)
    data = pose(model)
    for bounds in (FAR[::-1], [[0., 0., 0.], [1., np.nan, 1.]], [1, 2, 3]):
        with pytest.raises(ValueError):
            guard.check(data, bounds)
    with pytest.raises(ValueError):
        guard.object_distances(data, [0, 0, 0], [1, -1, 1], 0.)


def test_conditioning_of_nearly_parallel_faces_in_archived_grasp_36(scene):
    # Unconditioned MuJoCo 3.3.7 GJK reports zero on this frame, with its
    # witnesses 128.79 mm apart. Both terminal meshes are entirely above the
    # top face and within its footprint, so minimum vertex height is exact.
    model, guard = scene
    angles = [-.48423240188171823, .8639390639167613, .6606600533130144,
              .006708950858253539, -1.0476247473439302, -.5689515788125705]
    width = .010036920262583935
    data = pose(model, lift=.6, left_jaw_a=width/2, left_jaw_b=width/2,
                **{"left_"+key: a for key, a in zip(JOINTS, angles, strict=True)})
    bounds = [[.25909185779100286, -.3494031797671638, -.0702],
              [.7120293984867336, .40012769868209097, .7366149053601577]]
    result = guard.check(data, bounds)
    witnesses(result)
    assert result["left_tip"]["distance_m"] == pytest.approx(.00731542735, abs=1e-7)
    assert result["left_tip"]["pair"] == ["left_a_fin_tip", "cabinet"]
    assert result["left_tip"]["top"] is True


@pytest.mark.parametrize("clearance", [.027, -.001])
def test_box_face_fallback_survives_persistent_degenerate_gjk(scene, monkeypatch, clearance):
    model, guard = scene
    data = pose(model, lift=.22)
    top = .40603397227406046 + .22 - clearance
    bounds = [[.446, .09, -.07], [.56, .22, top]]
    expected = guard.check(data, bounds)["left_tip"]["distance_m"]
    native = mj.mj_geomDistance

    def simulate_degenerate_witnesses(m, d, a, b, maximum, out):
        if a == guard._box and guard._names[b].endswith("_fin_tip") and guard._names[b].startswith("left_"):
            out[:] = [0., 0., 0., .2, .1, .3]
            return 0.
        return native(m, d, a, b, maximum, out)

    monkeypatch.setattr(mj, "mj_geomDistance", simulate_degenerate_witnesses)
    result = guard.check(data, bounds)
    witnesses(result)
    assert result["left_tip"]["distance_m"] == pytest.approx(expected, abs=1e-7)
    assert result["left_tip"]["distance_m"] == pytest.approx(clearance, abs=1e-7)
