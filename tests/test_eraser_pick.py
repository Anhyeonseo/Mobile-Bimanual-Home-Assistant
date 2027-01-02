"""Eraser policy, stationary arm and free-body acceptance invariants."""
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("cv2")

from tools.lib.eraser_bench import START_M, score
from tools.lib.eraser_pick import EraserPick, plan_pick, relative, translate, transport
from tools.lib.surface_vision import PartialDepth, _observed_crop
from tools.lib.fingertip_calibration import load_fingertips
from tools.lib.tape_archive import load_paths
from tools.lib.tape_motion import Chain
from tools.run.verify_eraser import cases, expected


@pytest.fixture(scope="module")
def plans():
    return [plan_pick(row, START_M) for row in load_paths() if row["task"] == "grasp"]


def test_randomized_check_uses_separate_reproducible_offsets_and_seeds():
    def batch(randomized):
        return [spec for n in range(33, 41) for spec in cases(n, randomized)]

    fixed, random = batch(False), batch(True)
    assert random == batch(True)
    assert len(fixed) == 52 and len(random) == 16
    assert len({r[2] for r in random}) == 16
    assert not {r[2] for r in fixed}.intersection(r[2] for r in random)
    assert all(r[:2] == ("random", "stress") and r[4] is None for r in random)
    offsets = np.array([r[3] for r in random])
    assert (np.abs(offsets) < [10, 10, 8]).all()
    assert (offsets.min(axis=0) < 0).all() and (offsets.max(axis=0) > 0).all()


def test_grasp_plan_uses_the_original_rectangles_and_level_jaws(plans):
    assert [p.name for p in plans] == [f"grasp-{i}" for i in range(33, 41)]
    for p in plans:
        assert p.rotation[2, 1] == 0 and np.linalg.det(p.rotation) == pytest.approx(1.)
        assert 0 < p.closed < min(p.size[:2]) and p.width[0] > min(p.size[:2])
        assert np.linalg.norm(p.transfer) == pytest.approx(.050)
        assert .002 < p.pickup[2] < p.size[2]
    assert plans[4].closed < plans[5].closed
    assert plans[-1].transfer[1] < 0 < plans[0].transfer[1]
    with pytest.raises(ValueError, match="eraser"):
        plan_pick(load_paths()[0], START_M)


def test_knots_preserve_orientation_and_relative_lift(plans):
    chain = Chain(load_fingertips(), "left")
    for plan in plans:
        q0 = plan.inspection(chain).q[0]
        delta = np.array([0., 0., .038])
        q = translate(chain, q0, delta, START_M)
        xyz, rot, *_ = chain.forward(q, START_M)
        np.testing.assert_allclose(xyz[-1]-xyz[0], delta, atol=2e-5)
        assert np.max(abs(rot-rot[0])) < .0003
        np.testing.assert_array_equal(q[0], q0)
    with pytest.raises(ValueError):
        translate(chain, q0, np.array([.3, .05, 0.]), START_M)


def test_relative_height_and_xy_separate_mount_translation_from_table_error():
    # The redirection of the gravity axis is measured by the tabletop fit.
    ref = SimpleNamespace(mount=np.eye(4))
    for shift in (0., .025):
        foot = np.array([.35, .10, .44])+shift
        result = relative(ref, (foot, np.array([0., 0., 1.])), foot+[.008, -.002, .021])
        np.testing.assert_allclose(result, [.008, -.002, .021], atol=1e-10)


def test_transport_returns_to_local_encoder_height_without_a_fixed_world_z(plans):
    chain = Chain(load_fingertips(), "left")
    for plan in plans:
        home = plan.inspection(chain).q[0]
        q = translate(chain, home, plan.pickup-plan.hover, plan.lift)[-1]
        lift, carry, lower, retreat, withdraw = transport(chain, plan, q)
        for a, b in zip((lift, carry, lower, retreat), (carry, lower, retreat, withdraw)):
            np.testing.assert_array_equal(a[-1], b[0])
        p, _, _, _ = chain.forward(np.array([q, lower[-1]]), plan.lift)
        np.testing.assert_allclose(p[1]-p[0], plan.transfer, atol=.00005)


def test_missing_and_partly_visible_depth_are_not_interchangeable():
    ref = SimpleNamespace(depth=np.full((200, 200), .3), k=np.eye(3),
                          mount=np.eye(4), color_from_depth=np.eye(4))
    frame = dict(native_m=ref.depth, native_valid=np.zeros_like(ref.depth, bool), depth_K=ref.k,
                 base_from_optical=ref.mount, color_from_depth=ref.color_from_depth)
    frames = [SimpleNamespace(payload=frame)]*3
    with pytest.raises(ValueError, match="missing wrist depth"):
        _observed_crop(frames, ref, slice(None), slice(None), near_clipping=True)
    frame["native_valid"][:65] = True
    with pytest.raises(PartialDepth):
        _observed_crop(frames, ref, slice(None), slice(None), near_clipping=True)


def _obs(t):
    ticket = SimpleNamespace(session=1, boot=2, profile_crc32=3, generation=0, observed_ms=t)
    motors = [SimpleNamespace(code=0, age_us=1, plausible=lambda: True, position=0, current=0)
              for _ in range(18)]
    q = (0.,)*6+(.040,)+(0.,)*10+(START_M,)
    return SimpleNamespace(now_ms=t, ticket=ticket, anchor=q, measured=q, motors=motors,
                           sensors={}, at_rest=True, action=lambda kind, rows, **kw: rows[0])


@pytest.mark.parametrize("fault", ["reboot", "stale", "sequence", "lift", "base", "encoder", "jaw"])
def test_guard_latches_fault_and_never_resumes(plans, fault):
    policy = EraserPick(plans[0], ())
    assert policy.update(_obs(0)) is not None
    obs = _obs(20)
    if fault == "reboot":
        obs.ticket.boot += 1
    elif fault == "stale":
        obs.ticket.observed_ms -= 60
    elif fault == "sequence":
        obs.ticket.observed_ms = 0
    elif fault == "lift":
        obs.measured = obs.measured[:17]+(.590,)
    elif fault == "base":
        obs.motors[15].position = 300
    elif fault == "encoder":
        obs.motors[2].code = 2
    else:
        policy.phase = "lift"
    assert policy.update(obs) is None and policy.error and not policy.finished
    assert policy.update(_obs(40)) is None


def _transfer(plan):
    initial = plan.centre.copy()
    goal = initial+plan.transfer
    events = dict(close=50, lift=100, hold=180, transfer=680, lower=920,
                  open=1200, retreat=1300, stop=1500)
    samples = np.zeros((2500, 8))
    samples[:, :3] = initial
    samples[680:, :3] = goal
    samples[:, 4] = 1.
    samples[:, 7] = .12
    samples[100:1200, 5:7] = .8
    samples[180:920, 3] = .04
    samples[180:920, 2] += .04
    samples[180:920, 7] = 0.
    return (dict(reason="complete", fault=None, observed_move_mm=[0., 50., 0.],
                 stopped=True, events_ms=events, unexpected=[]),
            dict(initial=initial, goal=goal, samples=samples, qpos=np.zeros((63, 146))))


@pytest.mark.parametrize("fault", ["one_fin", "ground", "tipped", "drag", "settling", "premature",
                                   "low", "missed", "drop", "late_support", "wrong_link", "no_camera", "stop"])
def test_false_success_rejected_even_with_matching_final_camera_estimate(plans, fault):
    plan = plans[0]
    row, trace = _transfer(plan)
    assert score(plan, row, trace)["success"]
    s = trace["samples"]
    if fault == "one_fin":
        s[490, 5] = 0.
    elif fault == "ground":
        s[680, 7] = .04
    elif fault == "tipped":
        s[1400:, 4] = .3
    elif fault == "drag":
        s[1300:, 6] = .1
    elif fault == "settling":
        s[1990, 1] += .001
    elif fault == "premature":
        s[15, 6] = 1.
    elif fault == "low":
        s[690, 3] = .02
    elif fault == "missed":
        s[1300:, 0] += .007
    elif fault == "drop":
        s[1100, 3:7] = (.012, 1., 0., 0.)
    elif fault == "late_support":
        s[920:1205, 7] = 0.
    elif fault == "wrong_link":
        row["unexpected"] = ["right_b_fin_tip/bench"]
    elif fault == "no_camera":
        row["observed_move_mm"] = None
    elif fault == "stop":
        row["stopped"] = False
    result = dict(row, **score(plan, row, trace))
    assert not result["success"] and not expected(result)
