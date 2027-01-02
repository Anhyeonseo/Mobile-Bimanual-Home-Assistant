"""Offline TCP inverse kinematics. Always verify the returned pose independently."""
from copy import deepcopy
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from tools.lib.upgrade_calibration import build_profile, tcp_pose
from tools.lib.upgrade_ik import solve_tcp


@pytest.fixture(scope="module")
def profile():
    return build_profile()


@pytest.mark.parametrize("side, lift", [("left", .18), ("right", .22)])
@pytest.mark.parametrize("angles", [
    [.36, -.31, .54, -.41, .46, .39],
    [.22, .18, -.23, .32, 0., -.19],  # near-aligned roll axes at zero pitch
    [0., 0., 0., 0., 0., 0.],
])
def test_fk_ik_round_trip_and_bounds(profile, side, lift, angles):
    target = tcp_pose(profile, side, angles, lift)
    seed = np.add(angles, [.07, -.08, .1, .05, -.04, .08])
    solution = solve_tcp(profile, side, target.tolist(), lift, seed)
    assert json.loads(json.dumps(solution, allow_nan=False)) == solution
    assert solution["motion_authorized"] is False
    q = np.array(solution["q_rad"])
    low, high = np.array([row["range_rad"] for row in profile["chain"]]).T
    assert q.shape == (6,) and np.all((low <= q) & (q <= high))
    actual = tcp_pose(profile, side, q, lift)
    distance_mm = 1000 * np.linalg.norm(actual[:3, 3] - target[:3, 3])
    angle = Rotation.from_matrix(actual[:3, :3].T @ target[:3, :3]).magnitude()
    assert distance_mm == pytest.approx(solution["position_error_mm"], abs=1e-9)
    assert angle == pytest.approx(solution["orientation_error_rad"], abs=1e-12)
    assert distance_mm <= .1 and angle <= .001


def test_coaxial_rolls_at_zero_pitch_accept_non_unique_solution(profile):
    # Remove the small CAD inclinations to produce an exact wrist singularity.
    aligned = deepcopy(profile)
    chain = aligned["chain"]
    for i in (3, 5):
        chain[i]["axis"] = [1., 0., 0.]
    chain[4]["axis"] = [0., -1., 0.]
    for i in (4, 5):
        chain[i]["offset_m"][1:] = [0., 0.]
    target = tcp_pose(aligned, "left", [0., 0., 0., .5, 0., -.4], .2)
    result = solve_tcp(aligned, "left", target, .2, [0.]*6)
    actual = tcp_pose(aligned, "left", result["q_rad"], .2)
    assert np.allclose(actual, target, atol=1e-6)


def test_unreachable_position_cannot_return_best_effort(profile):
    target = tcp_pose(profile, "left", [0.]*6, .20).copy()
    target[0, 3] += 10.
    with pytest.raises(ValueError, match="no bounded TCP solution"):
        solve_tcp(profile, "left", target, .20, [0.]*6)


def test_unattainable_rotation_at_fixed_position(profile):
    limited = deepcopy(profile)
    for row in limited["chain"]:
        row["range_rad"] = [-.01, .01]
    target = tcp_pose(limited, "left", [0.]*6, .20).copy()
    target[:3, :3] = target[:3, :3] @ Rotation.from_rotvec([.5, 0, 0]).as_matrix()
    with pytest.raises(ValueError, match="no bounded TCP solution"):
        solve_tcp(limited, "left", target, .20, [0.]*6)


@pytest.mark.parametrize("arg,value", [
    ("side", "both"), ("lift_m", np.nan), ("lift_m", True), ("lift_m", [.2]),
    ("lift_m", -.001), ("lift_m", .601),
    ("seed_rad", [0.]*5), ("seed_rad", [True]+[0.]*5), ("seed_rad", [np.inf]*6),
    ("seed_rad", [10.]*6), ("base_from_tcp", np.eye(3)), ("base_from_tcp", np.full((4, 4), np.nan)),
    ("base_from_tcp", np.diag([1., 1., -1., 1.])), ("base_from_tcp", np.diag([2., 1., 1., 1.])),
    ("base_from_tcp", np.diag([1., 1., 1., 0.])),
])
def test_invalid_input(profile, arg, value):
    args = dict(side="right", lift_m=.2, seed_rad=[0.]*6,
                base_from_tcp=tcp_pose(profile, "right", [0.]*6, .2))
    args[arg] = value
    with pytest.raises(ValueError):
        solve_tcp(profile, **args)


@pytest.mark.parametrize("change", ["authorized", "nonfinite", "reversed", "shape"])
def test_reject_non_simulation_profile_or_invalid_limits(profile, change):
    invalid = deepcopy(profile)
    if change == "authorized":
        invalid["motion_authorized"] = True
    elif change == "shape":
        invalid["chain"] = invalid["chain"][:5]
    else:
        invalid["chain"][0]["range_rad"] = [-np.inf, 1.] if change == "nonfinite" else [1., -1.]
    with pytest.raises(ValueError):
        solve_tcp(invalid, "left", np.eye(4), .2, [0.]*6)
