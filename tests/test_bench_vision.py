"""Only optical depths, a surveyed table and known target dimensions are given."""
import numpy as np
import pytest

from tools.lib.bench_vision import consensus, locate, Station
from tools.lib.robust_bench import matrix


def exposure(offset=(0., 0.), *, extra=False):
    station = Station()
    v, u = np.indices((240, 320))
    transform = np.diag([1., -1., -1., 1.])
    transform[:3, 3] = [.555, .173, 1.08]
    k = np.array([[310., 0., 159.5], [0., 310., 119.5], [0., 0., 1.]])
    z = 1.08 - station.surface_z
    dx, dy = (u - 159.5) / 310., (119.5 - v) / 310.
    table = (abs(dx * z) < .133) & (abs(dy * z) < .165)
    depth = np.where(table, z, 0.)
    for x, y in [np.array(station.pick_xy) + offset] + ([(.59, .21)] if extra else []):
        top = z - station.height
        mask = (abs(.555 + dx * top - x) < .015) & (abs(.173 + dy * top - y) < .015)
        depth[mask] = top
    return dict(base_from_optical=transform, K=k, depth_m=depth, valid=depth > 0.)


@pytest.mark.parametrize("xy", [(0., 0.), (.005, -.010), (-.0042, .0077)])
def test_depth_centroid_tracks_the_top_and_removes_station_bias(xy):
    frame = exposure(xy)
    frame["base_from_optical"][:3, 3] += [.005, -.008, .004]
    centre, info = locate(frame)
    assert centre == pytest.approx(xy, abs=.0015)
    assert info["top_pixels"] > 100


@pytest.mark.parametrize("fault", ["ambiguous", "blind", "nan", "missing", "bad_rotation", "bad_focal"])
def test_invalid_observation_does_not_default_to_zero(fault):
    f = exposure(extra=fault == "ambiguous")
    if fault == "blind":
        f["valid"][:] = False
    if fault == "nan":
        f["depth_m"][:] = np.nan
    if fault == "missing":
        del f["depth_m"]
    if fault == "bad_rotation":
        f["base_from_optical"][0, 0] = -1.
    if fault == "bad_focal":
        f["K"][0, 0] = 0.
    with pytest.raises(ValueError):
        locate(f)


@pytest.mark.parametrize("stamps", [(0, 0, 0), (0, 100, 90), (0, 100, 200), (380, 480, 580)])
def test_consensus_rejects_repeated_stale_or_future_frames(stamps):
    with pytest.raises(ValueError):
        consensus([(stamp, exposure()) for stamp in stamps], 410)


def test_consensus_rejects_motion_even_if_two_exposures_agree():
    frames = [(t, exposure()) for t in (0, 100, 200)]
    assert np.linalg.norm(consensus(frames, 220)[0]) < .002
    with pytest.raises(ValueError, match="disagree"):
        consensus([*frames[:2], (200, exposure((0., .01)))], 220)


def test_matrix_keeps_failed_seeds_and_blind_controls():
    rows = list(matrix())
    assert len(rows) == 77
    assert len({r["case"]["start_pose"] for r in rows}) == 6
    assert {r["fault"] for r in rows if r["group"] == "refusal"} == {"blind", "replay", "range"}
    assert sum(r["mode"] == "stress" and r["seed"] == 71 for r in rows) == 2
    assert sum(r["group"] == "random" for r in rows) == 12
