"""Check repeatability arithmetic and provenance without private camera inputs."""
import json
from pathlib import Path

import numpy as np
import pytest

from tools.lib.depth_reference import RECORDINGS, summarize
from tools.lib.realism import Realism


@pytest.fixture
def source(tmp_path):
    stable = np.array([[True,True,True],[True,True,False]])
    mean = np.array([[.4,1.,1.5],[.399,1.501,np.nan]])
    std = np.array([[.16,8.,4.5],[22.,27.,np.nan]])
    for name in RECORDINGS:
        np.savez(tmp_path/(name+"_stats.npz"),stable=stable,mean=mean,std=std)
        sidecar = dict(name=name,always_valid_pixels=5,temporal_std_mm_median=8.,
                       serial="private_device_id",path="/private/recording.png")
        (tmp_path/(name+".json")).write_text(json.dumps(sidecar))
    return tmp_path


def test_selection_and_normalization_before_aggregation(source):
    result = summarize(source)
    assert "private" not in json.dumps(result,allow_nan=False)
    assert set(result["recordings"])==set(RECORDINGS)
    for r in result["recordings"].values():
        assert (r["summary_pixels"],r["always_valid_pixels"],r["selected_pixels"])==(6,5,3)
        assert r["full_mask_temporal_std_mm_median"]==8.
        assert r["temporal_std_mm"]==dict(q25=2.33,median=4.5,q75=6.25)
        # .16/.4², 8/1², 4.5/1.5² -> 1, 8, 2
        assert r["sigma_at_1m_mm"]==dict(q25=1.5,median=2.,q75=5.)
        assert r["simulated_minus_median_mm"]==1.
        assert r["simulated_within_pixel_iqr"]


@pytest.mark.parametrize("field,value",[("name","swapped"),("always_valid_pixels",4),
                                       ("temporal_std_mm_median",.008)])
def test_sidecar_cross_check_precedes_depth_filter(source,field,value):
    path = source/"baseline640.json"
    data = json.loads(path.read_text())
    data[field] = value
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match="sidecar"):
        summarize(source)


@pytest.mark.parametrize("fault",["mask","shape","nan","negative","outside"])
def test_bad_summaries_do_not_generate_an_aggregate(source,fault):
    path = source/"native720_stats.npz"
    with np.load(path,allow_pickle=False) as data:
        fields = dict(data)
    if fault=="mask":
        fields["stable"] = fields["stable"].astype(float)
    elif fault=="shape":
        fields["mean"] = fields["mean"].T
    elif fault=="nan":
        fields["std"][0,0] = np.nan
    elif fault=="negative":
        fields["std"][0,0] = -.01
    else:
        fields["mean"][:] = 2.
    np.savez(path,**fields)
    with pytest.raises(ValueError):
        summarize(source)


def test_checked_in_reference_and_typical_preset_are_consistent():
    file = Path(__file__).resolve().parents[1]/"config/robot/depth_repeatability.json"
    data = json.loads(file.read_text())
    assert data["mean_depth_band_m_inclusive"]==[.4,1.5]
    sigma = Realism.preset("typical").depth_sigma_at_1m_m
    assert data["simulated_sigma_at_1m_m"]==sigma
    recordings = data["recordings"]
    assert set(recordings)==set(RECORDINGS)
    for name,count,median in zip(RECORDINGS,[30047,25687,27102],[2.917537086,3.095076392,2.902320421],strict=True):
        r = recordings[name]
        assert r["selected_pixels"]==count<r["always_valid_pixels"]<=r["summary_pixels"]
        q = r["sigma_at_1m_mm"]
        assert q["median"]==pytest.approx(median)
        assert q["q25"]<=1000*sigma<=q["q75"] and r["simulated_within_pixel_iqr"]
        assert r["simulated_minus_median_mm"]==pytest.approx(1000*sigma-median)
