#!/usr/bin/env python3
"""Summarize stationary D415 repeatability without retaining the pixel arrays.

Run from the hardware-runtime root with the original private summaries:
python3 -B tools/lib/depth_reference.py ../../tmp/realsense-quality/stationary \
    --output config/robot/depth_repeatability.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


RECORDINGS = ("baseline640","native720","native720_ir240")
MIN_M,MAX_M = .4,1.5
SIGMA_AT_1M_M = .003


def _quartiles(values):
    quantiles = np.quantile(values,[.25,.5,.75],method="linear")
    return {k:round(float(q),9) for k,q in zip(("q25","median","q75"),quantiles,strict=True)}


def _recording(folder,name):
    sidecar = json.loads((folder/(name+".json")).read_text(encoding="utf-8"))
    with np.load(folder/(name+"_stats.npz"),allow_pickle=False) as source:
        stable,depth,std = (source[k] for k in ("stable","mean","std"))
    if (stable.ndim!=2 or stable.dtype!=np.bool_ or not stable.any() or
            any(a.shape!=stable.shape or a.dtype.kind not in "fiu" for a in (depth,std))):
        raise ValueError(f"{name} requires matching 2D mean, std and boolean stable arrays")
    z,mm = (a[stable].astype(np.float64) for a in (depth,std))
    if not (np.isfinite(z).all() and np.isfinite(mm).all() and (z>0).all() and (mm>=0).all()):
        raise ValueError(f"{name} contains invalid always-valid pixel statistics")

    # Check the original full-mask values before restricting to the workspace.
    # This detects unit mistakes and mismatched summary/metadata pairs.
    count,median = sidecar["always_valid_pixels"],sidecar["temporal_std_mm_median"]
    if (sidecar["name"]!=name or type(count) is not int or count!=z.size or
            type(median) not in (float,int) or not math.isfinite(median) or
            not math.isclose(float(np.median(mm)),median,rel_tol=1e-7,abs_tol=1e-9)):
        raise ValueError(f"{name} disagrees with stationary sidecar count or median in mm")
    selected = (MIN_M<=z)&(z<=MAX_M)
    if not selected.any():
        raise ValueError(f"{name} has no stable pixels in the specified depth band")
    # Normalize per pixel before aggregation. The ratio of two medians would
    # give a different statistic and would discard their joint distribution.
    sigma = mm[selected]/np.square(z[selected])
    quartiles = _quartiles(sigma)
    candidate = 1000*SIGMA_AT_1M_M
    return dict(summary_pixels=stable.size,always_valid_pixels=count,
                full_mask_temporal_std_mm_median=round(float(median),9),
                selected_pixels=int(selected.sum()),temporal_std_mm=_quartiles(mm[selected]),
                sigma_at_1m_mm=quartiles,
                simulated_minus_median_mm=round(candidate-quartiles["median"],9),
                simulated_within_pixel_iqr=quartiles["q25"]<=candidate<=quartiles["q75"])


def summarize(folder):
    """Only emit predefined labels and aggregate statistics, never source metadata."""
    folder = Path(folder)
    return dict(schema_version=1,source="D415 stationary per-pixel repeatability",
                mean_depth_band_m_inclusive=[MIN_M,MAX_M],
                selection="Original always-valid mask, then inclusive mean depth band",
                statistic="Per-pixel temporal std in mm divided by squared mean depth in m",
                quantiles="Linear interpolation, unweighted within each recording",
                simulated_sigma_at_1m_m=SIGMA_AT_1M_M,
                limitations=["Stationary repeatability excludes intermittent invalid pixels.",
                             "It does not measure absolute accuracy, moving-scene bias or dropout.",
                             "Pixel quartiles describe spatial variation, not confidence intervals."],
                recordings={name:_recording(folder,name) for name in RECORDINGS})


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder",type=Path,help="directory of stationary NPZ summaries and JSON sidecars")
    cli.add_argument("--output",type=Path,help="write aggregate JSON instead of printing it")
    args = cli.parse_args()
    content = json.dumps(summarize(args.folder),indent=2,allow_nan=False)+"\n"
    if args.output:
        args.output.write_text(content,encoding="utf-8")
    else:
        print(content,end="")


if __name__=="__main__":
    main()
