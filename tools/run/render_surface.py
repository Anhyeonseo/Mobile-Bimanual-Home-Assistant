#!/usr/bin/env python3
"""Static scientific figure from one verified trajectory at three hidden heights."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.ticker import MultipleLocator
import numpy as np

OUT = Path(__file__).resolve().parents[2]/"output/surface"


def main():
    plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "font.size": 12,
                         "text.color": "#16334b", "axes.unicode_minus": False})
    fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True, height_ratios=(1.1, 1.),
                             gridspec_kw=dict(hspace=.46, left=.083, right=.94, top=.78, bottom=.155))
    fig.text(.048, .92, "상판 높이에 따른 리프트 하강 거리와 손끝 접촉력", size=21, weight="bold")
    fig.text(.05, .864, "테이프 04   /   같은 시작 자세   /   모터 지연 21 ± 5 ms   /   상판 높이는 제어기에 비공개",
             color="#486174", size=12)
    upper, lower = axes
    for ax, title in zip(axes, ["리프트 엔코더로 측정한 하강 거리 (mm)", "시뮬레이터에서 따로 측정한 손끝 접촉력 (N)"]):
        ax.set_title(title, loc="left", pad=10, size=13, weight="bold", color="#16334b")
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dee5e9", lw=.8)
        ax.tick_params(length=0, pad=7, labelsize=11, colors="#456276")
        ax.spines[:].set_visible(False)
    upper.set_ylim(32, -1)
    upper.set_yticks([0, 10, 20, 30])
    upper.set_xlim(0, 18.8)
    lower.set_ylim(-.01, .70)
    lower.set_yticks([0, .2, .4, .6])
    lower.xaxis.set_major_locator(MultipleLocator(2))
    lower.set_xlabel("경과 시간 (초)", labelpad=9, color="#456276")
    lower.axhline(0, color="#8398a5", lw=.8)
    for dz, color in [(-8, "#9245b6"), (0, "#136dc1"), (8, "#007e69")]:
        path = OUT/f"height-tape-04-typical-{dz}-None"
        doc = json.loads(path.with_suffix(".json").read_text())
        row = doc["result"]
        if not row["success"]:
            raise ValueError("cannot illustrate an unsuccessful trial as a completed contact")
        trace = doc["trace"]
        when = np.array([x[0] for x in trace])/1000
        descent = (trace[0][2]-np.array([x[2] for x in trace]))*1000
        with np.load(path.with_suffix(".npz")) as f:
            force = f["normal_n"]
        t = (1+np.arange(len(force)))/1000
        e = row["events_ms"]
        a, b = e["hold"]/1000, e["retreat"]/1000
        # Coincident approach segments are drawn once, with the same neutral ink.
        start = row["first_contact_ms"]/1000
        mask = when >= start
        upper.plot(when[~mask], descent[~mask], color="#92a6b4", lw=2., zorder=1)
        upper.plot(when[mask], descent[mask], color=color, lw=2.6, zorder=2)
        upper.scatter(a, row["hold_descent_mm"], c=color, s=44, zorder=3)
        upper.text(when[-1]+.22, descent[-1], f'{row["hold_descent_mm"]:.1f} mm', va="center",
                   color=color, size=11, weight="bold")
        active = (t >= start-.03) & (t < when[-1])
        lower.plot(t[active], force[active], color=color, lw=1.8)
        lower.axvspan(a, b, color=color, alpha=.13, lw=0)
        label = f"상판 {dz:+d} mm" if dz else "기준 높이"
        lower.text((a+b)/2, .615, label, ha="center", color=color, size=11, weight="bold")
    fig.text(.05, .032, "음영은 접촉 유지 구간(0.5초)입니다. 접촉력은 검증용 가상 값이며 제어기는 모터 전류와 위치를 사용합니다.",
             size=10.5, color="#526b7c")
    fig.savefig(OUT/"surface.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    main()
