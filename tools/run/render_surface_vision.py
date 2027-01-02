#!/usr/bin/env python3
"""Compare the independent unloaded XY audit and loaded contact locations."""
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np

OUT = Path(__file__).resolve().parents[2]/"output/surface-vision"
INK, MUTED, GRID = "#143348", "#476277", "#dce6e9"
BEFORE, AFTER, PEAK = "#b25212", "#087e70", "#2463b3"


def offset(row, index):
    return np.linalg.norm(row["independent_xy_mm"][index])


def main():
    data = json.loads((OUT/"results.json").read_text())
    paired = [r for r in data["trials"] if r["group"] == "paired"]
    contacts = [r for r in data["trials"] if r["group"] != "fault"]
    if (len(paired) != 10 or not all(r["success"] for r in contacts)
            or not all(r["expected"] for r in data["trials"])):
        raise ValueError("require a complete verified surface-vision run")
    sample, = [r for r in paired if r["name"] == "tape-13" and r["level"] == "stress"]
    plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "font.size": 12,
                         "text.color": INK, "axes.unicode_minus": False})
    fig = plt.figure(figsize=(12, 8.45))
    fig.text(.05, .934, "손끝 수평 정렬과 상판 접촉 오차", size=22, weight="bold")
    fig.text(.052, .888, "D415 근거리 시뮬레이션   /   테이프 13번   /   관절 영점 오차 표준편차 0.8°",
             color=MUTED)
    labels = ["①  접근 전 목표 촬영", f"②  보정 전   {offset(sample, 0):.2f} mm",
              f"③  보정 후   {offset(sample, -1):.2f} mm"]
    for i, step in enumerate(["view0", "inspect0", f"inspect{len(sample['fits'])-1}"]):
        ax = fig.add_axes([.05+.307*i, .628, .287, .227])
        image = plt.imread(OUT/f"paired-tape-13-stress-3003-ok-{step}.png")
        ax.imshow(image[52:234, :326])
        ax.set_axis_off()
        fig.text(.052+.307*i, .592, labels[i], weight="bold", color=[INK, BEFORE, AFTER][i])
    fig.text(.052, .505, "기존 10건의 하강 전 손끝 오차", size=15, weight="bold")
    fig.text(.591, .505, f"접촉 중 최대 오차  ·  {len(contacts)}건", size=15, weight="bold")
    fig.text(.052, .463, "○  보정 전", color=BEFORE)
    fig.text(.155, .463, "●  보정 후", color=AFTER)
    fig.text(.591, .463, "점 하나가 한 번의 시험이며 숫자는 각 조건의 최댓값", size=10.8, color=MUTED)
    left = fig.add_axes([.129, .127, .37, .305])
    right = fig.add_axes([.678, .127, .267, .305])
    for ax in [left, right]:
        ax.spines[:].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis="x", color=GRID)
        ax.tick_params(length=0, labelsize=11, colors=MUTED, pad=7)
        ax.set_xlabel("목표 중심까지의 수평 거리 (mm)", color=MUTED, size=11, labelpad=9)
    left.set_xlim(-.35, 17.4)
    left.set_xticks([0, 4, 8, 12, 16])
    left.set_ylim(9.6, -.6)
    left.set_yticks(range(len(paired)), [r["name"][-2:]+(" 일반" if r["level"]=="typical" else " 가혹")
                                       for r in paired])
    for i, r in enumerate(paired):
        x, y = offset(r, 0), offset(r, -1)
        left.plot([x, y], [i, i], lw=2.1, color="#b7cbd3")
        left.scatter(x, i, facecolor="white", edgecolor=BEFORE, lw=1.8, s=63, zorder=3)
        left.scatter(y, i, color=AFTER, s=35, zorder=4)
    groups = ["paired", "shifted", "edge", "bias"]
    right.set_xlim(0, 2.48)
    right.set_xticks([0, .5, 1., 1.5, 2.])
    right.set_ylim(3.54, -.54)
    right.set_yticks(range(4), ["기존 조건", "위치·높이", "윤곽 누락", "손끝 변환"])
    for i, group in enumerate(groups):
        values = sorted(r["max_xy_mm"] for r in contacts if r["group"] == group)
        # Stack neighbouring marks vertically without changing their X value.
        levels = [0, .13, -.13, .26, -.26, .39, -.39]
        last = {level: -np.inf for level in levels}
        for x in values:
            level = next(v for v in levels if x-last[v] > .09)
            last[level] = x
            right.scatter(x, i+level, color=PEAK, s=37)
        right.text(max(values)+.13, i, f"{max(values):.2f}", va="center", color=PEAK, weight="bold")
    fig.text(.052, .018, "MuJoCo에서 별도 측정한 거리   ·   접촉 오차에는 TPU 변형과 후퇴 중 분리 직전까지의 이동이 포함됨",
             color=MUTED, size=10.5)
    fig.savefig(OUT/"alignment.png", dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    main()
