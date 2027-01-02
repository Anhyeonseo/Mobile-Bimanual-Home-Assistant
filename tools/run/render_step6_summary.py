#!/usr/bin/env python3
"""Plot the policy handover and all placement errors from a finished STEP 6 run."""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
from PIL import Image, ImageDraw
import numpy as np

from tools.lib.physics_video import _text
from tools.run.render_eraser import BG, FG, SUB, GRID, BLUE, GREEN, YELLOW


def policy(draw, trace, rows):
    _text(draw, 42, 125, "정책을 교체할 때 양쪽 그리퍼 폭", 25, FG, "bold")
    _text(draw, 42, 168, "가혹 조건  ·  20 ms마다 읽은 엔코더 값  ·  단위 mm", 20, SUB)
    phases = ("rl_50hz", "vla_10hz", "act_20x14")
    stream = [r for r in trace if r["phase"] in phases]
    t0 = stream[0]["t_ms"]-20

    def x(ms):
        return 95+(ms-t0)*.2

    def y(width):
        return 515-(width-22)*21

    for width in range(22, 35, 3):
        draw.line((95, y(width), 735, y(width)), fill=GRID, width=1)
        _text(draw, 78, y(width), str(width), 18, SUB, "mono", "rm")
    for phase, title in zip(phases, ("RL  50 Hz", "VLA  10 Hz", "ACT  20×14"), strict=True):
        samples = [r for r in stream if r["phase"] == phase]
        left, right = x(samples[0]["t_ms"]-20), x(samples[-1]["t_ms"])
        draw.line((left, 244, left, 515), fill=GRID, width=2)
        _text(draw, (left+right)/2, 218, title, 20, FG, "bold", "mm")
        _text(draw, left, 545, f"{(left-95)/200:g} s", 18, SUB, "mono", "mm")
    _text(draw, right, 545, f"{(right-95)/200:g} s", 18, SUB, "mono", "mm")
    for i, color in enumerate((BLUE, GREEN)):
        pts = [(x(r["t_ms"]), y(r["width_mm"][i])) for r in stream]
        draw.line(pts, fill=color, width=8 if i == 0 else 3)
        _text(draw, 92+i*200, 600, ("━  왼손", "━  오른손")[i], 21, color, "bold")
    act, = (r for r in rows if r["name"] == "act_20x14" and r["level"] == "stress")
    _text(draw, 42, 676, f"ACT 형식의 합성 명령 {act['requested']}개", 23, FG, "bold")
    pos = 42
    for k, label, color in (("sent", "전송", GREEN), ("superseded", "교체", BLUE),
                            ("expired_tail", "기한 초과", YELLOW)):
        end = pos+710*act[k]/act["requested"]
        draw.rectangle((pos, 713, end-3, 721), fill=color)
        _text(draw, pos, 751, f"{label}  {act[k]}", 21, color)
        pos = end


def placements(draw, trials):
    rows = sorted((t for t in trials if not t["fault"]), key=lambda t: (t["number"], t["seed"]))
    if len(rows) != 12 or not all(t["success"] for t in rows):
        raise ValueError("incomplete mission series")
    _text(draw, 840, 125, "다른 시작 조건에서 놓은 위치의 수평 오차", 25, FG, "bold")
    _text(draw, 840, 168, "이송 목표 180 mm  ·  허용 오차 5 mm  ·  고장 주입 4건 제외", 20, SUB)
    _text(draw, 840, 218, "형태 / 시드", 19, SUB)
    _text(draw, 1545, 218, "오차 (mm)", 19, SUB, "regular", "rm")
    for tick in range(6):
        xx = 1020+tick*80
        draw.line((xx, 246, xx, 690), fill=GRID if tick < 5 else YELLOW, width=2)
        _text(draw, xx, 218, str(tick), 17, SUB if tick < 5 else YELLOW, "mono", "mm")
    for j, t in enumerate(rows):
        yy = 261+37*j
        flat = t["number"] <= 36
        color = BLUE if flat else GREEN
        v = t["final_error_mm"]
        _text(draw, 840, yy, "눕힘" if flat else "세움", 19, color, "bold")
        _text(draw, 974, yy, str(t["seed"]), 18, SUB, "mono", "rm")
        draw.rectangle((1020, yy-6, 1020+v*80, yy+6), fill=color)
        _text(draw, 1545, yy, f"{v:.2f}", 20, FG, "mono", "rm")
    err = [r["final_error_mm"] for r in rows]
    _text(draw, 840, 751, f"중앙값  {np.median(err):.2f} mm      최대  {max(err):.2f} mm", 24, FG, "bold")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--folder", type=Path, default=ROOT/"output/step6")
    folder = cli.parse_args().folder
    report = json.loads((folder/"results.json").read_text())
    trace = json.loads((folder/"policy_trace.json").read_text())
    if report["phase"] != "complete" or not report["passed"]:
        raise ValueError("requires a completed passing report")
    img = Image.new("RGB", (1600, 813), BG)
    draw = ImageDraw.Draw(img)
    _text(draw, 42, 51, "STEP 6    /    정책 반응과 이송 정밀도", 33, FG, "bold")
    _text(draw, 1545, 51, "MuJoCo 시뮬레이션    ·    두 시험은 별도로 실행", 21, SUB, "regular", "rm")
    draw.line((42, 88, 1545, 88), fill=GRID, width=2)
    draw.line((797, 119, 797, 770), fill=GRID, width=2)
    policy(draw, trace["stress"], report["policy"]["trials"])
    placements(draw, report["trials"])
    img.save(folder/"summary.png")


if __name__ == "__main__":
    main()
