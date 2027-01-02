#!/usr/bin/env python3
"""Two synchronized views of recorded free-body grasp 40. No kinematic attachment."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import multiprocessing as mp
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.run.render_tape import (OUT, BG, PANEL, FG, MINT, SUB, AMBER, RED, BORDER,
                                   W, H, CW, CH, FPS, _camera, _text, _circle)
from tools.lib.tape_grasp import _scene

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

CASES = ("grasp-40", "replan-grasp-40")
FRAMES = 165
MASS_KG, FRICTION = .012, 1.
SUFFIX = f"-{MASS_KG*1000:g}g-mu{FRICTION:g}.npz"


def _load(folder, name):
    with np.load(folder/(name+".npz"), allow_pickle=False) as source:
        z = dict(source)
    with np.load(folder/(name+SUFFIX), allow_pickle=False) as archive:
        t, q, rec = (archive[k] for k in ("time_s", "qpos", "records"))
    if (len(t) < 2 or q.shape[0] != len(t) or rec.shape[1] != 8
            or not all(np.isfinite(v).all() for v in (t, q, rec))
            or not np.array_equal(t, rec[::5, 0]) or not np.allclose(np.diff(rec[:, 0]), .005)):
        raise ValueError("invalid free-body replay clock or sample")
    target = np.linspace(t[0], t[-1], FRAMES)
    ids = np.argmin(abs(target[:, None]-t[None, :]), axis=1)
    return z, q[ids], rec[ids*5], rec


def _views(folder, tmp, col, offset, stride):
    z, q, displayed, _ = _load(folder, CASES[col])
    model = _scene(folder, z, MASS_KG, FRICTION)
    model.vis.quality.shadowsize = 1024
    head = model.vis.headlight
    head.ambient[:], head.diffuse[:], head.specular[:] = .36, .41, .10
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    initial = data.body("block").xpos.copy()
    # The passive joints and the object's full pose are taken from the saved
    # plant state. mj_step evaluated the body sensors one 1 ms step earlier.
    a = model.joint("block_free").qposadr[0]
    if (q.shape[1] != model.nq or
            np.linalg.norm(q[:, a:a+3]-initial-displayed[:, 1:4], axis=1).max() > .0002):
        raise ValueError("recorded object pose differs from the displayed state")
    camera = _camera(initial+[0, 0, .034], .194, -172, -10)
    with mj.Renderer(model, CH, CW) as renderer:
        for k in range(offset, len(q), stride):
            data.qpos[:] = q[k]
            mj.mj_forward(model, data)
            renderer.update_scene(data, camera=camera)
            Image.fromarray(renderer.render()).save(tmp/f"{col}-{k}.png", compress_level=1)


def _panel(canvas, draw, tmp, k, col, series):
    _, _, sampled, rec = series
    row = sampled[k]
    x = 24+col*(CW+16)
    rise = row[3]*1000
    values = rec[:, 3]*1000
    close = bool(row[4])
    grounded = bool(row[5])
    accent = AMBER if col == 0 else MINT
    title = ("기존 경로", "준비 자세에서 재계획  ·  양 핀 교환")[col]
    _text(draw, x, 110, title, 21, FG, "bold")
    _text(draw, x+CW, 110, f"상승  {rise:.1f} mm", 22, accent, "bold", "rm")
    with Image.open(tmp/f"{col}-{k}.png") as img:
        canvas.paste(img, (x, 135))
    draw.rounded_rectangle((x, 640, x+CW, 819), 9, fill=PANEL)
    _text(draw, x+17, 667, "양쪽 핀 접촉" if close else "양쪽 핀 접촉 없음",
          18, MINT if close else SUB, "bold")
    _text(draw, x+181, 667, "상판 접촉 중" if grounded else "상판과 분리", 18,
          SUB if grounded else MINT, "bold")
    _text(draw, x+CW-18, 667, f"최고  {values.max():.1f} mm     종료  {values[-1]:.1f} mm",
          18, FG, "bold", "rm")
    # The same millimetre scale and time origin on both charts.
    lo, hi = x+20, x+CW-87
    t = (rec[:, 0]-rec[0, 0])/(rec[-1, 0]-rec[0, 0])
    xx = np.rint(lo+(hi-lo)*t).astype(int)
    yy = np.rint(795-2.5*values).astype(int)
    n = int(np.searchsorted(rec[:, 0], row[0]))
    for height in (0, 30):
        y = int(795-2.5*height)
        if height:
            for left in range(lo, hi, 12):
                draw.line((left,y,min(left+6,hi),y), fill=SUB, width=1)
        else:
            draw.line((lo,y,hi,y), fill=BORDER, width=1)
        _text(draw, x+CW-18, y-1, f"{height} mm", 15, SUB, "regular", "rm")
    pts = list(zip(xx.tolist(), yy.tolist()))
    draw.line(pts, fill="#546d82", width=2)
    if n:
        draw.line(pts[:n+1], fill=accent, width=3)
    draw.line((int(xx[n]),695,int(xx[n]),802), fill=FG, width=1)
    _circle(draw, pts[n], 5, accent)
    if k == FRAMES-1:
        tail = rec[rec[:, 0] >= rec[-1, 0]-.5]
        held = np.all((tail[:, 3]>.03) & (tail[:, 4]>0) & (tail[:, 5]==0))
        status = "유지 기준 충족" if held else "유지 기준 미충족"
        draw.rounded_rectangle((x+14, 149, x+210, 191), 7, fill=BG)
        _text(draw, x+112, 169, status, 18, MINT if held else RED, "bold", "mm")


def _compose(tmp, k, pairs):
    canvas = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(canvas)
    z, _, shown, rec = pairs[0]
    stamp = shown[k, 0]
    _text(draw, 24, 23, "ALOHA MINI    /    ParaFlex     ·     12 g 물체     ·     마찰계수 1.0 가정", 16, SUB, "bold")
    _text(draw, 24, 62, "파지 40   /   물체가 얼마나 따라 올라왔나", 30, FG, "bold")
    _text(draw, W-24, 23, "MuJoCo    /    물체 고정 없이 재생", 16, SUB, "regular", "rm")
    stage = "접근" if stamp < z["close_start_s"] else "닫기" if stamp <= z["close_at_s"] else "들어 올리기"
    _text(draw, W-337, 60, stage, 21, MINT, "bold", "rm")
    _text(draw, W-24, 60, f"{stamp:.1f} / {rec[-1,0]:.1f} s", 24, FG, "mono", "rm")
    for col, pair in enumerate(pairs):
        _panel(canvas, draw, tmp, k, col, pair)
    _text(draw, 24, 855, "유지 기준    마지막 0.5초 동안 물체 중심이 30 mm 넘게 상승하고, 두 핀과 접촉하며 상판에서 떨어져 있음",
          18, FG)
    _text(draw, W-24, 855, "시간 압축 재생", 17, SUB, "regular", "rm")
    return canvas


def _encode(folder, tmp, out):
    pairs = [_load(folder, name) for name in CASES]
    if not np.array_equal(pairs[0][2][:, 0], pairs[1][2][:, 0]):
        raise ValueError("different clocks for comparison")
    for key in ("object_center_m", "object_size_m", "object_yaw_rad", "close_start_s", "close_at_s"):
        if not np.array_equal(pairs[0][0][key], pairs[1][0][key]):
            raise ValueError("different task geometry or schedule")
    args = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264", "-threads", "4",
            "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
            str(tmp/"grasp-40.mp4")]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as enc:
        for k in range(FRAMES):
            image = _compose(tmp, k, pairs)
            enc.stdin.write(image.tobytes())
        image.save(tmp/"grasp-40.png")
        for _ in range(FPS*2):
            enc.stdin.write(image.tobytes())
        enc.stdin.close()
        if enc.wait():
            raise RuntimeError("ffmpeg failed")
    for filename in ("grasp-40.mp4", "grasp-40.png"):
        (tmp/filename).replace(out/filename)
        print(out/filename)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, default=OUT)
    args = cli.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output) as directory:
        tmp = Path(directory)
        with ProcessPoolExecutor(6, mp_context=mp.get_context("spawn")) as pool:
            jobs = [pool.submit(_views, OUT, tmp, col, k, 3) for col in (0,1) for k in range(3)]
            for job in jobs:
                job.result()
        _encode(OUT, tmp, args.output)


if __name__ == "__main__":
    main()
