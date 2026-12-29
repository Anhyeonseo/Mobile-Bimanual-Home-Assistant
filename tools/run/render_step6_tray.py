#!/usr/bin/env python3
"""Replay a verified shared U-frame transfer, including the in-motion STS retry."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("LP_NUM_THREADS", "1")
os.environ["OPENBLAS_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from tools.lib.step6_bimanual import score
from tools.run.render_tape import _camera, _text
from tools.run.render_eraser import BG, SUB, FG, GRID, GREEN, BLUE, YELLOW

OUT = ROOT/"output/step6/tray"
W, H, FPS, COUNT = 1600, 960, 20, 180
CW, CH = 752, 474
STAGES = (("ready", "높이 정렬"), ("close", "양손 파지"), ("raise", "들기"),
          ("carry", "동시 이동"), ("settle", "정지 대기"), ("lower", "내리기"),
          ("open", "놓기"), ("retreat", "후퇴"), ("stop", "정지 확인"))


class Replay:
    def __init__(self, folder):
        report = json.loads((folder/"results.json").read_text())
        self.row, = (r for r in report["trials"] if r["fault"] == "right_retry" and r["success"])
        self.events = self.row["events_ms"]
        if (not self.row["expected"] or self.row["retry_transactions"] != 1 or
                self.row["injected_ms"] is None or self.row["state"] != "STOPPED"):
            raise ValueError("expected a verified in-motion retry")
        with np.load(folder/(self.row["label"]+".npz"), allow_pickle=False) as z:
            self.q, self.s, self.start = (z[k] for k in ("qpos", "samples", "initial"))
        physical = score(self.s, self.events, self.start, interrupted=False)
        if physical["issues"] or any(self.row[k] != v for k, v in physical.items()):
            raise ValueError("bimanual trace does not match the scored trial")
        self.m = m = mj.MjModel.from_xml_path(str(folder/report["scene"]))
        self.d = mj.MjData(m)
        mj.mj_forward(m, self.d)
        a = m.joint("block_free").qposadr[0]
        if (self.q.shape != (len(self.s[::40]), m.nq) or not np.isfinite(self.q).all()
                or not np.allclose(self.d.body("block").xpos, self.start, atol=1e-6)
                or np.max(np.linalg.norm(self.q[:, a:a+3]-self.s[::40, :3], axis=1)) > .0005):
            raise ValueError("wrong scene or qpos history")
        self.indices = np.rint(np.linspace(0, len(self.q)-1, COUNT)).astype(int)
        m.vis.global_.fovy = 32.
        m.vis.quality.shadowsize = 1536
        m.vis.quality.offsamples = 4
        m.vis.map.shadowclip = .54
        head = m.vis.headlight
        head.ambient[:], head.diffuse[:], head.specular[:] = .36, .47, .04
        m.light_pos[0] = [1.03, .47, 2.25]
        m.light_diffuse[:], m.light_specular[:] = .42, .07
        m.geom("bench").rgba[:3] = [.57, .43, .35]
        self.wide = _camera([.22, .026, .48], 1.88, 118., -25.)
        self.detail = _camera([.424, .026, .709], .625, 163., -30.)

    def picture(self, renderer, ms, *, wide=False):
        idx = min(round(ms/40), len(self.q)-1)
        self.d.qpos[:] = self.q[idx]
        mj.mj_forward(self.m, self.d)
        renderer.update_scene(self.d, camera=self.wide if wide else self.detail)
        # Two corner pairs at the front edge of the carried frame. These are
        # visualization overlays only, never supplied to the policy.
        for shift, color in ((0., [.91, .89, .81, 1.]), (.0363, [1., .86, .18, 1.])):
            for sign in (-1, 1):
                p = self.start+[.067, shift+sign*.167, -.03005]
                for dest in (p-[.021, 0., 0.], p-[0., .012*sign, 0.]):
                    scene = renderer.scene
                    g = scene.geoms[scene.ngeom]
                    mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                    np.eye(3).ravel(), np.array(color, np.float32))
                    mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, .00135, p, dest)
                    g.emission = .4
                    scene.ngeom += 1
        return Image.fromarray(renderer.render())


def _header(draw, text):
    _text(draw, 36, 44, text, 34, FG, "bold")
    _text(draw, W-36, 44, "STEP 6    /    ParaFlex  ·  60 g  ·  MuJoCo 시뮬레이션", 21, SUB, "regular", "rm")


def _legend(draw, y):
    for x, col, label in ((36, FG, "시작 위치"), (212, YELLOW, "놓을 위치")):
        draw.line([(x, y-8), (x, y+8), (x+16, y+8)], width=4, fill=col)
        _text(draw, x+28, y, label, 19, col)


def preview(clip, output):
    img = Image.new("RGB", (W, 660), BG)
    draw = ImageDraw.Draw(img)
    _header(draw, "양팔로 한 물체를 들어 옆으로 옮기기")
    stages = [("01    양손 파지", clip.events["raise"]-160),
              ("02    양팔 · 리프트 · 베이스 동시 이동", clip.row["injected_ms"]),
              ("03    놓고 후퇴", len(clip.s)-1)]
    with mj.Renderer(clip.m, 346, 500) as r:
        for j, (stage, stamp) in enumerate(stages):
            x = 36+j*514
            _text(draw, x, 111, stage, 22, SUB, "bold")
            img.paste(clip.picture(r, stamp), (x, 138))
            s = clip.s[stamp]
            desc = ("네 손가락 중 최소 접촉력", "물체와 상판 사이 간격", "최종 수평 오차")[j]
            values = (f"{s[5:9].min():.2f} N", f"{1000*s[4]:.1f} mm",
                      f"{clip.row['placement_error_mm']:.2f} mm")
            _text(draw, x, 533, desc, 21, FG)
            _text(draw, x+496, 533, values[j], 28, GREEN if j != 1 else BLUE, "bold", "rm")
    draw.line((36, 577, W-36, 577), fill=GRID, width=2)
    _legend(draw, 617)
    _text(draw, W-36, 617, "오른팔 팔꿈치 롤 응답 1회 누락   ·   재조회 후 이송 완료", 21,
          SUB, "regular", "rm")
    img.save(output)


def _plot(draw, x, values, stamp, color, top, unit):
    floor, height = 884, 105
    for tick in (0, top):
        y = floor-height*tick//top
        draw.line((x, y, x+CW-84, y), fill=GRID)
        _text(draw, x+CW, y, f"{tick} {unit}", 16, SUB, "regular", "rm")
    times = np.unique(np.r_[np.arange(0, len(values), 12), stamp, len(values)-1])
    xx = x+np.rint(times/(len(values)-1)*(CW-84)).astype(int)
    yy = floor-np.rint(np.maximum(0., values[times])*height/top).astype(int)
    pts = list(zip(xx.tolist(), yy.tolist()))
    n = int(np.searchsorted(times, stamp))
    draw.line(pts, fill="#486681", width=3)
    if n:
        draw.line(pts[:n+1], fill=color, width=4)
    u, v = pts[n]
    draw.line((u, floor-height-5, u, floor+4), fill=SUB)
    draw.ellipse((u-6, v-6, u+6, v+6), fill=color)


def _canvas(clip, k, renderer):
    stamp = int(clip.indices[k])*40
    image = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(image)
    _header(draw, "두 손잡이를 함께 잡고 36.3 mm 옮기기")
    chapter = max(j for j, (name, _) in enumerate(STAGES) if stamp >= clip.events[name])
    step = (W-72)//len(STAGES)
    for j, (_, text) in enumerate(STAGES):
        x = 36+step*j
        col = GREEN if j == chapter else SUB if j > chapter else FG
        draw.line((x, 82, x+step-9, 82), width=4, fill=GREEN if j <= chapter else GRID)
        _text(draw, x+(step-9)//2, 110, text, 21, col, "bold" if j == chapter else "regular", "mm")
    s = clip.s[stamp]
    message = "오른팔 응답 1회 누락   ·   재조회 후 계속 이동"
    _text(draw, 36, 154, "전신 동작", 22, BLUE, "bold")
    _text(draw, 36+CW, 154, f"리프트 변위  {round(1000*(s[11]-clip.s[0, 11]), 2)+0.:.2f} mm", 20, FG, "regular", "rm")
    _text(draw, 812, 154, "양손 접촉", 22, GREEN, "bold")
    _text(draw, W-36, 154, f"핀 접촉  {int(sum(s[5:9] > .001))} / 4", 20, FG, "regular", "rm")
    image.paste(clip.picture(renderer, stamp, wide=True), (36, 179))
    image.paste(clip.picture(renderer, stamp), (812, 179))
    for left, color, label, col, top in ((36, BLUE, "베이스 이동 거리", 10, 40),
                                          (812, GREEN, "물체와 상판 사이 간격", 4, 50)):
        _text(draw, left, 716, label, 23, SUB)
        _text(draw, left+CW, 715, f"{max(0., 1000*s[col]):.2f} mm", 32, color, "bold", "rm")
        _plot(draw, left, 1000*clip.s[:, col], stamp, color, top, "mm")
    _legend(draw, 930)
    if stamp >= clip.events["retreat"]:
        _text(draw, W//2, 930, f"최종 수평 오차  {clip.row['placement_error_mm']:.2f} mm", 22,
              GREEN, "bold", "mm")
    elif clip.row["injected_ms"]+40 <= stamp < clip.events["lower"]:
        _text(draw, W//2, 930, message, 20, YELLOW, "bold", "mm")
    _text(draw, W-36, 930, f"시뮬레이션  {stamp/1000:.2f} / {len(clip.s)/1000:.2f} s", 19,
          SUB, "regular", "rm")
    return image


def _frames(folder, tmp, first, workers):
    clip = Replay(folder)
    with mj.Renderer(clip.m, CH, CW) as renderer:
        for k in range(first, COUNT, workers):
            _canvas(clip, k, renderer).save(tmp/f"{k:03d}.png", compress_level=1)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--folder", type=Path, default=OUT)
    cli.add_argument("--workers", type=int, default=4, choices=range(1, 9))
    cli.add_argument("--preview-only", action="store_true")
    args = cli.parse_args()
    clip = Replay(args.folder)
    with TemporaryDirectory(dir=args.folder) as folder:
        tmp = Path(folder)
        preview(clip, tmp/"preview.png")
        (tmp/"preview.png").replace(args.folder/"preview.png")
        if args.preview_only:
            return
        with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("spawn")) as pool:
            jobs = [pool.submit(_frames, args.folder, tmp, i, args.workers) for i in range(args.workers)]
            for job in jobs:
                job.result()
        subprocess.run(["ffmpeg", "-v", "error", "-nostdin", "-framerate", str(FPS),
                        "-i", str(tmp/"%03d.png"), "-an", "-c:v", "libx264", "-threads", "4",
                        "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags",
                        "+faststart", str(tmp/"transfer.mp4")], check=True)
        (tmp/"transfer.mp4").replace(args.folder/"transfer.mp4")


if __name__ == "__main__":
    main()
