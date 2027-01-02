#!/usr/bin/env python3
"""Render the measured STEP 6 route from logged 40 ms states and the independent 1 ms audit."""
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

from tools.lib.step6_bench import OUT, task, fixture, mission_score, score
from tools.run.render_eraser import BG, FG, SUB, GRID, BLUE, GREEN, YELLOW
from tools.run.render_step6_tray import _legend, _plot, CW, CH, W, H, FPS
from tools.run.render_tape import _camera, _text

# Use the whole measured timeline. Dwell times and drive speeds in each
# pane share one uniform acceleration factor.
COUNT = 480
STAGES = (("survey", "높이 측정"), ("dock", "주행 · 상승"), ("unfold", "팔 펼치기"),
          ("view", "시각 정렬"), ("close", "파지"), ("lift", "들기"),
          ("transfer", "주행 · 이송"), ("lower", "내리기"), ("open", "놓기"),
          ("retreat", "후퇴"), ("verify", "위치 확인"), ("stow", "접기"),
          ("return", "복귀"), ("stop", "정지 확인"))


CABINET_STAGES = (("localize", "위치 확인"), ("approach_front", "접근"), ("park", "주차"),
                  ("survey", "측정"), ("dock", "상승"), ("unfold", "팔 펼침"),
                  ("view", "정렬"), ("close", "파지"), ("lift", "들기"),
                  ("transfer", "이송"), ("lower", "내리기"), ("open", "놓기"),
                  ("verify", "재확인"), ("stow", "접기"), ("return", "복귀"),
                  ("back_out", "후진"), ("stop", "정지"))


class Replay:
    def __init__(self, folder, label):
        report = json.loads((folder/"results.json").read_text())
        self.row, = (r for r in report["trials"] if r["label"] == label and r["success"])
        r = self.row
        self.plan = plan = task(r["number"])
        with np.load(folder/(label+".npz"), allow_pickle=False) as z:
            data = dict(z)
        self.q, self.s, self.b = (data[k] for k in ("qpos", "samples", "body"))
        self.start, self.goal = data["initial"], data["goal"]
        self.events = r["events_ms"]
        self.stages = CABINET_STAGES if r.get("approach") else STAGES
        physical = score(plan, r, data)
        route = mission_score(dict(r, **physical), data)
        if not route["success"] or any(r[k] != v for k, v in {**physical, **route}.items()):
            raise ValueError("mission report differs from recorded motion")
        self.m = m = fixture(folder if (folder/"scene.xml").exists() else OUT, plan, r["shift"], r["drop"])
        self.d = mj.MjData(m)
        mj.mj_forward(m, self.d)
        a = m.joint("block_free").qposadr[0]
        if (self.q.shape != (len(self.s[::40]), m.nq) or
                not np.allclose(self.d.body("block").xpos, self.start, atol=1e-6) or
                np.max(np.linalg.norm(self.q[:, a:a+3]-self.s[::40, :3], axis=1)) > .0005):
            raise ValueError("wrong scene or qpos history")
        m.vis.global_.fovy = 32.
        m.vis.quality.shadowsize = 1536
        m.vis.quality.offsamples = 4
        m.vis.map.shadowclip = .58
        head = m.vis.headlight
        head.ambient[:], head.diffuse[:], head.specular[:] = .36, .47, .04
        m.light_pos[0] = [1.03, .47, 2.25]
        m.light_diffuse[:], m.light_specular[:] = .42, .07
        m.geom("bench").rgba[:3] = [.57, .43, .35]
        m.geom("destination").rgba[:3] = [.38, .51, .53]
        self.wide = _camera([.135, .095, .616], 2.40, -64., -20.)
        mid = (self.start+self.goal)/2+[0., 0., .023]
        self.detail = _camera(mid, .385, 161., -23.)

    def picture(self, renderer, stamp, wide=False):
        idx = min(round(stamp/40), len(self.q)-1)
        self.d.qpos[:] = self.q[idx]
        mj.mj_forward(self.m, self.d)
        renderer.update_scene(self.d, camera=self.wide if wide else self.detail)
        # These markers are never in a D415 exposure or in collision geometry.
        scene = renderer.scene
        for p, color in ((self.start, [.91, .89, .81, 1.]), (self.goal, [1., .86, .18, 1.])):
            span = np.abs(np.array([[np.cos(self.plan.yaw), -np.sin(self.plan.yaw)],
                                    [np.sin(self.plan.yaw), np.cos(self.plan.yaw)]]))
            hx, hy = span@self.plan.size[:2]*.5+.006
            for x in (-1, 1):
                for y in (-1, 1):
                    corner = p+[x*hx, y*hy, -.5*self.plan.size[2]+.0003]
                    for delta in ([x*.008, 0., 0.], [0., y*.008, 0.]):
                        g = scene.geoms[scene.ngeom]
                        mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                        np.eye(3).ravel(), np.array(color, np.float32))
                        mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, .0008, corner, corner-delta)
                        g.emission = .5
                        scene.ngeom += 1
        return Image.fromarray(renderer.render())


def _header(draw, clip):
    if clip.row.get("approach"):
        gap = clip.row["approach_gap_m"]*1000
        park = clip.row["physical_park_gap_mm"]
        _text(draw, 36, 44, "수납장 접근부터 지우개 이송과 복귀까지", 32, FG, "bold")
        _text(draw, W-36, 44, f"NavFn    /    출발 간격 {gap:.0f} mm  ·  주차 간격 {park:.1f} mm  ·  180 mm 이송",
              21, SUB, "regular", "rm")
        return
    _text(draw, 36, 44, "수납 자세에서 출발해 지우개를 옮기고 복귀하기", 32, FG, "bold")
    _text(draw, W-36, 44, f"STEP 6    /    {clip.row['number']}번  ·  180 mm 이송  ·  상판 단차 {clip.row['drop']:.1f} mm",
          21, SUB, "regular", "rm")


def preview(clip, path):
    img = Image.new("RGB", (W, 948), BG)
    draw = ImageDraw.Draw(img)
    _header(draw, clip)
    e = clip.events
    steps = [("출발", 0, True), ("주행과 리프트 상승 후", e["stage"], True),
             ("두 손가락으로 파지", e["lift"]-100, False),
             ("물체를 들고 주행", e["transfer"]+7600, False),
             ("낮은 상판에 놓기", e["verify"], False),
             ("팔을 접고 복귀", len(clip.s)-1, True)]
    if clip.row.get("approach"):
        steps[1] = ("주차 후 높이 측정", e["survey"], True)
        steps[-1] = ("출발 위치로 후진 후 정지", len(clip.s)-1, True)
    with mj.Renderer(clip.m, 318, 500) as renderer:
        for j, (title, stamp, wide) in enumerate(steps):
            x, y = 36+(j%3)*514, 110+391*(j//3)
            _text(draw, x, y, f"0{j+1}    {title}", 22, BLUE if wide else GREEN, "bold")
            _text(draw, x+499, y, f"{stamp/1000:.1f} s", 18, SUB, "mono", "rm")
            img.paste(clip.picture(renderer, stamp, wide), (x, y+26))
    _legend(draw, 897)
    _text(draw, W-36, 897, f"MuJoCo 시뮬레이션    /    물체 수평 오차 {clip.row['final_error_mm']:.2f} mm"
          f"    ·    베이스 복귀 오차 {clip.row['home_error_mm']:.2f} mm", 22, FG, "bold", "rm")
    img.save(path)


def canvas(clip, k, renderer):
    i = round(k*(len(clip.q)-1)/(COUNT-1))
    stamp = 40*i
    img = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(img)
    _header(draw, clip)
    stage = max(j for j, (key, _) in enumerate(clip.stages) if stamp >= clip.events[key])
    step = (W-72)//len(clip.stages)
    for j, (_, title) in enumerate(clip.stages):
        x = 36+j*step
        draw.line((x, 82, x+step-8, 82), fill=GREEN if j <= stage else GRID, width=4)
        _text(draw, x+(step-8)//2, 110, title, 18, GREEN if j == stage else FG if j < stage else SUB,
              "bold" if j == stage else "regular", "mm")
    _text(draw, 36, 153, "전신 동작", 22, BLUE, "bold")
    _text(draw, 36+CW, 153, f"리프트 높이  {clip.b[i,3]*1000:.1f} mm", 20, FG, "regular", "rm")
    _text(draw, 812, 153, "손끝과 지우개", 22, GREEN, "bold")
    label = ("상판에 놓임" if clip.s[stamp, 7] > .01 else "상판에서 분리")
    if stamp == 0:
        label = "초기 자세"
    if min(clip.s[stamp, 5:7]) > .001:
        label = "두 손가락 접촉  ·  "+label
    _text(draw, W-36, 153, label, 20, FG, "regular", "rm")
    img.paste(clip.picture(renderer, stamp, True), (36, 179))
    img.paste(clip.picture(renderer, stamp), (812, 179))
    for x, color, name, series, n, top in (
            (36, BLUE, "베이스 Y 위치", clip.b[:, 1], i, 180),
            (812, GREEN, "지우개와 상판 사이 간격", clip.s[:, 3], stamp, 60)):
        _text(draw, x, 716, name, 22, SUB)
        _text(draw, x+CW, 716, f"{max(0., series[n]*1000):.1f} mm", 31, color, "bold", "rm")
        _plot(draw, x, 1000*series, n, color, top, "mm")
    _legend(draw, 929)
    if stamp >= clip.events["stow"]:
        _text(draw, W//2, 929, f"놓은 뒤 수평 오차  {clip.row['final_error_mm']:.2f} mm", 22, GREEN, "bold", "mm")
    _text(draw, W-36, 929, f"시뮬레이션  {stamp/1000:.2f} / {len(clip.s)/1000:.2f} s", 19, SUB, "regular", "rm")
    return img


def frames(folder, label, tmp, first, workers):
    clip = Replay(folder, label)
    with mj.Renderer(clip.m, CH, CW) as renderer:
        for k in range(first, COUNT, workers):
            canvas(clip, k, renderer).save(tmp/f"{k:03d}.png", compress_level=1)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--folder", type=Path, default=OUT)
    cli.add_argument("--label", default="mobile-37-3370")
    cli.add_argument("--workers", type=int, default=6, choices=range(1, 13))
    cli.add_argument("--preview-only", action="store_true")
    args = cli.parse_args()
    clip = Replay(args.folder, args.label)
    with TemporaryDirectory(dir=args.folder) as folder:
        tmp = Path(folder)
        preview(clip, tmp/"preview.png")
        (tmp/"preview.png").replace(args.folder/"preview.png")
        if args.preview_only:
            return
        with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("spawn")) as pool:
            jobs = [pool.submit(frames, args.folder, args.label, tmp, i, args.workers)
                    for i in range(args.workers)]
            for job in jobs:
                job.result()
        subprocess.run(["ffmpeg", "-v", "error", "-nostdin", "-framerate", str(FPS),
                        "-i", str(tmp/"%03d.png"), "-an", "-c:v", "libx264", "-threads", "4",
                        "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags",
                        "+faststart", str(tmp/"transfer.mp4")], check=True)
        (tmp/"transfer.mp4").replace(args.folder/"transfer.mp4")


if __name__ == "__main__":
    main()
