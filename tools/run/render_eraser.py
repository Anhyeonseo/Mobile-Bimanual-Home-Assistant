#!/usr/bin/env python3
"""Render two verified MuJoCo eraser transfers from archived SIL states."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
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

from tools.lib.eraser_bench import make_model, START_M, plan_pick
from tools.lib.tape_archive import load_paths
from tools.run.render_tape import _camera, _text

OUT = ROOT/"output/eraser"
SCENE = ROOT/"output/surface"
W, H, FPS = 1600, 960, 20
VW, VH = 752, 488
BG, FG, SUB, GRID = "#0b1928", "#f7fafb", "#b3c6d7", "#345067"
GREEN, BLUE, YELLOW = "#6be3cc", "#91c7ff", "#ffdf62"
# Shared chapter durations in displayed frames. Each clip keeps its own
# simulation clock and snaps to the closest saved 40 ms pose in that phase.
CHAPTERS = (("view", "인식 · 준비", 34), ("approach", "접근 · 정렬", 38),
            ("descend", "하강", 21), ("close", "파지", 34),
            ("lift", "들기", 29), ("hold", "유지", 12),
            ("transfer", "이송", 30), ("lower", "내리기", 27),
            ("open", "놓기", 33), ("retreat", "후퇴", 19),
            ("withdraw", "시야 확보", 19), ("verify", "위치 확인", 15),
            ("stop", "정지 확인", 23))
ENDS = np.cumsum([n for _, _, n in CHAPTERS])
N = int(ENDS[-1])


def _select(rows, labels):
    by_name = {r["name"]: r for r in load_paths() if r["task"] == "grasp"}
    eligible = [(r, by_name[r["name"]]) for r in rows if r["success"] and r["stopped"]]
    if labels:
        selected = []
        for label in labels:
            item, = (pair for pair in eligible if pair[0]["label"] == label)
            selected.append(item)
    else:
        # Prefer a common perturbation and the same transfer direction.
        # Do not select on the magnitude of the final placement error.
        def rank(pair):
            r = pair[0]
            return ({"shifted": 0, "stress": 1, "paired": 2}.get(r["group"], 3),
                    r["level"] != "stress", r["name"], r["seed"])
        eligible.sort(key=rank)
        flat = next(pair for pair in eligible if _height(pair[1]) < .03)
        upright = [pair for pair in eligible if _height(pair[1]) > .03]
        vertical = min(upright, key=lambda p: (p[0]["shift_mm"] != flat[0]["shift_mm"],
                                               p[0]["level"] != flat[0]["level"],
                                               p[1]["object"]["center_xy_m"][1] >= .08, rank(p)))
        selected = [flat, vertical]
    if not (_height(selected[0][1]) < .03 < _height(selected[1][1])):
        raise ValueError("select a successful flat trial followed by a successful upright trial")
    return [r for r, _ in selected]


def _height(source):
    obj = source["object"]
    return obj["top_z_m"]-obj["table_z_m"]


@dataclass
class Clip:
    row: dict
    qpos: np.ndarray
    samples: np.ndarray
    initial: np.ndarray
    goal: np.ndarray
    indices: np.ndarray
    plan: object

    @classmethod
    def load(cls, folder, row):
        event = row["events_ms"]
        with np.load(folder/(row["label"]+".npz"), allow_pickle=False) as z:
            q, s, start, target = (z[k] for k in ("qpos", "samples", "initial", "goal"))
        source, = (r for r in load_paths() if r["name"] == row["name"])
        plan = plan_pick(source, START_M)
        if (s.ndim != 2 or s.shape[1] != 8 or q.shape[0] != len(s[::40])
                or not all(np.isfinite(a).all() for a in (q, s, start, target))
                or not np.allclose(start+plan.transfer, target)
                or abs(1000*np.linalg.norm(s[-1, :2]-target[:2])-row["final_error_mm"]) > .01):
            raise ValueError("pose, scoring history and placement result must describe the same trial")
        stamps = [event[k] for k, _, _ in CHAPTERS] + [len(s)]
        if stamps[0] != 0 or min(np.diff(stamps)) < 40:
            raise ValueError("missing or out-of-order transfer phase")
        indices = []
        for j, (_, _, count) in enumerate(CHAPTERS):
            first, stop = stamps[j:j+2]
            ms = np.linspace(first, stop, count, endpoint=False)
            indices.extend(np.rint(ms/40).astype(int).clip((first+39)//40, (stop-1)//40))
        indices[-1] = len(q)-1
        return cls(row, q, s, start, target, np.asarray(indices), plan)

    def label(self):
        return ("세운 지우개" if self.plan.size[2] > .03 else "눕힌 지우개") + "   /   " + self.row["name"][-2:]+"번"

    def conditions(self):
        x, y, h = self.row["shift_mm"]
        sigma = {"typical": "0.25", "stress": "0.8", "ideal": "0"}[self.row["level"]]
        return f"물체 ΔXY  ({x:+g}, {y:+g}) mm     상판 ΔZ  {h:+g} mm     영점 σ  {sigma}°"

    def measurements(self, k):
        i = 40*self.indices[k]
        s = self.samples[i]
        return i, max(0., s[3]*1000), min(s[5:7]), 1000*np.linalg.norm(s[:2]-self.goal[:2])


class View:
    """Forward only the recorded state. Markers exist in the render scene only."""
    def __init__(self, clip):
        self.clip = clip
        m = self.model = make_model(SCENE, clip.plan, clip.row["shift_mm"], clip.row["friction"])
        self.data = mj.MjData(m)
        mj.mj_forward(m, self.data)
        a = m.joint("block_free").qposadr[0]
        # Contact forces were sampled before the final integration at each ms.
        if (clip.qpos.shape[1] != m.nq or
                not np.allclose(self.data.body("block").xpos, clip.initial, atol=1e-6) or
                np.max(np.linalg.norm(clip.qpos[:, a:a+3]-clip.samples[::40, :3], axis=1)) > .0005):
            raise ValueError("wrong scene for the saved trajectory")
        m.vis.global_.fovy = 32.
        m.vis.quality.shadowsize = 1536
        m.vis.quality.offsamples = 4
        m.vis.map.shadowclip = .28
        head = m.vis.headlight
        head.ambient[:], head.diffuse[:], head.specular[:] = .36, .47, .04
        m.light_pos[0] = [1.03, .47, 2.25]
        m.light_diffuse[:], m.light_specular[:] = .42, .07
        m.geom("bench").rgba[:3] = [.57, .43, .35]
        center = (clip.initial+clip.goal)/2
        self.wide = _camera([.22, .082, .934], 1.05, -128, -23)
        self.z = m.geom("bench").pos[2]+m.geom("bench").size[2]
        tall = clip.plan.size[2] > .03
        center[2] = self.z+(.050 if tall else .036)
        self.detail = _camera(center, .253 if tall else .215, 163, -20)

    def _brackets(self, scene):
        # Brackets around the nominal footprint plus 5 mm on each side.
        yaw = self.clip.plan.yaw
        hx, hy = self.clip.plan.size[:2]/2+.005
        x = np.array([np.cos(yaw), np.sin(yaw), 0.])
        y = np.array([-x[1], x[0], 0.])
        for p, color in ((self.clip.goal, [1., .86, .26, 1.]), (self.clip.initial, [.84, .80, .74, 1.])):
            for u in (x, -x):
                for v in (y, -y):
                    corner = np.r_[p[:2], self.z+.00015]+hx*u+hy*v
                    for direction in (u, v):
                        g = scene.geoms[scene.ngeom]
                        mj.mjv_initGeom(g, mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3),
                                        np.eye(3).ravel(), np.array(color, np.float32))
                        mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, .00068, corner, corner-.006*direction)
                        g.emission = .4
                        scene.ngeom += 1

    def render(self, renderer, k, wide=False):
        self.data.qpos[:] = self.clip.qpos[self.clip.indices[k]]
        mj.mj_forward(self.model, self.data)
        renderer.update_scene(self.data, camera=self.wide if wide else self.detail)
        self._brackets(renderer.scene)
        return Image.fromarray(renderer.render())


def _frames(folder, row, tmp, col, stride, jobs):
    clip = Clip.load(folder, row)
    view = View(clip)
    with mj.Renderer(view.model, VH, VW) as renderer:
        for k in range(stride, N, jobs):
            image = view.render(renderer, k, wide=k < ENDS[0]+10)
            image.save(tmp/f"{col}-{k}.png", compress_level=1)


def _heading(draw, title):
    _text(draw, 36, 41, title, 34, FG, "bold")
    _text(draw, W-38, 42, "D415   /   ParaFlex   ·   12 g   ·   MuJoCo 시뮬레이션", 21, SUB, "regular", "rm")


def _legend(draw, y):
    for x, color, text in ((38, FG, "시작 위치"), (211, YELLOW, "놓을 위치")):
        draw.rectangle([x, y-7, x+14, y+7], outline=color, width=3)
        _text(draw, x+25, y, text, 19, color)


def _trace(draw, x, clip, k, accent):
    stamp, gap, force, error = clip.measurements(k)
    values = [("상판과의 간격", gap, "mm"), ("두 핀 중 작은 접촉력", force, "N"),
              ("시뮬레이터 수평 오차", error, "mm")]
    for j, (label, value, unit) in enumerate(values):
        left = x+[0, 236, 507][j]
        _text(draw, left, 729, label, 20, SUB)
        _text(draw, left, 768, f"{value:.2f} {unit}", 29, accent if j == 0 or j == 2 and k >= ENDS[-2] else FG, "bold")
    # Real per-clip time on the x axis. Only the video chapters are retimed.
    s = clip.samples
    floor, top = 887, 813
    width = VW-73
    for mm in (0, 40):
        y = floor-round(mm*(floor-top)/40)
        draw.line((x, y, x+width, y), fill=GRID, width=1)
        _text(draw, x+VW, y, f"{mm} mm", 16, SUB, "regular", "rm")
    times = np.unique(np.r_[np.arange(0, len(s), 10), stamp, len(s)-1])
    xx = x+np.rint(times/(len(s)-1)*width).astype(int)
    yy = floor-np.rint(np.maximum(0., s[times, 3])*1000*(floor-top)/40).astype(int)
    points = list(zip(xx.tolist(), yy.tolist()))
    now = int(np.searchsorted(times, stamp))
    draw.line(points, fill="#486681", width=3)
    if now:
        draw.line(points[:now+1], fill=accent, width=4)
    u, v = points[now]
    draw.line((u, top-5, u, floor+4), fill=SUB)
    draw.ellipse((u-6, v-6, u+6, v+6), fill=accent)


def _compose(tmp, k, clips):
    canvas = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(canvas)
    _heading(draw, "지우개 집기와 놓기   /   50 mm 이송")
    chapter = int(np.searchsorted(ENDS, k, side="right"))
    step = (W-72)//len(CHAPTERS)
    for j, (_, title, _) in enumerate(CHAPTERS):
        x = 36+step*j
        color = GREEN if j == chapter else SUB if j > chapter else FG
        draw.line((x, 82, x+step-9, 82), fill=GREEN if j <= chapter else GRID, width=4)
        _text(draw, x+(step-9)//2, 109, title, 20, color, "bold" if j == chapter else "regular", "mm")
    for col, (clip, color) in enumerate(zip(clips, (GREEN, BLUE))):
        x = 36+col*776
        _text(draw, x, 153, clip.label(), 23, color, "bold")
        _text(draw, x+VW, 153, clip.conditions(), 18, FG, "regular", "rm")
        with Image.open(tmp/f"{col}-{k}.png") as image:
            canvas.paste(image, (x, 179))
        stamp, _, force, _ = clip.measurements(k)
        on_table = clip.samples[stamp, 7] > .01
        state = ("상판에 놓임" if on_table else "상판과 분리") if force <= .001 else (
            "두 손가락과 상판에 접촉" if on_table else "두 손가락으로 지지")
        if stamp == 0:
            state = "초기 자세"
        if k >= ENDS[-2] and clip.row.get("observed_move_mm") is not None:
            movement = np.asarray(clip.row["observed_move_mm"])[:2]
            visual_error = np.linalg.norm(movement-1000*clip.plan.transfer[:2])
            state = f"D415로 확인한 목표와의 차이  {visual_error:.2f} mm"
        _text(draw, x, 694, state, 19, color, "bold")
        _text(draw, x+VW, 694, f"{stamp/1000:.2f} / {len(clip.samples)/1000:.2f} s",
              18, SUB, "mono", "rm")
        _trace(draw, x, clip, k, color)
    _legend(draw, 930)
    _text(draw, W-36, 930, "높이 곡선은 각 시험의 시뮬레이션 시간 기준   ·   영상은 동작 단계별로 시간 압축", 18, SUB,
          "regular", "rm")
    return canvas


def _preview(clips, out):
    width, height = 500, 316
    canvas = Image.new("RGB", (W, 994), BG)
    draw = ImageDraw.Draw(canvas)
    _heading(draw, "지우개를 50 mm 옮긴 뒤의 위치 오차")
    for j, text in enumerate(("01    집기 직전", "02    들어서 이동", "03    놓고 후퇴")):
        _text(draw, 36+514*j, 108, text, 22, SUB, "bold")
    # Use the recorded trajectory for each segment.
    indices = (ENDS[2]-1, ENDS[5]+12, N-1)
    for i, clip in enumerate(clips):
        top = 138+413*i
        view = View(clip)
        with mj.Renderer(view.model, height, width) as renderer:
            for j, k in enumerate(indices):
                canvas.paste(view.render(renderer, k), (36+514*j, top))
        color = GREEN if i == 0 else BLUE
        _text(draw, 36, top+349, clip.label(), 25, color, "bold")
        _text(draw, 290, top+349, clip.conditions(), 20, SUB)
        _text(draw, 870, top+349, f"이송 중 간격  {clip.measurements(indices[1])[1]:.1f} mm", 21, FG)
        _text(draw, W-36, top+349, f"최종 수평 오차  {clip.row['final_error_mm']:.2f} mm",
              25, color, "bold", "rm")
    _legend(draw, 962)
    _text(draw, W-36, 962, "간격은 지우개 최하단과 상판 사이에서 측정   ·   수평 오차는 목표 중심 기준", 19,
          SUB, "regular", "rm")
    canvas.save(out/"preview.png")


def _encode(tmp, clips):
    args = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
            "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
            "-threads", "4", "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(tmp/"transfer.mp4")]
    with subprocess.Popen(args, stdin=subprocess.PIPE) as proc:
        for k in range(N):
            proc.stdin.write(_compose(tmp, k, clips).tobytes())
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError("ffmpeg failed")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--folder", type=Path, default=OUT)
    cli.add_argument("--labels", nargs=2, metavar=("FLAT", "UPRIGHT"))
    cli.add_argument("--workers", type=int, default=4, choices=(2, 4, 6, 8))
    cli.add_argument("--preview-only", action="store_true")
    args = cli.parse_args()
    rows = _select(json.loads((args.folder/"results.json").read_text())["trials"], args.labels)
    clips = [Clip.load(args.folder, row) for row in rows]
    print("Rendering", *(r["label"] for r in rows), flush=True)
    with TemporaryDirectory(dir=args.folder) as temp:
        tmp = Path(temp)
        _preview(clips, tmp)
        (tmp/"preview.png").replace(args.folder/"preview.png")
        if not args.preview_only:
            n = args.workers//2
            with ProcessPoolExecutor(args.workers, mp_context=mp.get_context("spawn")) as pool:
                tasks = [pool.submit(_frames, args.folder, row, tmp, col, stride, n)
                         for col, row in enumerate(rows) for stride in range(n)]
                for task in tasks:
                    task.result()
            _encode(tmp, clips)
            (tmp/"transfer.mp4").replace(args.folder/"transfer.mp4")


if __name__ == "__main__":
    main()
