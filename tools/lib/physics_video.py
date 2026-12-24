"""Silent two-camera replay of a recorded MuJoCo trajectory.

Every displayed pose, contact flag and measurement comes from the same trace
sample. Rendering forwards the recorded generalized positions without stepping
the physics a second time.
"""
from __future__ import annotations

from bisect import bisect_left
from functools import lru_cache
import json
import math
from pathlib import Path
import subprocess
import tempfile

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont


WIDTH, HEIGHT, FPS = 1280, 720, 20
VIEW_W, VIEW_H, DETAIL_W = 690, 426, 522
PHASES = ("ready", "close", "lift", "hold", "lower", "open", "retreat")
STAGES = ("준비", "닫기", "들기", "유지", "내리기", "열기", "복귀")
SURFACE, PANEL, BORDER = "#101D2C", "#192C3F", "#344B60"
WHITE, MUTED, MINT, AMBER = "#F0F6FC", "#A4BACF", "#6DE9CC", "#FFC070"
FONTS = Path("/usr/share/fonts")


@lru_cache(maxsize=24)
def _font(size, weight):
    if weight == "mono":
        return ImageFont.truetype("DejaVuSansMono.ttf", size)
    family = "NotoSansCJK-Bold.ttc" if weight == "bold" else "NotoSansCJK-Regular.ttc"
    return ImageFont.truetype(str(FONTS / "opentype/noto" / family), size, index=1)


def _text(draw, x, y, text, size, color=WHITE, weight="regular", anchor="lm"):
    draw.text((x, y), text, fill=color, font=_font(size, weight), anchor=anchor)


def _samples(trace, nq):
    if len(trace) < 2:
        raise ValueError("expected at least two physics samples")
    stamps = []
    for row in trace:
        stamp = row["t_ms"]
        if not math.isfinite(stamp) or (stamps and stamp <= stamps[-1]):
            raise ValueError("expected strictly increasing physics timestamps")
        stamps.append(stamp)
        if (row["phase"] not in PHASES or len(row["contact"]) != 2
                or not all(isinstance(x, bool) for x in row["contact"])
                or len(row["qpos"]) != nq
                or not all(math.isfinite(x) for x in (*row["qpos"], row["width_m"], row["rise_m"]))):
            raise ValueError(f"invalid physics sample at {stamp} ms")

    # Nearest recorded state, including the exact endpoints. Never interpolate
    # a position across a change of contact state.
    frames = []
    for k in range(math.ceil((stamps[-1] - stamps[0]) * FPS / 1000) + 1):
        t = min(stamps[-1], stamps[0] + k * 1000 / FPS)
        i = bisect_left(stamps, t)
        if i and t - stamps[i-1] < stamps[i] - t:
            i -= 1
        frames.append(trace[i])
    return frames


def _layout(frames, peak_m, caption):
    canvas = Image.new("RGB", (WIDTH, HEIGHT), SURFACE)
    draw = ImageDraw.Draw(canvas)
    # Gripper symbol and title.
    draw.line([(28, 30), (28, 54), (36, 54)], MINT, 4)
    draw.line([(61, 30), (61, 54), (53, 54)], MINT, 4)
    draw.line([(31, 34), (58, 34)], MINT, 3)
    draw.rectangle((39, 23, 50, 30), fill=MINT)
    _text(draw, 83, 38, "평행 그리퍼 파지 시험", 30, WHITE, "bold")
    _text(draw, 370, 40, caption, 17, MUTED)
    _text(draw, 1254, 39, f"/ {frames[-1]['t_ms']/1000:.2f} s", 20, MUTED, "mono", "rm")

    for x in (26, 300, 555, 810):
        end = {26:286, 300:541, 555:796, 810:1254}[x]
        draw.rounded_rectangle((x, 524, end, 625), 11, fill=PANEL)
    for x, title in ((45, "패드 접촉"), (320, "그리퍼 개구폭"), (575, "물체 상승량"),
                     (830, "상승량 변화")):
        _text(draw, x, 548, title, 16, MUTED, "bold")
    for x in (522, 777):
        _text(draw, x, 593, "mm", 18, MUTED, "regular", "rm")

    # Shared time coordinate for the full height history and current cursor.
    rise = [f["rise_m"] * 1000 for f in frames]
    minimum, maximum = min(0., min(rise)), max(1., max(rise))
    t0, t1 = frames[0]["t_ms"], frames[-1]["t_ms"]
    points = [(round(831 + 402 * (f["t_ms"] - t0) / (t1 - t0)),
               round(609 - 40 * (z - minimum) / (maximum - minimum)))
              for f, z in zip(frames, rise)]
    draw.line(points, BORDER, 3)
    _text(draw, 1234, 549, f"최대 {peak_m*1000:.1f} mm", 16, MUTED, "regular", "rm")
    return canvas, points


def _compose(renderer, data, layout, points, frames, index):
    frame = frames[index]
    image = layout.copy()
    draw = ImageDraw.Draw(image)
    for camera, x, w, label in (("overview", 26, VIEW_W, "로봇 전체"),
                                 ("detail", 732, DETAIL_W, "왼쪽 그리퍼")):
        renderer.update_scene(data, camera=camera)
        margin = (VIEW_W - w) // 2
        pixels = renderer.render()[:, margin:margin+w]
        image.paste(Image.fromarray(pixels), (x, 82))
        draw.rounded_rectangle((x+13, 95, x+124, 127), 7, fill=SURFACE)
        _text(draw, x+68, 110, label, 16, WHITE, "bold", "mm")

    stage = PHASES.index(frame["phase"])
    _text(draw, 947, 38, STAGES[stage], 24, MINT, "bold", "rm")
    _text(draw, 1144, 39, f"{frame['t_ms']/1000:.2f}", 28, WHITE, "mono", "rm")
    for j, flag in enumerate(frame["contact"]):
        x = 45 + 116 * j
        color = MINT if flag else MUTED
        draw.rounded_rectangle((x, 570, x+106, 610), 8, fill="#1D464C" if flag else SURFACE)
        _text(draw, x+53, 589, "AB"[j] + ("  접촉" if flag else "  분리"), 17, color, "bold", "mm")
    for x, key, color in ((320, "width_m", WHITE), (575, "rise_m", AMBER)):
        mm = round(frame[key] * 1000, 1) or 0.
        _text(draw, x, 590, f"{mm:.1f}", 35, color, "mono")

    if index:
        draw.line(points[:index+1], AMBER, 3)
    x, y = points[index]
    draw.ellipse((x-5, y-5, x+5, y+5), fill=AMBER)
    for k, label in enumerate(STAGES):
        x = 26 + 177 * k
        selected = stage == k
        color = MINT if selected else (WHITE if k < stage else MUTED)
        draw.rounded_rectangle((x, 644, x+166, 693), 9,
                               fill="#1D464C" if selected else SURFACE,
                               outline=MINT if selected else BORDER, width=2 if selected else 1)
        _text(draw, x+18, 669, f"{k+1:02}", 15, color, "mono")
        _text(draw, x+94, 667, label, 19, color, "bold", "mm")
    return image


def render_video(folder: Path) -> None:
    """Publish demo.mp4 and poster.png after the complete render succeeds."""
    folder = Path(folder)
    model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    data = mujoco.MjData(model)
    trace = json.loads((folder / "trace.json").read_text(encoding="utf-8"))
    frames = _samples(trace, model.nq)
    grams = model.body("block").mass[0] * 1000
    friction = model.geom("left_pad_a").friction[0]
    layout, points = _layout(frames, max(row["rise_m"] for row in trace),
                             f"MuJoCo   /   {grams:.0f} g   /   마찰계수 {friction:.1f}")
    poster = max(range(len(frames)), key=lambda i: (
        all(frames[i]["contact"]), frames[i]["phase"] == "hold", frames[i]["rise_m"]))
    def frame_at(renderer, index):
        frame = frames[index]
        data.qpos[:] = frame["qpos"]
        data.time = frame["t_ms"] / 1000
        mujoco.mj_forward(model, data)
        return _compose(renderer, data, layout, points, frames, index)

    _encode(folder, model, "demo.mp4", "poster.png", len(frames), poster, frame_at)


def _encode(folder, model, filename, preview, count, poster, frame_at):
    # One framebuffer for both cameras. Cap shadow-map cost on software EGL.
    model.vis.global_.offwidth, model.vis.global_.offheight = VIEW_W, VIEW_H
    model.vis.quality.shadowsize = min(model.vis.quality.shadowsize, 1024)
    model.vis.quality.offsamples = min(model.vis.quality.offsamples, 2)
    with tempfile.TemporaryDirectory(dir=folder) as tmp:
        movie = Path(tmp) / filename
        still = Path(tmp) / preview
        args = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264",
                "-threads", "4", "-preset", "veryfast", "-crf", "17", "-pix_fmt", "yuv420p",
                "-movflags", "+faststart", str(movie)]
        with mujoco.Renderer(model, VIEW_H, VIEW_W) as renderer:
            with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
                for i in range(count):
                    image = frame_at(renderer, i)
                    if i == poster:
                        image.save(still)
                    encoder.stdin.write(image.tobytes())
                encoder.stdin.close()
                if encoder.wait():
                    raise RuntimeError("ffmpeg could not encode the physics replay")
        movie.replace(folder / movie.name)
        still.replace(folder / still.name)


def render_comparison(folder: Path, *, grams=150, surface="패드") -> None:
    """Same load and command program. Only the pad friction differs."""
    model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    data = mujoco.MjData(model)
    runs = []
    peaks = []
    for mu in (.1, .3):
        trace = json.loads((folder / f"compare_{grams}g_mu{mu}.json").read_text(encoding="utf-8"))
        runs.append((mu, _samples(trace, model.nq)))
        peaks.append(max(f["rise_m"] for f in trace))
    times = [f["t_ms"] for f in runs[0][1]]
    if times != [f["t_ms"] for f in runs[1][1]]:
        raise ValueError("mismatched comparison timestamps")
    blank = Image.new("RGB", (WIDTH, HEIGHT), SURFACE)
    draw = ImageDraw.Draw(blank)
    _text(draw, 28, 39, "마찰에 따른 파지 변화", 30, WHITE, "bold")
    _text(draw, 355, 42, f"MuJoCo    /    물체 {grams} g    /    동일한 제어 명령", 18, MUTED)
    for j, (mu, frames) in enumerate(runs):
        x = 26 + 625*j
        draw.rounded_rectangle((x, 82, x+602, 676), 14, fill=PANEL)
        _text(draw, x+20, 114, f"{surface} 마찰계수   {mu:.1f}", 21, WHITE, "bold")
        _text(draw, x+578, 113, f"최대 상승 {peaks[j]*1000:.1f} mm",
              17, MUTED, "regular", "rm")
        _text(draw, x+20, 614, "높이 변화", 16, MUTED)
        _text(draw, x+314, 615, "mm", 16, MUTED)
    _text(draw, 27, 699, "양쪽 접촉과 물체의 실제 이동을 별도로 판정합니다.", 15, MUTED)

    def frame_at(renderer, i):
        image = blank.copy()
        draw = ImageDraw.Draw(image)
        t = times[i]/1000
        _text(draw, 1252, 39, f"{t:.2f} / {times[-1]/1000:.2f} s", 22, WHITE, "mono", "rm")
        for j, (_, frames) in enumerate(runs):
            x = 26 + 625*j
            frame = frames[i]
            data.qpos[:] = frame["qpos"]
            data.time = t
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera="detail")
            image.paste(Image.fromarray(renderer.render()[:,44:646]), (x,144))
            _text(draw, x+293, 613, f"{frame['rise_m']*1000:.1f}", 37, WHITE, "mono", "rm")
            pads = sum(frame["contact"])
            _text(draw, x+582, 614, ("접촉 없음", "한쪽 접촉", "양쪽 접촉")[pads],
                  21, MINT if pads==2 else MUTED, "bold", "rm")
            pts = [(x+20+round(562*k/(len(frames)-1)),
                    658-round(27*f["rise_m"]/.06)) for k,f in enumerate(frames)]
            draw.line(pts, BORDER, 2)
            if i:
                draw.line(pts[:i+1], AMBER, 3)
            a,b = pts[i]
            draw.ellipse((a-4,b-4,a+4,b+4), fill=AMBER)
        return image
    _encode(folder, model, "friction.mp4", "friction.png", len(times),
            min(range(len(times)), key=lambda k: abs(times[k]-3050)), frame_at)
