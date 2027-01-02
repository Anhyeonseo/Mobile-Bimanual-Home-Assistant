"""Replay ParaFlex and the six-axis arm with an added elbow roll in MuJoCo."""
from __future__ import annotations

import json
import math
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from .physics_video import (
    AMBER, BORDER, DETAIL_W, FPS, HEIGHT, MINT, MUTED, PANEL, PHASES,
    STAGES, SURFACE, VIEW_W, WHITE, WIDTH, _encode, _samples, _text,
)

# Recorded J4, J5 and J6 angles are ordered as elbow roll, wrist pitch, wrist roll.
AXES = ("elbow_roll", "pitch", "roll", "combined")
LABELS = ("팔꿈치 롤", "손목 피치", "손목 롤", "복합 회전")
COLORS = (MINT, "#82BDFF", AMBER, WHITE)


def _wrist_frames(rows, nq):
    stamps = np.asarray([r["t_ms"] for r in rows], dtype=float)
    if (len(rows) < 2 or not np.isfinite(stamps).all() or np.any(np.diff(stamps) <= 0)
            or any(r["phase"] not in AXES or len(r["qpos"]) != nq or len(r["angles_rad"]) != 3
                   or not all(math.isfinite(x) for x in (*r["angles_rad"], *r["qpos"], r["width_m"]))
                   for r in rows)):
        raise ValueError("invalid elbow and wrist replay")
    # Sample recorded positions without blending them with another time's telemetry.
    step = 1000 / FPS
    times = np.minimum(stamps[-1], stamps[0] + np.arange(math.ceil(np.ptp(stamps)/step)+1)*step)
    return [rows[np.argmin(np.abs(stamps-t))] for t in times]


def _graph(frames, values, left, right):
    low, high = min(0., min(values)), max(0., max(values))
    t0, t1 = frames[0]["t_ms"], frames[-1]["t_ms"]
    return [(round(left + (right-left)*(f["t_ms"]-t0)/(t1-t0)),
             round(602 - 46*(v-low)/max(1., high-low))) for f, v in zip(frames, values)]


def _cursor(draw, points, index, color):
    if index:
        draw.line(points[:index+1], color, 3)
    x, y = points[index]
    draw.ellipse((x-4, y-4, x+4, y+4), fill=color)


def _layout(frames, wrist, grams):
    image = Image.new("RGB", (WIDTH, HEIGHT), SURFACE)
    draw = ImageDraw.Draw(image)
    draw.rounded_rectangle((26, 23, 32, 56), 3, fill=MINT)
    title = "팔꿈치·손목 시험" if wrist else "ParaFlex 파지 시험"
    _text(draw, 49, 37, title, 30, WHITE, "bold")
    if wrist:
        _text(draw, 323, 40, "MuJoCo   /   6자유도 팔   ·   팔꿈치 롤과 손목 2축", 17, MUTED)
    else:
        _text(draw, 323, 25, f"MuJoCo   /   TPU 95A 가정   ·   물체 {grams:.0f} g   ·   추정 유효 탄성률 7 MPa",
              16, MUTED)
        _text(draw, 323, 52, "Fin Ray 탄성 모델   ·   실제 출력물의 강성과 마찰은 미측정", 16, MUTED)
    graphs = []
    if wrist:
        for j, title in enumerate(("팔꿈치 롤   ELBOW ROLL", "손목 피치   WRIST PITCH",
                                   "손목 롤   WRIST ROLL", "모의 손끝 간격")):
            x = 26 + 310*j
            draw.rounded_rectangle((x, 521, x+298, 624), 10, fill=PANEL)
            _text(draw, x+17, 545, title, 16, COLORS[j], "bold")
            values = ([math.degrees(f["angles_rad"][j]) for f in frames] if j < 3
                      else [f["width_m"]*1000 for f in frames])
            graphs.append(_graph(frames, values, x+161, x+277))
    else:
        for x, end, title in ((26, 336, "손가락 접촉력"), (348, 556, "모의 손끝 간격"),
                              (568, 776, "모터 기준 간격"), (788, 1254, "물체 상승량")):
            draw.rounded_rectangle((x, 521, end, 624), 10, fill=PANEL)
            _text(draw, x+16, 545, title, 16, MUTED, "bold")
        graphs.append(_graph(frames, [f["rise_m"]*1000 for f in frames], 970, 1232))
    for points in graphs:
        draw.line(points, BORDER, 3)
    return image, graphs


def _readouts(draw, frame, graphs, index, wrist):
    if wrist:
        for j, color in enumerate(COLORS):
            x = 26 + 310*j
            if j < 3:
                value = f"{math.degrees(frame['angles_rad'][j]):+.1f}°"
            else:
                value = f"{frame['width_m']*1000:.1f}"
                _text(draw, x+118, 592, "mm", 16, MUTED, "regular", "mm")
            _text(draw, x+15, 588, value, 30, WHITE, "mono")
            _cursor(draw, graphs[j], index, color)
    else:
        for j, (contact, force) in enumerate(zip(frame["contact"], frame["force_n"], strict=True)):
            x = 41 + j*144
            draw.rounded_rectangle((x, 565, x+135, 608), 7, fill="#1B494D" if contact else SURFACE)
            _text(draw, x+67, 587, f"{'AB'[j]} {force:.2f} N", 19, MINT if contact else MUTED,
                  "mono", "mm")
        _text(draw, 320, 545, ("분리", "한쪽 접촉", "양쪽 접촉")[sum(frame["contact"])],
              16, MINT if any(frame["contact"]) else MUTED, "bold", "rm")
        for x, key, pad, color in ((365, "width_m", 170, WHITE), (585, "rack_m", 170, WHITE),
                                   (805, "rise_m", 141, AMBER)):
            _text(draw, x, 587, f"{round(frame[key]*1000, 1) or 0.:.1f}", 34, color, "mono")
            _text(draw, x+pad, 591, "mm", 18, MUTED, "regular", "rm")
        _cursor(draw, graphs[0], index, AMBER)


def _render(folder, model, wrist):
    path = folder / ("wrist.json" if wrist else "trace.json")
    trace = json.loads(path.read_text(encoding="utf-8"))
    if wrist:
        frames = _wrist_frames(trace, model.nq)
        phases, labels = AXES, LABELS
        movie, poster = "wrist.mp4", "wrist.png"
        key = max(range(len(frames)), key=lambda i: (
            frames[i]["phase"] == "combined", sum(abs(v) for v in frames[i]["angles_rad"])))
    else:
        frames = _samples(trace, model.nq)
        if any(len(r["force_n"]) != 2 or not all(math.isfinite(v) for v in
               (*r["force_n"], r["rack_m"])) for r in trace):
            raise ValueError("invalid ParaFlex force or rack samples")
        phases, labels = PHASES, STAGES
        movie, poster = "demo.mp4", "poster.png"
        key = max(range(len(frames)), key=lambda i: (
            all(frames[i]["contact"]), frames[i]["phase"] == "hold", frames[i]["rise_m"]))
    data = mujoco.MjData(model)
    bg, graphs = _layout(frames, wrist, 1000*model.body("block").mass[0])

    def frame_at(renderer, index):
        f = frames[index]
        data.qpos[:] = f["qpos"]
        data.time = f["t_ms"]/1000
        mujoco.mj_forward(model, data)
        image = bg.copy()
        draw = ImageDraw.Draw(image)
        for camera, x, width, label in (("overview", 26, VIEW_W, "로봇 전체"),
                                        ("detail", 732, DETAIL_W, "팔꿈치·손목" if wrist else "그리퍼")):
            renderer.update_scene(data, camera=("wrist_" if wrist else "") + camera)
            offset = (VIEW_W - width)//2
            image.paste(Image.fromarray(renderer.render()[:, offset:offset+width]), (x, 80))
            draw.rounded_rectangle((x+12, 92, x+114, 123), 7, fill=SURFACE)
            _text(draw, x+63, 107, label, 16, WHITE, "bold", "mm")
        active = phases.index(f["phase"])
        _text(draw, 962, 38, labels[active], 23, MINT, "bold", "rm")
        _text(draw, 1254, 39, f"{data.time:.2f} / {frames[-1]['t_ms']/1000:.2f} s",
              22, WHITE, "mono", "rm")
        _readouts(draw, f, graphs, index, wrist)
        step = 310 if wrist else 177
        for j, label in enumerate(labels):
            x = 26+j*step
            selected = j == active
            color = MINT if selected else WHITE if j < active else MUTED
            draw.rounded_rectangle((x, 643, x+step-12, 693), 9,
                                   fill="#1D464C" if selected else SURFACE,
                                   outline=MINT if selected else BORDER, width=2 if selected else 1)
            _text(draw, x+17, 668, f"{j+1:02}", 15, color, "mono")
            _text(draw, x+step//2+7, 667, label, 19, color, "bold", "mm")
        return image

    _encode(folder, model, movie, poster, len(frames), key, frame_at)


def render_upgrade(folder):
    """Encode both 20 fps videos from the same compliant robot model."""
    folder = Path(folder)
    model = mujoco.MjModel.from_xml_path(str(folder / "scene.xml"))
    _render(folder, model, False)
    _render(folder, model, True)
