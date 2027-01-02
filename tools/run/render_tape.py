#!/usr/bin/env python3
"""Replay the evaluated arm states and recorded task geometry without reading hardware."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import math
import multiprocessing as mp
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "output/tape"
sys.path[:0] = [str(ROOT / p) for p in (".", "build/physics_deps", "build/sil_deps",
                                       "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("LP_NUM_THREADS", "1")

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from so101_arm_bridge.hardware_profile import load_profile
from tools.lib.finray import Upgrade
from tools.lib.fingertip_calibration import JOINTS, load_fingertips
from tools.lib.physics_scene import PROFILE, build_scene, vec
from tools.lib.physics_video import _text
from tools.lib.tape_archive import load_paths
from tools.lib.tape_replay import ANGLE_DEG, POSITION_MM

W, H, FPS = 1440, 900, 15
CW, CH = 688, 492
BG, PANEL, BORDER = "#0c1622", "#172838", "#355064"
FG, SUB, MINT, AMBER, RED, BLUE = "#f3f7fc", "#afc3d5", "#55e4c8", "#ffbb5f", "#ff8676", "#85c4ff"
DARK = "#182a39"


@lru_cache(maxsize=1)
def _tape_offsets():
    return {row["name"]: row["hover_above_target_m"] for row in load_paths() if row["task"] == "tape"}


def _title(name):
    n = name.rsplit("-", 1)[-1]
    if "grasp" in name:
        kind = "준비 자세에서 재계획" if "replan" in name else "기존 경로"
        return f"물체 파지 {n}  ·  {kind}"
    if "replan" in name:
        return f"테이프 {n}  ·  준비 자세에서 재계획"
    delta = 1000*_tape_offsets()[name]
    kind = "접촉 목표" if abs(delta)<.1 else f"{delta:g} mm 상공" if delta>0 else f"표면 기준 {delta:g} mm"
    return f"테이프 {n}  ·  {kind}"


def _task_start(trace):
    return int(np.searchsorted(trace["time_s"], float(trace.get("task_start_s", 0.))))


def _task_label(trace):
    if trace.get("swapped", False):
        return "개폐축 유지 · 양 핀 교환"
    if "probe_offset_m" in trace:
        return "핀 최저점 기준"
    return ""


def _scene(directory, trace, floor):
    """Use the same pinned fingertip assembly and the task's recorded AABB."""
    directory.mkdir(parents=True, exist_ok=True)
    root = build_scene(directory, load_profile(PROFILE), upgrade=Upgrade())
    world = root.find("worldbody")
    for geom in list(world.findall("geom")):
        if geom.get("name", "").startswith(("bench", "leg_")):
            world.remove(geom)
    world.remove(world.find("body[@name='block']"))

    def box(name, center, size, color, yaw=0.):
        ET.SubElement(world, "geom", name=name, type="box", pos=vec(center+floor),
                      size=vec(size/2), euler=vec([0., 0., yaw]), rgba=color,
                      contype="0", conaffinity="0")

    low, high = trace["cabinet_bounds_m"]
    size = high-low
    center = (high+low)/2
    # Split the recorded solid at the wood top for display only. The top face
    # and lateral extents are unchanged, as is the numerical collision test.
    top = min(.017, size[2]/2)
    box("cabinet", center-[0, 0, top/2], size-[0, 0, top], ".38 .435 .50 1")
    box("wood", np.r_[center[:2], high[2]-top/2], np.r_[size[:2], top], ".72 .565 .405 1")
    if "object_center_m" in trace:
        box("reference_object", trace["object_center_m"], trace["object_size_m"],
            ".90 .93 .99 1", float(trace["object_yaw_rad"]))
    if "tape_xyz_m" in trace:
        # A visual mark, not an extra obstacle.
        box("mark", np.r_[trace["tape_xyz_m"][:2], high[2]+.0001],
            np.array([.018, .018, .0002]), ".075 .095 .12 1")
    root.find("visual/quality").set("shadowsize", "1024")
    root.find("visual/headlight").attrib.update(ambient=".36 .36 .36", diffuse=".41 .41 .41",
                                                  specular=".10 .10 .10")
    root.find("visual/global").set("offwidth", str(CW))
    root.find("visual/global").set("offheight", str(CH))
    ET.ElementTree(root).write(directory/"scene.xml")
    return mj.MjModel.from_xml_path(str(directory/"scene.xml"))


def _camera(center, distance, azimuth, elevation):
    camera = mj.MjvCamera()
    camera.lookat[:] = center
    camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
    return camera


def _projector(renderer, model):
    # Mean eye position cancels the stereo offset used by MuJoCo.
    cams = renderer.scene.camera
    center = np.mean([c.pos for c in cams], axis=0)
    up = cams[0].up.copy()
    forward = cams[0].forward.copy()
    right = np.cross(forward, up)
    focal = CH/2 / math.tan(math.radians(model.vis.global_.fovy)/2)

    def project(xyz):
        delta = np.asarray(xyz)-center
        uv = np.stack((delta @ right, -delta @ up), axis=-1)
        return np.rint([CW/2, CH/2] + uv * np.expand_dims(focal / (delta @ forward), -1)).astype(int)

    return project


def _circle(draw, xy, r, color, outline=DARK):
    x, y = xy
    draw.ellipse((x-r, y-r, x+r, y+r), fill=color, outline=outline, width=2)


def _arrow(draw, start, end, color, width=3):
    tip = np.array(end)
    axis = tip-start
    d = np.linalg.norm(axis)
    if d < 12:
        _circle(draw, start, 8, color)
        return
    axis = axis / d
    across = np.array([-axis[1], axis[0]])
    for line, w in ((DARK, width*2+5), (color, width*2)):
        draw.line([tuple(start), tuple(end)], fill=line, width=w)
    wing = tip - axis * 23
    draw.polygon([tuple(tip+axis*2), tuple(wing+across*12), tuple(wing-across*12)], fill=color)


def _path(draw, pts, color, dashed=False):
    points = [tuple(p) for p in pts]
    if len(points) < 2:
        return
    if dashed:
        length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
        if length[-1] < 3:
            return
        for d in np.arange(0., length[-1], 30.):
            ends = np.array([np.interp([d, d+17.], length, dim) for dim in pts.T]).T
            draw.line([tuple(x) for x in ends], fill=DARK, width=11)
            draw.line([tuple(x) for x in ends], fill=color, width=7)
    else:
        draw.line(points, fill=DARK, width=10, joint="curve")
        draw.line(points, fill=color, width=5, joint="curve")


def _view(renderer, model, data, camera, trace, i, floor, detail=False):
    renderer.update_scene(data, camera=camera)
    panel = Image.fromarray(renderer.render())
    layer = Image.new("RGBA", (2*CW, 2*CH))
    draw = ImageDraw.Draw(layer)
    project = _projector(renderer, model)
    def uv(point):
        return 2*project(point)
    goal = trace["goal_path_m"]+floor
    actual = trace["replay_path_m"]+floor
    if not detail:
        first = _task_start(trace)
        _path(draw, uv(goal[first:]), AMBER, dashed=True)
        _path(draw, uv(actual[:i+1]), MINT)
        _circle(draw, uv(goal[-1]), 14, AMBER)
        if i >= first:
            _circle(draw, uv(goal[i]), 13, AMBER)
        _circle(draw, uv(actual[i]), 9, MINT)
    else:
        # Tool +X is forward, ±Y is the signed direction of the rails.
        for p, key, col, length in ((goal[i], "target_rotation", AMBER, .049),
                                    (actual[i], "actual_rotation", MINT, .036)):
            if i < _task_start(trace) and key == "target_rotation":
                continue
            axes = trace[key][i, 0]
            origin = uv(p)
            a, b = uv(p + np.array([-1., 1.])[:, None]*axes[:, 1]*.022)
            draw.line([tuple(a), tuple(b)], fill=DARK, width=9)
            draw.line([tuple(a), tuple(b)], fill=col, width=4)
            _circle(draw, b, 6, col)
            _arrow(draw, uv(p-length*axes[:, 0]), origin, col)
            _circle(draw, origin, 8, col)
    layer = layer.resize((CW, CH), Image.Resampling.LANCZOS)
    panel.paste(layer, (0, 0), layer)
    if trace["collision"][i] and "witness_xyz_m" in trace:
        draw = ImageDraw.Draw(panel)
        x, y = project(trace["witness_xyz_m"][i]+floor)
        if 0 <= x < CW and 0 <= y < CH:
            for w, col in ((6, DARK), (4, RED)):
                draw.ellipse((x-14, y-14, x+14, y+14), outline=col, width=w)
                for dx, dy in [(1,0),(-1,0),(0,1),(0,-1)]:
                    draw.line((x+dx*15, y+dy*15, x+dx*21, y+dy*21), fill=col, width=w)
    return panel


def _pose(model, data, trace, i, floor):
    data.joint("lift").qpos[0] = trace["lift_m"][i]
    for j, side in enumerate(("left", "right")):
        for key, angle in zip(JOINTS, trace["q_rad"][i, j], strict=True):
            data.joint(f"{side}_{key}").qpos[0] = angle
        for suffix in "ab":
            data.joint(f"{side}_jaw_{suffix}").qpos[0] = trace["rack_width_m"][i, j]/2
    mj.mj_forward(model, data)
    for j, side in enumerate(("left", "right")):
        mid = np.mean([data.site(f"{side}_tip_{suffix}").xpos for suffix in "ab"], axis=0)
        if not np.allclose(mid, trace["actual_xyz_m"][i, j]+floor, atol=1e-7, rtol=0):
            raise ValueError(f"midpoint mismatch in {side} sample {i}")
        if not np.allclose(data.site(side+"_tcp").xmat.reshape(3, 3),
                           trace["actual_rotation"][i, j], atol=1e-7, rtol=0):
            raise ValueError(f"tool rotation mismatch in {side} sample {i}")


def _camera_pair(trace, i, floor):
    points = trace["actual_xyz_m"][:, 0]
    center = np.array([.20, .06, .5*(points[:, 2].mean()+trace["lift_m"].mean()+.42)])
    target = points[i] - .036*trace["actual_rotation"][i, 0, :, 0]
    return (_camera(center+floor, .84, -104, -25),
            _camera(target+floor, .294, -139, -16))


def _metrics(trace):
    return (("왼쪽 손끝 위치 오차", trace["left_task_error_mm"], "mm", MINT),
            ("왼손 방향 오차", trace["orientation_error_deg"][:, 0], "°", AMBER),
            ("최소 여유 거리", trace["clearance_mm"], "mm", BLUE))


def _outlier(value, unit):
    return value < 0 or value > (ANGLE_DEG if unit == "°" else POSITION_MM)


def _times(trace):
    t = trace["time_s"]
    return (t-t[0]) / (t[-1]-t[0])


def _value(x, unit):
    return f"{x:.2f}" + (" " if unit == "mm" else "") + unit


def _chart(draw, metric, left, times, i, first):
    name, vals, unit, color = metric
    minimum = name == "최소 여유 거리"
    top, width = 652, 452
    if minimum:
        first = 0
    value = vals[i]
    peak = vals.min() if minimum else vals[first:].max()
    draw.rounded_rectangle((left, top, left+width, top+133), 10, fill=PANEL)
    _text(draw, left+17, top+25, name, 19, FG, "bold")
    def shade(x):
        return RED if (x < 0 if minimum else _outlier(x, unit)) else color
    if i >= first:
        _text(draw, left+width-17, top+25, _value(value, unit), 23, shade(value), "bold", "rm")
    else:
        _text(draw, left+width-17, top+25, "미판정", 20, SUB, "bold", "rm")
    high, low = max(.01, vals[first:].max()), min(0, vals[first:].min())
    def y(v):
        return np.rint(top+101 - (v-low)/(high-low)*51).astype(int)
    xs = np.rint(left+17+(width-34)*times).astype(int)
    points = list(zip(xs.tolist(), y(vals).tolist()))
    draw.line((left+16, int(y(0.)), left+width-16, int(y(0.))), fill=BORDER, width=1)
    draw.line(points[first:], fill="#567089", width=2)
    if i > first:
        draw.line(points[first:i+1], fill=color, width=3)
    px, py = points[i]
    draw.line((px, top+45, px, top+102), fill=FG, width=1)
    if i >= first:
        _circle(draw, (px, py), 5, shade(value))
    _text(draw, left+17, top+116, "작업 구간" if first else "전체 구간", 14, SUB)
    label = "최소" if minimum else "최대"
    _text(draw, left+width-16, top+116, label+"  "+_value(peak, unit), 15, shade(peak),
          "regular", "rm")


def _compose(trace, name, i, views, chapter, chapters):
    times = _times(trace)
    canvas = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(canvas)
    collision = bool(trace["collision"][i])
    sec, total = trace["time_s"][[i, -1]]
    _text(draw, 25, 27, f"ALOHA MINI     /     6축 팔 + ParaFlex     /     경로 검증  {chapter:02d}  ·  {chapters:02d}",
          16, SUB, "bold")
    _text(draw, 24, 68, _title(name), 31, FG, "bold")
    first = _task_start(trace)
    if "replan" in name:
        _text(draw, 558, 28, _task_label(trace), 16, AMBER, "bold")
    if i < first:
        stage = "자유 접근  ·  오차 미판정"
    elif "close_start_s" in trace:
        stage = ("파지 위치 접근" if sec < trace["close_start_s"] else
                 "그리퍼 닫기" if sec <= trace["close_at_s"] else "닫기 이후  ·  물체 이동 미검증")
    else:
        stage = "목표 지점 접근"
    _text(draw, 558, 68, stage, 20, FG, "bold")
    if "grasp" in name:
        _text(draw, W-24, 28, "무부하 모델    /    물체는 초기 위치에 표시    /    MuJoCo", 16, SUB, "regular", "rm")
    else:
        _text(draw, W-24, 28, "무부하 모델    /    MuJoCo", 16, SUB, "regular", "rm")
    _text(draw, W-24, 68, f"{sec:.1f} / {total:.1f} s", 24, FG, "mono", "rm")
    # Legend and view labels sit outside the image; all displayed coordinates
    # belong to this frame's checked sample, not an interpolated drawing.
    _text(draw, 24, 114, "왼팔 이동 경로", 20, FG, "bold")
    for x, col, label in ((442, AMBER, "목표"), (560, MINT, "새 손끝")):
        draw.line((x, 115, x+31, 115), fill=col, width=3)
        if col == AMBER:
            draw.line((x+11, 115, x+18, 115), fill=BG, width=3)
        _text(draw, x+42, 113, label, 17, col, "bold")
    _text(draw, 728, 114, "손목 방향", 20, FG, "bold")
    _text(draw, W-24, 114, "화살표  접근축     /     직선  개폐축", 17, SUB, "regular", "rm")
    for col, view in enumerate(views):
        x = 24 + col*(CW+16)
        canvas.paste(view, (x, 139))
    for j, metric in enumerate(_metrics(trace)):
        _chart(draw, metric, 24 + j*470, times, i, first)
    progress = (24+np.rint((W-48)*times)).astype(int)
    draw.rounded_rectangle((24, 809, W-24, 817), 4, fill=BORDER)
    draw.rounded_rectangle((24, 809, int(progress[i])+1, 817), 4, fill=MINT)
    if first:
        draw.line((progress[first], 801, progress[first], 825), fill=AMBER, width=3)
    for k in np.flatnonzero(trace["collision"]):
        draw.rectangle((progress[k]-1, 809, progress[min(k+1,len(times)-1)]+1, 817), fill=RED)
    _circle(draw, (int(progress[i]), 813), 7, FG)
    _text(draw, 24, 855, f"리프트   {trace['lift_m'][i]*1000:.1f} mm", 18, FG, "bold")
    _text(draw, 246, 855, f"왼쪽 랙 폭   {trace['rack_width_m'][i,0]*1000:.1f} mm", 18, FG, "bold")
    _text(draw, 508, 855, "시간 압축 재생", 17, SUB)
    _text(draw, 691, 855, f"경로 기준   {POSITION_MM:g} mm  ·  {ANGLE_DEG:g}°", 17, SUB)
    _text(draw, W-257, 855, "빨간 구간   충돌 검출", 16, SUB, "regular", "rm")
    col = RED if collision else MINT
    draw.rounded_rectangle((W-230, 833, W-24, 878), 7, fill=PANEL, outline=col, width=1)
    _text(draw, W-127, 854, "현재 충돌 검출" if collision else "현재 충돌 미검출", 19, col, "bold", "mm")
    return canvas


def _read(path):
    with np.load(path, allow_pickle=False) as file:
        trace = {k: file[k] for k in file.files}
    t = trace["time_s"]
    if len(t) < 2 or not np.all(np.diff(t) > 0):
        raise ValueError(f"missing or invalid timestamps in {path}")
    shapes = {"q_rad": (2, 6), "rack_width_m": (2,), "lift_m": (), "collision": (), "clearance_mm": (),
              "position_error_mm": (2,), "orientation_error_deg": (2,), "target_xyz_m": (2, 3),
              "actual_xyz_m": (2, 3), "actual_rotation": (2, 3, 3), "target_rotation": (2, 3, 3)}
    for k, shape in shapes.items():
        if trace[k].shape != (len(t), *shape) or not np.isfinite(trace[k]).all():
            raise ValueError(f"invalid {k} in {path}")
    if _task_start(trace) >= len(t):
        raise ValueError(f"no task samples in {path}")
    # The alternative tape path scores a physical surface vertex. Keep the
    # neutral midpoint in the source data for the independent FK cross-check.
    offset = trace.get("probe_offset_m", np.zeros(3))
    for src, dst in (("target", "goal_path_m"), ("actual", "replay_path_m")):
        trace[dst] = trace[src+"_xyz_m"][:, 0] + trace[src+"_rotation"][:, 0] @ offset
    trace["left_task_error_mm"] = np.linalg.norm(trace["replay_path_m"]-trace["goal_path_m"], axis=1)*1000
    return trace


def _indices(trace, frame_count):
    progress = _times(trace)
    # Uniform replay speed with the nearest recorded state. Preserve each
    # chapter's worst clearance, including isolated single-sample collisions.
    idx = [int(np.argmin(np.abs(progress-x))) for x in np.linspace(0., 1., frame_count)]
    key = list(np.flatnonzero(np.diff(trace["collision"].astype(int)) == 1)+1)
    key.append(_preview_index(trace))
    for i in key:
        j = int(round(progress[i]*(frame_count-1)))
        if frame_count > 2 and 0 < i < len(progress)-1:
            idx[min(max(j, 1), frame_count-2)] = int(i)
    return sorted(idx)


def _preview_index(trace):
    if np.any(trace["collision"]):
        return int(np.argmin(trace["clearance_mm"]))
    if "close_start_s" in trace:
        return int(np.argmin(abs(trace["time_s"]-trace["close_start_s"])))
    if "object_center_m" in trace:
        return int(np.argmin(trace["actual_xyz_m"][:, 0, 2]))
    return len(trace["time_s"])-1


def _render(name, trace_dir, directory, chapter, chapters, frame_count):
    cal = load_fingertips()
    floor = np.array([0., 0., -cal.profile["ground_z_m"]])
    trace = _read(trace_dir / f"{name}.npz")
    model = _scene(directory, trace, floor)
    data = mj.MjData(model)
    frames = _indices(trace, frame_count)
    with mj.Renderer(model, CH, CW) as renderer:
        for k, i in enumerate(frames):
            _pose(model, data, trace, i, floor)
            views = [_view(renderer, model, data, c, trace, i, floor, j == 1)
                     for j, c in enumerate(_camera_pair(trace, i, floor))]
            frame = _compose(trace, name, i, views, chapter, chapters)
            frame.save(directory / f"{k:04d}.png", compress_level=1)
    preview = int(np.argmin(np.abs(np.asarray(frames)-_preview_index(trace))))
    return preview, frames[preview]


def _poster(clips, out):
    width = 1440
    sheet = Image.new("RGB", (width, 93+len(clips)*345+28), BG)
    draw = ImageDraw.Draw(sheet)
    _text(draw, 25, 35, "손끝 경로와 손목 방향", 30, FG, "bold")
    _text(draw, 24, 74, f"MuJoCo    /    양팔 6축 · ParaFlex    /    무부하 · 고정 물체    /    경로 기준  {POSITION_MM:g} mm · {ANGLE_DEG:g}°", 17, SUB)
    for x, col, name in ((1020, AMBER, "목표 경로 · 축"), (1214, MINT, "새 손끝 · 축")):
        _circle(draw, (x, 58), 8, col)
        _text(draw, x+19, 57, name, 19, col, "bold")
    for row, (name, directory, preview, i, trace) in enumerate(clips):
        y = 98 + 345*row
        draw.rounded_rectangle((24, y, width-24, y+329), 8, fill=PANEL)
        with Image.open(directory / f"{preview:04d}.png") as src:
            for j in range(2):
                x = 24 + j*(CW+16)
                view = src.crop((x,139,x+CW,139+CH)).resize((460,329), Image.Resampling.LANCZOS)
                sheet.paste(view, (24+j*466, y))
        _text(draw, 980, y+38, _title(name), 24, FG, "bold")
        label = "마지막 지점"
        if np.any(trace["collision"]):
            label = "최소 여유 지점"
        elif "object_center_m" in trace:
            label = "닫기 시작" if "close_start_s" in trace else "손끝 최저점"
        _text(draw, 980, y+78, f"{trace['time_s'][i]:.1f} s  /  "+label, 17, SUB)
        if "replan" in name:
            _text(draw, 1394, y+78, _task_label(trace), 16, AMBER, "bold", "rm")
        first = _task_start(trace)
        for k, (label, vals, unit, color) in enumerate(_metrics(trace)):
            low = k == 2
            val = vals.min() if low else vals[first:].max()
            label = label if low else label+("  ·  작업 최대" if first else "  ·  최대")
            _text(draw, 980, y+128+42*k, label, 18, SUB)
            warn = val < 0 if low else _outlier(val, unit)
            _text(draw, 1394, y+128+42*k, _value(val, unit), 22, RED if warn else color, "bold", "rm")
        bad = np.any(trace["collision"])
        _text(draw, 980, y+281, "충돌 검사  ·  전 구간", 18, SUB)
        _text(draw, 1394, y+280, "충돌 검출" if bad else "충돌 미검출", 22, RED if bad else MINT, "bold", "rm")
    sheet.save(out)


def _encode(clips, tmp, frames, output):
    _poster(clips, tmp/"comparison.png")
    cmd = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264", "-threads", "4",
           "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
           str(tmp / "comparison.mp4")]
    with subprocess.Popen(cmd, stdin=subprocess.PIPE) as encoder:
        for _, folder, *_ in clips:
            for i in range(frames):
                with Image.open(folder/f"{i:04d}.png") as image:
                    frame = image.tobytes()
                    encoder.stdin.write(frame)
            for _ in range(FPS):
                encoder.stdin.write(frame)
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("ffmpeg failed")
    for filename in ("comparison.mp4", "comparison.png"):
        (tmp/filename).replace(output/filename)
        print(output/filename)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("cases", nargs="+")
    parser.add_argument("--traces", type=Path, default=OUT)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--frames", type=int, default=120, help="frames per chapter at 15 FPS")
    parser.add_argument("--workers", type=int, default=5)
    args = parser.parse_args()
    if args.frames < 2 or args.workers < 1:
        parser.error("at least two frames and one worker required")
    args.output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output) as workspace:
        tmp = Path(workspace)
        clips = []
        with ProcessPoolExecutor(min(args.workers, len(args.cases)), mp_context=mp.get_context("spawn")) as pool:
            jobs = []
            for n, name in enumerate(args.cases):
                folder = tmp / str(n)
                jobs.append((name, folder, pool.submit(_render, name, args.traces, folder,
                                                      n+1, len(args.cases), args.frames)))
            for name, folder, job in jobs:
                clips.append((name, folder, *job.result(), _read(args.traces/f"{name}.npz")))
                print(f"Rendered {name}", flush=True)
        _encode(clips, tmp, args.frames, args.output)


if __name__ == "__main__":
    main()
