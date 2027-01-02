#!/usr/bin/env python3
"""Synchronized MuJoCo replays. Render only measured coordinates from the trials."""
from __future__ import annotations

from concurrent.futures import ProcessPoolExecutor
import json
import multiprocessing as mp
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

from verify_robustness import ROOT, OUT, _save

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw

from tools.lib.physics_video import _text
from tools.lib.robust_bench import build_station, matrix
from tools.lib.robust_pick import pick_trial, _phase
from tools.lib.step4_pick import pick_trial as original_trial
from tools.lib.bench_vision import StationCamera
from tools.lib.realism import Realism
from tools.lib.whole_body_validation import require

W, H = 1440, 900
CW, CH = 456, 264
BG, PANEL, FG, MUTED = "#101923", "#192736", "#f3f7fc", "#b6c7d7"
ACCENT, AMBER, RED = "#5de1c3", "#ffbf70", "#ff9987"
PHASE = dict(align="자세 정렬", approach="접근", close="파지", lift="들기", transfer="이송",
             lower="내리기", release="놓기", retreat="팔 복귀", stop="정지 확인")


def _reference(scene, revised):
    """Pair the same physical scene, start and actuation, changing the policy only."""
    case = list(matrix())[35]["case"]
    poses = []

    def record(robot, tick, *_):
        if not tick % 5:
            poses.append(robot._lab.plant.data.qpos.copy())

    if revised:
        sensor = StationCamera(Realism.preset("typical", 245))
        try:
            row = pick_trial(scene, case, sensor, on_frame=record)
        finally:
            sensor.close()
    else:
        row = original_trial(scene, case, on_frame=record)
    require(len(poses) == 142 and row["success"] == revised, "unreproduced comparison")
    return row, np.asarray(poses)


def _camera(target, distance, azimuth, elevation):
    camera = mj.MjvCamera()
    camera.lookat[:] = target
    camera.distance, camera.azimuth, camera.elevation = distance, azimuth, elevation
    return camera


def _panel(scene, poses, dest, angle):
    model = mj.MjModel.from_xml_path(str(scene))
    data = mj.MjData(model)
    model.vis.quality.offsamples = 2
    model.vis.quality.shadowsize = 768
    cams = [_camera((.24, .04, .66), .78, -126, -21),
            _camera((.45, .187, .71), .285, angle, -20)]
    require(poses.shape == (142, model.nq) and np.isfinite(poses).all(), "invalid replay coordinates")
    pos = []
    with mj.Renderer(model, CH, CW) as renderer:
        for i, q in enumerate(poses):
            data.qpos[:] = q
            mj.mj_forward(model, data)
            pos.append(data.body("block").xpos.copy())
            panel = Image.new("RGB", (CW, CH * 2 + 5), BG)
            for j, camera in enumerate(cams):
                renderer.update_scene(data, camera=camera)
                panel.paste(Image.fromarray(renderer.render()), (0, j * (CH + 5)))
            panel.save(dest / f"{i}.png", compress_level=1)
    # The judge zeroes height after the one-second alignment, once the free
    # block has settled under gravity. Use that same frame for every readout.
    return (np.asarray(pos) - pos[10]) * 1000


def _compose(chapter, index, panels, stats):
    title, subtitle = [
        ("세 가지 시작 자세", "카메라로 위치를 측정한 뒤 파지 높이와 놓을 높이를 맞춤"),
        ("같은 블록, 같은 시작 위치", "Y축 +10 mm   /   왼쪽과 가운데는 물리 설정이 같고 접근·이송 제어만 다름"),
    ][chapter]
    canvas = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(canvas)
    _text(draw, 24, 32, f"0{chapter+1}   /   {title}", 29, FG, "bold")
    _text(draw, 24, 73, subtitle, 18, MUTED)
    _text(draw, W-186, 35, PHASE[_phase(index*5)], 24, ACCENT, "bold", "rm")
    _text(draw, W-26, 35, f"{index/10:04.1f} s", 27, FG, "mono", "rm")
    _text(draw, W-26, 73, "MuJoCo    /    SO-101 + ParaFlex    /    40 g", 17, MUTED, "regular", "rm")
    for col, (folder, heading, row) in enumerate(panels):
        x = 24 + col * (CW + 12)
        accent = ACCENT if row["success"] else RED
        draw.rectangle((x, 106, x + CW - 1, 773), fill=PANEL)
        _text(draw, x + 14, 133, heading, 21, FG, "bold")
        if chapter == 0:
            dx, dy = row["offset_mm"]
            detail = f"X {dx:+.1f}    Y {dy:+.1f} mm"
        else:
            detail = ("기존 물리 설정", "기존 물리 설정", "새 물리 설정")[col]
        _text(draw, x + CW - 14, 133, detail, 16, MUTED, "regular", "rm")
        with Image.open(folder / f"{index}.png") as img:
            canvas.paste(img, (x, 159))
        points = stats[col]
        rise = points[index, 2]
        travel = np.linalg.norm(points[index, :2])
        _text(draw, x + 15, 716, "상승", 16, MUTED)
        _text(draw, x + 62, 716, f"{rise:5.1f} mm", 20, AMBER, "mono")
        _text(draw, x + 230, 716, "수평 이동", 16, MUTED)
        _text(draw, x + CW - 14, 716, f"{travel:5.1f} mm", 20, FG, "mono", "rm")
        if index >= 128:
            status = "안착 확인" if row["success"] else "블록 전도 · 이송 실패"
        else:
            status = f"처음부터 현재까지 최고 상승   {points[:index+1, 2].max():.1f} mm"
        _text(draw, x+15, 753, status, 16, accent if index >= 128 else MUTED, "bold")
    for k, (name, label) in enumerate(PHASE.items()):
        left = 24 + k*155
        active = name == _phase(index*5)
        draw.rounded_rectangle((left, 796, left+148, 849), 7, fill="#18433f" if active else PANEL)
        _text(draw, left+74, 821, label, 18, ACCENT if active else MUTED, "bold", "mm")
    draw.rectangle((24, 873, W-24, 877), fill=PANEL)
    draw.rectangle((24, 873, 24+int((W-48)*index/141), 877), fill=ACCENT)
    return canvas


def main():
    from so101_arm_bridge.hardware_profile import load_profile
    from tools.lib.sim_runtime import PROFILE
    from tools.lib.upgrade_trials import prepare_upgrade

    data = json.loads((OUT / "transfers.json").read_text())
    rows = data["rows"]
    profile = load_profile(PROFILE)
    require(data["simulation_only"] and not data["hardware_release"] and
            data["profile_crc32"] == profile.crc32, "unmatched replay profile")
    with TemporaryDirectory(dir=OUT) as folder, ProcessPoolExecutor(5, mp_context=mp.get_context("spawn")) as pool:
        tmp = Path(folder)
        prepare_upgrade(profile, tmp)
        original = tmp / "scene.xml"
        updated = build_station(original)
        first = pool.submit(_reference, original, False)
        second = pool.submit(_reference, original, True)
        chapters = [[], []]
        tasks = [[], []]

        def add(chapter, heading, row, scene, poses, angle):
            directory = tmp / f"c{chapter}-{len(chapters[chapter])}"
            directory.mkdir()
            chapters[chapter].append((directory, heading, row))
            tasks[chapter].append(pool.submit(_panel, scene, poses, directory, angle))

        def trace(index):
            return np.load(OUT / "traces" / f"pose-{index}.npz")["qpos"]

        for i, label, angle in [(37, "높은 시작 자세", -141), (42, "낮은 시작 자세", -162),
                                (47, "손목 회전 자세", -191)]:
            add(0, label, rows[i], updated, trace(i), angle)
        baseline, revised = first.result(), second.result()
        add(1, "고정 경로", baseline[0], original, baseline[1], -160)
        add(1, "측정 기반 경로", revised[0], original, revised[1], -160)
        add(1, "측정 경로 + 지연", rows[66], updated, trace(66), -160)
        require(rows[66]["offset_mm"] == baseline[0]["offset_mm"] == [0, 10] and
                rows[66]["start_pose"] == baseline[0]["start_pose"] and rows[66]["success"],
                "mismatched replay fixtures")
        stats = [[future.result() for future in jobs] for jobs in tasks]
        for panels, tracks in zip(chapters, stats):
            for (_, _, row), points in zip(panels, tracks):
                require(np.max(np.abs(points[-1] - row["shift_mm"])) < .03, "report and rendered poses differ")
        args = ["ffmpeg", "-v", "error", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", f"{W}x{H}", "-r", "10", "-i", "-", "-an", "-c:v", "libx264", "-threads", "4",
                "-preset", "fast", "-crf", "17", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                str(tmp / "comparison.mp4")]
        with subprocess.Popen(args, stdin=subprocess.PIPE) as encoder:
            for chapter in (0, 1):
                for i in range(142):
                    frame = _compose(chapter, i, chapters[chapter], stats[chapter])
                    if i == 74:
                        frame.save(tmp / ("starts.png" if not chapter else "comparison.png"))
                    encoder.stdin.write(frame.tobytes())
                for _ in range(10):
                    encoder.stdin.write(frame.tobytes())
            encoder.stdin.close()
            require(encoder.wait() == 0, "video encoding failed")
        for name in ("comparison.mp4", "starts.png", "comparison.png"):
            (tmp / name).replace(OUT / name)
        _save(OUT / "comparison.json", dict(reference=baseline[0], revised=revised[0], delayed_index=66))
        print(OUT / "comparison.mp4", flush=True)


if __name__ == "__main__":
    main()
