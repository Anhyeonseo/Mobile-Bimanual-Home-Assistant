"""Add synchronized, local-only sensor previews to the standard runtime replay."""
from __future__ import annotations

import base64
from io import BytesIO
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image, ImageDraw

from . import runtime_replay


def _png(image):
    output = BytesIO()
    image.save(output, format="PNG")
    return base64.b64encode(output.getvalue()).decode("ascii")


def _stamp(value):
    if type(value) is not int or not 0 <= value < 2**53:
        raise ValueError("expected a nonnegative MCU timestamp")
    return value


def _camera(frame):
    p = frame.payload
    rgb, depth, valid = map(np.asarray, (p["rgb"], p["depth_m"], p["valid"]))
    if (rgb.dtype != np.uint8 or depth.ndim != 2 or rgb.shape != (*depth.shape, 3)
            or valid.dtype != np.bool_ or valid.shape != depth.shape or not depth.size
            or not np.all(np.isfinite(depth[valid]) & (depth[valid] > 0))):
        raise ValueError("invalid aligned RGB-D frame")
    # A fixed scale lets the same colour retain its meaning across the episode.
    scale = [0., .625, 1.25, 1.875, 2.5]
    palette = [(239, 99, 70), (255, 204, 97), (70, 201, 176), (57, 125, 202), (67, 49, 120)]
    colors = np.full(rgb.shape, (15, 25, 38), dtype=np.uint8)
    z = depth[valid]
    colors[valid] = np.column_stack([np.interp(z, scale, c) for c in zip(*palette)])
    return dict(ms=_stamp(frame.captured_ms), rgb=_png(Image.fromarray(rgb)),
                depth=_png(Image.fromarray(colors)))


def _scan(frame):
    p = frame.payload
    ranges, valid = np.asarray(p["ranges_m"]), np.asarray(p["valid"])
    if (ranges.ndim != 1 or valid.dtype != np.bool_ or valid.shape != ranges.shape
            or not np.all(np.isfinite(ranges[valid]) & (ranges[valid] > 0))):
        raise ValueError("invalid lidar ranges")
    r = ranges[valid]
    a = p["angle_min_rad"] + np.flatnonzero(valid) * p["angle_increment_rad"]
    # The simulated lidar faces backwards. Centre on the scanner, rotate
    # directions to base axes, map +X to screen up and +Y to screen left.
    rotation = np.asarray(p["base_from_lidar"])[:2, :2]
    xy = rotation @ np.stack((r * np.cos(a), r * np.sin(a)))
    if not np.isfinite(xy).all() or np.any(r > 3.5):
        raise ValueError("invalid simulated lidar geometry")
    outer = max(1., math.ceil(float(r.max(initial=0)) * 2) / 2)
    image = Image.new("RGB", (640, 480), "#101f32")
    pen = ImageDraw.Draw(image)
    for radius in np.arange(.5, outer + .25, .5):
        d = 216 * radius / outer
        pen.ellipse((320-d, 240-d, 320+d, 240+d), outline="#3c566f", width=2)
    pen.line((320, 12, 320, 468), "#34506a", 2)
    pen.line((92, 240, 548, 240), "#34506a", 2)
    pen.polygon([(320, 218), (308, 252), (320, 246), (332, 252)], fill="#f0f7ff")
    for x, y in xy.T:
        u, v = 320 - y * 216 / outer, 240 - x * 216 / outer
        pen.ellipse((u-5, v-5, u+5, v+5), fill="#58ead2")
    return dict(ms=_stamp(frame.captured_ms), image=_png(image), hits=len(r), outer_m=outer,
                nearest_m=round(float(r.min()), 3) if len(r) else None)


def capture(sensors) -> dict:
    """Copy previews only. No simulator access, sensor mutation or pose labels."""
    return {name: encode(sensors[name]) if name in sensors else None
            for name, encode in (("rgbd", _camera), ("lidar", _scan))}


def _image(text):
    if not isinstance(text, str) or not base64.b64decode(text, validate=True).startswith(
            b"\x89PNG\r\n\x1a\n"):
        raise ValueError("expected a base64 PNG preview")
    return text


def _snapshots(report, frames):
    origin = _stamp(report.get("origin_ms", 0))
    last = {"rgbd": -1, "lidar": -1}
    public = []
    for row, snapshot in zip(report["trace"], frames, strict=True):
        if snapshot is None:
            public.append(None)
            continue
        now = _stamp(origin + row["t_ms"])
        item = {}
        for name in last:
            frame = snapshot[name]
            if frame is None:
                item[name] = None
                continue
            ms = _stamp(frame["ms"])
            if not last[name] <= ms <= now:
                raise ValueError(f"reordered or future {name} frame")
            last[name] = ms
            if name == "rgbd":
                item[name] = dict(ms=ms, rgb=_image(frame["rgb"]), depth=_image(frame["depth"]))
            else:
                hits, outer, nearest = frame["hits"], frame["outer_m"], frame["nearest_m"]
                if (type(hits) is not int or hits < 0 or type(outer) not in (float, int)
                        or not 1 <= outer <= 3.5):
                    raise ValueError("invalid scan summary")
                if hits == 0 and nearest is not None:
                    raise ValueError("empty scan cannot have a nearest point")
                if hits and (type(nearest) not in (float, int) or not 0 < nearest <= outer):
                    raise ValueError("invalid nearest lidar point")
                item[name] = dict(ms=ms, image=_image(frame["image"]), hits=hits,
                                  outer_m=outer, nearest_m=nearest)
        public.append(item)
    return dict(origin_ms=origin, frames=public)


_PANEL = """
<section class="panel table-panel" id="sensors">
  <div class="bar"><h2>가상 센서</h2><span class="small" id="sensor-time"></span></div>
  <div class="table-grid" style="text-align:center">
    <section><h2>컬러 카메라</h2><p class="small mono" id="rgb-time"></p>
      <img id="rgb" hidden style="width:100%;max-width:420px;border-radius:8px" alt="가상 카메라 RGB 영상">
      <p class="small">제어 표본 시점에 수신한 최신 영상</p></section>
    <section><h2>깊이 · 광학축 기준</h2><p class="small mono" id="depth-time"></p>
      <img id="depth" hidden style="width:100%;max-width:420px;border-radius:8px" alt="거리별 색상 깊이 영상">
      <div class="small">0 m <span style="display:inline-block;width:35%;height:9px;border-radius:5px;background:linear-gradient(90deg,#ef6346,#ffcc61,#46c9b0,#397dca,#433178)"></span> 2.5 m 이상 · 검정은 미측정</div></section>
    <section><h2>라이다 · 위쪽이 전방</h2><p class="small mono" id="scan-time"></p>
      <img id="scan" hidden style="width:100%;max-width:420px;border-radius:8px" alt="라이다 중심의 유효 반사점">
      <p class="small" id="scan-info"></p></section>
  </div>
  <div hidden id="sensor-data">__SENSOR_JSON__</div>
</section>"""

_INIT = """
  const sensorData=JSON.parse($('sensor-data').textContent);
  let held=null,shown;
  // Build the timeline once so backwards seeking never retains a future frame.
  const snapshots=sensorData.frames.map(next=>held=next??held);
  function showSensors(i){
    const now=sensorData.origin_ms+frames[i].t_ms;
    const snapshot=snapshots[i],camera=snapshot?.rgbd,scan=snapshot?.lidar;
    const age=frame=>frame?'측정 '+frame.ms+' ms · '+(now-frame.ms)+' ms 경과':'수신 기록 없음';
    $('sensor-time').textContent='가상 MCU 시각 '+now+' ms';
    $('rgb-time').textContent=$('depth-time').textContent=age(camera);
    $('scan-time').textContent=age(scan);
    if(snapshot===shown)return;
    shown=snapshot;
    for(const [id,image] of [['rgb',camera?.rgb],['depth',camera?.depth],['scan',scan?.image]]){
      const target=$(id);
      target.hidden=!image;
      if(image)target.src='data:image/png;base64,'+image;
      else target.removeAttribute('src');
    }
    $('scan-info').textContent=scan?'원 간격 0.5 m · 외곽 '+scan.outer_m.toFixed(1)+' m · '+
        (scan.hits?scan.hits+'점 · 최근접 '+scan.nearest_m.toFixed(3)+' m':'유효 반사점 없음'):'';
  }"""


def write_replay(path, report, frames):
    """Preserve the base writer's validation, filtering and offline protections."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as temp:
        output = Path(temp) / "replay.html"
        runtime_replay.write_replay(output, report)
        data = _snapshots(report, frames)
        if any(data["frames"]):
            # The allowlist above only emits numbers, fixed keys and PNG base64.
            encoded = json.dumps(data, allow_nan=False, separators=(",", ":"))
            panel = _PANEL.replace("__SENSOR_JSON__", encoded)
            html = output.read_text(encoding="utf-8")
            for marker, content in (("<!-- <sensor-panel> -->", panel),
                                    ("// <sensor-init>", _INIT),
                                    ("// <sensor-update>", "showSensors(i);")):
                if html.count(marker) != 1:
                    raise ValueError("incompatible runtime replay template")
                html = html.replace(marker, content)
            output.write_text(html, encoding="utf-8")
        output.replace(path)
