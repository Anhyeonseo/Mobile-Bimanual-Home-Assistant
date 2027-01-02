"""Offline sensor rendering, sparse playback and backwards seeking."""
import base64
from copy import deepcopy
from io import BytesIO
import json
import math
import re
import shutil
import subprocess

import numpy as np
from PIL import Image
import pytest

from so101_arm_bridge.robot_runtime import SensorFrame
from tools.lib.system_replay import capture, write_replay
from test_runtime_replay import _Page, report


def snapshot(ms=0, value=255):
    rgbd = SensorFrame(ms, dict(rgb=np.full((1, 3, 3), value, dtype=np.uint8),
                               depth_m=np.array([[np.nan, 1.25, 3.]]),
                               valid=np.array([[False, True, True]])))
    lidar = SensorFrame(0, dict(ranges_m=np.array([.5, np.nan, .25]),
                                valid=np.array([True, False, True]),
                                angle_min_rad=0., angle_increment_rad=math.pi/2,
                                base_from_lidar=np.diag([-1., -1., 1., 1.])))
    return capture(dict(rgbd=rgbd, lidar=lidar, private="omit this"))


def image(encoded):
    return np.asarray(Image.open(BytesIO(base64.b64decode(encoded, validate=True))))


def test_rgb_depth_colours_and_rear_facing_scan_are_aligned():
    frame = json.loads(json.dumps(snapshot(), allow_nan=False))
    assert set(frame) == {"rgbd", "lidar"}
    assert np.all(image(frame["rgbd"]["rgb"]) == 255)
    assert image(frame["rgbd"]["depth"]).tolist() == [
        [[15, 25, 38], [70, 201, 176], [67, 49, 120]]]
    scan = frame["lidar"]
    assert scan["hits"] == 2 and scan["nearest_m"] == .25 and scan["outer_m"] == 1.
    points = image(scan["image"])
    for row in (240 + 108, 240 - 54):
        assert points[row, 320].tolist() == [88, 234, 210]
    assert capture({}) == {"rgbd": None, "lidar": None}


def test_base_writer_filters_untrusted_metadata_and_preserves_checks(tmp_path, report):
    path = tmp_path / "test.html"
    report["checks"][0]["detail"] = "<script>alert(1)</script><!-- <sensor-panel> -->"
    report["trace"][0]["private"] = "omit this"
    frame = snapshot()
    frame["rgbd"]["private"] = "</div><script>omit this</script>"
    write_replay(path, report, [frame, None])
    html = path.read_text(encoding="utf-8")
    page = _Page()
    page.feed(html)
    assert page.scripts == 2 and {"rgb", "depth", "scan", "seek"} <= page.ids
    assert "omit this" not in html and "<script>alert" not in html
    assert "img-src data:;" in html and "connect-src 'none'" in html
    assert json.loads(page.data)["checks"] == report["checks"]
    write_replay(path, report, [None, None])
    assert 'id="sensors"' not in path.read_text(encoding="utf-8")


@pytest.mark.parametrize("case", ["short", "long", "future", "reordered", "url", "scan", "trace"])
def test_bad_input_cannot_replace_previous_replay(tmp_path, report, case):
    path = tmp_path / "replay.html"
    path.write_text("previous")
    report["origin_ms"] = 30
    frames = [snapshot(25), snapshot(50)]
    if case == "short":
        frames.pop()
    elif case == "long":
        frames.append(None)
    elif case == "future":
        frames[0]["lidar"]["ms"] = 31
    elif case == "reordered":
        frames[1]["rgbd"]["ms"] = 0
    elif case == "url":
        frames[0]["rgbd"]["rgb"] = 'https://example.invalid/"></div><script>alert(1)</script>'
    elif case == "scan":
        frames[0]["lidar"]["nearest_m"] = float("nan")
    else:
        report["trace"][1]["pose"][0] = float("nan")
    with pytest.raises(ValueError):
        write_replay(path, report, frames)
    assert path.read_text() == "previous"


@pytest.mark.skipif(not shutil.which("node"), reason="Node not installed")
def test_generated_viewer_scrubs_backwards_without_showing_future_images(tmp_path, report):
    path = tmp_path / "replay.html"
    report["origin_ms"] = 30
    report["trace"] = [dict(deepcopy(report["trace"][0]), t_ms=t) for t in (0, 20, 40, 100, 120)]
    write_replay(path, report, [None, snapshot(40), None, snapshot(130, 0), None])
    html = path.read_text(encoding="utf-8")
    script = re.search(r"<script>(.*?)</script>", html, re.S)[1]
    subprocess.run(["node", "--check", "-"], input=script, text=True, check=True)
    # Run the same viewer code and seek handler with a minimal canvas/DOM stand-in.
    setup = """
    const assert=require('node:assert/strict'), nodes=new Map(),devicePixelRatio=1;
    const context=new Proxy({},{get:(o,key)=>o[key]??(()=>{})});
    function element(){return {clientWidth:640,clientHeight:340,append(){},
      classList:{toggle(){}},getContext:()=>context,removeAttribute(k){delete this[k]}}}
    const window={addEventListener(){}},cancelAnimationFrame=()=>{};
    const document={createElement:element,getElementById(id){
      if(!nodes.has(id))nodes.set(id,element());return nodes.get(id);
    }};
    """
    for key in ("data", "sensor-data"):
        text = re.search(f'id="{key}">([^<]*)<', html)[1]
        setup += f"document.getElementById('{key}').textContent={json.dumps(text)};\n"
    checks = """
    const seek=value=>$('seek').oninput({target:{value}});
    assert($('rgb').hidden);
    seek(4);const late=$('rgb').src;
    assert(late.startsWith('data:image/png;base64,'));
    assert($('rgb-time').textContent.includes('130 ms · 20 ms'));
    assert($('scan-time').textContent.includes('0 ms · 150 ms'));
    seek(2);assert.notEqual($('rgb').src,late);
    assert($('depth-time').textContent.includes('40 ms · 30 ms'));
    seek(0);assert($('rgb').hidden&&$('depth').hidden&&$('scan').hidden);
    assert.equal($('rgb').src,undefined);
    seek(3);assert.equal($('rgb').src,late);
    """
    subprocess.run(["node", "-"], input=setup + script + checks, text=True, check=True)
