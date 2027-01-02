"""Portable comparison chart checks without a browser or hardware dependencies."""
from html.parser import HTMLParser
import re
import shutil
import subprocess

import pytest

from tools.lib.realism_report import write_comparison


def fixture():
    rows,traces = [],[]
    for seed in (7,8):
        for ctrl in ("standard","damped"):
            fault = seed==8 and ctrl=="standard"
            n = 83 if fault else 120
            rows.append(dict(mode="stress",seed=seed,controller=ctrl,
                             state="FAULT" if fault else "STOPPED",
                             reason="TRACKING" if fault else "</script><script>ATTACK</script>",
                             motion_samples=n,stop_confirm_ms=None if fault else 160,
                             observed_delay_ms=[16,26],tcp_initial_error_mm=[4.,8.],
                             top_center_error_mm=None if seed==7 else 2.56,
                             rise_90_ms=400,lift_rms_mm=seed/10,lift_peak_mm=2.))
            traces.append([dict(ms=i*20,lift_mm=200.+min(i*.55,12.),
                                vx_m_s=.019 if 83<=i<103 else 0.) for i in range(1,n+1)])
    return rows,traces


class Tags(HTMLParser):
    def __init__(self,source):
        super().__init__()
        self.tags = []
        self.feed(source)

    def handle_starttag(self,tag,attrs):
        self.tags.append((tag,dict(attrs)))

    def all(self,tag):
        return [a for k,a in self.tags if k==tag]


def test_paired_figures_stop_at_last_observation_without_padding(tmp_path):
    path = tmp_path/"nested/comparison.html"
    rows,traces = fixture()
    # Pairs need not arrive together or in controller order.
    order = (1,2,3,0)
    write_comparison(path,[rows[i] for i in order],[traces[i] for i in order])
    page = path.read_text()
    tags = Tags(page)
    assert len(tags.all("article"))==len(tags.all("option"))==2
    assert "selected" in tags.all("option")[1] and "hidden" in tags.all("article")[0]
    assert len(tags.all("svg"))==4 and len(tags.all("circle"))==2
    lines = tags.all("polyline")
    stopped = [p for p in lines if p.get("data-last-ms")=="1660"]
    assert [len(p["points"].split()) for p in stopped]==[83,14]
    assert all(p["class"]=="standard" for p in stopped)
    assert all(len(p["points"].split()) in (120,51)
               for p in lines if p.get("data-last-ms")=="2400")
    assert "TRACKING · 1660 ms까지 관측" in page and "1 / 2" in page
    assert "0.750 mm" in page and "6.00 mm" in page and "미검출" in page
    assert "ATTACK" not in page
    assert [a["href"] for a in tags.all("a")]==["replay.html","report.json"]
    assert not any("src" in attrs for _,attrs in tags.tags)


@pytest.mark.parametrize("fault",["nan","count","unpaired","duplicate","injection","time","unmatched"])
def test_bad_input_leaves_prior_report_untouched(tmp_path,fault):
    path = tmp_path/"comparison.html"
    path.write_text("previous")
    rows,traces = fixture()
    if fault=="nan":
        traces[0][0]["vx_m_s"] = float("nan")
    elif fault=="count":
        traces[0].pop()
    elif fault=="unpaired":
        rows.pop()
        traces.pop()
    elif fault=="duplicate":
        rows[1]["controller"] = "standard"
    elif fault=="injection":
        rows[0]["seed"] = "<script>unexpected()</script>"
    elif fault=="time":
        traces[1][10]["ms"] += 1
    else:
        rows[1]["tcp_initial_error_mm"][0] += 1.
    with pytest.raises(ValueError):
        write_comparison(path,rows,traces)
    assert path.read_text()=="previous"


@pytest.mark.skipif(not shutil.which("node"),reason="Node not installed")
def test_selection_script_syntax_and_navigation(tmp_path):
    path = tmp_path/"comparison.html"
    write_comparison(path,*fixture())
    js = re.search(r"<script>(.*?)</script>",path.read_text(),re.S)[1]
    subprocess.run(["node","--check","-"],input=js,text=True,check=True)
    setup = """
const assert = require('node:assert/strict');
const controls={pair:{selectedIndex:1},prev:{},next:{}}, articles=[{},{}];
const document={getElementById:id=>controls[id],querySelectorAll:()=>articles};
"""
    check = """
assert(articles[0].hidden && !articles[1].hidden && controls.next.disabled);
controls.prev.onclick();
assert(!articles[0].hidden && articles[1].hidden && controls.prev.disabled);
controls.next.onclick();
assert(articles[0].hidden && !articles[1].hidden);
controls.pair.selectedIndex=0;
controls.pair.onchange();
assert(!articles[0].hidden && articles[1].hidden);
"""
    subprocess.run(["node","-"],input=setup+js+check,text=True,check=True)
