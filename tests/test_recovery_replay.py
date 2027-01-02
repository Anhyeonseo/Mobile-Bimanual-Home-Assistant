"""Offline recovery diagnostics keep the two time axes and truth fields separate."""
from html.parser import HTMLParser
import json
from shutil import which
import subprocess

import pytest

from tools.lib.recovery_replay import write_replay


class Page(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.scripts = []
        self.in_script = False

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        assert not {"src", "href"}.intersection(attrs)
        if "id" in attrs:
            assert attrs["id"] not in self.ids
            self.ids.add(attrs["id"])
        if tag == "script":
            self.in_script = True
            self.scripts.append("")

    def handle_data(self, text):
        if self.in_script:
            self.scripts[-1] += text

    def handle_endtag(self, tag):
        if tag == "script":
            self.in_script = False


@pytest.fixture
def pair():
    def frame(i, phase):
        return dict(ms=i*20, phase=phase, state="RUNNING", alert=i==1,
                    width_mm=20., lift_mm=215., effort=-i, rise_mm=15.,
                    contact=True, supported=False)
    return dict(name="HF XY",baseline=[frame(i,"stop") for i in range(3)],
                recovery=[frame(i,"hold") for i in range(3)])


def test_matching_pairs_roundtrip_and_controls(tmp_path, pair):
    path = tmp_path/"results"/"replay.html"
    data = [pair,dict(pair, name="HF Z")]
    write_replay(path,data)
    page = Page()
    html = path.read_text(encoding="utf-8")
    page.feed(html)
    assert len(page.scripts)==2 and json.loads(page.scripts[0])==data
    assert {"case","seek","alert","motor","score","values","events","stamp"} <= page.ids
    assert "독립 채점 전용" in html and "connect-src 'none'" in html
    if which("node"):
        subprocess.run(["node","--check"],input=page.scripts[1],text=True,check=True)


def test_only_public_fields_and_inert_labels(tmp_path, pair):
    pair["name"] = '</script><script>alert("sample")</script>'
    pair["baseline"][0]["phase"] = "<img src=a>&phase"
    pair["private"] = pair["recovery"][0]["note"] = "omit-this"
    path = tmp_path/"test.html"
    write_replay(path,[pair])
    html = path.read_text(encoding="utf-8")
    assert "omit-this" not in html and "<img" not in html and "innerHTML" not in html
    page = Page()
    page.feed(html)
    assert len(page.scripts)==2
    decoded = json.loads(page.scripts[0])[0]
    assert decoded["name"]==pair["name"]
    assert decoded["baseline"][0]["phase"]==pair["baseline"][0]["phase"]


@pytest.mark.parametrize("key,bad",[
    ("phase",""),("state",None),("ms",True),("ms",0),("ms",21),("ms",-20),
    ("width_mm",float("nan")),("rise_mm",float("inf")),("lift_mm",False),("effort",None),
    ("contact",1),("supported",[]),("alert","no"),
])
def test_bad_frame_does_not_overwrite_previous_result(tmp_path, pair, key, bad):
    path = tmp_path/"test.html"
    path.write_text("prior",encoding="utf-8")
    pair["recovery"][1][key] = bad
    with pytest.raises(ValueError):
        write_replay(path,[pair])
    assert path.read_text(encoding="utf-8")=="prior"


def test_no_empty_or_unmatched_series(tmp_path, pair):
    path = tmp_path/"test.html"
    for data in ([],[dict(pair,recovery=[])],[dict(pair,baseline=pair["baseline"][:-1])]):
        with pytest.raises(ValueError):
            write_replay(path,data)
    assert not path.exists()
