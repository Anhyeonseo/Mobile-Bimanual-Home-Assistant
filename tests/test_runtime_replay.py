"""The offline viewer must preserve measurements without activating trace text."""
import json
from html.parser import HTMLParser

import pytest

from tools.lib.runtime_replay import write_replay


class _Page(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.scripts = 0
        self.in_data = False
        self.data = ""

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if "id" in attrs:
            assert attrs["id"] not in self.ids
            self.ids.add(attrs["id"])
        assert not {"src", "href"}.intersection(attrs)
        if tag == "script":
            self.scripts += 1
            self.in_data = attrs.get("type") == "application/json"

    def handle_endtag(self, tag):
        if tag == "script":
            self.in_data = False

    def handle_data(self, data):
        if self.in_data:
            self.data += data


@pytest.fixture
def report():
    initial = ([0.] * 6 + [.025]) * 2 + [0., 0., 0., .2]
    return {
        "profile_crc32": 0xABCD4321,
        "axis_names": [f"axis_{i}" for i in range(18)],
        "checks": [dict(name="모의 전송", passed=True, detail="두 표본")],
        "trace": [
            dict(t_ms=0, kind="init", command=initial.copy(), measured=initial.copy(),
                 pose=[0, 0, 0], state="READY"),
            dict(t_ms=25, kind="rl", command=[.05, *initial[1:]], measured=[.03, *initial[1:]],
                 pose=[.003, .002, .001], state="ACTIVE"),
        ],
    }


def test_self_contained_and_round_trip(tmp_path, report):
    path = tmp_path / "reports" / "replay.html"
    write_replay(path, report)
    page = _Page()
    page.feed(path.read_text(encoding="utf-8"))
    assert json.loads(page.data) == report
    assert {"play", "seek", "robot", "plot", "checks", "tables", "axis"} <= page.ids
    assert page.scripts == 2


def test_trace_text_cannot_close_data_element(tmp_path, report):
    path = tmp_path / "replay.html"
    report["checks"][0]["detail"] = '</script><script>alert(1)</script>&따옴표"'
    report["trace"][0]["kind"] = "<svg onload=alert(1)>"
    report["trace"][0]["private"] = "do-not-export"
    report["sensitive"] = "do-not-export"
    write_replay(path, report)
    html = path.read_text(encoding="utf-8")
    page = _Page()
    page.feed(html)
    assert "do-not-export" not in html and "<svg onload" not in html
    assert page.scripts == 2
    assert json.loads(page.data)["checks"] == report["checks"]


def test_empty_trace_keeps_failure(tmp_path, report):
    report["trace"] = []
    report["checks"][0].update(passed=False, detail="초기 상태 없음")
    path = tmp_path / "replay.html"
    write_replay(path, report)
    page = _Page()
    page.feed(path.read_text(encoding="utf-8"))
    assert json.loads(page.data) == report


@pytest.mark.parametrize("field,invalid", [
    ("t_ms", -1), ("command", [0.] * 17), ("measured", [float("nan")] * 18),
    ("pose", [0, True, 0]), ("kind", None), ("state", []),
])
def test_invalid_data_cannot_replace_report(tmp_path, report, field, invalid):
    path = tmp_path / "replay.html"
    report["trace"][1][field] = invalid
    with pytest.raises(ValueError, match=field):
        write_replay(path, report)
    assert not path.exists()


def test_duplicate_axis_and_reversed_time_are_ambiguous(tmp_path, report):
    path = tmp_path / "replay.html"
    report["trace"][0]["t_ms"] = 70
    with pytest.raises(ValueError, match="t_ms"):
        write_replay(path, report)
    report["axis_names"][1] = report["axis_names"][0]
    with pytest.raises(ValueError, match="axis_names"):
        write_replay(path, report)
