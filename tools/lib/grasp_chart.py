"""Three matched-scale, offline grasp traces. No model or hardware imports."""
from __future__ import annotations

from functools import lru_cache
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


START, END = 1950, 4700
W, H, SS = 1360, 1052, 2
INK, GRAY, GRID = "#182F45", "#536B7D", "#DCE5EB"
EVENTS = (
    ("onset_ms", "5 mm 하강", "#50677D", (4, 4)),
    ("alert_ms", "경보", "#7D38C1", ()),
    ("loss_ms", "파지 상실", "#C42C50", (10, 4)),
)
SIGNALS = (
    ("position", "그리퍼 엔코더", "위치 측정값 · tick", "#1858AE"),
    ("current", "그리퍼 전류", "모사값 · count", "#007965"),
    ("arm", "팔 3축 전류 변화", "합성값 · count", "#106985"),
    ("dz_mm", "물체의 하강량", "상대 변위 · mm", "#B45A06"),
)


@lru_cache(maxsize=16)
def _font(size, bold):
    weight = "Bold" if bold else "Regular"
    path = Path("/usr/share/fonts/opentype/noto") / f"NotoSansCJK-{weight}.ttc"
    return ImageFont.truetype(str(path), size*SS, index=1)


def _scale(values, field):
    """A common, rounded range for the three plots of one quantity."""
    lo, hi = min(values), max(values)
    if field != "position":
        lo, hi = min(0., lo), max(0., hi)
    span = hi - lo
    scale = 10 ** math.floor(math.log10(span/3)) if span else 1.
    step = next(s*scale for s in (1, 2, 2.5, 5, 10) if s*scale >= span/3)
    if field in ("current", "position"):
        step = max(1, math.ceil(step))
    first, last = math.floor(lo/step), math.ceil(hi/step)
    if first == last:
        first, last = first-1, last+1
    ticks = [n*step for n in range(first, last+1)]
    return ticks, ticks[0]-.12*step, ticks[-1]+.12*step


def render_chart(path, examples):
    """Write a Korean PNG from three cases, including externally labelled events.

    Rows are in chronological order. Event times use the same absolute
    simulation clock as the rows. The table retains events outside the plot.
    """
    if len(examples) != 3:
        raise ValueError("expected stable, slip and slow-sag examples")
    traces = []
    for case in examples:
        rows = [r for r in case["rows"] if START <= r["t_ms"] <= END]
        if (len(rows) < 2 or any(a["t_ms"] >= b["t_ms"] for a, b in zip(rows, rows[1:]))
                or not all(math.isfinite(r[key]) for r in rows for key, *_ in SIGNALS)):
            raise ValueError("need ordered, finite data in the plotted interval")
        traces.append(rows)
    image = Image.new("RGB", (W*SS, H*SS), "white")
    draw = ImageDraw.Draw(image)

    def text(x, y, label, size=17, color=INK, bold=False, anchor="lm"):
        draw.text((x*SS, y*SS), label, font=_font(size, bold), fill=color, anchor=anchor)

    def line(points, color, width=1):
        draw.line([(round(x*SS), round(y*SS)) for x, y in points],
                  fill=color, width=round(width*SS), joint="curve")

    def stripe(x0, y0, x1, y1, color):
        draw.rectangle((x0*SS, y0*SS, x1*SS, y1*SS), fill=color)

    def marker(x, y0, y1, color, dash):
        if not dash:
            line([(x, y0), (x, y1)], color, 2)
        else:
            for y in range(y0, y1, sum(dash)):
                line([(x, y), (x, min(y+dash[0], y1))], color, 2)

    text(30, 37, "파지 중 모터 신호와 물체의 상대 이동", 31, INK, True)
    text(31, 80, "Bambu Lab TPU 95A HF  ·  유효 탄성률 7.4 MPa 가정  ·  모의 수신 지연 20 ms", 17, GRAY)
    for x, (_, name, color, dash) in zip((857, 1052, 1184), EVENTS):
        marker(x, 29, 55, color, dash)
        text(x+14, 41, name, 17, color, True)
    text(1327, 80, "세로선은 해당 사건이 발생한 시각입니다.", 16, GRAY, anchor="rm")
    stripe(30, 106, 1329, 107, GRID)

    columns = (242, 611, 980)
    width = 349
    plots = ((180, 300), (334, 454), (488, 608), (669, 789))
    ticks_x = range(2000, END+1, 500)
    stripe(15, 637, 1345, 837, "#FFFAF2")
    for col, (x, case) in enumerate(zip(columns, examples)):
        title = str(case["title"])
        size = 21
        while size > 13 and _font(size, True).getlength(title) > (width-49)*SS:
            size -= 1
        stripe(x, 123, x+width, 162, "#EDF3F7")
        text(x+14, 141, "ABC"[col], 18, "#426A8A", True)
        text(x+42, 141, title, size, INK, True)

    for (key, title, unit, color), (top, bottom) in zip(SIGNALS, plots):
        middle = (top+bottom)//2
        text(31, middle-11, title, 18, color, True)
        text(31, middle+18, unit, 14, GRAY)
        if key == "dz_mm":
            text(31, top+3, "정답 · 판정 입력 제외", 14, color, True)
        elif key == "position":
            text(31, top+3, "가상 센서 입력", 14, GRAY, True)
        ticks, low, high = _scale([r[key] for trace in traces for r in trace], key)

        def y(value):
            return bottom - (value-low)/(high-low)*(bottom-top)

        for tick in ticks:
            text(230, y(tick), f"{tick:g}", 15, GRAY, anchor="rm")
        for left, case, trace in zip(columns, examples, traces):
            def x(time):
                return left + width*(time-START)/(END-START)

            if key == "dz_mm":
                text(left+width, top-17, f"마지막 표본  {trace[-1]['dz_mm']:+.2f} mm",
                     15, color, True, "rm")
            for t in ticks_x:
                line([(x(t), top), (x(t), bottom)], "#E7EDF1")
                if key == "dz_mm":
                    text(x(t), 810, str(t), 14, GRAY, anchor="mm")
            for tick in ticks:
                line([(left, y(tick)), (left+width, y(tick))],
                     "#ACBEC9" if tick == 0 else GRID)
            line([(left, top), (left, bottom), (left+width, bottom)], "#A7BAC8")
            for event, _, ink, dash in EVENTS:
                t = case[event]
                if t is not None and START <= t <= END:
                    marker(x(t), top, bottom, ink, dash)
            line([(x(r["t_ms"]), y(r[key])) for r in trace], color, 2.4)

    text(31, 810, "시뮬레이션 시간 (ms)", 15, GRAY, True)
    for j, (event, name, color, dash) in enumerate(EVENTS):
        y0 = 868+j*39
        marker(35, y0-12, y0+12, color, dash)
        text(53, y0-1, name, 16, color, True)
        for left, case in zip(columns, examples):
            value = case[event]
            label = "—" if value is None else f"{value:,} ms"
            text(left+width/2, y0, label, 17, GRAY if value is None else INK,
                 value is not None, "mm")
        line([(30, y0+20), (1329, y0+20)], GRID)
    text(31, 992, "전류는 모터 토크로부터 모사한 값입니다. 팔 3축은 어깨·팔꿈치·손목의 부호를 맞춘 전류 변화량의 합입니다.", 16, GRAY)
    text(31, 1021, "하강량은 양쪽 손끝에서 본 물체의 상대 변위입니다. 아래쪽이 양수이며, 표의 — 표시는 기록된 사건이 없다는 뜻입니다.",
         16, GRAY)
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    image.resize((W, H), Image.Resampling.LANCZOS).save(path, format="PNG")
