"""Build a portable, dependency-free Korean comparison from paired MuJoCo runs."""
from __future__ import annotations

import math
from pathlib import Path
from statistics import median

MODES = {"ideal":"추가 오차 없음", "typical":"일반 오차", "stress":"큰 오차"}
CONTROL = {"standard":"기존 제어", "damped":"감쇠·가감속 적용"}


def _number(value):
    if type(value) not in (int,float) or not math.isfinite(value):
        raise ValueError("expected finite trial measurement")
    return value


def _paired(rows,traces):
    cases = {}
    for row,trace in zip(rows,traces,strict=True):
        mode,seed,ctrl = row["mode"],row["seed"],row["controller"]
        if (mode not in MODES or ctrl not in CONTROL or type(seed) is not int
                or not 0<=seed<2**32):
            raise ValueError("invalid comparison identity")
        pair = cases.setdefault((mode,seed),{})
        if ctrl in pair:
            raise ValueError("duplicate controller trial")
        n = row["motion_samples"]
        if type(n) is not int or not 80<=n<=120 or n!=len(trace):
            raise ValueError("inconsistent motion sample count")
        if row["state"]=="FAULT":
            if row["reason"]!="TRACKING" or row["stop_confirm_ms"] is not None:
                raise ValueError("unexpected failure type or stop acknowledgement")
        elif row["state"]!="STOPPED" or n!=120 or _number(row["stop_confirm_ms"])<0:
            raise ValueError("incomplete successful trial")
        for field in ("tcp_initial_error_mm","observed_delay_ms"):
            if len(row[field])!=2 or any(_number(x)<0 for x in row[field]):
                raise ValueError("expected a pair of nonnegative values")
        for field in ("rise_90_ms","lift_rms_mm","lift_peak_mm"):
            if _number(row[field])<0:
                raise ValueError("negative metric")
        if row["top_center_error_mm"] is not None:
            _number(row["top_center_error_mm"])
        for i,sample in enumerate(trace,1):
            if type(sample["ms"]) is not int or sample["ms"]!=20*i:
                raise ValueError("trace is not on the 20 ms grid")
            _number(sample["lift_mm"])
            _number(sample["vx_m_s"])
        pair[ctrl] = (row,trace)
    if not cases or any(set(pair)!=set(CONTROL) for pair in cases.values()):
        raise ValueError("expected one run per controller in every case")
    for pair in cases.values():
        a,b = pair.values()
        if any(a[0][key]!=b[0][key] for key in ("tcp_initial_error_mm","top_center_error_mm")):
            raise ValueError("unmatched initial observations")
    return cases


def _chart(pair,lift):
    # Draw only actual samples. The x domain stays fixed after an early fault.
    start = 0 if lift else 1400
    values = {c:[(s["ms"],s["lift_mm"] if lift else 1000*s["vx_m_s"])
                 for s in trace if s["ms"]>=start] for c,(_,trace) in pair.items()}
    ys = [v for points in values.values() for _,v in points]
    unit = 4 if lift else 10
    low = min(200 if lift else -10,unit*math.floor(min(ys)/unit))
    high = max(216 if lift else 30,unit*math.ceil(max(ys)/unit))
    x = lambda t: 46+520*(t-start)/(2400-start)
    y = lambda v: 194-162*(v-low)/(high-low)
    def coord(t,v):
        return f"{x(t):.2f},{y(v):.2f}"

    name = "리프트 높이 · mm" if lift else "베이스 X축 속도 · mm/s"
    annotation = ("목표 212 mm · 음영은 RMS 계산 구간" if lift else
                  "점선은 차체 기준 속도 요청 · 실선은 월드 X축 속도")
    parts = [f'<section class="plot"><h3>{name}</h3><p>{annotation}</p>',
             f'<svg viewBox="0 0 594 234" role="img" aria-label="{name}"><title>{name}</title>']
    if lift:
        parts.append(f'<rect x="{x(800):.2f}" y="32" width="{x(1600)-x(800):.2f}" height="162" fill="#e9f4f1"/>')
    step = unit*max(1,math.ceil((high-low)/unit/6))
    for v in range(low,high+1,step):
        parts.append(f'<path class="grid" d="M46 {y(v):.2f}H566"/>'
                     f'<text x="38" y="{y(v)+5:.2f}" text-anchor="end">{v:g}</text>')
    for t in range(start,2401,400 if lift else 200):
        parts.append(f'<text x="{x(t):.2f}" y="217" text-anchor="middle">{t}</text>')
    parts.append('<text x="566" y="19" text-anchor="end">ms</text>')
    target = [(0,212),(2400,212)] if lift else [(1400,0),(1600,0),(1600,20),(2000,20),(2000,0),(2400,0)]
    points = " ".join(coord(*p) for p in target)
    parts.append(f'<polyline class="target" points="{points}"/>')
    markers = []
    for ctrl in CONTROL:
        samples = values[ctrl]
        points = " ".join(coord(*p) for p in samples)
        at,last = samples[-1]
        parts.append(f'<polyline class="{ctrl}" data-last-ms="{at}" points="{points}"/>')
        if pair[ctrl][0]["state"]=="FAULT":
            markers.append(f'<circle cx="{x(at):.2f}" cy="{y(last):.2f}" r="5" fill="#ce342f" stroke="white" stroke-width="1.8">'
                           f'<title>TRACKING · 마지막 관측 {at} ms</title></circle>')
    return "".join([*parts,*markers,"</svg></section>"])


def _case(i,mode,seed,pair,active):
    ref = pair["standard"][0]
    left,right = ref["tcp_initial_error_mm"]
    top = ref["top_center_error_mm"]
    vision = "미검출" if top is None else f"{top:.2f} mm"
    rows = []
    for ctrl,label in CONTROL.items():
        row,trace = pair[ctrl]
        lo,hi = row["observed_delay_ms"]
        end = (f'<strong>TRACKING · {trace[-1]["ms"]} ms까지 관측</strong>' if row["state"]=="FAULT"
               else f'정지 확인 {row["stop_confirm_ms"]} ms')
        rows.append(f'<tr><th class="{ctrl}">{label}</th><td>{lo:g}–{hi:g} ms</td>'
                    f'<td>{row["rise_90_ms"]:g} ms</td><td>{row["lift_rms_mm"]:.3f} mm</td>'
                    f'<td>{row["lift_peak_mm"]:.3f} mm</td><td>{end}</td></tr>')
    return f"""
    <article id="case-{i}"{'' if active else ' hidden'}>
      <h2>{MODES[mode]} · 시드 {seed}</h2>
      <p class="metrics">초기 TCP 위치 오차　왼팔 <b>{left:.2f} mm</b>　오른팔 <b>{right:.2f} mm</b>
      <span>카메라로 추정한 물체 윗면 중심 오차　<b>{vision}</b></span></p>
      <div class="plots">{_chart(pair,True)}{_chart(pair,False)}</div>
      <div class="scroll"><table><thead><tr><th>제어 방식</th><th>모터 응답 지연</th><th>90% 도달</th>
      <th>리프트 RMS</th><th>최대 오차</th><th>종료 상태</th></tr></thead><tbody>{''.join(rows)}</tbody></table></div>
    </article>"""


def _summary(cases):
    rows = []
    for mode,title in MODES.items():
        for ctrl,label in CONTROL.items():
            group = [pair[ctrl][0] for (m,_),pair in cases.items() if m==mode]
            if not group:
                continue
            failures = sum(r["state"]=="FAULT" for r in group)
            rms = median(r["lift_rms_mm"] for r in group)
            rise = median(r["rise_90_ms"] for r in group)
            tcp = median(v for r in group for v in r["tcp_initial_error_mm"])
            rows.append(f'<tr><th>{title}</th><td class="{ctrl}">{label}</td><td>{tcp:.2f} mm</td>'
                        f'<td>{rise:g} ms</td><td>{rms:.3f} mm</td>'
                        f'<td class="{"bad" if failures else ""}">{failures} / {len(group)}</td></tr>')
    return "".join(rows)


_STYLE = """
*{box-sizing:border-box}body{margin:0;background:#f2f5f7;color:#132c40;font:15px/1.55 system-ui,sans-serif}
main{max-width:1250px;margin:auto;padding:30px 22px}header,nav,.legend,.metrics{display:flex;flex-wrap:wrap;align-items:center;gap:10px 20px}
header{justify-content:space-between}a{color:#116279}h1,h2,h3,p{margin:0}h1{font-size:clamp(24px,3vw,34px);letter-spacing:-.05em}
h2{font-size:20px}h3{font-size:16px}header small{color:#36647e;font-weight:700;letter-spacing:.08em}
p,.legend{color:#526475;font-size:14px}nav{margin:20px 0 12px}select,button{font:inherit;color:inherit;background:white;padding:8px 12px;border:1px solid #bbc9d4;border-radius:8px}
select,button{cursor:pointer}button:disabled{opacity:.45;cursor:default}.legend{margin-left:auto}.standard{color:#ac5010;stroke:#c36118}.damped{color:#007467;stroke:#008474}
.legend span:before{content:"";display:inline-block;border-top:3px solid;width:22px;vertical-align:middle;margin-right:6px}.legend .target:before{border-top:2px dashed}
article,.summary{margin-top:15px;background:white;padding:20px 22px;border:1px solid #d9e1e9;border-radius:14px}
.metrics{margin:5px 0 20px}.metrics b{color:#16344a}.plots{display:grid;grid-template-columns:1fr 1fr;gap:16px}
.plot{min-width:0;padding:12px;background:#f9fbfc;border-radius:8px}.plot p{font-size:13px}
svg{display:block;width:100%;margin-top:6px}text{fill:#536479;font:14px system-ui,sans-serif;font-variant-numeric:tabular-nums}
.grid{stroke:#d7e0e7;stroke-width:1}polyline{fill:none;stroke-width:2.6;stroke-linejoin:round}polyline.target{stroke:#465b71;stroke-width:1.6;stroke-dasharray:6 4}
.scroll{overflow-x:auto;margin-top:10px}table{width:100%;border-collapse:collapse;white-space:nowrap;font-size:14px;font-variant-numeric:tabular-nums}
td,th{border-bottom:1px solid #e4eaf0;padding:9px 11px;text-align:right}th:first-child,.summary td:nth-child(2){text-align:left}thead th{color:#57667b;font-size:13px}
strong,.bad{color:#b42f31;font-weight:700}aside,footer{font-size:13px;color:#536479;margin:14px 3px}aside p{margin:5px 0;font-size:13px}
.summary p{margin:5px 0}.summary tr:nth-child(4n+2),.summary tr:nth-child(4n+3){background:#f7f9fb}
@media(max-width:840px){.plots{grid-template-columns:1fr}main{padding:16px 10px}article,.summary{padding:15px 11px}.legend{margin-left:0;width:100%}nav{gap:8px}select,button{padding:7px 8px}.plot{padding:9px}text{font-size:17px}}
"""

_SCRIPT = """
const select=document.getElementById('pair'), prev=document.getElementById('prev'),
      next=document.getElementById('next'), views=[...document.querySelectorAll('article')];
function display(index){
  if(index<0||index>=views.length)return;
  select.selectedIndex=index;
  views.forEach((view,i)=>view.hidden=i!==index);
  prev.disabled=index===0;
  next.disabled=index===views.length-1;
}
select.onchange=()=>display(select.selectedIndex);
prev.onclick=()=>display(select.selectedIndex-1);
next.onclick=()=>display(select.selectedIndex+1);
display(select.selectedIndex);
"""


def write_comparison(path,rows,traces):
    """Validate before writing. Only known labels and finite numeric fields leave the trials."""
    cases = _paired(rows,traces)
    # Prefer a pair showing an actual interruption, when present.
    index = next((i for i,p in enumerate(cases.values()) if p["standard"][0]["state"]=="FAULT"),0)
    options,panels = [],[]
    for i,((mode,seed),pair) in enumerate(cases.items()):
        options.append(f'<option value="{i}"{" selected" if i==index else ""}>{MODES[mode]} · 시드 {seed}</option>')
        panels.append(_case(i,mode,seed,pair,i==index))
    content = f"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>가상 로봇 제어 응답 비교</title><style>{_STYLE}</style></head><body><main>
<header><div><small>STM32G474RE · MUJOCO · {len(cases)}쌍</small><h1>가상 로봇 제어 응답 비교</h1></div>
<div><a href="replay.html">센서 리플레이</a>　<a href="report.json">검증 결과 JSON</a></div></header>
<nav><label for="pair">시험 조건</label><select id="pair">{''.join(options)}</select>
<button id="prev">이전</button><button id="next">다음</button>
<div class="legend"><span class="standard">기존 제어</span><span class="damped">감쇠·가감속 적용</span><span class="target">목표</span></div></nav>
<noscript>다른 조건을 선택하려면 브라우저에서 JavaScript를 켜세요.</noscript>
<div aria-live="polite">{''.join(panels)}</div>
<aside><p>가상 시각은 제어 시작부터의 경과 시간이다. 리프트는 200 mm에서 212 mm로 이동한다.
90% 도달 시간은 처음 210.8 mm 이상이 된 시점이다. RMS와 최대 오차는 800 ms 초과부터 1,600 ms까지 계산했다.</p>
<p>전진 요청은 1,600 ms에 시작하며 첫 목표의 적용 예약은 1,640 ms다. 속도 그래프는 1,400 ms부터 확대했다.
빨간 점은 TRACKING 오류 전 마지막 관측이다. 이후 궤적은 표시하지 않는다. 정지 확인 시간은 STOP 요청 이후부터 잰다.</p></aside>
<section class="summary"><h2>전체 조건별 결과</h2>
<p>위치 오차와 도달 시간, RMS는 중앙값이다. 초기 TCP 오차는 양팔을 함께 집계했다. TRACKING 열은 추종 오류 횟수와 전체 시행 수다.</p>
<div class="scroll"><table><thead><tr><th>오차 조건</th><th>제어 방식</th><th>초기 TCP 오차</th><th>90% 도달</th>
<th>리프트 RMS</th><th>TRACKING</th></tr></thead><tbody>{_summary(cases)}</tbody></table></div></section>
<footer>같은 시드의 두 제어기에 동일한 정책 출력을 입력했다. 오차 조건은 시뮬레이션 가정이며 실물 운전 결과는 포함하지 않는다.</footer>
</main><script>{_SCRIPT}</script></body></html>"""
    path = Path(path)
    path.parent.mkdir(exist_ok=True,parents=True)
    path.write_text(content,encoding="utf-8")
