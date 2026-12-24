"""Self-contained, read-only comparison of paired recovery simulations."""
from __future__ import annotations

import json
import math
from numbers import Real
from pathlib import Path


def _label(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"expected nonempty {name}")
    return value


def _frames(rows):
    if not isinstance(rows, (list, tuple)) or len(rows) < 2:
        raise ValueError("expected two or more frames")
    frames = []
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("expected a frame")
        ms = row.get("ms")
        if type(ms) is not int or not 0 <= ms < 2**53 or (frames and ms <= frames[-1]["ms"]):
            raise ValueError("expected increasing integer ms")
        frame = dict(ms=ms, phase=_label(row.get("phase"), "phase"),
                     state=_label(row.get("state"), "state"))
        for key in ("width_mm", "lift_mm", "effort", "rise_mm"):
            value = row.get(key)
            if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
                raise ValueError(f"expected finite {key}")
            frame[key] = float(value)
        for key in ("contact", "supported", "alert"):
            if type(row.get(key)) is not bool:
                raise ValueError(f"expected boolean {key}")
            frame[key] = row[key]
        frames.append(frame)
    return frames


def write_replay(path, pairs):
    """Export only the named presentation fields, with no external resources."""
    data = []
    for pair in pairs:
        name = _label(pair.get("name"), "name")
        baseline = _frames(pair.get("baseline"))
        recovery = _frames(pair.get("recovery"))
        if [r["ms"] for r in baseline] != [r["ms"] for r in recovery]:
            raise ValueError("expected identical time grids in each pair")
        data.append(dict(name=name, baseline=baseline, recovery=recovery))
    if not data:
        raise ValueError("expected at least one pair")
    text = json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    text = text.replace("&", r"\u0026").replace("<", r"\u003c").replace(">", r"\u003e")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(_HTML.replace("__PAIRS__", text), encoding="utf-8")


_HTML = r"""<!doctype html>
<html lang="ko"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'none'; base-uri 'none'; form-action 'none'">
<title>파지 경보 후 복구 비교 · STEP 3</title>
<style>
:root{color-scheme:light;--ink:#172e43;--muted:#526579;--line:#d6e0e6;--base:#3a548f;--rule:#047466;--alert:#ad4317}
*{box-sizing:border-box}
body{margin:0;color:var(--ink);background:#f1f5f7;font:14px/1.5 system-ui,"Apple SD Gothic Neo","Malgun Gothic",sans-serif;word-break:keep-all;overflow-wrap:anywhere}
main{max-width:1370px;padding:26px;margin:auto}
h1,h2,p{margin:0}h1{font-size:27px;letter-spacing:-.9px}h2{font-size:17px;letter-spacing:-.4px}
header,.row,.bar,.nav{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
header,.bar{justify-content:space-between}
header{margin-bottom:18px}.label{font:700 12px monospace;color:var(--rule);letter-spacing:.08em}
select,button{font:inherit;background:white;border:1px solid #b8c6d1;border-radius:7px;color:inherit;padding:6px 12px;max-width:100%;cursor:pointer}
button:disabled{opacity:.48;cursor:default}button:enabled:hover{background:#edf4f6}
:focus-visible{outline:3px solid #2366bd;outline-offset:2px}
#choose{max-width:min(100%,460px);min-width:0}#case{max-width:100%}
.box{background:#fff;border:1px solid var(--line);border-radius:13px;min-width:0;overflow:hidden;padding:16px 18px}
.nav{gap:8px;margin-bottom:14px}#seek{flex:1;min-width:140px;accent-color:var(--rule);cursor:pointer}
output,td,button{font-variant-numeric:tabular-nums}
#time{font-size:16px;min-width:72px;text-align:center;font-weight:700}
.grid{display:grid;grid-template-columns:minmax(0,1.65fr) minmax(355px,1fr);gap:14px;align-items:start}
.side{display:grid;gap:14px;min-width:0}
.base{color:var(--base)}.rule{color:var(--rule)}.legend{font-weight:650;font-size:13px}
.legend span:before{content:"";display:inline-block;border-top:3px solid currentColor;vertical-align:middle;width:20px;margin-right:6px}
.legend .base:before{border-top-style:dashed}.legend .alert:before{border-top:2px dotted currentColor}
.alert{color:var(--alert)}
.note,footer{color:var(--muted);font-size:12px;margin-top:6px}
.truth{margin:12px -18px -16px;padding:14px 18px;background:#f8f6ef;border-top:1px solid #e7dfca}
.truth h2{color:#6a5221}
svg{display:block;width:100%;cursor:crosshair;touch-action:pan-y;font:12px system-ui,sans-serif}
table{border-collapse:collapse;width:100%;font-size:13px;margin-top:9px;table-layout:fixed}
td,th{padding:6px 4px;text-align:right;border-top:1px solid #e5ebef;font-variant-numeric:tabular-nums}
th:first-child{text-align:left;width:31%}
tbody th{font-weight:500;color:var(--muted)}
tr.score{background:#f8f6ef}tr.score th{color:#6a5221}
#stages{max-height:310px;overflow:auto;margin-top:8px}#stages table{margin-top:0}
#stages thead{position:sticky;top:0;background:white}#stages th:first-child{width:22%}
#events button{padding:4px 6px;color:#214b88}#events tr.current{background:#e8f4f3}
#events td{font-size:12px}footer{margin-top:13px}
@media(max-width:920px){.grid{grid-template-columns:1fr}main{padding:12px}#seek{order:2;flex-basis:100%}h1{font-size:23px}.box{padding:13px}.truth{margin:10px -13px -13px;padding:12px 13px}}
</style>
</head><body><main>
<header><div><div class="label">STEP 3 · STS3215 · MUJOCO</div><h1>파지 경보 후 복구 비교</h1></div>
<div id="choose" class="row"><label for="case">실험 조건</label><select id="case"></select></div></header>
<noscript>비교 기록을 확인하려면 브라우저에서 JavaScript를 활성화하세요.</noscript>
<div class="box nav">
<button id="back" aria-label="이전 표본">이전</button><button id="next" aria-label="다음 표본">다음</button>
<output id="time" for="seek"></output><input id="seek" type="range" min="0" step="1" aria-label="관측 시각">
<button id="alert">첫 경보</button><button id="end">마지막</button>
</div>
<div class="grid">
<section class="box">
<div class="bar"><h2>모터 관측</h2><div class="row legend"><span class="base">즉시 정지</span><span class="rule">규칙 복구</span><span class="alert">첫 경보</span></div></div>
<p class="note">그래프를 누르거나 시간 슬라이더에서 좌우 방향키를 사용해 같은 시각의 값을 비교할 수 있습니다.</p>
<div id="motor"></div>
<div class="truth"><h2>독립 채점 전용</h2><p class="note">물체 높이, 접촉과 지지 여부는 시뮬레이터가 기록한 값입니다. 정책 입력에서 제외했습니다.</p>
<div id="score"></div></div>
</section>
<div class="side">
<section class="box"><div class="bar"><h2>선택한 시각</h2><output id="stamp"></output></div>
<table aria-label="선택한 시각의 관측과 채점값"><thead><tr><th>측정 항목</th><th class="base">즉시 정지</th><th class="rule">규칙 복구</th></tr></thead><tbody id="values"></tbody></table>
<p class="note">연한 갈색 행은 독립 채점값입니다. 정지 요청과 정지 확인은 구분해 읽어야 합니다.</p></section>
<section class="box"><h2>단계와 실행기 상태 변화</h2><p class="note">시각을 누르면 해당 표본으로 이동합니다. 각 열의 첫 줄은 단계, 둘째 줄은 실행기 상태입니다.</p>
<div id="stages" tabindex="0" role="region" aria-label="단계 전환 기록">
<table aria-label="단계와 상태가 변한 시각"><thead><tr><th>시간 (초)</th><th class="base">즉시 정지</th><th class="rule">규칙 복구</th></tr></thead><tbody id="events"></tbody></table>
</div></section>
</div></div>
<footer>무장치 시뮬레이션 · 그래프는 조건별 공통 축을 사용합니다. 접촉과 지지 표시는 해당 표본의 관측이며 분리나 파지 성공을 보장하지 않습니다.</footer>
</main>
<script type="application/json" id="data">__PAIRS__</script>
<script>
'use strict';
const $=id=>document.getElementById(id);
const add=(parent,tag,text='')=>{
  const el=document.createElement(tag);el.textContent=text;parent.append(el);return el;
};
const pairs=JSON.parse($('data').textContent);
const colors=['#3a548f','#047466'];
const fields=[
 ['phase','단계'],['state','실행기'],['alert','경보'],['width_mm','벌림 폭 (mm)'],
 ['lift_mm','리프트 (mm)'],['effort','상대 부하 (raw)'],['rise_mm','물체 상승 (mm)'],
 ['contact','물체 접촉'],['supported','지지면 접촉']
];
const cells=fields.map(([key,name],j)=>{
  const tr=add($('values'),'tr');if(j>=6)tr.className='score';
  add(tr,'th',name).scope='row';return [add(tr,'td'),add(tr,'td')];
});
const seconds=ms=>(ms/1000).toFixed(2);
const display=x=>typeof x==='boolean'?(x?'예':'아니요'):typeof x==='number'?x.toFixed(2):x;
let runs,first,alerts,rows,cursors,index=0;
function show(i){
  index=Math.min(runs[0].length-1,Math.max(0,i));
  const ms=runs[0][index].ms;
  $('time').textContent=seconds(ms)+' 초';$('stamp').textContent=ms+' ms';
  $('seek').value=index;$('seek').setAttribute('aria-valuetext',ms+' 밀리초');
  $('back').disabled=index===0;$('next').disabled=index===runs[0].length-1;
  fields.forEach(([key],j)=>runs.forEach((run,k)=>cells[j][k].textContent=display(run[index][key])));
  rows.forEach(([at,tr],j)=>tr.classList.toggle('current',at<=index&&(!rows[j+1]||rows[j+1][0]>index)));
  for(const move of cursors)move(ms);
}
function chart(key,label,score,digital){
  const parent=$(score?'score':'motor');
  const w=Math.max(190,parent.clientWidth),h=digital?76:118;
  const svg=document.createElementNS('http://www.w3.org/2000/svg','svg');
  svg.setAttribute('viewBox','0 0 '+w+' '+h);svg.setAttribute('role','img');
  svg.setAttribute('aria-label',label+' 시간별 비교');parent.append(svg);
  function node(tag,attrs,text=''){
    const n=document.createElementNS(svg.namespaceURI,tag);
    for(const [name,value] of Object.entries(attrs))n.setAttribute(name,value);
    n.textContent=text;svg.append(n);return n;
  }
  const caption=(x,y,text,anchor='start',fill='#536779')=>node('text',{x,y,fill,'text-anchor':anchor},text);
  const line=(x1,y1,x2,y2,stroke,dash='')=>node('line',{x1,y1,x2,y2,stroke,'stroke-dasharray':dash});
  const start=runs[0][0].ms,end=runs[0][runs[0].length-1].ms;
  const left=56,right=w-22,top=27,bottom=h-20;
  const x=t=>left+(t-start)*(right-left)/(end-start);
  let lo=Infinity,hi=-Infinity;
  for(const r of runs)for(const f of r){lo=Math.min(lo,+f[key]);hi=Math.max(hi,+f[key]);}
  if(digital){lo=0;hi=1;}else if(hi===lo){hi+=1;lo-=1;}
  const y=v=>bottom-(v-lo)*(bottom-top)/(hi-lo);
  caption(0,16,label,'start',score?'#6a5221':'#172e43').setAttribute('font-weight','600');
  const n=w<370?2:4;
  for(let j=0;j<=n;j++){
    const t=start+(end-start)*j/n;
    line(x(t),top,x(t),bottom,'#dfe6e9');caption(x(t),h-4,seconds(t)+'s','middle');
  }
  for(const v of digital?[0,1]:[lo,(lo+hi)/2,hi]){
    line(left,y(v),right,y(v),'#dae3e9');
    caption(left-7,y(v)+4,digital?(v?'예':'아니요'):v.toFixed(hi-lo<1?2:1),'end');
  }
  for(const ms of new Set(alerts))line(x(ms),top-6,x(ms),bottom,'#ad4317','3 3');
  for(const k of [1,0]){
    const d=runs[k].map((f,i)=>{
      const u=x(f.ms).toFixed(2),v=y(+f[key]).toFixed(2);
      return !i?'M'+u+' '+v:digital?'H'+u+'V'+v:'L'+u+' '+v;
    }).join('');
    node('path',{d,fill:'none',stroke:colors[k],'stroke-width':k?2.6:1.8,'stroke-dasharray':k?'':'6 4'});
  }
  const cursor=line(left,top-3,left,bottom+2,'#152b3f');
  cursors.push(ms=>{cursor.setAttribute('x1',x(ms));cursor.setAttribute('x2',x(ms));});
  svg.onclick=e=>{
    const b=svg.getBoundingClientRect();
    const t=start+((e.clientX-b.left)*w/b.width-left)*(end-start)/(right-left);
    let pick=0;
    runs[0].forEach((r,i)=>{if(Math.abs(r.ms-t)<Math.abs(runs[0][pick].ms-t))pick=i;});
    show(pick);
  };
}
function draw(){
  cursors=[];$('motor').replaceChildren();$('score').replaceChildren();
  fields.slice(3).forEach(([key,label],j)=>chart(key,label,j>=3,j>=4));
  show(index);
}
function choose(){
  const pair=pairs[Number($('case').value)];
  runs=[pair.baseline,pair.recovery];
  $('seek').max=runs[0].length-1;
  alerts=runs.map(r=>r.find(f=>f.alert)).filter(Boolean).map(f=>f.ms);
  first=alerts.length?runs[0].findIndex(f=>f.ms===Math.min(...alerts)):-1;
  $('alert').disabled=first<0;
  rows=[];$('events').replaceChildren();$('stages').scrollTop=0;
  runs[0].forEach((f,i)=>{
    if(i&&!runs.some(r=>r[i].phase!==r[i-1].phase||r[i].state!==r[i-1].state||(r[i].alert&&!r[i-1].alert)))return;
    const tr=add($('events'),'tr');rows.push([i,tr]);
    const button=add(add(tr,'th'),'button',seconds(f.ms));button.onclick=()=>show(i);
    for(const run of runs){
      const row=run[i],td=add(tr,'td');
      add(td,'strong',row.phase);add(td,'div',row.state);
      if(row.alert)add(td,'div','경보').className='alert';
    }
  });
  index=first<0?runs[0].length-1:first;draw();
}
pairs.forEach((pair,i)=>add($('case'),'option',pair.name).value=i);
$('case').onchange=choose;
$('back').onclick=()=>show(index-1);$('next').onclick=()=>show(index+1);
$('alert').onclick=()=>show(first);$('end').onclick=()=>show(runs[0].length-1);
$('seek').oninput=()=>show(Number($('seek').value));
window.addEventListener('resize',draw);choose();
</script></body></html>"""
