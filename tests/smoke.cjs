// Run the actual embedded application logic with a minimal, in-memory DOM.
// This tests the data and handlers, not browser layout.
const {readFileSync}=require('node:fs'),path=require('node:path'),vm=require('node:vm'),assert=require('node:assert/strict');
const html=readFileSync(path.resolve(__dirname,'../index.html'),'utf8');
const snapshot=html.match(/<script id="seed"[^>]*>([^<]+)<\/script>/)[1];
// Preserve the two-record legacy fixture for migration and numbering tests.
const base=JSON.parse(snapshot);
const seed=JSON.stringify([base[0],{...base[1],body:'',status:'Initializing'}]);
const script=html.split('<script>')[1].split('</script>')[0];
const simulationContext=new Proxy({measureText:t=>({width:t.length*10})},{get:(o,k)=>o[k]||(()=>({addColorStop(){}}))});
let numbersCache=null,notesCache=null,draftCache=null,buttons={},els={},created={},viewport={w:900,h:800};
const el=id=>els[id]??=( {
  style:{}, textContent:id==='seed'?seed:'',value:'',innerHTML:'',hidden:false,
  get clientHeight(){return viewport.h},get clientWidth(){return viewport.w},
  classList:{contains:()=>false,add(){},remove(){},toggle(){}},
  elements:new Proxy({env:{value:'sim'}},{get:(obj,k)=>obj[k]??={}}),
  showModal(){this.open=true},close(){this.open=false},setAttribute(){},
  addEventListener(k,f){buttons[id+k]=f},scrollIntoView(){},
  querySelectorAll(q){return q==='canvas'?Array.from(this.innerHTML.matchAll(/<canvas/g),(_,i)=>el('image'+i)):[]},
  getContext(){return simulationContext}
});
const location={protocol:'file:',pathname:'/index.html',hash:''};
const context={console,markdownit:require('../assets/markdown-it.min.js'),crypto:require('node:crypto').webcrypto,innerWidth:1280,
 location,history:{pushState(_a,_b,hash){location.hash=hash}},
 localStorage:{getItem(k){return k.endsWith(':numbers')?numbersCache:k.endsWith(':notes')?notesCache:draftCache},setItem(k,v){if(k.endsWith(':numbers'))numbersCache=v;else if(k.endsWith(':notes'))notesCache=v;else draftCache=v}},
 setTimeout(){},clearTimeout(){},setInterval(){},window:{},
 FormData:class{constructor(){return Object.entries(created)}},
 document:{getElementById:el,addEventListener(k,f){buttons[k]=f},querySelectorAll(){return []},createElement:el}
};
vm.createContext(context);vm.runInContext(readFileSync(path.join(__dirname,'../assets/page.js'),'utf8'),context);vm.runInContext(script,context);
const run=q=>vm.runInContext(q,context);
const click=(action,id)=>buttons.click({target:{closest:q=>q==='[data-action]'?{dataset:{action,id}}:null}});
function submit(values){created=values;el('form').onsubmit({preventDefault(){},currentTarget:el('form')})}
function save(values){
 submit(values);assert.equal(el('err').textContent,'');
 assert.equal(el('modal').open,false,'saving should return to the map')
}
function attach(id){
 click('record',id);assert.match(el('fields').innerHTML,/Link a commit/);
 submit({commit:'bad'});assert.match(el('err').textContent,/40-character/);
 submit({commit:'f'.repeat(40)});assert.equal(el('err').textContent,'');assert(!el('fields').innerHTML.includes('Link a commit'));el('modal').close()
}
assert.match(html,/#modal,#modal form\{background:#fff;color:#182338/);
assert.equal(run('active'),'E01');assert.equal(run('runs.length'),0);
assert.equal(el('world').innerHTML.match(/data-action="branch"/g).length,2);
assert.match(html,/\.node \.branch\{[^}]*top:12px;right:12px;width:24px;height:24px/);
assert.match(html,/\.node\.root \.branch\{top:161px;right:16px/);
assert(!html.includes('portWidth'));
assert.equal(run('experiments.length'),2);assert.equal(run('byID.get("E01").parent'),'E00');
assert.match(el('side').innerHTML,/DovSG/);assert.match(el('side').innerHTML,/Initializing/);
assert.equal(el('noteBody').value,'');assert.equal(el('world').innerHTML.match(/<canvas/g).length,1);
assert(!/gate|Not run|Hardware|Simulation|data-action="sim"|data-action="real"/.test(el('world').innerHTML));
assert.match(el('world').innerHTML,/목표/);assert.match(el('world').innerHTML,/기록 없음/);
assert(run('points.get("E00").cy===points.get("E01").cy'));
assert(run('points.get("E01").w<points.get("E00").w && points.get("E01").h<points.get("E00").h'));
assert(run('points.get("E00").h===244 && points.get("E01").h===164'));
assert.match(el('world').innerHTML,/node compact selected/);
assert.match(el('lines').innerHTML,/marker-end="url\(#edge-derived\)"/);
assert.match(el('legend').innerHTML,/marker-end="url\(#key-derived\)"/);
assert.match(el('legend').innerHTML,/기준 실험.*파생 실험/);
assert.equal(run("Object.keys(relations).length"),1);
assert.throws(()=>run('prepare([seed[0],{...seed[1],relation:"invalid"}])'),/relationship/);
assert(!/box-search|remote|First-choice|Inherited from|undefined/.test(el('side').innerHTML));
assert(run('tx>=0 && tx+732*scale<=900'));
el('noteBody').value='변경: 첫 로그 <b>123</b>\n결과: 동작 확인';el('noteBody').oninput();
assert.match(el('facts-E01').innerHTML,/첫 로그 &lt;b&gt;123&lt;\/b&gt;/);
assert.match(el('facts-E01').innerHTML,/동작 확인/);
assert(!el('facts-E01').innerHTML.includes('<b>123</b>'));
el('noteBody').value='가나다\n<sample>';el('noteBody').oninput();
assert.equal(JSON.parse(notesCache).E01.body,'가나다\n<sample>');
assert.equal(run('withNote(byID.get("E01")).body'),'가나다\n<sample>');
assert.equal(run('byID.get("E01").body'),'');
click('select','E00');assert.match(el('side').innerHTML,/3DGS object memory/);
click('select','E01');assert.equal(el('noteBody').value,'가나다\n<sample>');
assert.equal(run('readBody(seed[1],JSON.stringify({...seed[1],body:"agent text"}))'),'agent text');
assert.throws(()=>run('readBody(seed[1],JSON.stringify(seed[0]))'),/Wrong/);
el('noteBody').value='';el('noteBody').oninput();
click('select','E00');
for(const [w,h] of [[320,465],[390,500],[494,600],[680,810],[920,730],[1100,920]]){
 viewport={w,h};run('graph()');
 if(w<620)assert(run('points.get("E01").y>points.get("E00").h'));
 else assert(run('points.get("E01").x>points.get("E00").w'));
 for(const all of ['true','false',"'auto'"]){
  run('fit('+all+')');
  const selected=run('points.get(active)');
  const pos=all==='true'?run('[...points.values()]'):[selected];
  for(const box of pos){
    const [x,y,k]=run('[tx,ty,scale]');
    assert(x+box.x*k>=0&&y+box.y*k>=65);
    assert(x+(box.x+box.w)*k<w&&y+(box.y+box.h)*k<h-55);
  }
 }
}
click('branch','E00');
const nFields=()=>el('fields').innerHTML.split('<details')[0].match(/<(?:input|textarea|select)\b/g)?.length||0;
assert.equal(nFields(),2);assert.match(el('fields').innerHTML,/value="E00a"/);assert.match(el('fields').innerHTML,/name="title"/);
submit({title:''});assert.match(el('err').textContent,/title/);
save({title:'<script src=evil>'});
assert.equal(run('active'),'E00a');assert.equal(run('points.get("E00a").x'),446);
assert.equal(run('byID.get("E00a").relation'),'derived');
assert.equal(el('lines').innerHTML.match(/data-relation="derived"/g).length,2);
assert(run('points.get("E01").y+points.get("E01").h < points.get("E00a").y'));
assert.equal(el('world').innerHTML.match(/<canvas/g).length,1);
assert.equal(run('setupFor(byID.get("E00a")).protocol'),'box-search-v1');
assert.match(el('side').innerHTML,/Inherited from/);
assert(el('side').innerHTML.includes('&lt;script'));assert(!el('world').innerHTML.includes('<script'));
click('tab','runs');click('addRun','E00a');
assert.match(el('resultFields').innerHTML,/name="score"/);
submit({env:'sim',score:'4/3'});assert.match(el('err').textContent,/exceed/);
submit({env:'sim',score:'0/0'});assert.match(el('err').textContent,/total trials/);
save({env:'sim',score:'2 / 3',change:'baseline update'});
assert.match(el('world').innerHTML,/baseline update/);
assert.match(el('world').innerHTML,/시뮬 · 2\/3/);assert.match(el('side').innerHTML,/66.67%/);
assert(!/extra checks per trial|NaN|undefined/.test(el('side').innerHTML));
assert.throws(()=>run('prepare([...seed,...drafts],[])'),/revision/);
attach(run('runs[0].id'));
el('env').onchange({target:{value:'real'}});
assert.match(el('side').innerHTML, /<select class="filterSelect" aria-label="Environment" id="env">/);
assert.match(el('side').innerHTML, /value="real" selected>Hardware/);
assert.match(html,/select\.filterSelect\{[^}]*color:#182338;background-color:#fff/);
el('env').onchange({target:{value:'sim'}});
assert.equal(run('env'),'sim');
assert.match(el('side').innerHTML,/66.67%/);
el('env').onchange({target:{value:'real'}});
assert.equal(run('env'),'real');
assert.match(el('side').innerHTML,/No hardware runs yet/);
click('addRun','E00a');
submit({env:'real',score:'0/3'});assert.match(el('err').textContent,/confirmation/);
save({env:'real',operator:'tester',confirm:'on',score:'0/3',checks:'0',config:'c1',commit:'a'.repeat(40)});
assert.match(el('side').innerHTML,/0<\/b> extra checks per trial/);
assert.match(el('world').innerHTML,/실기 · 0\/3/);
assert(!el('world').innerHTML.includes('시뮬 · 2/3'));
assert.equal(run('runs.length'),2);assert.equal(run('latest("E00a","real").operator'),'tester');
click('tab','history');assert(el('entries').innerHTML.includes('tester'));
click('tab','map');click('tab','bugs');click('addIssue','E00a');assert.equal(nFields(),1);
save({title:'Observed occlusion'});attach(run('issues[0].id'));
assert.equal(run('openIssues().length'),1);
click('update',run('issues[0].id'));save({status:'verified',commit:'c'.repeat(40),note:'Synthetic test'});
assert.equal(run('openIssues().length'),0);
viewport={w:650,h:720};click('tab','map');click('fit');assert(run('scale<1'));
assert.equal(JSON.parse(draftCache).length,5);
run('updateData([ ...seed, ...drafts ])');assert.equal(run('drafts.length'),0);
assert.throws(()=>run('prepare([...shared,seed[0]])'),/Duplicate/);
assert.throws(()=>run('prepare([seed[0],{...seed[0],id:"E00aa",parent:"E00aa"}])'),/lineage/);
assert.equal(run('experiments.length'),3);
click('branch','E00a');save({title:'Third generation'});
assert.equal(run('setupFor(byID.get("E00aa")).question'),run('seed[0].question'));
assert.equal(run('byID.get("E00aa").parent'),'E00a');
run("drafts=[runs[0]];prepare(seed);synced='error'");
click('record',run('drafts[0].id'));assert(el('fields').innerHTML.includes('E00a'));
console.log('Pass: suggested number, title-only input, light colors, lineage and setup inheritance, fit math, measurements, verification, draft linking and sync.');

run("drafts=[];prepare(shared);synced=false");el('modal').close();
click('select','E01');click('tab','runs');click('addRun','E01');
assert.match(el('resultFields').innerHTML,/name="result"/);
assert(!/score|checks|first pick/.test(el('resultFields').innerHTML+el('runOptions').innerHTML));
save({env:'sim',result:'integration test',commit:'a'.repeat(40),change:'RGB-D input'});
assert.match(el('side').innerHTML,/integration test/);
assert(!/NaN|undefined|first picks|first choices/.test(el('side').innerHTML+el('world').innerHTML));
assert.match(el('world').innerHTML,/시뮬 · integration test/);
assert.match(el('world').innerHTML,/RGB-D input/);
assert.equal(el('world').innerHTML.match(/<canvas/g).length,1);
assert(!el('world').innerHTML.includes('gate'));
assert.equal(run('latest("E01","sim").protocol'),undefined);
click('branch','E01');save({title:'Child of E01'});
assert(run('isFree(byID.get(active))'));assert.equal(el('noteBody').value,'');
run("drafts=[{type:'experiment',id:'E01',parent:'E00',title:'legacy'},{type:'issue',id:'I1',experiment:'E01',title:'legacy issue',at:new Date().toISOString()}];renameOldDraft();prepare([...seed,...drafts])");
assert.equal(run('byID.get("I1").experiment'),'E02');assert.equal(run('byID.get("E02").title'),'legacy');
console.log('Pass: E01 initial state, notes round trip, freeform runs, old draft migration.');

// Exercise the main line, sibling runs, renumbering, and manual branch selection.
viewport={w:1100,h:770};
run("drafts=[];shared=seed;prepare(seed);route('map/E01',true)");
assert.equal(run('nextExperiment("E01")'),'E02');
assert.equal(run('nextExperiment("E00")'),'E00a');
assert.equal(run('nextExperiment("E01","side")'),'E01a');
assert.equal(run('letters(26)'),'z');assert.equal(run('letters(27)'),'aa');
click('branch','E01');click('chooseLane','side');
assert.match(el('numberControls').innerHTML,/value="E01a"/);
save({title:'Alternative'});assert.equal(run('active'),'E01a');
assert.equal(run('nextExperiment("E01")'),'E02');
assert.equal(run('nextExperiment("E01","side")'),'E01b');
click('branch','E01');save({title:'New baseline'});
assert.equal(run('active'),'E02');assert.equal(run('nextExperiment("E02")'),'E03');
click('branch','E01');save({title:'Second variant'});
assert.equal(run('active'),'E01b');
assert.equal(run('nextExperiment("E01")'),'E01c');
assert.equal(run('nextExperiment("E01a")'),'E01aa');
assert(run('points.get("E01").cy===points.get("E02").cy&&points.get("E01").cy===points.get("E00").cy'));
assert(run('points.get("E01a").cy>points.get("E02").cy&&points.get("E01b").cy>points.get("E01a").cy'));
click('branch','E02');submit({title:'Conflicting',number:'e01B'});assert.match(el('err').textContent,/이미/);
save({title:'Override',number:'E40'});assert.equal(run('active'),'E40');
assert.equal(run('nextExperiment("E40")'),'E41');
click('renumber','E40');save({number:'12'});
assert.equal(run('numberOf("E40")'),'E12');
assert.equal(run('nextExperiment("E40")'),'E13');
assert.equal(run('byID.get("E40").parent'),'E02');
assert.match(el('world').innerHTML,/>E12<\/span>/);
click('select','E01');el('noteBody').value='persistent';el('noteBody').oninput();
click('addRun','E01');save({env:'sim',result:'linked'});
click('addIssue','E01');save({title:'linked issue'});
click('renumber','E01');submit({number:'E12'});assert.match(el('err').textContent,/이미/);
submit({number:'!'});assert.match(el('err').textContent,/영문/);
save({number:'E09'});
assert.equal(JSON.parse(numbersCache).E01,'E09');
assert.equal(run('byID.get("E02").parent'),'E01');
assert.equal(run('withNote(byID.get("E01")).number'),'E09');
assert.equal(run('withNote(byID.get("E01")).body'),'persistent');
assert.equal(run('latest("E01","sim").result'),'linked');
assert.equal(run('issues[0].experiment'),'E01');
assert.equal(run('nextExperiment("E01")'),'E09a');
assert.match(el('world').innerHTML,/>E09<\/span>/);
click('tab','history');assert.match(el('entries').innerHTML,/>E09<\/button>/);
click('tab','map');el('search').value='E09';run('search()');assert.match(el('results').innerHTML,/E09/);
run('prepare([...seed,...drafts])');assert.equal(run('numberOf("E01")'),'E09');
assert.throws(()=>run('prepare([...seed,{...seed[1],id:"E23"}])'),/메인/);
console.log('Pass: numbering, side-first, manual creation and edits, stable links, duplicates and main-line alignment.');
// A reused display number should never point a new experiment at an old record.
click('branch','E01');save({title:'Reused display number',number:'E01'});
assert.notEqual(run('active'),'E01');
assert.equal(run('numberOf(active)'),'E01');
assert.equal(run('byID.get(active).parent'),'E01');
assert.equal(run('numberOf("E01")'),'E09');
run('updateData([seed[0],{...seed[1],number:"E09"}])');
assert.equal(JSON.parse(numbersCache).E01,undefined);
assert.equal(run('numberOf("E01")'),'E09');
assert.equal(run('numberOf(active)'),'E01');
console.log('Pass: released numbers can be reused and synced labels follow the shared record.');

const recordsDir=path.resolve(__dirname,'../_data/records');
context.published=['E00','E01','E02','R0'].map(id=>JSON.parse(readFileSync(path.join(recordsDir,id+'.json'),'utf8')));
run("drafts=[];notes=Object.create(null);updateData(published);route('map/E01/setup')");
assert.doesNotMatch(el('side').innerHTML,/evidence\/E01\/index\.html/);
assert.match(el('side').innerHTML,/<video [^>]*relocation-replay\.mp4/);
assert.match(el('side').innerHTML,/graph-after\.png/);
assert.deepEqual(JSON.parse(snapshot),context.published);
assert.match(el('noteBody').value,/40개/);
assert.equal(run('byID.get("E02").parent'),'E01');
assert.equal(run('byID.get("E02").lane'),'main');
assert.equal(run('runs.filter(r=>r.experiment==="E02").length'),0);
run("route('map/R0/setup')");
assert.equal(run('active'),'R0');
assert.equal(run('byID.get("R0").parent'),null);
assert.equal(run('lanes.get("R0")'),'main');
assert.equal(run('numberOf("R0")'),'R00');
assert.equal(run('nextExperiment("R0")'),'R01');
assert.equal(run('setupFor(byID.get("R0")).protocol'),'drawer-orchestration-v1');
assert.match(el('side').innerHTML,/class="protocol" open/);
assert.doesNotMatch(el('side').innerHTML,/From E00|box-search-v1/);
assert.equal(el('world').innerHTML.match(/<canvas/g).length,2);
assert.equal(el('image1').width,724);
assert.throws(()=>run('prepare(published.map(e=>e.id==="R0"?{...e,parent:"E00"}:e))'),/Incomplete setup/);
assert.match(el('side').innerHTML,/drawer-pilot-results\.json/);
assert.throws(()=>run('prepare([published[0],{...published[1],evidence:"javascript:alert(1)"},published[2]])'),/evidence path/);
console.log('Pass: E01 inline evidence and E02 main-line follow-up load from shared records.');
run("route('map/E02/setup')");
for (const room of ['living-room', 'workshop', 'break-room']) {
  assert(el('side').innerHTML.includes('src="evidence/E02/'+room+'.mp4"'));
}
assert.doesNotMatch(el('side').innerHTML,/evidence\/E02\/index\.html/);
run("route('map/E01/setup')");
console.log('Pass: E02 room videos render inline on the shared Markdown page.');


// Keep this check independent of later updates to the published experiment.
run("prepare(published.map(r=>r.id==='E01'?{...r,status:'Simulation baseline recorded',body:'결과: 시뮬레이션 위치 오차 약 14 mm'}:r));graph()");
assert.match(el('world').innerHTML,/title="Simulation baseline recorded"><span>Simulation baseline recorded<\/span>/);
assert.match(el('world').innerHTML,/위치 오차 약 14 mm/);
assert.match(html,/\.badge>span\{[^}]*text-overflow:ellipsis/);
assert.match(html,/\.factValue\{[^}]*-webkit-line-clamp:3/);
// The mock has no layout engine. Supply a measured height to exercise reflow.
viewport={w:1000,h:760};el('node-E01').offsetHeight=199;run('graph()');
assert.equal(run('points.get("E01").h'),199);
assert(run('points.get("R0").x===points.get("E00").x'));
assert(run('points.get("R0").y>points.get("E00").y+points.get("E00").h'));
assert(run('points.get("E00").cy===points.get("E01").cy&&points.get("E01").cy===points.get("E02").cy'));
assert.equal(run('points.get("E02").h'),164);
viewport={w:370,h:700};run('graph()');
assert(run('points.get("E02").y===points.get("E01").y+199+54'));
assert(run('points.get("R0").y===points.get("E00").y'));
assert(run('points.get("R0").x>points.get("E00").x+points.get("E00").w'));
el('node-E01').offsetHeight=164;el('noteBody').value='변경: 수정';el('noteBody').oninput();
assert(run('points.get("E02").y===points.get("E01").y+164+54'));
console.log('Pass: status label, long summaries, main-line alignment and mobile reflow after editing.');

// The page is available on structured experiments and new drafts too.
const classes=new Set();
el('map').classList={
 contains:k=>classes.has(k),
 toggle:(k,v)=>{if(v)classes.add(k);else classes.delete(k);return v}
};
el('noteBody').focus=()=>{};
el('noteBody').setSelectionRange=function(a,b){this.selectionStart=a;this.selectionEnd=b};
el('noteBody').setRangeText=function(t,a,b){this.value=this.value.slice(0,a)+t+this.value.slice(b)};
click('fold');assert(classes.has('full'));assert.match(el('full').innerHTML,/Open page/);
click('select','E00');assert(!classes.has('full'));
assert.match(el('side').innerHTML,/Experimental setup/);
click('editPage','E00');assert.equal(run('editingPage'),'E00');
el('noteBody').value='Root';el('noteBody').setSelectionRange(0,4);click('format','bold');
assert.equal(el('noteBody').value,'**Root**');
click('editPage');assert.match(el('side').innerHTML,/<strong>Root<\/strong>/);
assert.equal(run('withNote(byID.get("E00")).body'),'**Root**');
assert.equal(run('withNote(byID.get("E00")).protocol'),'box-search-v1');
click('select','E01');click('editPage');
el('noteBody').value='- [ ] Check graph';el('noteBody').oninput();click('editPage');
el('preview').onchange({target:{dataset:{line:'0'},checked:true}});
assert.equal(run('noteBody(byID.get("E01"))'),'- [x] Check graph');
click('select','E02');click('select','E01');
assert.match(el('side').innerHTML,/data-line="0" checked/);
click('branch','E02');save({title:'Draft page'});
const publishedDraft=run('active');
el('noteBody').value='## Trial\n\n![Image](test.png)';el('noteBody').oninput();
run('updateData([...shared,withNote(byID.get(active))])');
assert.equal(run('drafts.length'),0);
assert.equal(run('byID.get(active).title'),'Draft page');
assert.match(run('byID.get(active).body'),/test.png/);
click('branch',publishedDraft);save({title:'Discard this'});
const discarded=run('active');
el('noteBody').value='Private scratch';el('noteBody').oninput();click('discard',discarded);
assert(!JSON.parse(notesCache)[discarded]);
console.log('Pass: page fold, structured and draft Markdown, formatting, tasks, published draft reconciliation and discard.');
