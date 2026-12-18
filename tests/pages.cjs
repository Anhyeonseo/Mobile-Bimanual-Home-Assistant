// Node 20+. Exercise the actual renderer and browser attachment protocol offline.
const assert=require('node:assert/strict');
const fs=require('node:fs'), vm=require('node:vm'), path=require('node:path');
const read=file=>fs.readFileSync(path.resolve(__dirname,'..',file),'utf8');
const get=file=>JSON.parse(read(file));
const stored=new Map();
const indexedDB={
  open(){
    const request={result:{transaction(){
      const tx={objectStore:()=>({
        get:key=>({result:stored.get(key)}),
        put:(blob,key)=>{stored.set(key,blob);return {result:key}}
      })};
      queueMicrotask(()=>tx.oncomplete());return tx;
    }}};
    queueMicrotask(()=>request.onsuccess());return request;
  }
};
class FileReader{
  async readAsDataURL(blob){
    this.result='data:'+blob.type+';base64,'+Buffer.from(await blob.arrayBuffer()).toString('base64');
    this.onload();
  }
}
const context={window:{},crypto:require('node:crypto').webcrypto,Blob,FileReader,atob,indexedDB,URL};
vm.createContext(context);
const exec=code=>vm.runInContext(code,context);
exec(read('assets/markdown-it.min.js'));
const page=exec(read('assets/page.js')+';experimentPages');
const html=read('index.html');
const seed=JSON.parse(html.match(/<script id="seed"[^>]*>([^<]+)<\/script>/)[1]);
assert.deepEqual(seed.map(r=>r.id).slice(0,3),['E00','E01','E02']);
assert.deepEqual(seed.find(r=>r.id==='E01'),get('_data/records/E01.json'));
const body=get('_data/records/E01.json').body;
const e01=page.render(body);
for(const f of fs.readdirSync(path.resolve(__dirname,'../evidence/E01'))){
  if(f==='index.html')continue;
  assert(e01.includes('evidence/E01/'+f),f);
}
assert(!e01.includes('index.html'));
assert.match(e01,/<video controls [^>]+poster="evidence\/E01\/replay-poster.jpg"/);
assert.match(e01,/graph-before\.png[^\n]+<\/figure><figure>[^\n]+graph-after\.png/);
assert.equal((e01.match(/<tr>/g)||[]).length,8);
assert.match(e01,/<a href="#map\/E02\/setup"/);
assert.equal((e01.match(/<img /g)||[]).length,4);
assert.equal((e01.match(/<details/g)||[]).length,(e01.match(/<\/details>/g)||[]).length);
const sample=page.render('# Title\n\n**bold** _italic_ ~~past~~\n\n- [x] done\n- [ ] test\n\n> quote\n\n```py\nx = 1\n```\n\n## Section\n\n![Audio](a.mp3)\n![Video](v.WEBM?t=5)\n\n[Link](https://example.com)');
for(const tag of ['<h1>Title','<strong>bold','<em>italic','<s>past','data-line="4" checked','data-line="5"','<blockquote>','<pre><code','<details','<audio controls','<video controls','rel="noopener noreferrer"'])assert(sample.includes(tag),tag);
for(const url of ['javascript:alert(1)','data:text/html;base64,SGk=','data:image/svg+xml;base64,SGk=','file:///tmp/test','//example.com/x','vbscript:alert(1)','javascript&#58;alert(1)']){
  const result=page.render('[link]('+url+') ![alt]('+url+')');
  assert(!/<(?:a |img |video |audio )/.test(result),result);
}
assert.doesNotMatch(page.render('<iframe src="abc"></iframe>\n<script>evil()</script>\n![<video>](safe.png)'),/<script|<iframe|<video/);
assert.doesNotThrow(()=>page.render('![test](data.constructor)'));
assert.match(page.render('![safe](image.png "title")'),/alt="safe"/);
context.window.trackerFiles={'evidence/E01/relocation-replay.mp4':'data:video/mp4;base64,YWJj'};
assert.match(page.render(body),/src="data:video\/mp4;base64,YWJj"/);
(async()=>{
  const png=await page.attach(new Blob(['hello']),'png');
  const mp4=await page.attach(new Blob(['world']),'mp4');
  const md='![photo]('+png+')\n![movie]('+mp4+' "poster.png")';
  assert.match(page.render(md),/data-attachment="attachment:/);
  const result=await page.portable(md);
  assert.match(result,/data:image\/png;base64,aGVsbG8=/);
  assert.match(result,/data:video\/mp4;base64,d29ybGQ=/);
  assert.match(page.render(result),/<video controls[^>]+poster="poster.png"/);
  stored.clear();
  const compact=await page.compact(result);
  assert(!compact.includes('base64'));
  assert.equal(await page.portable(compact),result);
  await assert.rejects(page.portable(md),/Missing media/);
  await assert.rejects(page.attach(new Blob(['unsafe']),'html'),/Unsupported/);
  console.log('Pass: inline E01 evidence, heading folds, Markdown, tasks, safe links, portable media round trip and missing storage.');
})().catch(err=>{console.error(err);process.exitCode=1});
