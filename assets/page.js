'use strict';
// Markdown-it handles Markdown syntax. Raw HTML is disabled for shared records,
// imports, and local edits alike. Only this renderer creates interactive markup.
const experimentPages = (() => {
  const md = markdownit({html:false, breaks:true, linkify:false});
  const escape = md.utils.escapeHtml;
  const types = {
    jpg:'image/jpeg', jpeg:'image/jpeg', png:'image/png', webp:'image/webp',
    gif:'image/gif', avif:'image/avif', mp4:'video/mp4', webm:'video/webm',
    mov:'video/quicktime', m4v:'video/mp4', mp3:'audio/mpeg', wav:'audio/wav',
    ogg:'audio/ogg', m4a:'audio/mp4', flac:'audio/flac'
  };
  const accept = Object.keys(types).map(ext=>'.'+ext).join(',');
  const extension = src => src.split(/[?#]/)[0].match(/\.([a-z0-9]+)$/i)?.[1].toLowerCase();
  const localPattern = 'attachment:[0-9a-f]{32}\\.[a-z0-9]{2,5}';
  const local = new RegExp('^'+localPattern+'$');
  const dataPattern = 'data:('+[...new Set(Object.values(types))].join('|')+');base64,([A-Za-z0-9+/]+={0,2})';
  const dataURL = new RegExp('^'+dataPattern+'$');
  const ordinary = url => {
    if(!url || /[\x00-\x20\\]/.test(url) || url.startsWith('//'))return false;
    if(/^https?:\/\//i.test(url))return true;
    return !/^[^/?#]*:/.test(url) && !url.startsWith('/') && !/(^|\/)\.\.(\/|$)/.test(url);
  };
  const mediaURL = url => !!url && (local.test(url) || dataURL.test(url) || ordinary(url) && !url.startsWith('#'));
  md.validateLink = url => mediaURL(url) || ordinary(url) || /^mailto:/i.test(url);

  // A standalone download can carry the reviewed E01 files in its HTML.
  const resolve = src => Object.hasOwn(window.trackerFiles || {},src) ? window.trackerFiles[src] : src;
  md.renderer.rules.link_open = (tokens,i) => {
    const url = tokens[i].attrGet('href');
    if(!ordinary(url) && !/^mailto:/i.test(url))return '<a>';
    const download = /^evidence\/[\w-]+\/[\w.-]+$/i.test(url);
    const attrs = download ? ' download="'+escape(url.split('/').pop())+'"' :
      url.startsWith('#') ? '' : ' target="_blank" rel="noopener noreferrer"';
    return '<a href="'+escape(resolve(url))+'"'+attrs+'>';
  };
  function media(token,block){
    const src = token.attrGet('src'), title = token.attrGet('title');
    const alt = escape(token.content);
    if(!mediaURL(src))return alt;
    const ext=extension(src);
    const type = dataURL.exec(src)?.[1] || (Object.hasOwn(types,ext)?types[ext]:'image');
    const kind = type.split('/')[0];
    const ref = local.test(src) ? 'data-attachment="'+escape(src)+'"' : 'src="'+escape(resolve(src))+'"';
    const label = 'aria-label="'+(alt || kind)+'"';
    let tag;
    if(kind==='image'){
      const img = '<img '+ref+' alt="'+alt+'" loading="lazy" decoding="async" referrerpolicy="no-referrer">';
      tag = block ? '<button type="button" class="zoomImage" data-action="zoomImage" title="View full image" '+label+'>'+img+'</button>' : img;
    }else{
      const poster = kind==='video' && ordinary(title) ? ' poster="'+escape(resolve(title))+'"' : '';
      tag = '<'+kind+' controls preload="metadata" playsinline '+ref+poster+' '+label+'></'+kind+'>';
    }
    return block ? '<figure>'+tag+(alt?'<figcaption>'+alt+'</figcaption>':'')+'</figure>' : tag;
  }
  md.renderer.rules.image = (tokens,i)=>media(tokens[i],false);
  md.renderer.rules.table_open = ()=>'<div class="pageTable"><table>';
  md.renderer.rules.table_close = ()=>'</table></div>';
  md.renderer.rules.gallery = (tokens,i)=>'<div class="gallery">'+tokens[i].children.map(t=>media(t,true)).join('')+'</div>';
  md.renderer.rules.checkbox = (tokens,i)=>'<input type="checkbox" aria-label="Toggle task" data-line="'+tokens[i].meta.line+'"'+(tokens[i].meta.checked?' checked':'')+'> ';
  md.core.ruler.after('inline','page_blocks',state=>{
    const tokens=state.tokens;
    for(let i=1;i<tokens.length-1;i++){
      const t=tokens[i];
      if(t.type!=='inline'||tokens[i-1].type!=='paragraph_open')continue;
      const parts=t.children.filter(c=>!['softbreak','hardbreak'].includes(c.type)&&!(c.type==='text'&&!c.content.trim()));
      if(parts.length && parts.every(c=>c.type==='image')){
        t.type='gallery';t.children=parts;
        tokens[i-1].hidden=tokens[i+1].hidden=true;
      }else if(tokens[i-2]?.type==='list_item_open' && /^\[[ xX]\]\s+/.test(t.content) && t.children[0]?.type==='text'){
        const check=new state.Token('checkbox','input',0);
        check.meta={line:t.map[0],checked:t.content[1]!==' '};
        t.children[0].content=t.children[0].content.slice(4);
        t.children.unshift(check);
        tokens[i-2].attrSet('class','task');
      }
    }
  });
  function render(body){
    // Fold each section independently. Keep headings semantic inside summaries.
    const tokens=md.parse(body,{}), out=[], levels=[];
    for(const token of tokens){
      if(token.type==='heading_open' && token.level===0){
        while(levels.length && levels.at(-1)>=token.tag){
          out.push({type:'section_end'});levels.pop();
        }
        levels.push(token.tag);
        out.push({type:'section_start'});
      }
      out.push(token);
      if(token.type==='heading_close' && token.level===0)out.push({type:'summary_end'});
    }
    return md.renderer.render(out,md.options,{})+'</details>'.repeat(levels.length);
  }
  md.renderer.rules.section_start=()=>'<details class="pageSection" open><summary>';
  md.renderer.rules.summary_end=()=>'</summary>';
  md.renderer.rules.section_end=()=>'</details>';

  // Keep binary data out of localStorage and the editor. Each exported document
  // expands its own attachment URLs, so it can be opened in another browser.
  let dbPromise;
  function database(){
    if(!dbPromise)dbPromise=new Promise((resolve,reject)=>{
      const r=indexedDB.open('minialoha-media-v1',1);
      r.onupgradeneeded=()=>r.result.createObjectStore('files');
      r.onsuccess=()=>resolve(r.result);
      r.onerror=()=>reject(r.error);
    });
    return dbPromise;
  }
  async function fileStore(key,blob){
    const db=await database();
    return new Promise((resolve,reject)=>{
      const tx=db.transaction('files',blob?'readwrite':'readonly');
      const store=tx.objectStore('files');
      const request=blob?store.put(blob,key):store.get(key);
      tx.oncomplete=()=>request.result?resolve(request.result):reject(Error('Missing media'));
      tx.onabort=()=>reject(tx.error);
    });
  }
  async function attach(blob,ext){
    if(!Object.hasOwn(types,ext)||!blob.size)throw Error('Unsupported file');
    const id=Array.from(crypto.getRandomValues(new Uint8Array(16)),n=>n.toString(16).padStart(2,'0')).join('');
    const key='attachment:'+id+'.'+ext;
    await fileStore(key,blob.slice(0,blob.size,types[ext]));
    return key;
  }
  function data(blob){
    return new Promise((resolve,reject)=>{
      const reader=new FileReader();
      reader.onload=()=>resolve(reader.result);reader.onerror=()=>reject(reader.error);
      reader.readAsDataURL(blob);
    });
  }
  async function portable(body){
    const refs=new Set(body.match(new RegExp(localPattern,'g'))||[]);
    for(const key of refs)body=body.replaceAll(key,await data(await fileStore(key)));
    return body;
  }
  async function compact(body){
    const pattern=new RegExp('\\(('+dataPattern+')(?=\\s|\\))','g');
    const refs=new Map();
    for(const [,uri,mime] of body.matchAll(pattern)){
      if(refs.has(uri))continue;
      const ext=Object.keys(types).find(k=>types[k]===mime);
      const bytes=Uint8Array.from(atob(uri.split(',')[1]),c=>c.charCodeAt(0));
      refs.set(uri,await attach(new Blob([bytes],{type:mime}),ext));
    }
    return body.replace(pattern,(_,uri)=>'('+refs.get(uri));
  }
  const objectURLs=new Set();
  function release(){
    for(const url of objectURLs)URL.revokeObjectURL(url);
    objectURLs.clear();
  }
  function hydrate(container){
    for(const el of container.querySelectorAll('img,video,audio')){
      const failed=()=>{
        const warning=document.createElement('span');
        warning.className='mediaError';
        warning.textContent='Unable to load media · '+(el.alt||el.getAttribute('aria-label'));
        (el.closest('.zoomImage')||el).replaceWith(warning);
      };
      el.onerror=failed;
      if(el.dataset.attachment){
        fileStore(el.dataset.attachment).then(blob=>{
          if(!el.isConnected)return;
          el.src=URL.createObjectURL(blob);objectURLs.add(el.src);
        }).catch(failed);
      }
    }
  }
  return {render,mediaURL,accept,extension,attach,portable,compact,hydrate,release};
})();
