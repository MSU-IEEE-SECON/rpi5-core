"""The dashboard's Demo page (/demo): one card per rubric requirement, with live measurements
where the rover can make them, and buttons to record each trial (kept in ~/rover_data/trials.json)."""

DEMO_PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Rover Demo Trials</title>
<style>
:root{--bg:#f4f5f7;--card:#fff;--ink:#1d2330;--mute:#6b7385;--line:#dde1e8;--ok:#1f9d55;--warn:#c98a00;--bad:#d23b3b;--acc:#2f6fdb}
@media (prefers-color-scheme:dark){:root{--bg:#12151b;--card:#1b2029;--ink:#e6e9ef;--mute:#8d96a8;--line:#2c3340}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.4 system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
header{display:flex;align-items:center;gap:12px;padding:12px 16px;flex-wrap:wrap}h1{font-size:18px;margin:0}
a{color:var(--acc)}.pill{padding:3px 10px;border-radius:99px;background:var(--card);border:1px solid var(--line);font-size:12px}
main{padding:0 16px 24px;max-width:1300px}h2{font-size:13px;text-transform:uppercase;letter-spacing:.04em;color:var(--mute);margin:18px 0 8px}
.cards{display:grid;grid-template-columns:repeat(auto-fill,minmax(380px,1fr));gap:12px}
@media (max-width:440px){.cards{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px}
.top{display:flex;gap:8px;align-items:baseline}.id{font-weight:700}.req{color:var(--mute);font-size:13px;margin:4px 0 8px}
.bar{height:6px;background:var(--line);border-radius:3px;overflow:hidden;margin:6px 0}.bar i{display:block;height:100%;background:var(--acc)}
.stat{font-size:13px}.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}
button{font:inherit;padding:7px 10px;border-radius:8px;border:1px solid var(--line);background:var(--bg);color:var(--ink);cursor:pointer}
button:hover{border-color:var(--acc)}button:disabled{opacity:.45;cursor:default}.pass{border-color:var(--ok)}.fail{border-color:var(--bad)}
input,select{font:inherit;padding:6px;border-radius:6px;border:1px solid var(--line);background:var(--bg);color:var(--ink);width:5.5em}
.row{display:flex;gap:6px;flex-wrap:wrap;align-items:center;margin:6px 0}.live{font:12px ui-monospace,Consolas,monospace;color:var(--mute)}
.hist{font:12px ui-monospace,Consolas,monospace;margin-top:6px;max-height:84px;overflow:auto}
</style></head><body>
<header><h1>Demo trials</h1><a class="pill" href="/">&larr; Dashboard</a>
<a class="pill" href="/files/demo_results.js">Export for website (demo_results.js)</a>
<a class="pill" href="/files/trials.json">Download all trials</a><span class="pill" id="conn">connecting…</span></header>
<main id="main"></main>
<script>
const $=id=>document.getElementById(id);let D=null,built=false;const sw={};
async function j(u,o){const r=await fetch(u,o);return r.json()}
async function op(b){const r=await j('/api/demo',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b)});
 if(!r.ok)alert(r.msg);await poll();return r}
const add=(req,ok,data)=>op({op:'add',req,ok,data});
const num=id=>parseFloat($(id).value);
function stopwatch(id){if(!sw[id]){sw[id]=performance.now();$(id+'-sw').textContent='Stop';tick(id)}
 else{const s=(performance.now()-sw[id])/1000;sw[id]=0;$(id+'-sw').textContent='Start';$(id+'-s').value=s.toFixed(2)}}
function tick(id){if(!sw[id])return;$(id+'-s').value=((performance.now()-sw[id])/1000).toFixed(1);requestAnimationFrame(()=>tick(id))}
const SW=id=>`<button id="${id}-sw" onclick="stopwatch('${id}')">Start</button> <input id="${id}-s" type="number" step="0.01"> s`;
const PF=(id,data)=>`<button class="pass" onclick="add('${id}',true,${data})">Pass</button> <button class="fail" onclick="add('${id}',false,${data})">Fail</button>`;
const CTL={
 lap:r=>r.id!=='A1'?'<div class="req">Recorded together with A1 (one form per run).</div>':
  `<div class="live" id="run-live"></div><div class="row">Collisions <input id="lap-col" type="number" value="0" min="0">
  <label><input id="lap-pit" type="checkbox" style="width:auto"> pit stop correct</label>
  <button onclick="recLap()">Record run (A1 + A2)</button></div>`,
 loc:r=>`<div class="row">Measured centre x <input id="loc-x" type="number" step="0.1" value="40.1"> y <input id="loc-y" type="number" step="0.1" value="20"> in, heading <input id="loc-th" type="number" value="90"> deg</div>
  <div class="row"><button onclick="measure()">Measure with the LiDAR</button><span class="live" id="loc-out"></span></div>
  <div class="row"><button id="loc-rec" onclick="recLoc()" disabled>Record</button></div>`,
 detect:r=>`<div class="row"><label><input id="det-board" type="checkbox" checked style="width:auto"> on the board (measure the start in A3 first: walls are then ignored)</label></div>
  <div class="row"><button onclick="op({op:'detect_start',board:$('det-board').checked})">Start counting</button>
  <button onclick="detStop()">Stop</button><span class="live" id="det-live"></span></div>
  <div class="row"><span class="live" id="det-out"></span><button id="det-rec" onclick="recDet()" disabled>Record</button></div>`,
 flag:r=>`<div class="row"><label><input id="flag-on" type="checkbox" style="width:auto" onchange="op({op:'flag_mode',on:this.checked})"> start on the flag (then press AUTO, raise the flag)</label></div>
  <div class="live" id="flag-live"></div><div class="row">Raise to moving (stopwatch/video) ${SW('flag')}</div>
  <div class="row"><button onclick="recFlag()">Record</button></div>`,
 tag:r=>`<div class="live" id="tag-live"></div><div class="row">Tag in front <select id="tag-truth"><option>1</option><option>2</option><option>3</option></select>
  camera to wall <input id="tag-dist" type="number" value="16" step="0.5"> in <button onclick="recTag()">Read + record</button></div>`,
 laptime:r=>`<div class="row">3 manual laps ${SW('d1')} + 30 s tire change</div><div class="row"><button onclick="recTime('D1','d1',${30},${165})">Record</button></div>`,
 pf:r=>`<div class="row">${r.id==='D3'?'Zone <input id="d3-zone" type="number" value="1">':''} ${PF(r.id,r.id==='D3'?"{zone:num('d3-zone')}":'{}')}</div>`,
 timed15:r=>`<div class="row">${SW(r.id)} <button class="pass" onclick="recTime('${r.id}','${r.id}',0,15)">Done</button> <button class="fail" onclick="add('${r.id}',false,{s:num('${r.id}-s')})">Failed</button></div>`,
 timed3:r=>`<div class="row">${SW(r.id)} <button class="pass" onclick="recTime('${r.id}','${r.id}',0,3)">Raised</button> <button class="fail" onclick="add('${r.id}',false,{s:num('${r.id}-s')})">Failed</button></div>`};
function build(){const m=$('main');let sub='',h='';
 for(const r of D.reqs){if(r.subsystem!==sub){if(sub)h+='</div>';sub=r.subsystem;h+=`<h2>${sub}</h2><div class="cards">`}
  h+=`<section class="card"><div class="top"><span class="id">${r.id}</span><span class="stat" id="st-${r.id}"></span></div>
  <div class="req">${r.text}</div><div class="bar"><i id="bar-${r.id}"></i></div>${CTL[r.kind](r)}
  <div class="hist" id="h-${r.id}"></div><div class="row"><button onclick="op({op:'undo',req:'${r.id}'})">Undo last</button></div></section>`}
 m.innerHTML=h+'</div>';built=true}
let lastLoc=null,lastDet=null;
async function measure(){$('loc-out').textContent='matching…';const r=await op({op:'localize',x_in:num('loc-x'),y_in:num('loc-y'),th_deg:num('loc-th')});
 if(!r.ok){$('loc-out').textContent=r.msg;return}lastLoc=r.msg;const m=r.msg;
 $('loc-out').innerHTML=`LiDAR: x ${m.x_in} y ${m.y_in} in, ${m.th_deg} deg (match ${m.q}). Error <b class="${m.ok?'ok':'bad'}">${m.err_in} in</b>`;$('loc-rec').disabled=false}
function recLoc(){const m=lastLoc;add('A3',m.ok,{meas:[num('loc-x'),num('loc-y'),num('loc-th')],est:[m.x_in,m.y_in,m.th_deg],err_in:m.err_in,q:m.q});$('loc-rec').disabled=true}
async function detStop(){const r=await op({op:'detect_stop'});if(!r.ok)return;lastDet=r.msg;const m=r.msg;
 $('det-out').innerHTML=`${m.seen} of ${m.scans} scans saw it (<b class="${m.ok?'ok':'bad'}">${(m.rate*100).toFixed(0)}%</b>), ${m.rmin_in??'-'} to ${m.rmax_in} in`;$('det-rec').disabled=false}
function recDet(){add('P1',lastDet.ok,lastDet);$('det-rec').disabled=true}
function recLap(){const col=parseInt($('lap-col').value)||0,pit=$('lap-pit').checked,run=D.run||{};
 add('A1',col===0,{collisions:col,secs:run.secs,states:run.states}).then(()=>add('A2',pit,{secs:run.secs}))}
function recFlag(){const s=num('flag-s'),lat=D.lap&&D.lap.flag_s;add('P2',s<=3.0,{s,detect_to_move:lat})}
function recTag(){const t=D.tags&&D.tags.tags||[],truth=parseInt($('tag-truth').value);const read=t.length?t[0].id:null;
 add('P3',read===truth,{truth,read,dist_in:num('tag-dist'),cam_dist_in:t.length?t[0].dist_in:null})}
function recTime(req,id,extra,lim){const s=num(id+'-s')+extra;add(req,s<=lim,{s:+s.toFixed(2)})}
function fmt(t){const d=Object.entries(t).filter(([k])=>!['ok','t','states'].includes(k)).map(([k,v])=>k+' '+JSON.stringify(v)).join(', ');
 return `<span class="${t.ok?'ok':'bad'}">${t.ok?'pass':'fail'}</span> ${new Date(t.t*1000).toLocaleTimeString()} ${d}`}
function update(){for(const r of D.reqs){const need=Math.round(r.need*100);
  $('st-'+r.id).innerHTML=`${r.done}/${r.planned} trials, ${r.passed} passed`+(r.rate===null?'':` = <b class="${r.rate>=r.need?'ok':'bad'}">${(r.rate*100).toFixed(0)}%</b>`)+` (need ${need}%)`+(r.met===null?'':r.met?' <b class="ok">MET</b>':' <b class="bad">NOT MET</b>');
  $('bar-'+r.id).style.width=Math.min(100,100*r.done/r.planned)+'%';$('h-'+r.id).innerHTML=r.trials.slice(-6).reverse().map(fmt).join('<br>')}
 const run=D.run||{};$('run-live').textContent=`Newest AUTO run: ${run.states?run.states.join(' > '):'none yet'}${run.secs?', done in '+run.secs+' s':''}`;
 if(run.states&&run.states.includes('PIT_STOP')&&!$('lap-pit').dataset.set){$('lap-pit').checked=true;$('lap-pit').dataset.set=1}
 const d=D.det;$('det-live').textContent=d?`counting: ${d.seen}/${d.n} scans, now ${d.last?(d.last/0.0254).toFixed(1)+' in':'no car'}`:(D.tracking?'pose known':'');
 const f=D.flag;$('flag-on').checked=D.start_on_flag;
 const lf=D.lflag;$('flag-live').textContent=`LiDAR: ${lf?(lf.raised?'RAISED':'lowered')+' ('+lf.pts+' pts ahead)':'no data (laps running?)'}; camera: ${f?(f.raised?'RAISED':'lowered')+' (green '+(f.green*100).toFixed(1)+'%)':'no data'}; rover: ${D.lap_state||'-'}${D.lap&&D.lap.flag_s!=null?'; flag seen to moving '+D.lap.flag_s+' s':''}`;
 const t=D.tags;$('tag-live').textContent=t?(t.tags.length?t.tags.map(x=>`tag ${x.id} at ~${x.dist_in} in (margin ${x.margin})`).join('; '):'no tag in view'):'no tag data (camera off?)'}
async function poll(){try{D=await j('/api/demo');if(!built)build();update();$('conn').textContent='connected'}catch(e){$('conn').textContent='no connection'}}
poll();setInterval(poll,1000);
</script></body></html>
"""
