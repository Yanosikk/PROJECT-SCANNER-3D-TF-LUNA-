// Strona WWW skanera (wszystko w jednym pliku, bez internetu/CDN). Podglad 3D = wlasny renderer na <canvas>.
#pragma once
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="pl"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Skaner LiDAR</title>
<style>
:root{--bg:#0f1419;--pn:#1a2129;--ln:#2a333d;--tx:#e6edf3;--mu:#8b98a5;--ac:#2f81f7;--ok:#3fb950;--er:#f85149}
*{box-sizing:border-box}body{margin:0;font:14px system-ui,"Segoe UI",sans-serif;background:var(--bg);color:var(--tx)}
a{color:#58a6ff}
header{display:flex;align-items:center;gap:10px;padding:10px 16px;border-bottom:1px solid var(--ln);flex-wrap:wrap}
header h1{font-size:18px;margin:0 6px 0 0;font-weight:600}
.dot{width:10px;height:10px;border-radius:50%;background:var(--er)}.dot.on{background:var(--ok)}
main{display:grid;grid-template-columns:350px 1fr;gap:12px;padding:12px;height:calc(100vh - 52px)}
@media(max-width:850px){main{grid-template-columns:1fr;height:auto}#view{height:70vh}}
.side{display:flex;flex-direction:column;gap:12px;overflow:auto}
.card{background:var(--pn);border:1px solid var(--ln);border-radius:10px;padding:12px}
.card h2{font-size:12px;text-transform:uppercase;letter-spacing:.06em;color:var(--mu);margin:0 0 8px;font-weight:600}
.grid{display:grid;grid-template-columns:auto 1fr;gap:5px 10px}.grid b{font-weight:600;text-align:right;font-variant-numeric:tabular-nums}
.btns{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
button{background:#2a333d;color:var(--tx);border:1px solid #3a444f;border-radius:8px;padding:9px 6px;font:inherit;cursor:pointer}
button:hover{background:#34404c}button:disabled{opacity:.4;cursor:default}
button.pri{background:var(--ac);border-color:var(--ac)}button.stop{background:#b62324;border-color:#da3633;font-weight:600}
.form{display:grid;grid-template-columns:auto repeat(3,1fr);gap:6px;align-items:center}
.form span{color:var(--mu);font-size:12px;text-align:center}
input,select{width:100%;background:#0d1117;color:var(--tx);border:1px solid #3a444f;border-radius:6px;padding:6px;font:inherit}
.bar{height:8px;background:#0d1117;border-radius:4px;overflow:hidden;margin:10px 0 4px}.bar div{height:100%;width:0;background:var(--ac);transition:width .3s}
.mu{color:var(--mu);font-size:12px}
#view{position:relative;background:#0b0f14;border:1px solid var(--ln);border-radius:10px;overflow:hidden;min-height:300px}
#cv{width:100%;height:100%;display:block;touch-action:none;cursor:grab}
.tools{position:absolute;top:8px;left:8px;right:8px;display:flex;gap:6px;flex-wrap:wrap;pointer-events:none}
.tools>*{pointer-events:auto;width:auto;padding:5px 9px;font-size:12px;background:rgba(26,33,41,.9)}
#info{position:absolute;bottom:8px;left:10px;right:10px;color:var(--mu);font-size:12px;pointer-events:none}
#log{height:120px;overflow:auto;font:12px ui-monospace,Consolas,monospace;background:#0d1117;border-radius:6px;padding:6px;white-space:pre-wrap}
.badge{padding:2px 9px;border-radius:10px;font-size:12px;background:#2a333d}.badge.ok{background:#1f4d2b;color:#7ee787}.badge.wa{background:#4d3a12;color:#e3b341}
.tabs{display:flex;gap:4px;margin-left:12px}.tabs button{padding:6px 14px;border-radius:8px 8px 0 0;background:transparent;border-color:transparent;color:var(--mu)}
.tabs button.on{background:var(--pn);border-color:var(--ln);color:var(--tx)}
[hidden]{display:none!important}
#tabTest{display:grid;grid-template-columns:minmax(320px,1.4fr) minmax(300px,1fr);gap:12px;padding:12px;align-content:start}
@media(max-width:850px){#tabTest{grid-template-columns:1fr}}
.big{font-size:76px;font-weight:700;line-height:1;font-variant-numeric:tabular-nums}.big small{font-size:28px;color:var(--mu);font-weight:500}
.row{display:flex;gap:8px;align-items:center;flex-wrap:wrap}
.jog{display:grid;grid-template-columns:repeat(5,1fr);gap:6px}
#plot{width:100%;height:230px;display:block;background:#0d1117;border-radius:6px;margin-top:10px}
#optoBox{font-size:22px;font-weight:700;text-align:center;padding:18px;border-radius:8px;background:#2a333d}
#optoBox.blk{background:#4d3a12;color:#e3b341}#optoBox.clr{background:#1f4d2b;color:#7ee787}
#raw{height:260px;overflow:auto;font:12px ui-monospace,Consolas,monospace;background:#0d1117;border-radius:6px;padding:6px;white-space:pre-wrap;margin-top:8px}
input[type=range]{padding:0}
</style></head><body>
<header><span class="dot" id="conn" title="połączenie ze skanerem"></span><h1>Skaner LiDAR</h1>
<span class="badge" id="st">brak połączenia</span><span class="badge" id="hm">nie zbazowany</span>
<div class="tabs"><button id="tS" class="on">Skan</button><button id="tT">Tester</button></div>
<span class="mu" id="ip" style="margin-left:auto"></span></header>
<main id="tabScan">
<div class="side">
 <div class="card"><h2>Sterowanie</h2>
  <div class="btns"><button id="bH">Bazuj</button><button id="bS" class="pri">Start</button><button id="bX" class="stop">Stop</button><button id="bK">Parkuj</button></div>
  <div class="bar"><div id="pb"></div></div><div class="mu" id="prog">Brak skanu</div>
 </div>
 <div class="card"><h2>Stan na żywo</h2><div class="grid">
  <span>Luna</span><b id="lu">—</b><span>Transoptor</span><b id="op">—</b>
  <span>Pan</span><b id="pa">—</b><span>Tilt</span><b id="ti">—</b><span>Silnik</span><b id="mo">—</b></div></div>
 <div class="card"><h2>Ustawienia skanu</h2>
  <div class="form"><span></span><span>od</span><span>do</span><span>krok</span>
   <label>Pan [°]</label><input id="p0" type="number" step="any"><input id="p1" type="number" step="any"><input id="dp" type="number" step="any">
   <label>Tilt [°]</label><input id="t0" type="number" step="1"><input id="t1" type="number" step="1"><input id="dt" type="number" step="1"></div>
  <div class="form" style="grid-template-columns:1fr 1fr;margin-top:8px">
   <label>Próbek na punkt</label><input id="n" type="number" min="1" max="20">
   <label>Pauza przed pomiarem [ms]</label><input id="se" type="number" min="0" max="1000">
   <label>Tryb</label><select id="md"><option value="0">wiersze – dokładniej</option><option value="1">kolumny – serwo przemiata</option></select>
   <label>Bazuj przed skanem</label><select id="ah"><option value="1">zawsze</option><option value="0">tylko gdy trzeba</option></select></div>
  <div class="mu" style="margin:10px 0 4px">Filtr pomiaru (punkt = mediana próbek)</div>
  <div class="form" style="grid-template-columns:1fr 1fr">
   <label>Odrzuć echo poniżej</label><input id="ma" type="number" min="0" max="30000">
   <label>Echo „pewne” od</label><input id="oa" type="number" min="0" max="60000">
   <label>Odległość min [cm]</label><input id="dn" type="number" min="0" max="1200">
   <label>Odległość max [cm]</label><input id="dx" type="number" min="1" max="1200"></div>
  <div class="mu" id="est" style="margin-top:8px"></div>
 </div>
 <div class="card"><h2>Ruch ręczny</h2><div class="form" style="grid-template-columns:auto 1fr auto">
   <label>Pan [°]</label><input id="mp" type="number" value="0"><button id="bP">Jedź</button>
   <label>Tilt [°]</label><input id="mt" type="number" value="0"><button id="bT">Jedź</button></div></div>
 <div class="card"><h2>Pobierz chmurę punktów</h2><div class="btns" style="grid-template-columns:1fr 1fr">
   <button id="dC">CSV</button><button id="dP">PLY</button></div>
   <div class="mu" style="margin-top:6px">Z przeglądarki: punkty widoczne w podglądzie (kolumna „pewny” 1/0). Kopia z pamięci skanera (wszystkie): <a href="/scan.csv">CSV</a> · <a href="/scan.ply">PLY</a></div></div>
 <div class="card"><h2>Komunikaty</h2><div id="log"></div></div>
</div>
<div id="view"><canvas id="cv"></canvas>
 <div class="tools"><select id="cm"><option value="z">kolor: wysokość</option><option value="d">kolor: odległość</option><option value="a">kolor: siła echa</option><option value="q">kolor: pewność</option></select>
 <select id="sh"><option value="1">pokaż niepewne</option><option value="0">ukryj niepewne</option></select>
 <select id="ps"><option value="1">punkt 1 px</option><option value="2" selected>punkt 2 px</option><option value="3">punkt 3 px</option></select>
 <button id="vT">Z góry</button><button id="vF">Z boku</button><button id="vR">Dopasuj</button></div>
 <div id="info"></div></div>
</main>
<main id="tabTest" hidden>
 <div class="card" style="grid-row:span 2"><h2>TF-Luna na żywo</h2>
  <div class="big" id="tD">—<small> cm</small></div>
  <div class="row" style="margin-top:8px"><span class="badge" id="tQ">—</span><span>echo <b id="tA">—</b></span><span>temperatura <b id="tC">—</b></span><span class="mu" id="tR"></span></div>
  <canvas id="plot"></canvas>
  <div class="row" style="margin-top:8px"><span class="mu">— odległość [cm]</span><span class="mu" style="color:#e3b341">— echo</span>
   <select id="pW" style="width:auto;margin-left:auto"><option value="200">10 s</option><option value="600" selected>30 s</option><option value="1200">60 s</option></select>
   <button id="pP" style="width:auto">Pauza</button><button id="pC" style="width:auto">Wyczyść</button></div>
  <div class="mu" style="margin-top:6px">Echo poniżej 100 albo 65535 = pomiar niewiarygodny (za słabo / przesterowane). Lustro i ekran często dają skoki albo za dużą odległość.</div>
 </div>
 <div class="card"><h2>Transoptor</h2><div id="optoBox">—</div></div>
 <div class="card"><h2>Serwo (tilt)</h2>
  <div class="row"><input type="range" id="sR" min="0" max="180" value="90" style="flex:1"><b id="sV" style="width:70px;text-align:right">90°</b></div>
  <div class="btns" style="grid-template-columns:repeat(5,1fr);margin-top:8px"><button data-s="0">0</button><button data-s="45">45</button><button data-s="90">90 (poziom)</button><button data-s="135">135</button><button data-s="180">180</button></div>
  <div class="mu" style="margin-top:6px">Kąt serwa wprost (90 = Luna poziomo). Skan używa zakresu 20–160.</div>
 </div>
 <div class="card"><h2>Silnik (pan)</h2>
  <div class="row"><button id="eOn" class="pri" style="width:auto">Włącz (trzymaj)</button><button id="eOff" style="width:auto">Wyłącz</button>
   <span style="margin-left:auto">stan: <b id="mS">—</b></span></div>
  <div class="row" style="margin:8px 0"><span>pozycja: <b id="mP">—</b></span>
   <select id="mV" style="width:auto;margin-left:auto"><option value="300">szybko</option><option value="500" selected>normalnie</option><option value="1000">wolno</option><option value="3000">bardzo wolno</option></select></div>
  <div class="jog"><button data-j="-90">−90°</button><button data-j="-10">−10°</button><button data-j="-1">−1°</button><button data-k="-10">−10 kr.</button><button data-k="-1">−1 krok</button>
   <button data-k="1">+1 krok</button><button data-k="10">+10 kr.</button><button data-j="1">+1°</button><button data-j="10">+10°</button><button data-j="90">+90°</button></div>
  <div class="btns" style="grid-template-columns:1fr 1fr;margin-top:8px"><button id="mH">Bazuj</button><button id="mX" class="stop">Stop</button></div>
  <div class="mu" style="margin-top:6px">3200 kroków = obrót. Ruch nigdy poza ±180° (przewody); bez bazowania liczone od pozycji przy włączeniu.</div>
 </div>
 <div class="card" style="grid-column:1/-1"><h2>Surowy log</h2>
  <div class="row"><input id="cI" placeholder="komenda, np. R, O, J 100, A 90, ?" style="flex:1"><button id="cB" style="width:auto">Wyślij</button>
   <label class="mu"><input type="checkbox" id="rL" style="width:auto"> ramki Luny</label><label class="mu"><input type="checkbox" id="rS" style="width:auto"> status</label>
   <label class="mu"><input type="checkbox" id="rP" style="width:auto"> pauza</label><button id="rC" style="width:auto">Wyczyść</button></div>
  <div id="raw"></div></div>
</main>
<script>
const $=i=>document.getElementById(i);
const F=['p0','p1','dp','t0','t1','dt','n','md','se','ah','ma','oa','dn','dx'];
const DEF={p0:-180,p1:180,dp:1,t0:-30,t1:60,dt:2,n:3,md:0,se:30,ah:1,ma:100,oa:500,dn:20,dx:800};
let cfg={lat:0.0477,fwd:0.0115,cap:0,tl:70,spd:3200/360},busy=false,ws=null;
let saved={};try{saved=JSON.parse(localStorage.skaner||'{}')}catch(e){}
F.forEach(k=>{const e=$(k);e.value=saved[k]??DEF[k];e.addEventListener('input',()=>{const o={};F.forEach(j=>o[j]=$(j).value);localStorage.skaner=JSON.stringify(o);est()})});

function fmtT(s){s=Math.max(0,Math.round(s));return s>=3600?`${Math.floor(s/3600)} h ${Math.floor(s%3600/60)} min`:s>=60?`${Math.floor(s/60)} min ${s%60} s`:`${s} s`}
function est(){const v=k=>parseFloat($(k).value);
 const np=Math.floor((v('p1')-v('p0'))/v('dp')+1e-3)+1,nt=Math.floor((v('t1')-v('t0'))/v('dt')+1e-3)+1;
 if(!(np>0&&nt>0)||v('dp')<1/cfg.spd||v('dt')<1){$('est').textContent='Złe zakresy (krok pan ≥ 0,12°, krok tilt ≥ 1°, od ≤ do)';return}
 const tot=np*nt,ms=v('se')+(v('n')+1)*10+20+(v('md')==0?v('dp')*cfg.spd*2.4:48);
 $('est').textContent=`${np} × ${nt} = ${tot} punktów, ok. ${fmtT(tot*ms/1000)}`+(Math.abs(v('t0'))>cfg.tl||Math.abs(v('t1'))>cfg.tl?` · tilt obcięty do ±${cfg.tl}°`:'');}
function log(t){const l=$('log');l.textContent+=new Date().toLocaleTimeString()+'  '+t+'\n';if(l.textContent.length>9000)l.textContent=l.textContent.slice(-7000);l.scrollTop=l.scrollHeight}

function connect(){
 ws=new WebSocket(`ws://${location.hostname||'192.168.4.1'}:81/`);
 ws.onopen=()=>{$('conn').classList.add('on');log('Połączono ze skanerem');ws.send(tester?'Q 1':'Q 0')};
 ws.onclose=()=>{$('conn').classList.remove('on');$('st').textContent='brak połączenia';$('st').className='badge';setTimeout(connect,2000)};
 ws.onmessage=e=>{let m;try{m=JSON.parse(e.data)}catch(x){return}
  if(m.t!='p'&&(m.t!='l'||$('rL').checked)&&(m.t!='s'||$('rS').checked))rawLog(e.data);
  if(m.t=='s')status(m);else if(m.t=='l')live(m);else if(m.t=='p')addPts(m.d);else if(m.t=='new')clearPts();else if(m.t=='m')log(m.m);else if(m.t=='c'){cfg=m;est()}};
}
function send(c){if(ws&&ws.readyState==1)ws.send(c);else log('Brak połączenia ze skanerem')}
function status(s){busy=s.st!='GOTOWY';
 $('st').textContent=s.st;$('st').className='badge '+(busy?'wa':'ok');
 $('hm').textContent=s.h?'zbazowany':'nie zbazowany';$('hm').className='badge '+(s.h?'ok':'wa');
 $('lu').textContent=s.lok?(s.a>=100?`${s.d} cm (echo ${s.a}, ${Math.round(s.tc)}°C)`:`brak echa (${s.a})`):'brak ramek z Luny';
 $('op').textContent=s.o?'zasłonięty (1)':'odsłonięty (0)';
 $('pa').textContent=s.pan.toFixed(2)+'°';$('ti').textContent=s.tilt.toFixed(0)+'°'+(s.sv?'':' (serwo luzem)');
 $('mo').textContent=s.m?'włączony':'wyłączony (cisza)';$('ip').textContent=s.ip?'adres: '+s.ip:'';
 ['bS','bH','bK','bP','bT'].forEach(i=>$(i).disabled=busy);
 $('pb').style.width=(s.tot?100*Math.min(1,s.n/s.tot):0).toFixed(1)+'%';
 $('prog').textContent=s.tot?`${s.n} / ${s.tot} punktów · ${fmtT(s.el)}`+(s.st=='SKAN'&&s.n>0?` · zostało ok. ${fmtT(s.el*(s.tot-s.n)/s.n)}`:''):'Brak skanu';
 $('mS').textContent=s.m?(s.hold?'włączony (trzyma)':'włączony'):'wyłączony';$('mP').textContent=`${s.ps} kroków = ${s.pan.toFixed(2)}°`+(s.h?'':' (bez bazowania)');
 ['eOn','eOff','mH'].concat([...document.querySelectorAll('[data-j],[data-k]')]).forEach(b=>(typeof b=='string'?$(b):b).disabled=busy);
 if(!sDrag&&s.sv){$('sR').value=s.sa;$('sV').textContent=s.sa+'°'}}
$('bH').onclick=()=>send('H');$('bX').onclick=()=>send('X');$('bK').onclick=()=>send('K');
$('bS').onclick=()=>send('S '+F.map(k=>$(k).value||DEF[k]).join(' '));
$('bP').onclick=()=>send('P '+$('mp').value);$('bT').onclick=()=>send('T '+$('mt').value);

// ---- tester ----
let tester=false,sDrag=false,sLast=0,sTimer=null,plotPause=false;const PD=[],PA2=[];
function tab(t){tester=t;$('tabScan').hidden=t;$('tabTest').hidden=!t;$('tS').classList.toggle('on',!t);$('tT').classList.toggle('on',t);
 if(ws&&ws.readyState==1)ws.send(t?'Q 1':'Q 0');if(t)plotSize();else resize()}
$('tS').onclick=()=>tab(false);$('tT').onclick=()=>tab(true);
function rawLog(t){if($('rP').checked)return;const r=$('raw');r.textContent+=new Date().toLocaleTimeString()+'  '+t+'\n';
 if(r.textContent.length>20000)r.textContent=r.textContent.slice(-15000);r.scrollTop=r.scrollHeight}
function live(m){const ok=m.ok&&m.a>=100&&m.a!=65535;
 $('tD').innerHTML=(m.ok?m.d:'—')+'<small> cm</small>';$('tD').style.color=ok?'':'#f85149';
 $('tA').textContent=m.ok?m.a:'—';$('tC').textContent=m.ok?m.tc.toFixed(1)+' °C':'—';
 $('tQ').textContent=!m.ok?'brak ramek z Luny':m.a==65535?'przesterowane':m.a<100?'za słabe echo':'pomiar OK';$('tQ').className='badge '+(ok?'ok':'wa');
 $('optoBox').textContent=m.o?'ZASŁONIĘTY (1)':'odsłonięty (0)';$('optoBox').className=m.o?'blk':'clr';
 if(!plotPause&&m.ok){PD.push(m.d);PA2.push(m.a);const w=+$('pW').value;while(PD.length>w){PD.shift();PA2.shift()}drawPlot()}}
const pc=$('plot'),pctx=pc.getContext('2d');
function plotSize(){const r=pc.getBoundingClientRect();pc.width=Math.max(100,r.width|0);pc.height=Math.max(100,r.height|0);drawPlot()}
new ResizeObserver(()=>{if(tester)plotSize()}).observe(pc);
function drawPlot(){const W2=pc.width,H2=pc.height,w=+$('pW').value;pctx.clearRect(0,0,W2,H2);if(!PD.length)return;
 let lo=Math.min(...PD),hi=Math.max(...PD);if(hi-lo<10){const m=(hi+lo)/2;lo=m-5;hi=m+5}const pad=(hi-lo)*0.1;lo-=pad;hi+=pad;
 const amax=Math.max(200,...PA2),xs=i=>W2-(PD.length-1-i)*W2/(w-1),yd=v=>H2-(v-lo)/(hi-lo)*H2,ya=v=>H2-v/amax*H2*0.95;
 pctx.strokeStyle='#2a333d';pctx.fillStyle='#8b98a5';pctx.font='11px sans-serif';pctx.lineWidth=1;
 for(let g=0;g<=4;g++){const v=lo+(hi-lo)*g/4,y=yd(v);pctx.beginPath();pctx.moveTo(0,y);pctx.lineTo(W2,y);pctx.stroke();pctx.fillText(v.toFixed(0)+' cm',4,y-2)}
 pctx.strokeStyle='rgba(227,179,65,.7)';pctx.beginPath();PA2.forEach((v,i)=>i?pctx.lineTo(xs(i),ya(v)):pctx.moveTo(xs(i),ya(v)));pctx.stroke();
 pctx.strokeStyle='#58a6ff';pctx.lineWidth=2;pctx.beginPath();PD.forEach((v,i)=>i?pctx.lineTo(xs(i),yd(v)):pctx.moveTo(xs(i),yd(v)));pctx.stroke();
 pctx.fillStyle='#e3b341';pctx.fillText('echo max '+amax,W2-90,12)}
$('pP').onclick=()=>{plotPause=!plotPause;$('pP').textContent=plotPause?'Wznów':'Pauza'};$('pC').onclick=()=>{PD.length=0;PA2.length=0;drawPlot()};
$('pW').onchange=drawPlot;
function servoSend(v){$('sV').textContent=v+'°';const now=Date.now();clearTimeout(sTimer);
 if(now-sLast>80){sLast=now;send('A '+v)}else sTimer=setTimeout(()=>{sLast=Date.now();send('A '+v)},80)}
$('sR').addEventListener('input',e=>{sDrag=true;servoSend(e.target.value)});$('sR').addEventListener('change',e=>{sDrag=false;servoSend(e.target.value)});
document.querySelectorAll('[data-s]').forEach(b=>b.onclick=()=>{$('sR').value=b.dataset.s;servoSend(b.dataset.s)});
document.querySelectorAll('[data-j],[data-k]').forEach(b=>b.onclick=()=>{const st=b.dataset.k?+b.dataset.k:Math.round(+b.dataset.j*cfg.spd);send(`J ${st} ${$('mV').value}`)});
$('eOn').onclick=()=>send('E 1');$('eOff').onclick=()=>send('E 0');$('mH').onclick=()=>send('H');$('mX').onclick=()=>send('X');
$('cB').onclick=()=>{const c=$('cI').value.trim();if(c){rawLog('>> '+c);send(c);$('cI').value=''}};$('cI').addEventListener('keydown',e=>{if(e.key=='Enter')$('cB').click()});
$('rC').onclick=()=>$('raw').textContent='';

// ---- chmura punktów ----
let N=0,CAP=0,raw=0,nU=0,X,Y,Z,PA,TI,DM,AM,QU,zmin=1e9,zmax=-1e9,dmax=1;
function ensure(n){if(n<=CAP)return;let c=Math.max(8192,CAP*2);while(c<n)c*=2;
 const g=a=>{const b=new Float32Array(c);if(a)b.set(a.subarray(0,N));return b};
 X=g(X);Y=g(Y);Z=g(Z);PA=g(PA);TI=g(TI);DM=g(DM);AM=g(AM);QU=g(QU);CAP=c}
function xyz(p,t,d){const pr=p*Math.PI/180,tr=t*Math.PI/180,r=cfg.fwd+d,ct=Math.cos(tr),cp=Math.cos(pr),sp=Math.sin(pr);
 return[-sp*cfg.lat+ct*cp*r,cp*cfg.lat+ct*sp*r,Math.sin(tr)*r]}
function clearPts(){N=0;raw=0;nU=0;zmin=1e9;zmax=-1e9;dmax=1;dirty=true;fitNext=true;info()}
let fitNext=true;
function addPts(d){ensure(N+d.length/5);
 for(let k=0;k+4<d.length;k+=5){raw++;const mm=d[k+2],a=d[k+3];if(!(mm>0))continue;
  const q=xyz(d[k],d[k+1],mm/1000);X[N]=q[0];Y[N]=q[1];Z[N]=q[2];PA[N]=d[k];TI[N]=d[k+1];DM[N]=mm;AM[N]=a;QU[N]=d[k+4];
  if(!d[k+4])nU++;if(q[2]<zmin)zmin=q[2];if(q[2]>zmax)zmax=q[2];if(mm>dmax)dmax=mm;N++}
 if(fitNext&&N>300){fit();fitNext=false}dirty=true;info()}
function info(){$('info').textContent=`${N} punktów (${nU} niepewnych)`+(raw>N?` · ${raw-N} bez echa`:'')+' · lewy przycisk: obrót · prawy / Shift: przesuń · kółko: zoom · 2× klik: dopasuj'}
function shown(i){return QU[i]||$('sh').value=='1'}

// ---- renderer 3D na canvas (bez bibliotek) ----
const cv=$('cv'),ctx=cv.getContext('2d'),CAM=8;let W=0,H=0,img=null,b32,zb,dirty=true;
let V={yaw:-2.3,pitch:0.55,zoom:80,ox:0,oy:0};
const LUT=new Uint32Array(256);for(let i=0;i<256;i++){const t=i/255,c=x=>Math.round(255*Math.max(0,Math.min(1,1.5-Math.abs(4*t-x))));LUT[i]=0xff000000|(c(1)<<16)|(c(2)<<8)|c(3)}
function resize(){const r=cv.getBoundingClientRect();W=cv.width=Math.max(50,r.width|0);H=cv.height=Math.max(50,r.height|0);
 img=ctx.createImageData(W,H);b32=new Uint32Array(img.data.buffer);zb=new Float32Array(W*H);dirty=true}
new ResizeObserver(resize).observe(cv);
function fit(){if(!N){V.zoom=80;V.ox=V.oy=0;dirty=true;return}const s=DM.slice(0,N).sort();const r=Math.max(0.5,s[Math.floor(N*0.9)]/1000);
 V.zoom=Math.min(W,H)/(2.3*r);V.ox=V.oy=0;dirty=true}
function project(x,y,z,c){const xr=x*c.cy-y*c.sy,yr=x*c.sy+y*c.cy,dep=yr*c.cp-z*c.sp,f=V.zoom*CAM/Math.max(0.2,CAM+dep);
 return[W/2+V.ox+xr*f,H/2+V.oy-(yr*c.sp+z*c.cp)*f]}
function render(){requestAnimationFrame(render);if(!dirty||!img)return;dirty=false;
 b32.fill(0xff140f0b);zb.fill(1e9);
 const c={cy:Math.cos(V.yaw),sy:Math.sin(V.yaw),cp:Math.cos(V.pitch),sp:Math.sin(V.pitch)};
 const s=+$('ps').value,mode=$('cm').value;let lo,hi,src;
 if(mode=='z'){lo=zmin;hi=zmax;src=Z}else if(mode=='d'){lo=200;hi=dmax;src=DM}else{lo=Math.log(100);hi=Math.log(3000);src=null}
 const k=255/Math.max(1e-6,hi-lo),cx=W/2+V.ox,cy=H/2+V.oy,showU=$('sh').value=='1';
 for(let i=0;i<N;i++){if(!showU&&!QU[i])continue;const x=X[i],y=Y[i],z=Z[i],xr=x*c.cy-y*c.sy,yr=x*c.sy+y*c.cy,dep=yr*c.cp-z*c.sp,den=CAM+dep;
  if(den<0.2)continue;const f=V.zoom*CAM/den,px=Math.floor(cx+xr*f),py=Math.floor(cy-(yr*c.sp+z*c.cp)*f);
  if(px<0||py<0||px>W-s||py>H-s)continue;const o=py*W+px;if(dep>=zb[o])continue;
  let col;if(mode=='q')col=QU[i]?0xff50b93f:0xff2871f8;else{let ci=(((src?src[i]:Math.log(AM[i]))-lo)*k)|0;ci=ci<0?0:ci>255?255:ci;col=LUT[ci]}
  for(let yy=0;yy<s;yy++){const r=o+yy*W;for(let xx=0;xx<s;xx++){b32[r+xx]=col;zb[r+xx]=dep}}}
 ctx.putImageData(img,0,0);
 const O=project(0,0,0,c);[[0.5,0,0,'#f85149','X (pan 0)'],[0,0.5,0,'#3fb950','Y'],[0,0,0.5,'#58a6ff','Z']].forEach(a=>{
  const P=project(a[0],a[1],a[2],c);ctx.strokeStyle=a[3];ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(O[0],O[1]);ctx.lineTo(P[0],P[1]);ctx.stroke();
  ctx.fillStyle=a[3];ctx.font='11px sans-serif';ctx.fillText(a[4],P[0]+3,P[1]-3)});
 ctx.fillStyle='#fff';ctx.beginPath();ctx.arc(O[0],O[1],3,0,7);ctx.fill();}
requestAnimationFrame(render);

const ptrs=new Map();let pinch=0;
function pdist(){const a=[...ptrs.values()];return Math.hypot(a[0].x-a[1].x,a[0].y-a[1].y)}
cv.addEventListener('pointerdown',e=>{cv.setPointerCapture(e.pointerId);ptrs.set(e.pointerId,{x:e.clientX,y:e.clientY,b:e.button,sh:e.shiftKey||e.ctrlKey});if(ptrs.size==2)pinch=pdist()});
cv.addEventListener('pointermove',e=>{const p=ptrs.get(e.pointerId);if(!p)return;const dx=e.clientX-p.x,dy=e.clientY-p.y;p.x=e.clientX;p.y=e.clientY;
 if(ptrs.size>=2){const d=pdist();if(pinch>0)V.zoom*=d/pinch;pinch=d}
 else if(p.b==1||p.b==2||p.sh){V.ox+=dx;V.oy+=dy}
 else{V.yaw-=dx*0.008;V.pitch=Math.max(-1.55,Math.min(1.55,V.pitch+dy*0.008))}dirty=true});
const up=e=>{ptrs.delete(e.pointerId);pinch=0};cv.addEventListener('pointerup',up);cv.addEventListener('pointercancel',up);
cv.addEventListener('wheel',e=>{e.preventDefault();const k=e.deltaY<0?1.15:1/1.15,r=cv.getBoundingClientRect(),mx=e.clientX-r.left-W/2,my=e.clientY-r.top-H/2;
 V.ox=mx-(mx-V.ox)*k;V.oy=my-(my-V.oy)*k;V.zoom*=k;dirty=true},{passive:false});
cv.addEventListener('contextmenu',e=>e.preventDefault());cv.addEventListener('dblclick',fit);
$('vT').onclick=()=>{V.pitch=1.55;V.yaw=0;fit()};$('vF').onclick=()=>{V.pitch=0;fit()};$('vR').onclick=fit;
$('cm').onchange=$('ps').onchange=$('sh').onchange=()=>dirty=true;

// ---- zapis plików ----
function dl(name,text){const a=document.createElement('a');a.href=URL.createObjectURL(new Blob([text],{type:'text/plain'}));a.download=name;document.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),2000)}
function stamp(){const d=new Date(),p=n=>String(n).padStart(2,'0');return`skan_${d.getFullYear()}${p(d.getMonth()+1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`}
$('dC').onclick=()=>{if(!N)return log('Brak punktów do zapisu');const L=['x,y,z,pan_deg,tilt_deg,dist_cm,amp,pewny'];
 for(let i=0;i<N;i++)if(shown(i))L.push(`${X[i].toFixed(4)},${Y[i].toFixed(4)},${Z[i].toFixed(4)},${PA[i].toFixed(3)},${TI[i].toFixed(1)},${(DM[i]/10).toFixed(1)},${AM[i]},${QU[i]}`);
 dl(stamp()+'.csv',L.join('\n')+'\n')};
$('dP').onclick=()=>{if(!N)return log('Brak punktów do zapisu');const L=[];
 for(let i=0;i<N;i++)if(shown(i))L.push(`${X[i].toFixed(4)} ${Y[i].toFixed(4)} ${Z[i].toFixed(4)} ${AM[i]} ${QU[i]}`);
 dl(stamp()+'.ply',`ply\nformat ascii 1.0\nelement vertex ${L.length}\nproperty float x\nproperty float y\nproperty float z\nproperty float amp\nproperty uchar pewny\nend_header\n`+L.join('\n')+'\n')};

est();info();connect();
</script></body></html>)HTML";
