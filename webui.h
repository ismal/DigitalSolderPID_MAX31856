#pragma once
// Web interface for the ST-801 station. Self-contained (no CDN), so it also
// works on the station's own access point without internet.

static const char INDEX_HTML[] = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ST-801</title>
<style>
:root{color-scheme:dark}
body{font-family:system-ui,sans-serif;margin:0;background:#111;color:#eee}
main{max-width:900px;margin:auto;padding:12px}
h1{font-size:15px;font-weight:600;color:#888;margin:4px 0 8px}
.row{display:flex;flex-wrap:wrap;gap:14px;align-items:center}
.row.fields{align-items:flex-end}
#idle{flex-basis:100%;color:#fb4;font-size:14px}
#idle:empty{display:none}
.fields input,.fields button{height:34px;box-sizing:border-box}
.big{font-size:60px;font-weight:650;line-height:1;font-variant-numeric:tabular-nums}
.card{background:#1b1b1b;border-radius:8px;padding:12px;margin:10px 0}
.muted{color:#999;font-size:13px}
.fault{color:#ff5a5a;font-weight:650}
.ok{color:#5ad17a;font-weight:650}
canvas{width:100%;height:260px;display:block;background:#0b0b0b;border-radius:6px}
label{display:inline-flex;flex-direction:column;font-size:12px;color:#aaa;gap:3px}
input{width:90px;padding:6px;background:#222;color:#eee;border:1px solid #444;border-radius:4px;font-size:15px}
button{padding:8px 14px;border:0;border-radius:4px;background:#2d6cdf;color:#fff;font-size:14px;cursor:pointer}
button.off{background:#b33}
#log{font:12px ui-monospace,Consolas,monospace;white-space:pre-wrap;max-height:240px;overflow:auto;background:#0b0b0b;padding:8px;border-radius:6px}
.key span{display:inline-block;width:10px;height:3px;vertical-align:middle;margin:0 4px 0 10px}
table{border-collapse:collapse;margin-top:10px;font-variant-numeric:tabular-nums}
th,td{padding:5px 12px 5px 0;text-align:left}
th{color:#999;font-weight:500;font-size:12px}
button.small{padding:4px 10px;font-size:13px;background:#444}
</style></head><body><main>
<h1>StarTec ST-801</h1>
<div class="card row">
  <div class="big" id="temp">--</div>
  <div>
    <div>set <b id="sp">--</b> °C · output <b id="out">--</b> % <span id="ready"></span></div>
    <div class="muted" id="state">connecting…</div>
  </div>
</div>
<div class="card">
  <canvas id="chart"></canvas>
  <div class="muted key">last 10 min<span style="background:#ff8a1f"></span>temperature<span style="background:#4aa8ff"></span>setpoint<span style="background:rgba(255,255,255,0.25);height:8px"></span>heater output (0–100 %)</div>
</div>
<div class="card row fields">
  <label>Setpoint °C<input id="inSp" type="number" min="0" step="5"></label>
  <button id="setBtn" onclick="setSp()">Set</button>
  <button class="off" onclick="heaterOff()">Heater OFF</button>
  <div id="idle"></div>
</div>
<div class="card">
  <div class="row fields">
    <label>Kp<input id="kp" type="number" step="0.1" min="0"></label>
    <label>Ki<input id="ki" type="number" step="0.01" min="0"></label>
    <label>Kd<input id="kd" type="number" step="0.1" min="0"></label>
    <button onclick="setPid()">Apply &amp; save</button>
    <button onclick="loadPid()" style="background:#444">Reload</button>
  </div>
  <div class="muted" id="pidmsg" style="margin-top:6px">Gains are saved in the station and survive a power cycle.</div>
</div>
<div class="card">
  <div class="row">
    <button id="atBtn" onclick="atToggle()">Start autotune</button>
    <span id="atState" class="muted"></span>
  </div>
  <div class="muted" style="margin-top:6px">Switches the heater fully on and off around the current setpoint and
  measures how the temperature swings (usually 2–5 minutes), then suggests PID gains.
  Tune at the temperature you normally solder at.
  Turning the knob or pressing the button on the station cancels it without changing the setpoint.</div>
  <div id="atRes"></div>
</div>
<div class="card">
  <div class="muted" style="margin-bottom:6px">Firmware update · running: <span id="fw">--</span></div>
  <div class="row">
    <input id="fwFile" type="file" accept=".bin" style="width:auto;max-width:100%">
    <button id="fwBtn" onclick="uploadFw()">Upload</button>
  </div>
  <div class="muted" id="fwMsg" style="margin-top:6px">The heater is switched off during the update and stays off after it, until you press "Heat up".</div>
</div>
<div class="card"><div class="muted" style="margin-bottom:6px">Event log</div><div id="log"></div></div>
</main>
<script>
const $=id=>document.getElementById(id);
const HIST=600;
let hist=[],hseq=0,lseq=0,last=null,boot=null;
let spDirty=false;   // a setpoint has been typed but not sent yet

async function post(url,data){
  try{
    const r=await fetch(url,{method:'POST',headers:{'X-ST801':'1'},body:new URLSearchParams(data),signal:AbortSignal.timeout(10000)});
    const t=await r.text();
    if(!r.ok){alert(t);return false;}
    return true;
  }catch(e){alert('Station not reachable');return false;}
}
async function setSp(){
  const v=$('inSp').value.trim();
  if(v===''){alert('Enter a setpoint first');return;}
  if(await post('/api/setpoint',{sp:v})&&$('inSp').value.trim()===v)spDirty=false;
}
async function heaterOff(){if(await post('/api/off',{}))spDirty=false;}
$('inSp').addEventListener('input',()=>{spDirty=true;});
$('inSp').addEventListener('keydown',e=>{
  if(e.key==='Enter')setSp();
  if(e.key==='Escape'&&last){spDirty=false;e.target.value=last.asp;}
});
function loadPid(){if(last){$('kp').value=last.kp;$('ki').value=last.ki;$('kd').value=last.kd;}}
async function setPid(){
  if(await post('/api/pid',{kp:$('kp').value,ki:$('ki').value,kd:$('kd').value}))
    $('pidmsg').textContent='Saved at '+new Date().toLocaleTimeString();
}
function atToggle(){
  if(last&&last.at.state==='running'){post('/api/autotune/cancel',{});return;}
  if(confirm('Autotune switches the heater fully on and off around '+(last?last.sp:'the')+' °C for a few minutes.\n'+
             'Put the iron in its stand and stay with the station.\n\nStart autotune?'))
    post('/api/autotune/start',{});
}
function useRule(i){
  const r=last.at.rules[i];
  $('kp').value=r.kp;$('ki').value=r.ki;$('kd').value=r.kd;
  $('pidmsg').textContent='Filled in the "'+r.name+'" values: press Apply & save to use them.';
}
let atKey='';
function renderAt(a){
  const running=a.state==='running';
  $('atBtn').textContent=running?'Cancel autotune':'Start autotune';
  $('atBtn').className=running?'off':'';
  let s='';
  if(running) s='running at '+a.sp+' °C · cycle '+a.cycles+' of '+a.need+' measured · '+Math.floor(a.el/60)+':'+String(a.el%60).padStart(2,'0');
  else if(a.state==='failed') s='<span class="fault">stopped: '+a.msg+'</span>';
  else if(a.state==='done') s='<span class="ok">done</span> at '+a.sp+' °C · Ku '+a.ku.toFixed(2)+' · Pu '+a.pu.toFixed(1)+' s · swing ±'+a.amp.toFixed(1)+' °C';
  $('atState').innerHTML=s;
  const key=a.state+a.ku;
  if(key===atKey)return;
  atKey=key;
  let h='';
  if(a.state==='done'){
    h='<table><tr><th>Suggestion</th><th>Kp</th><th>Ki</th><th>Kd</th><th></th></tr>';
    a.rules.forEach((r,i)=>{h+='<tr><td>'+r.name+'</td><td>'+r.kp.toFixed(2)+'</td><td>'+r.ki.toFixed(3)+
      '</td><td>'+r.kd.toFixed(1)+'</td><td><button class="small" onclick="useRule('+i+')">Use</button></td></tr>';});
    h+='</table><div class="muted" style="margin-top:6px">Start with "gentle". If it recovers too slowly after soldering a joint, try "medium".</div>';
  }
  $('atRes').innerHTML=h;
}
function fmtUp(s){const h=Math.floor(s/3600),m=Math.floor(s/60)%60;return h+'h '+String(m).padStart(2,'0')+'m';}

// ---- firmware upload ----
let uploading=false,fwSent=false;
async function uploadFw(){
  const f=$('fwFile').files[0],msg=t=>{$('fwMsg').textContent=t;};
  if(uploading)return;
  if(!f){msg('Choose the firmware .bin file first.');return;}
  if(!last){msg('Not connected to the station.');return;}
  if(!last.ota){msg('This flash layout has no room for updates. Upload once over USB with a partition scheme that has OTA.');return;}
  const b=new Uint8Array(await f.slice(0,36).arrayBuffer());
  if(b.length<36||b[0]!==0xE9||b[32]!==0x32||b[33]!==0x54||b[34]!==0xCD||b[35]!==0xAB||f.size>last.ota){
    msg('Wrong file: choose the one ending in .ino.bin (not merged, bootloader or partitions). Maximum size '+Math.floor(last.ota/1024)+' KB.');return;}
  if(!confirm('Switch the heater off and install '+f.name+'?'))return;
  uploading=true;$('fwBtn').disabled=true;
  const done=t=>{uploading=false;$('fwBtn').disabled=false;msg(t);};
  const x=new XMLHttpRequest(),d=new FormData();d.append('f',f,'firmware.bin');
  x.open('POST','/api/update');x.setRequestHeader('X-ST801','1');
  x.upload.onprogress=e=>{if(e.lengthComputable)msg('Uploading '+Math.round(100*e.loaded/e.total)+' % – do not switch the station off');};
  x.onload=()=>{
    if(x.status===200){fwSent=true;done('Installed. The station is restarting…');}
    else done('Update failed: '+x.responseText+'. The old firmware is still running.');
  };
  x.onerror=()=>done('Connection lost during the upload. Check "running" above once the station is back.');
  x.send(d);
}

async function get(url){
  const r=await fetch(url,{signal:AbortSignal.timeout(8000)});
  if(!r.ok)throw new Error(r.status===401?'not logged in, reload the page':'station error '+r.status);
  return r.json();
}
// The station restarted: its history and log start again from zero
function checkBoot(b){
  if(b===boot)return;
  if(boot!==null&&fwSent){location.reload();return;}   // the page itself may be new
  if(boot!==null){hist=[];hseq=0;lseq=0;$('log').textContent='';}
  boot=b;
}
function showStale(msg){
  $('temp').textContent='--';$('out').textContent='--';$('ready').innerHTML='';$('idle').textContent='';
  $('state').textContent=msg+', retrying…';
  $('chart').style.opacity=.35;
}

async function poll(){
  if(uploading){setTimeout(poll,1000);return;}   // the station handles one request at a time
  try{
    const s=await get('/api/status');
    checkBoot(s.b);
    $('chart').style.opacity=1;
    const first=!last; last=s;
    $('temp').textContent=s.t===null?'--':Math.round(s.t)+' °C';
    $('sp').textContent=s.sp; $('out').textContent=s.out.toFixed(0);
    $('ready').innerHTML=s.ready?'<span class="ok">· READY</span>':'';
    let st=s.state+(s.heating?' · heating':'')+' · CJ '+(s.cj===null?'--':s.cj.toFixed(1))+' °C';
    if(s.rssi) st+=' · WiFi '+s.rssi+' dBm';
    st+=' · up '+fmtUp(s.up);
    $('state').innerHTML=(s.fault?'<span class="fault">'+s.fault+'</span> · ':'')+st;
    $('inSp').max=s.max; $('fw').textContent=s.fw;
    if(first)loadPid();
    // keep the setpoint field in step with the station, except while it holds
    // a typed value that has not been sent
    if(!spDirty&&document.activeElement!==$('inSp')) $('inSp').value=s.asp;
    // Off or standby: the field holds the remembered setpoint, not the active one
    const idle=!s.fault&&s.asp>0&&s.asp!==s.sp;
    $('setBtn').textContent=idle?'Heat up':'Set';
    $('idle').textContent=!idle?'':(s.sp===0?'Heater is OFF, not heating.':'Standby at '+s.sp+' °C.')+
      ' Press "Heat up" to go to the temperature above (last used: '+s.asp+' °C).';
    renderAt(s.at);

    const h=await get('/api/history?since='+hseq);
    if(h.b!==boot) throw new Error('station restarted');
    if(h.reset) hist=[];
    hist=hist.concat(h.s).slice(-HIST); hseq=h.next;

    const l=await get('/api/log?since='+lseq);
    if(l.b!==boot) throw new Error('station restarted');
    const el=$('log');
    if(l.reset) el.textContent='';
    if(l.l.length){
      const atEnd=el.scrollTop+el.clientHeight>=el.scrollHeight-4;
      el.textContent+=l.l.join('\n')+'\n';
      if(atEnd) el.scrollTop=el.scrollHeight;
    }
    lseq=l.next;
    draw();
  }catch(e){showStale(/^(not|station)/.test(e.message)?e.message:'connection lost');}
  setTimeout(poll,1000);
}

function draw(){
  const c=$('chart'),dpr=window.devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
  c.width=W*dpr;c.height=H*dpr;
  const g=c.getContext('2d');g.scale(dpr,dpr);g.clearRect(0,0,W,H);
  if(!hist.length)return;
  let lo=1e9,hi=-1e9;
  for(const p of hist)for(const v of [p[0],p[1]])if(v!==null&&v>0){lo=Math.min(lo,v);hi=Math.max(hi,v);}
  if(lo>hi){lo=0;hi=100;}
  lo=Math.max(0,Math.floor((lo-10)/50)*50); hi=Math.ceil((hi+10)/50)*50;
  const L=38,R=W-6,T=6,B=H-6;
  const x=i=>R-(hist.length-1-i)*(R-L)/(HIST-1), y=v=>B-(v-lo)*(B-T)/(hi-lo);
  g.font='11px system-ui,sans-serif';
  const step=(hi-lo)>300?100:50;
  for(let v=lo;v<=hi;v+=step){
    g.strokeStyle='#222';g.beginPath();g.moveTo(L,y(v));g.lineTo(R,y(v));g.stroke();
    g.fillStyle='#777';g.fillText(v,4,y(v)+4);
  }
  // heater output as a filled area, 0..100 % = full chart height
  g.fillStyle='rgba(255,255,255,0.12)';g.beginPath();g.moveTo(x(0),B);
  hist.forEach((p,i)=>g.lineTo(x(i),B-p[2]/100*(B-T)));
  g.lineTo(x(hist.length-1),B);g.closePath();g.fill();
  const line=(k,col)=>{
    g.strokeStyle=col;g.lineWidth=2;g.beginPath();let pen=false;
    hist.forEach((p,i)=>{
      if(p[k]===null){pen=false;return;}
      if(pen)g.lineTo(x(i),y(p[k]));else g.moveTo(x(i),y(p[k]));
      pen=true;
    });
    g.stroke();
  };
  line(1,'#4aa8ff'); line(0,'#ff8a1f');
}
window.addEventListener('resize',draw);
poll();
</script>
</body></html>)HTML";
