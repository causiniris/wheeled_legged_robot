#pragma once
#include <Arduino.h>
static const char REMOTE_PAGE[] PROGMEM = R"PAGE(<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>轮腿机器人遥控</title>
<style>button:disabled{opacity:.48}#state{font-weight:600}.readout{background:#203343;padding:10px;border-radius:10px;font:15px/1.7 system-ui;font-variant-numeric:tabular-nums}.readout output{color:#8debcf}body{font:17px system-ui;max-width:500px;margin:8px auto;padding:12px;background:#15202b;color:white}button{font:inherit;padding:14px 18px;margin:5px;border:0;border-radius:12px;touch-action:none}input{width:100%}.pad{text-align:center}#stop{background:#e44;color:white;width:100%}small{color:#bbc}</style>
<h2>轮腿机器人 · <span id="mode">Wi-Fi</span></h2>
<p id="state">连接中</p>
<div class="readout">
目标 / 实测平均轮速　<output id="wheels">—</output> rad/s<br>
俯仰 / Trim / 零点　<output id="angles">—</output> °<br>
差动指令　<output id="turn">—</output> V
</div>
<div id="trimBox" hidden style="text-align:center;margin:8px 0">
  <button id="minus" disabled>−0.1°</button>
  <button id="fineMinus" disabled>−0.01°</button>
  <strong style="display:block">平衡角 <output id="setpoint" style="color:#8debcf">—</output></strong>
  <button id="finePlus" disabled>+0.01°</button>
  <button id="plus" disabled>+0.1°</button>
</div>
<button id="arm" disabled>启动平衡</button><button id="cal" disabled>置零 CAL</button><button id="stop">急停（关闭电机）</button>
<div id="slider" hidden><p>按住前进或后退时的目标轮速 <output id="value">1.0</output> rad/s</p><input id="speed" type="range" min="0" max="3" step="0.1" value="1">
</div>
<p id="hint" hidden style="text-align:center">P 启动 · WASD 移动 · X 急停 · C 校准<br>＋/− 粗调 · J/K 精调<br>前后 5 rad/s · 2 秒 ｜ 转向 1 V · 1 秒</p>
<div class="pad"><button data-v="1" data-t="0">前进 ↑</button><br><button data-v="0" data-t="-1">左转 ←</button><button data-v="0" data-t="1">右转 →</button><br><button data-v="-1" data-t="0">后退 ↓</button></div>
<small>请保持页面在前台。急停或心跳中断超过 500 ms 将关闭电机，车身可能倒下。</small>
<script>
const byId=id=>document.getElementById(id);
const state=byId('state'),speed=byId('speed'),cal=byId('cal'),arm=byId('arm');
const pad=document.querySelectorAll('[data-v]');
let timed=false,pending=null,until=0;
let held=null,busy=false,enabled=false,action=null,requested=false;
const release=()=>{held=null;};
function controls(on){
  enabled=on;
  if(!on){release();pending=null;}
  for(const b of pad)b.disabled=!on||(timed&&performance.now()<until);
}
controls(false);
speed.oninput=()=>byId('value').value=Number(speed.value).toFixed(1);
for(const b of pad){
  b.onclick=()=>{
    if(!timed||!enabled||pending||performance.now()<until)return;
    pending=+b.dataset.v>0?'F':+b.dataset.v<0?'B':+b.dataset.t<0?'L':'R';
    until=performance.now()+((pending==='F'||pending==='B')?2000:1000);
    controls(true);
  };
  b.onpointerdown=e=>{
    if(timed)return;
    if(!enabled||held||!e.isPrimary||e.button!==0)return;
    b.setPointerCapture(e.pointerId);
    held={id:e.pointerId,v:+b.dataset.v,t:+b.dataset.t};
  };
  b.onpointerup=b.onpointercancel=b.onlostpointercapture=e=>{
    if(held&&held.id===e.pointerId)release();
  };
}
const steps=[];
function trimControls(ok,value){
  byId('fineMinus').disabled=byId('minus').disabled=!ok||value<=-5;
  byId('finePlus').disabled=byId('plus').disabled=!ok||value>=5;
  byId('setpoint').textContent=ok?value.toFixed(2)+'°':'—';
  if(!ok)steps.length=0;
}
byId('fineMinus').onclick=()=>steps.push('J');
byId('finePlus').onclick=()=>steps.push('K');
byId('minus').onclick=()=>steps.push('-');
byId('plus').onclick=()=>steps.push('+');
function queue(cmd){
  trimControls(false);
  controls(false);
  requested=cmd==='A';
  arm.disabled=cal.disabled=true;
  action=cmd;
}
cal.onclick=()=>queue('C');
arm.onclick=()=>queue('A');
byId('stop').onclick=()=>queue('X');
function leave(){
  trimControls(false);
  if(requested)queue('X');
}
window.addEventListener('keydown',e=>{
  if(!timed||e.isComposing||e.altKey||e.ctrlKey||e.metaKey||document.hidden)return;
  const k=e.key.toLowerCase();
  const id={p:'arm',x:'stop',c:'cal',j:'fineMinus',k:'finePlus','-':'minus','=':'plus','+':'plus'}[k];
  const key={w:'1,0',s:'-1,0',a:'0,-1',d:'0,1'}[k];
  const button=id?byId(id):Array.from(pad).find(b=>b.dataset.v+','+b.dataset.t===key);
  if(!button)return;
  e.preventDefault();
  if(!e.repeat&&!button.disabled)button.click();
});
window.onblur=leave;
document.addEventListener('visibilitychange',()=>{if(document.hidden)leave();});
async function request(url,options={}){
  const c=new AbortController(), timer=setTimeout(()=>c.abort(),350);
  try{
    const r=await fetch(url,{...options,signal:c.signal,cache:'no-store'});
    if(!r.ok)throw Error(r.status);
    if(url==='/status')return await r.json();
  }finally{clearTimeout(timer);}
}
function show(s){
  timed=s.mode==='LQR';
  byId('slider').hidden=timed;
  byId('hint').hidden=!timed;
  cal.textContent=s.mode==='LQR'?'校准并恢复 −2.12°':'置零 CAL';
  byId('mode').textContent='Wi-Fi · '+s.mode;
  const ok=s.valid&&s.ready&&!s.fault&&s.cal!==1;
  byId('trimBox').hidden=s.mode!=='LQR';
  trimControls(ok&&s.mode==='LQR'&&!action,s.trim);
  const fmt=x=>x.toFixed(2);
  byId('wheels').textContent=ok?[s.target,s.wheel].map(fmt).join(' / '):'—';
  byId('angles').textContent=ok?[s.pitch,s.trim,s.zero].map(fmt).join(' / '):'—';
  byId('turn').textContent=ok?fmt(s.turn):'—';
  if(enabled&&!s.armed)requested=false;
  controls(requested&&ok&&s.armed&&s.remote&&!action&&!document.hidden);
  arm.disabled=!ok||s.armed||!!action;
  cal.disabled=arm.disabled&&!(s.cal===3&&!s.fault&&!action);
  state.style.color=s.fault||s.cal===3?'#ff8888':ok?'#78e5ac':'#ffd477';
  state.textContent=s.fault?'故障锁定，请检查后复位':
    s.cal===1?'置零中，请扶正并保持静止':s.cal===3?'校准失败，请检查后重试':
    !ok?'初始化中，请保持车身静止':s.armed?(s.remote?'平衡中 · 网页控制':'平衡中 · 串口控制'):
    s.cal===2?'置零完成，系统就绪':'待机，请扶正后启动平衡';
}
setInterval(async()=>{
  if(busy||(document.hidden&&action!=='X'))return;
  busy=true;
  try{
    let cmd=action;
    action=null;
    if(!cmd&&enabled){
      if(timed){
        cmd=pending||'H';
        if(pending)until=performance.now()+((pending==='F'||pending==='B')?2000:1000);
        pending=null;
      }else cmd=held?'D '+(held.v*Number(speed.value))+' '+(held.t*0.3):'H';
    }
    const send=body=>request('/command',{method:'POST',headers:{'Content-Type':'text/plain'},body});
    // Trim never replaces a heartbeat or a stop.
    const work=cmd?[send(cmd)]:[];
    if(steps.length&&(!cmd||cmd==='H'||cmd.startsWith('D ')))work.push(send(steps.shift()));
    await Promise.all(work);
    show(await request('/status'));
  }catch(e){
    leave();
    trimControls(false);
    controls(false);
    arm.disabled=cal.disabled=true;
    state.style.color='#ff8888';
    state.textContent='通信中断或指令被拒绝，请检查连接与车身状态';
    for(const id of ['wheels','angles','turn'])byId(id).textContent='—';
  }finally{busy=false;}
},100);
</script></html>)PAGE";
