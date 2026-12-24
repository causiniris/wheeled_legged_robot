#pragma once
#include <Arduino.h>
static const char REMOTE_PAGE[] PROGMEM = R"PAGE(<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>轮腿机器人遥控</title>
<style>button:disabled{opacity:.48}#state{font-weight:600}body{font:18px system-ui;max-width:500px;margin:30px auto;padding:16px;background:#15202b;color:white}button{font:inherit;padding:20px;margin:5px;border:0;border-radius:12px;touch-action:none}input{width:100%}.pad{text-align:center}#stop{background:#e44;color:white;width:100%}small{color:#bbc}</style>
<h2>轮腿机器人 · Wi-Fi</h2><p id="state">连接中</p><button id="arm" disabled>启动平衡</button><button id="cal" disabled>置零 CAL</button><button id="stop">急停（关闭电机）</button>
<p>速度上限 <output id="value">1.0</output> rad/s</p><input id="speed" type="range" min="0" max="3" step="0.1" value="1">
<div class="pad"><button data-v="1" data-t="0">前进 ↑</button><br><button data-v="0" data-t="-1">左转 ←</button><button data-v="0" data-t="1">右转 →</button><br><button data-v="-1" data-t="0">后退 ↓</button></div>
<p>高度调节（预留，尚未接入舵机）</p><input type="range" disabled><small>置零会停机并恢复默认 Trim，请扶正并保持静止。按住方向按钮移动，松开后目标轮速回零，速度环继续工作。断连超过 500 ms 关闭电机，车身可能倒下。启动前扶正；首次试车限速并使用支撑。</small>
<script>
const state=document.querySelector('#state'),speed=document.querySelector('#speed');
const cal=document.querySelector('#cal'),arm=document.querySelector('#arm');
cal.onclick=()=>{release();enabled=false;action='C';cal.disabled=arm.disabled=true;state.textContent='置零中，请扶正并保持静止';};
let v=0,t=0,busy=false,enabled=false,action=null;
speed.oninput=()=>document.querySelector('#value').value=Number(speed.value).toFixed(1);
function release(){v=0;t=0;}
for(const b of document.querySelectorAll('[data-v]')){
 b.onpointerdown=e=>{if(!enabled)return;b.setPointerCapture(e.pointerId);v=+b.dataset.v;t=+b.dataset.t;};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=release;
}
document.querySelector('#arm').onclick=()=>{release();action='A';};
document.querySelector('#stop').onclick=()=>{release();enabled=false;action='X';};
window.onblur=()=>{release();enabled=false;action='X';};
document.addEventListener('visibilitychange',()=>{if(document.hidden){release();enabled=false;action='X';}});
async function request(url,options={}){const c=new AbortController(),timer=setTimeout(()=>c.abort(),350);try{const r=await fetch(url,{...options,signal:c.signal,cache:'no-store'});if(!r.ok)throw Error(r.status);return r;}finally{clearTimeout(timer);}}
setInterval(async()=>{
 if(busy)return;busy=true;
 try{
  const cmd=action;action=null;
  if(cmd || enabled)await request('/command',{method:'POST',headers:{'Content-Type':'text/plain'},body:cmd || `D ${v*Number(speed.value)} ${t*0.3}`});
  const s=await(await request('/status')).json();enabled=s.ready&&s.armed&&!s.fault&&s.cal!==1;
  arm.disabled=!s.ready||s.fault||s.cal===1;
  cal.disabled=arm.disabled&&!(s.cal===3&&!s.fault);
  state.style.color=s.fault||s.cal===3?'#ff8888':s.ready?'#78e5ac':'#ffd477';
  if(!s.fault && s.cal===1){state.textContent='置零中，请扶正并保持静止';return;}
  if(!s.fault && s.cal===3){state.textContent='校准失败，请检查传感器并复位';return;}
  if(!s.fault && !s.ready){state.textContent='初始化中，请保持车身静止';return;}
  state.textContent=s.fault?'故障锁定：检查后复位':s.armed?'平衡已启动':s.cal===2?'置零完成，系统就绪':'初始化完成，请扶正后启动平衡';
 }catch(e){enabled=false;arm.disabled=cal.disabled=true;state.style.color="#ff8888";release();state.textContent='通信中断，请重新连接并手动启动';}
 finally{busy=false;}
},100);
</script></html>)PAGE";
