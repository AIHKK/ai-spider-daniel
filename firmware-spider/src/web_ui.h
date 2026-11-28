#pragma once

// 内嵌控制台页面 (无外部依赖, 手机/电脑浏览器直接打开)
static const char INDEX_HTML[] = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>四足机器蜘蛛控制台</title>
<style>
:root{--bg:#0f1115;--card:#181c24;--line:#2a3140;--txt:#e6e9ef;--dim:#8b93a5;--acc:#3ea6ff;--ok:#31c48d}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--txt);font-family:system-ui,"Microsoft YaHei",sans-serif}
header{padding:14px 16px;border-bottom:1px solid var(--line);display:flex;justify-content:space-between;align-items:center;position:sticky;top:0;background:var(--bg);z-index:5}
h1{font-size:17px;margin:0}
.badge{font-size:13px;color:var(--ok);border:1px solid var(--ok);padding:2px 10px;border-radius:999px;white-space:nowrap}
main{max-width:920px;margin:0 auto;padding:14px;display:grid;gap:12px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px}
.card h2{font-size:13px;margin:0 0 10px;color:var(--dim);font-weight:600;letter-spacing:.5px}
.grid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
button{background:#222936;color:var(--txt);border:1px solid var(--line);border-radius:10px;padding:12px 6px;font-size:14px;cursor:pointer;font-family:inherit}
button:active{transform:scale(.97)}
button.on{background:var(--acc);border-color:var(--acc);color:#06111d;font-weight:700}
.row{display:flex;align-items:center;gap:10px;margin:9px 0;font-size:13px}
.row label{width:56px;color:var(--dim);flex:none}
.row input[type=range]{flex:1;accent-color:var(--acc)}
.val{width:48px;text-align:right;font-variant-numeric:tabular-nums;color:var(--acc)}
table{width:100%;border-collapse:collapse;font-size:13px}
th,td{padding:7px 4px;border-bottom:1px solid var(--line);text-align:left}
th{color:var(--dim);font-weight:500}
td input[type=range]{width:100%;accent-color:var(--acc)}
.num{width:58px;background:#0f131a;border:1px solid var(--line);color:var(--txt);border-radius:6px;padding:4px 6px;font-family:inherit}
.hint{color:var(--dim);font-size:12px;line-height:1.7;margin:10px 0 0}
@media(max-width:520px){.grid{grid-template-columns:repeat(2,1fr)}}
</style>
</head>
<body>
<header><h1>四足机器蜘蛛 · 控制台</h1><span class="badge" id="badge">连接中…</span></header>
<main>
  <div class="card"><h2>摄像头 · 实时画面</h2>
    <img id="cam" alt="camera" style="width:100%;display:block;border-radius:10px;background:#000;aspect-ratio:4/3;object-fit:contain">
    <div class="grid" style="margin-top:8px;grid-template-columns:repeat(3,1fr)">
      <button onclick="camFlip('hm')">左右镜像</button>
      <button onclick="camFlip('vm')">上下翻转</button>
      <button onclick="camReload()">重连画面</button>
    </div>
    <p class="hint" id="camhint">画面地址 http://设备IP:81/stream （Python 手势脚本也用这个地址）</p>
  </div>
  <div class="card"><h2>运动模式</h2><div class="grid" id="modes"></div>
    <div class="grid" id="gaits" style="margin-top:8px;grid-template-columns:repeat(2,1fr)"></div>
  </div>
  <div class="card"><h2>步态参数</h2>
    <div class="row"><label>步幅</label><input id="p_step" type="range" min="0" max="40" step="1"><span class="val" id="v_step">-</span></div>
    <div class="row"><label>抬腿</label><input id="p_lift" type="range" min="0" max="50" step="1"><span class="val" id="v_lift">-</span></div>
    <div class="row"><label>周期</label><input id="p_period" type="range" min="500" max="4000" step="100"><span class="val" id="v_period">-</span></div>
  </div>
  <div class="card"><h2>关节手动 / 标定</h2>
    <table><thead><tr><th style="width:78px">关节</th><th>角度</th><th style="width:46px">当前</th><th style="width:66px">微调</th></tr></thead><tbody id="joints"></tbody></table>
    <p class="hint">拖动角度会先切到「停止」再直接驱动该舵机；微调用于机械零位校准（±15°）。调好后点保存，掉电不丢。</p>
  </div>
  <div class="card"><h2>保存</h2><button style="width:100%" onclick="saveCfg()">保存标定与参数到 Flash</button></div>
</main>
<script>
const NAMES=['左前髋','左前膝','右前髋','右前膝','左后髋','左后膝','右后髋','右后膝'];
const MODES=[['stand','站立'],['sit','坐下'],['walk','前进'],['back','后退'],['left','左转'],['right','右转'],['hold','停止'],['demo','演示'],['greet','打招呼'],['wiggle','扭屁股'],['dance','跳舞'],['sway','左右扭身'],['stretch','伸懒腰'],['lift_fl','抬左前'],['lift_fr','抬右前'],['lift_rl','抬左后'],['lift_rr','抬右后'],['lean_front','前趴'],['lean_back','后趴']];
let curMode='',inited=false,timers={};
const CAM_URL='http://'+location.hostname+':81/stream';
function camReload(){document.getElementById('cam').src=CAM_URL+'?t='+Date.now();}
function camFlip(k){
  fetch('/api/cam?toggle='+k).then(function(r){return r.json();}).then(function(d){
    document.getElementById('camhint').textContent='镜像 hm='+d.hm+'  翻转 vm='+d.vm;
    camReload();
  }).catch(function(){});
}
camReload();
function api(u){return fetch(u);}
MODES.forEach(function(m){
  const b=document.createElement('button');
  b.textContent=m[1];b.dataset.m=m[0];
  b.onclick=function(){api('/api/cmd?m='+m[0]).then(refresh);};
  document.getElementById('modes').appendChild(b);
});
const GAITS=[['crawl','爬行步态'],['trot','对角小跑']];
GAITS.forEach(function(g){
  const b=document.createElement('button');
  b.textContent=g[1];b.dataset.g=g[0];
  b.onclick=function(){api('/api/param?gait='+g[0]).then(refresh);};
  document.getElementById('gaits').appendChild(b);
});
const jb=document.getElementById('joints');
for(let i=0;i<8;i++){
  const tr=document.createElement('tr');
  tr.innerHTML='<td>'+NAMES[i]+'</td><td><input type="range" min="0" max="180" value="90" data-ch="'+i+'"></td><td id="cur'+i+'">90</td><td><input class="num" type="number" min="-15" max="15" step="1" value="0" data-trim="'+i+'"></td>';
  jb.appendChild(tr);
}
jb.querySelectorAll('input[type=range]').forEach(function(el){el.oninput=function(){servo(+el.dataset.ch,+el.value);};});
jb.querySelectorAll('input.num').forEach(function(el){el.onchange=function(){api('/api/trim?ch='+el.dataset.trim+'&deg='+el.value);};});
function servo(ch,a){
  if(curMode!=='hold'){
    api('/api/cmd?m=hold');curMode='hold';
    document.querySelectorAll('#modes button').forEach(function(b){b.classList.toggle('on',b.dataset.m==='hold');});
  }
  api('/api/servo?ch='+ch+'&a='+a);
}
function setParam(name,v){
  document.getElementById('v_'+name).textContent=v;
  clearTimeout(timers[name]);
  timers[name]=setTimeout(function(){api('/api/param?'+name+'='+v);},120);
}
['step','lift','period'].forEach(function(n){document.getElementById('p_'+n).oninput=function(e){setParam(n,e.target.value);};});
function saveCfg(){
  api('/api/save').then(function(){
    const b=document.getElementById('badge');b.textContent='已保存';
    setTimeout(refresh,800);
  });
}
async function refresh(){
  try{
    const r=await fetch('/api/status');
    const d=await r.json();
    curMode=d.modeKey;
    document.getElementById('badge').textContent='运行中 · '+d.mode;
    document.querySelectorAll('#modes button').forEach(function(b){b.classList.toggle('on',b.dataset.m===d.modeKey);});
    document.querySelectorAll('#gaits button').forEach(function(b){b.classList.toggle('on',b.dataset.g===d.gait);});
    if(!inited){
      document.getElementById('p_step').value=d.step;
      document.getElementById('p_lift').value=d.lift;
      document.getElementById('p_period').value=d.period;
      document.getElementById('v_step').textContent=d.step;
      document.getElementById('v_lift').textContent=d.lift;
      document.getElementById('v_period').textContent=d.period;
      d.angles.forEach(function(v,i){document.querySelector('input[data-ch="'+i+'"]').value=Math.round(v);});
      d.trims.forEach(function(v,i){document.querySelector('input[data-trim="'+i+'"]').value=v;});
      inited=true;
    }
    d.angles.forEach(function(v,i){document.getElementById('cur'+i).textContent=v.toFixed(0);});
  }catch(e){
    document.getElementById('badge').textContent='连接断开';
  }
}
setInterval(refresh,500);
refresh();
</script>
</body>
</html>)rawliteral";
