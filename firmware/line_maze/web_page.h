// Line Maze Robot firmware - the tuning/status page served at http://192.168.4.1/ (spec section 7).
// Copyright (c) 2026 Hawkridge. MIT licence, see firmware/LICENSE.
// One HTML file with inline JS, no external resources.
#pragma once

static const char WEB_PAGE[] = R"HTML(<!doctype html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Line Maze Robot</title>
<style>
body{font-family:sans-serif;margin:12px;max-width:520px;background:#f4f4f4;color:#222}
h1{font-size:20px;margin:0 0 8px}
.box{background:#fff;border-radius:8px;padding:10px;margin:8px 0}
.bars{display:flex;gap:4px;height:80px;align-items:flex-end}
.bars div{flex:1;background:#333;min-height:2px}
button{font-size:16px;padding:8px 12px;margin:3px}
#stop{background:#c00;color:#fff;font-weight:bold;width:100%;font-size:22px}
label{display:inline-block;width:130px}
input{width:90px}
small{color:#666}
</style></head><body>
<h1>Line Maze Robot</h1>
<div class="box"><button id="stop" onclick="cmd('stop')">STOP</button></div>
<div class="box" id="st">...</div>
<div class="box"><div class="bars" id="bars"></div><div id="pos"></div></div>
<div class="box">
<select id="mode"><option value="line">line</option><option value="learn">learn</option><option value="run">run</option></select>
<button onclick="cmd('mode '+document.getElementById('mode').value)">Set mode</button>
<button onclick="cmd('start')">Start</button>
<button onclick="cmd('cal')">Calibrate</button>
<button onclick="cmd('path clear')">Clear path</button>
<div id="reply"><small>Start, calibrate, drive and settings work only while the robot is idle.</small></div>
</div>
<div class="box">Test drive (idle only, max 1000 ms): left % <input id="dl" value="30"> right % <input id="dr" value="30">
ms <input id="dm" value="1000"> <button onclick="cmd('drive '+v('dl')+' '+v('dr')+' '+v('dm'))">Drive</button></div>
<div class="box" id="tune"></div>
<div class="box"><button onclick="cmd('save')">Save settings</button></div>
<script>
var names=['kp','ki','kd','i_max','line_pct','maze_pct','inch_pct','turn_pct','inch_speed_mm_s'];
function v(id){return document.getElementById(id).value.trim();}
function post(u,b){return fetch(u,{method:'POST',headers:{'Content-Type':'text/plain'},body:b}).then(function(r){return r.json()});}
function cmd(c){post('/api/cmd',c).then(function(j){document.getElementById('reply').textContent=c+': '+j.reply;});}
function setv(n){post('/api/set',n+'='+document.getElementById('t_'+n).value).then(function(j){document.getElementById('reply').textContent=n+': '+j.reply;});}
var t=document.getElementById('tune'),b=document.getElementById('bars'),i;
for(i=0;i<names.length;i++){t.innerHTML+='<div><label>'+names[i]+'</label><input id="t_'+names[i]+'"> <button onclick="setv(\''+names[i]+'\')">Set</button></div>';}
for(i=0;i<8;i++){b.appendChild(document.createElement('div'));}
var loaded=false;
function poll(){fetch('/api/status').then(function(r){return r.json()}).then(function(s){
document.getElementById('st').innerHTML='State <b>'+s.state+'</b> &middot; mode <b>'+s.mode+'</b> &middot; battery '+s.vbat+' V &middot; duty_max '+s.duty_max+'<br>Path: <b>'+(s.path||'-')+'</b> &middot; last stop: '+s.reason+' &middot; calibration: <b>'+s.cal+'</b>';
for(var k=0;k<8;k++){b.children[k].style.height=(2+s.norm[k]*0.078)+'px';}
document.getElementById('pos').textContent='line position: '+(s.pos<0?'no line':s.pos);
if(!loaded){loaded=true;document.getElementById('mode').value=s.mode;for(var k2=0;k2<names.length;k2++){document.getElementById('t_'+names[k2]).value=s.tune[names[k2]];}}
}).catch(function(){}).then(function(){setTimeout(poll,200);});}
poll();
</script></body></html>
)HTML";
