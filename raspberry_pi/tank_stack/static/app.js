'use strict';
const $=id=>document.getElementById(id), client=crypto.randomUUID ? crypto.randomUUID() : `client-${Date.now()}-${Math.random()}`;
let token=sessionStorage.getItem('tank-token')||'', lease=null, seq=0, mode='IDLE', lastState=null, lastStateAt=0;
let v=0,w=0, sending=false, polling=false, framesBusy=false;
const imageURLs={}, pressed=new Set(); $('token').value=token;
function error(text){$('operator').textContent=text;}
async function api(path, body){
 const response=await fetch(path,{method:body===undefined?'GET':'POST',headers:{'X-Tank-Token':token,...(body===undefined?{}:{'Content-Type':'application/json'})},body:body===undefined?undefined:JSON.stringify(body),signal:AbortSignal.timeout(1500)});
 const result=await response.json(); if(!response.ok)throw Error(result.error||response.status);return result;
}
async function stop(){v=w=0;pressed.clear();lease=null;try{await api('/api/stop',{});}catch(e){error(`STOP 전달 미확인: ${e.message}`);}}
$('token').addEventListener('change',()=>{token=$('token').value.trim();sessionStorage.setItem('tank-token',token);lease=null;});
$('arm').onclick=async()=>{try{const r=await api('/api/arm',{client_id:client});lease=r.lease;seq=0;error('제어권 요청됨 · 영점 handshake 확인 중');}catch(e){error(e.message);}};
$('stop').onclick=stop; $('zero').onclick=()=>{v=w=0;pressed.clear();};
$('speed').oninput=()=>{$('speed-value').textContent=Number($('speed').value).toFixed(2)+' m/s';};
for(const b of document.querySelectorAll('[data-v]')){
 b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);v=Number(b.dataset.v);w=Number(b.dataset.w);};
 b.onpointerup=b.onpointercancel=()=>{v=w=0;};
}
function keyDrive(){v=Number(pressed.has('w')||pressed.has('arrowup'))-Number(pressed.has('s')||pressed.has('arrowdown'));w=Number(pressed.has('a')||pressed.has('arrowleft'))-Number(pressed.has('d')||pressed.has('arrowright'));}
window.addEventListener('keydown',e=>{if(['INPUT','TEXTAREA'].includes(e.target.tagName))return;const k=e.key.toLowerCase();if(['w','a','s','d','arrowup','arrowdown','arrowleft','arrowright'].includes(k)){e.preventDefault();pressed.add(k);keyDrive();}if(k==='escape'||k===' '){e.preventDefault();stop();}});
window.addEventListener('keyup',e=>{pressed.delete(e.key.toLowerCase());keyDrive();});
window.addEventListener('blur',stop);document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
$('auto').onclick=async()=>{if(!lease)return error('먼저 ARM을 요청하세요.');try{await api('/api/command',{client_id:client,lease,seq:++seq,action:'autonomous',waypoints:JSON.parse($('waypoints').value)});mode='AUTONOMOUS';v=w=0;}catch(e){error(e.message);}};
for(const id of ['flip','obstacle','grade'])$(id).oninput=async()=>{const grade=Number($('grade').value);$('grade-value').textContent=grade+'°';try{await api('/api/demo',{inverted:$('flip').checked,obstacle:$('obstacle').checked,grade_deg:grade});}catch(e){error(e.message);}};
setInterval(async()=>{
 if(!lease||sending||document.hidden)return;sending=true;
 try{await api('/api/command',{client_id:client,lease,seq:++seq,action:mode==='AUTONOMOUS'&&v===0&&w===0?'heartbeat':'remote',v_m_s:v*Number($('speed').value),yaw_rad_s:w*.4});}
 catch(e){lease=null;error(e.message);}finally{sending=false;}
},100);
const fmt=(x,n=1)=>typeof x==='number'&&Number.isFinite(x)?x.toFixed(n):'—';
function render(s){
 lastState=s;lastStateAt=performance.now();mode=s.mode;
 $('connection').textContent='CONNECTED';$('banner').textContent=s.demo?'SIMULATION · 합성 영상/IMU/모터 · 실제 출력 없음':`HARDWARE · ${s.allow_motors?'명시 ARM 필요':'수신 전용'} · 실제 정지는 별도 확인`;
 $('banner').className='notice'+(s.demo?'':' warn');$('demo').hidden=!s.demo;
 const a=s.attitude,fresh=s.imu_fresh&&a.valid;
 $('roll').textContent=fresh?fmt(a.roll_deg)+'°':'—';$('pitch').textContent=fresh?fmt(a.pitch_deg)+'°':'—';
 $('rotation').textContent=(a.display_rotation_deg||0)+'°';$('estimator').textContent=(a.algorithm||'—').toUpperCase();
 $('attitude-note').textContent=fresh?`${a.healthy?'추정 정상':'보수적 제어 / 자동주행 중단'} · ${fmt(a.elapsed_ms,2)} ms · yaw는 절대 방위가 아님`:'IMU INVALID / STALE · 마지막 화면 회전 유지';
 $('rpm').textContent=`${fmt(s.target_rpm.drive)} / ${fmt(s.target_rpm.steering)} RPM`;
 $('velocity').textContent=s.pose_valid?`${fmt(s.pose.v_m_s,3)} m/s / ${fmt(s.pose.yaw_rad_s,3)} rad/s`:'오도메트리 미확인';
 $('mode').textContent=s.mode;$('reason').textContent=s.reason;
 if(!s.arm_requested&&lease){lease=null;error('제어권 해제됨 · 다시 ARM 필요');}
 if(lease)$('operator').textContent=s.armed?'제어권 활성 · heartbeat 전송 중':'영점 handshake 대기';
 $('mission').textContent=s.pose_valid?`경유점 ${s.waypoint}/${s.waypoints} · 위치 ${fmt(s.pose.x_m,2)}, ${fmt(s.pose.y_m,2)} m · 로컬 dead reckoning`:'기구 환산/오도메트리 미확인 · 자율주행 불가';
 for(const role of ['front','rear']){const c=s.cameras[role],analysis=$('analysis-view').checked,live=analysis?c.detection_fresh:c.fresh;const angle=(c.base_rotation_deg||0)+(a.display_rotation_deg||0);$(role).style.transform=`rotate(${angle}deg) scale(${angle%180===0?1:.5625})`;$(role+'-stale').style.display=live?'none':'grid';$(role+'-stale').textContent=live?'':analysis?'YOLO 결과 없음 / STALE':'영상 없음 / STALE';$(role+'-status').textContent=live?(analysis?'ANALYSIS':'LIVE'):'STALE';const labels=(c.detections||[]).map(d=>`${d.label} ${Math.round(d.confidence*100)}%`).join(' / ');$(role+'-meta').textContent=`frame ${(analysis?c.detection_frame_id:c.frame_id)||'—'} · ${c.synthetic?'합성 객체 표시':c.detection_ok?'YOLO 활성':'YOLO OFF/미확인'} · ${c.blocked?'STOP ZONE':labels||'—'} · 추론 ${fmt(c.inference_ms)} ms`;}
 $('diagnostics').textContent=JSON.stringify({errors:s.errors,backend:s.backend,range:s.ranges},null,2);
 const canvas=$('map'),ctx=canvas.getContext('2d'),scale=canvas.width/(2*s.geofence_m);ctx.clearRect(0,0,canvas.width,canvas.height);ctx.strokeStyle='#2d435b';ctx.beginPath();ctx.moveTo(canvas.width/2,0);ctx.lineTo(canvas.width/2,canvas.height);ctx.moveTo(0,canvas.height/2);ctx.lineTo(canvas.width,canvas.height/2);ctx.stroke();
 ctx.save();ctx.translate(canvas.width/2+s.pose.x_m*scale,canvas.height/2-s.pose.y_m*scale);ctx.rotate(-s.pose.yaw_rad);ctx.fillStyle='#71dfc0';ctx.beginPath();ctx.moveTo(11,0);ctx.lineTo(-8,-6);ctx.lineTo(-8,6);ctx.closePath();ctx.fill();ctx.restore();
}
setInterval(async()=>{if(!token||polling)return;polling=true;try{render(await api('/api/state'));}catch(e){$('connection').textContent='DISCONNECTED';if(performance.now()-lastStateAt>500){v=w=0;lease=null;for(const r of ['front','rear']){$(r+'-stale').style.display='grid';$(r+'-stale').textContent='연결 단절';}}}finally{polling=false;}},150);
setInterval(async()=>{if(!token||framesBusy||document.hidden)return;framesBusy=true;try{await Promise.all(['front','rear'].map(async role=>{const response=await fetch('/api/frame/'+role+($('analysis-view').checked?'?analysis=1':''),{headers:{'X-Tank-Token':token},signal:AbortSignal.timeout(1200)});if(!response.ok)return;const blob=await response.blob(),old=imageURLs[role];imageURLs[role]=URL.createObjectURL(blob);$(role).src=imageURLs[role];if(old)URL.revokeObjectURL(old);}));}catch(e){}finally{framesBusy=false;}},150);
