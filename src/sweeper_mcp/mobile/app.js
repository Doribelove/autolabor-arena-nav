'use strict';
const el = id => document.getElementById(id);
const FINAL = new Set(['SUCCEEDED','FAILED','PREVIEW','ANSWERED','NEEDS_CLARIFICATION','CANCELLED']);
const PHASES = {TRANSCRIBING:'正在识别语音',SUBMITTING:'正在提交',PARSING:'正在理解指令',EXECUTING:'正在执行',SUCCEEDED:'已完成',FAILED:'未完成',PREVIEW:'步骤预览',ANSWERED:'已答复',NEEDS_CLARIFICATION:'请补充信息',CANCELLED:'已取消'};
const TOOLS = {navigate_relative:'相对导航',navigate_map_pose:'地图导航',start_spot_cleaning:'垃圾定点清扫',start_coverage_cleaning:'区域覆盖清扫',get_robot_status:'查询机器人状态',get_navigation_status:'查询导航状态',get_visual_servo_status:'查询垃圾清扫状态',get_coverage_status:'查询覆盖状态',list_saved_coverage_regions:'查询已保存区域',cancel_navigation:'取消导航',stop_spot_cleaning:'停止垃圾清扫',pause_coverage:'暂停覆盖',resume_coverage:'继续覆盖',skip_coverage_region:'跳过当前区域',cancel_coverage:'取消覆盖'};
let token = localStorage.getItem('robotConnection') || '';
const fragment = new URLSearchParams(location.hash.slice(1));
if (fragment.has('key')) { token = fragment.get('key'); localStorage.setItem('robotConnection',token); history.replaceState(null,'',location.pathname); }
let connected=false, parseEnabled=false, robotBusy=false, activeJob=localStorage.getItem('robotLastJob') || '', job=null;
let recorder=null, stream=null, chunks=[], startAt=0, timer=null, discard=false, uploading=false, installPrompt=null;
let polling=false;
el('address').textContent=location.origin;

function notice(text=''){el('notice').textContent=text;el('notice').hidden=!text;}
async function api(path, options={}) {
  const headers = Object.assign({'Authorization':'Bearer '+token}, options.headers || {});
  const controller=new AbortController();const timeout=setTimeout(()=>controller.abort(),15000);
  let response;
  try {response=await fetch(path, Object.assign({}, options, {headers, cache:'no-store',signal:controller.signal}));}
  finally {clearTimeout(timeout);}
  let data; try {data=await response.json();} catch (_) {throw new Error('服务器返回异常，请检查导航程序。');}
  if (!response.ok) throw new Error(data.error || '连接失败');
  return data;
}
function updateControls(){
  const busy=uploading || (job && !FINAL.has(job.state));
  el('record').disabled=!recorder && (!connected || !parseEnabled || robotBusy || busy);
  el('sendText').disabled=!connected || !parseEnabled || robotBusy || busy || !!recorder;
  el('enableParse').hidden=!connected || parseEnabled;
}
function renderJob(value){
  job=value; el('phase').textContent=PHASES[value.state] || value.state;
  el('transcript').textContent=value.transcript || (value.state==='TRANSCRIBING'?'已收到录音，正在本机识别…':'正在提交指令…');
  el('reuse').hidden=!value.transcript;
  el('result').textContent=value.error || value.result || '';
  el('plan').replaceChildren();
  for (const step of (value.plan && value.plan.steps) || []) {
    const li=document.createElement('li'); li.textContent=step.description || TOOLS[step.tool] || step.tool;
    const small=document.createElement('small');small.textContent=TOOLS[step.tool] || step.tool;li.append(small);el('plan').append(li);
  }
  el('cancel').hidden=FINAL.has(value.state);
  updateControls();
}
async function poll(){
  if(polling)return;polling=true;
  if (!token) {connected=false;el('connection').textContent='未连接';el('connection').className='badge offline';notice('请先扫描电脑上的连接二维码，或在下方填写连接码。');updateControls();polling=false;return;}
  try {
    const data=await api('/api/status');connected=data.connected;parseEnabled=!!data.ai.parse_authorized;robotBusy=!!data.ai.task_active;
    if(!recorder)el('recordHint').textContent=data.asr && data.asr.phase==='LOADING'?'语音模型正在预热；现在也可直接输入文字。':'例如：向前走两米，然后清扫周围垃圾';
    el('connection').textContent=connected?'已连接机器人':'等待导航';el('connection').className='badge'+(connected?'':' offline');
    el('mode').textContent=data.ai.control_authorized?'允许执行任务':'只解析 · 不执行';
    el('modeDetail').textContent=(data.navigation.chassis_enabled===false?'底盘接口关闭。':'')+(data.ai.control_authorized?'任务将按 Qt 当前控制权限执行。':'识别语音并展示步骤，执行开关沿用 Qt。');
    if (activeJob && !uploading) {
      try {renderJob(await api('/api/jobs/'+activeJob));}
      catch (error) {if (/找不到/.test(error.message)){activeJob='';job=null;localStorage.removeItem('robotLastJob');}else throw error;}
    }
    if (connected && navigator.onLine && !el('notice').dataset.sticky) notice();
  } catch (error) {connected=false;el('connection').textContent='连接中断';el('connection').className='badge offline';notice(error.message+'，不会自动重发指令。');}
  polling=false;updateControls();
}
async function send(content,audio){
  uploading=true;updateControls();notice();
  const id=crypto.randomUUID();
  activeJob=id;localStorage.setItem('robotLastJob',id);
  try {
    const value=await api(audio?'/api/audio':'/api/text', {method:'POST',headers:audio?{'Content-Type':content.type || 'application/octet-stream','X-Request-ID':id}:{'Content-Type':'application/json'},body:audio?content:JSON.stringify({id,text:content})});
    activeJob=id;localStorage.setItem('robotLastJob',id);renderJob(value);
    el('resultCard').scrollIntoView({behavior:'smooth',block:'nearest'});
  } catch(error){notice(error.message);el('notice').dataset.sticky='1';}
  finally {uploading=false;updateControls();}
}
function closeMicrophone(){ if(stream){for(const track of stream.getTracks())track.stop();stream=null;}clearInterval(timer);timer=null; }
function stopRecording(abandon=false){
  if(!recorder)return;discard=abandon;
  if(recorder.state!=='inactive')recorder.stop();
  closeMicrophone();
}
async function startRecording(){
  if(!window.isSecureContext || !(navigator.mediaDevices && navigator.mediaDevices.getUserMedia)){notice('浏览器录音需要可信 HTTPS。请先按连接说明安装证书，再用 Chrome 打开专用链接。');el('notice').dataset.sticky='1';return;}
  if(!window.MediaRecorder){notice('当前浏览器不支持录音，请使用新版 Chrome。');return;}
  try {
    delete el('notice').dataset.sticky;notice();
    stream=await navigator.mediaDevices.getUserMedia({audio:{echoCancellation:true,noiseSuppression:true},video:false});
    const type=['audio/webm;codecs=opus','audio/webm','audio/mp4'].find(t=>MediaRecorder.isTypeSupported(t));
    recorder=new MediaRecorder(stream,type?{mimeType:type}:{});chunks=[];discard=false;startAt=Date.now();
    recorder.ondataavailable=e=>{if(e.data.size)chunks.push(e.data);};
    recorder.onstop=()=>{
      const audio=new Blob(chunks,{type:recorder.mimeType});const abandoned=discard;
      recorder=null;chunks=[];closeMicrophone();el('record').classList.remove('recording');el('recordLabel').textContent='点击开始录音';el('record').setAttribute('aria-label','开始录音');el('discard').hidden=true;el('timer').textContent='最长 30 秒';
      updateControls();if(!abandoned)send(audio,true);
    };
    recorder.onerror=()=>{notice('录音发生错误，请重试。');stopRecording(true);};
    recorder.start(250);el('record').classList.add('recording');el('recordLabel').textContent='结束并发送';el('record').setAttribute('aria-label','结束并发送');el('discard').hidden=false;
    timer=setInterval(()=>{const seconds=Math.floor((Date.now()-startAt)/1000);el('timer').textContent=String(seconds).padStart(2,'0')+' / 30 秒';if(seconds>=30)stopRecording();},200);
    updateControls();
  }catch(error){closeMicrophone();notice(error.name==='NotAllowedError'?'未获得麦克风权限，请在浏览器网站设置中允许录音。':error.message);el('notice').dataset.sticky='1';}
}
el('record').onclick=()=>recorder?stopRecording():startRecording();
el('discard').onclick=()=>stopRecording(true);
el('sendText').onclick=()=>{const text=el('text').value.trim();if(text)send(text,false);else notice('请先输入指令。');};
el('reuse').onclick=()=>{el('text').value=(job && job.transcript) || '';el('text').focus();};
el('cancel').onclick=async()=>{try{renderJob(await api('/api/cancel',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({id:activeJob})}));}catch(error){notice(error.message);}};
el('enableParse').onclick=async()=>{try{await api('/api/enable-parse',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});await poll();}catch(error){notice(error.message);}};
el('connect').onclick=()=>{
  let value=el('key').value.trim();try{if(value.includes('://'))value=new URLSearchParams(new URL(value).hash.slice(1)).get('key') || '';}catch(_){value='';}
  if(!value){notice('请粘贴连接码或电脑上的专用链接。');return;}
  token=value;localStorage.setItem('robotConnection',token);el('key').value='';delete el('notice').dataset.sticky;poll();
};
addEventListener('beforeinstallprompt',event=>{event.preventDefault();installPrompt=event;el('install').hidden=false;});
el('install').onclick=async()=>{if(installPrompt){await installPrompt.prompt();installPrompt=null;el('install').hidden=true;}};
addEventListener('pagehide',()=>stopRecording(true));
addEventListener('offline',()=>{connected=false;notice('网络已断开，不会自动重发指令。');updateControls();});
if('serviceWorker' in navigator && window.isSecureContext)navigator.serviceWorker.register('/sw.js').catch(()=>{});
poll();setInterval(poll,1500);
