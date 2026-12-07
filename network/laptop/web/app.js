import {ManualStream} from './manual.js';
import {KEYMAP, STEP_OPTIONS, axesFor, keyForEvent, modeView, shouldSwallowSpace, espOf} from './mode.js';
import {MissionTracker, SpatialGridView, targetStyle} from './spatial.js';
const $=id=>document.getElementById(id);
const motionButtons=[...document.querySelectorAll('.motion')];
let fresh=false,inhibited=true,enabled=false,paused=true,estopped=true,lastState=null,lastStateAt=0,inputGeneration='';
// Operator mode request not yet confirmed by Pi/ESP32 state ('manual' | 'auto' | null).
let localRequested=null,localRequestedAt=0,takeoverReady=false;
let step=STEP_OPTIONS[0],activeStep=STEP_OPTIONS[0],deadmanSource=null,fanHeld=null,fanSource=null;
let pollTimer=null,pollSeq=0,stateAbort=null,capturesTimer=null,capturesInFlight=false,capturesConfigured=true,lastRemoteKey='',lastLocalKey='';
let currentLabPhase='balloon',currentGoalColor=null,goalPending=null,goalPendingAt=0;
const tracker=new MissionTracker();
const spatialView=new SpatialGridView($('spatial-canvas'));
let lastEventSig='';
const telemetryNodes=new Map();
const held=new Map(); // motion token -> owning source (pointer id or 'key:<token from e.code>')
const text=(id,value)=>{const el=$(id);if(el&&el.textContent!==value)el.textContent=value;};
function needsGeneration(path,payload){return (path==='/api/manual'&&payload.hold)||path==='/api/estop/reset'||path==='/api/resume'||(path==='/api/mode'&&payload.mode==='auto');}
function timeoutSignal(timeoutMs,signal){
 const t=typeof AbortSignal==='function'&&typeof AbortSignal.timeout==='function'?AbortSignal.timeout(timeoutMs):null;
 if(signal&&t&&typeof AbortSignal.any==='function')return AbortSignal.any([signal,t]);
 return signal||t||undefined;
}
async function request(path,payload,opts={}){
 const timeoutMs=opts.timeoutMs??(path==='/api/manual'?1500:(path==='/api/state'||path==='/api/captures')?2000:4000);
 const signal=timeoutSignal(timeoutMs,opts.signal);
 const response=await fetch(path,{method:payload===undefined?'GET':'POST',headers:payload===undefined?{}:{'Content-Type':'application/json','X-DTR-Request':'1',...(needsGeneration(path,payload)?{'X-DTR-Control-Generation':inputGeneration}:{})},body:payload===undefined?undefined:JSON.stringify(payload),cache:'no-store',...(signal?{signal}:{})});
 if(!response.ok)throw Error((await response.text()).slice(0,240)||`HTTP ${response.status}`);
 return response.json();
}
const stream=new ManualStream(request,value=>text('receipt',value),()=>{if(localRequested==='auto')localRequested=null;disable(false);},()=>renderButtons());
const heldCount=()=>held.size+(deadmanSource!==null?1:0);
// A manual hold or its queued release is still on the wire: Auto would discard it.
const streamBusy=()=>stream.busy||stream.releasePending;
// Either latch counts: the Pi's E-stop request or the ESP32's own report (controller-only E-stop).
const anyEstop=(v=view())=>estopped||v.anyEstop||v.esp?.estop_latched===true;
const view=()=>modeView(lastState&&fresh?lastState:{...(lastState||{}),connected:false},localRequested,heldCount(),streamBusy());
function requestMode(mode){localRequested=mode;localRequestedAt=Date.now();}
function refreshStateNow(){if(pollTimer!==null){clearTimeout(pollTimer);pollTimer=null;}if(stateAbort){stateAbort.abort();stateAbort=null;}pollState();}
// HTTP 200 with a REJECTED/BUSY receipt: the request is over, stop waiting for it.
function modeResult(mode){return result=>{const status=result?.receipt?.status;if((status==='REJECTED'||status==='BUSY')&&localRequested===mode){localRequested=null;if(mode==='manual')takeoverReady=false;}renderButtons();refreshStateNow();};}

function clearActive(){
 held.clear();deadmanSource=null;fanHeld=null;fanSource=null;
 motionButtons.forEach(b=>b.classList.remove('active'));
 $('deadman').classList.remove('active');
 $('fan-suction').classList.remove('active');
 $('fan-blow').classList.remove('active');
}
function disable(release=true){const wasActive=enabled||deadmanSource!==null||stream.axes!==null;enabled=false;stream.axes=null;$('enable').checked=false;clearActive();if(release&&wasActive)stream.release();renderButtons();}
const canFly=()=>enabled&&fresh&&!inhibited&&!view().autoish;
function sendHold(){
 if(deadmanSource===null)return;
 const axes=axesFor(held.keys(),activeStep),neutral=Object.values(axes).every(v=>v===0)&&fanHeld===null;
 const payload=neutral?{...axes,arm_hold:true}:(fanHeld?{...axes,fan:fanHeld}:axes);
 stream.hold(payload);stream.tick();
 motionButtons.forEach(b=>b.classList.toggle('active',held.has(b.dataset.key)));
 $('fan-suction').classList.toggle('active',fanHeld==='suction');
 $('fan-blow').classList.toggle('active',fanHeld==='blow');
 renderPad();
}
function startFan(mode,source){
 if(!canFly()||deadmanSource===null||fanHeld===mode)return;
 fanHeld=mode;fanSource=source;sendHold();
}
function stopFan(mode,source){
 if(fanHeld!==mode||fanSource!==source)return;
 fanHeld=null;fanSource=null;
 if(deadmanSource!==null)sendHold();
 else{$('fan-suction').classList.remove('active');$('fan-blow').classList.remove('active');}
}
function startDeadman(source){
 if(!canFly()||deadmanSource!==null)return;
 deadmanSource=source;$('deadman').classList.toggle('active',true);
 sendHold();renderButtons();
}
function stopDeadman(source){
 if(deadmanSource!==source)return;
 clearActive();stream.release();renderButtons();
}
function press(key,source){
 if(!canFly()||deadmanSource===null||!KEYMAP[key]||held.has(key))return;
 activeStep=step;held.set(key,source);sendHold();
}
function releaseKey(key,source){
 if(!held.has(key)||held.get(key)!==source)return;
 held.delete(key);
 if(deadmanSource!==null)sendHold();
 else{motionButtons.forEach(b=>b.classList.toggle('active',held.has(b.dataset.key)));stream.release();}
}
// Safety-class: bypasses any pending hold, clears local input, keeps console ready.
function takeover(){
 requestMode('manual');takeoverReady=true;
 clearActive();stream.axes=null;
 enabled=fresh&&!inhibited;$('enable').checked=enabled;
 stream.stop('/api/mode',{mode:'manual'},modeResult('manual'));
 renderButtons();
}
function renderPad(v=view()){
 if(v.autoish){text('pad-center','Press Space or Take Over to fly manually');return;}
 if(deadmanSource===null){text('pad-center',`Hold deadman to fly · ${Math.round(step*100)}% step`);return;}
 const a=axesFor(held.keys(),activeStep),f=x=>`${x>0?'+':''}${Math.round(x*100)}`;
 text('pad-center',`F ${f(a.forward)} · R ${f(a.right)} · U ${f(a.up)} · Yaw ${f(a.yaw)}${fanHeld?' · Fan '+fanHeld.toUpperCase():''}`);
}
function setAttr(el,name,val){const s=String(val);if(typeof el.getAttribute!=='function'||el.getAttribute(name)!==s)el.setAttribute(name,s);}
function syncGoal(goal,phase){
 if(phase==='balloon'||phase==='goal')currentLabPhase=phase;
 if(goal==='yellow'||goal==='orange'){
  currentGoalColor=goal;
  if(goalPending===goal||(goalPending&&Date.now()-goalPendingAt>3000))goalPending=null;
 }
}
function renderGoal(){
 if(goalPending&&Date.now()-goalPendingAt>3000)goalPending=null;
 const active=goalPending||currentGoalColor;
 const yBtn=$('goal-yellow'),oBtn=$('goal-orange');
 const canChoose=capturesConfigured;
 yBtn.disabled=!canChoose;oBtn.disabled=!canChoose;
 setAttr(yBtn,'aria-pressed',active==='yellow');
 setAttr(oBtn,'aria-pressed',active==='orange');
 const label=c=>c==='yellow'?'Yellow Goal':c==='orange'?'Orange Goal':c;
 if(!canChoose)text('goal-status','Goal selector unavailable (Pi lab tunnel offline)');
 else if(goalPending)text('goal-status',`Switching to ${label(goalPending)}…`);
 else if(currentGoalColor)text('goal-status',`Active: ${label(currentGoalColor)} (phase: ${currentLabPhase})`);
 else text('goal-status','Pick Yellow or Orange once Pi connects');
 const labForm=$('lab-config');
 const gSel=labForm?.elements?.namedItem?.('goal_color');
 if(gSel&&active&&gSel.value!==active)gSel.value=active;
 const pSel=labForm?.elements?.namedItem?.('phase');
 if(pSel&&currentLabPhase&&pSel.value!==currentLabPhase)pSel.value=currentLabPhase;
}
async function selectGoalColor(color){
 if(color!=='yellow'&&color!=='orange')return;
 const phase=currentLabPhase==='goal'?'goal':'balloon';
 goalPending=color;goalPendingAt=Date.now();renderGoal();
 try{
  await request('/api/captures/config',{phase,goal_color:color});
  currentGoalColor=color;currentLabPhase=phase;
  renderGoal();refreshStateNow();await captures();
 }catch(e){
  goalPending=null;renderGoal();
  text('goal-status',`Goal switch failed: ${e.message}`);
  text('capture-status','Capture request failed: '+e.message);
 }
}
function renderButtons(){
 const v=view(),blocked=!enabled||!fresh||inhibited||v.autoish;
 $('enable').disabled=!fresh||inhibited||v.autoish;
 $('deadman').disabled=blocked;
 const motionBlocked=blocked||deadmanSource===null;
 motionButtons.forEach(b=>{if(b.disabled!==motionBlocked)b.disabled=motionBlocked;});
 $('fan-suction').disabled=motionBlocked;
 $('fan-blow').disabled=motionBlocked;
 const estop=anyEstop(v);
 const resumeBtn=$('resume');
 $('reset-estop').disabled=!(fresh&&estop);resumeBtn.disabled=!fresh||!paused||estop;
 resumeBtn.classList.toggle('ready',!resumeBtn.disabled);
 $('disarm').disabled=false;$('pause').disabled=false;$('estop').disabled=false;
 const manual=$('mode-manual'),auto=$('mode-auto');
 manual.disabled=false;if(manual.textContent!==v.manualLabel)manual.textContent=v.manualLabel;manual.classList.toggle('urgent',v.takeoverUrgent);setAttr(manual,'aria-pressed',v.mode==='manual'&&!v.autoish);
 auto.disabled=!v.autoEnabled;if(auto.textContent!==v.autoLabel)auto.textContent=v.autoLabel;setAttr(auto,'aria-pressed',v.mode==='auto');
 const badge=$('mode-badge');if(badge.textContent!==v.modeText)badge.textContent=v.modeText;if(badge.dataset.mode!==v.mode)badge.dataset.mode=v.mode;
 const esp=$('esp-badge');if(esp.textContent!==v.espText)esp.textContent=v.espText;if(esp.dataset.state!==v.espState)esp.dataset.state=v.espState;
 const pill=$('bench-pill');if(pill.textContent!==v.headerText)pill.textContent=v.headerText;if(pill.dataset.state!==v.headerState)pill.dataset.state=v.headerState;
 text('mode-hint',v.pendingHint||(v.autoConfirmed?'Autonomous in control. Press Space or Take Over to fly manually.':v.autoish?'Autonomous requested · waiting for confirmation. Press Space or Take Over to fly manually.':v.autoReason&&v.autoReason!=='Autonomous active'?`Autonomous unavailable: ${v.autoReason}.`:'Autonomous ready.'));
 const padMode=v.autoish?'auto':'manual';if($('pad').dataset.mode!==padMode)$('pad').dataset.mode=padMode;
 renderGoal();
 renderPad(v);
}

$('enable').addEventListener('change',()=>{enabled=$('enable').checked&&fresh&&!inhibited&&!view().autoish;if(!enabled)disable();renderButtons();});
$('step').addEventListener('change',e=>{const value=Number(e.target.value);if(STEP_OPTIONS.includes(value))step=value;renderPad();});
const deadman=$('deadman');
deadman.addEventListener('pointerdown',e=>{e.preventDefault();if(deadmanSource!==null)return;deadman.setPointerCapture(e.pointerId);startDeadman(e.pointerId);});
for(const event of ['pointerup','pointercancel','lostpointercapture'])deadman.addEventListener(event,e=>stopDeadman(e.pointerId));
motionButtons.forEach(b=>{
 b.disabled=true;
 b.addEventListener('pointerdown',e=>{e.preventDefault();if(held.has(b.dataset.key))return;b.setPointerCapture(e.pointerId);press(b.dataset.key,e.pointerId);});
 for(const event of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(event,e=>releaseKey(b.dataset.key,e.pointerId));
});
for(const [id,mode] of [['fan-suction','suction'],['fan-blow','blow']]){
 const btn=$(id);btn.disabled=true;
 btn.addEventListener('pointerdown',e=>{e.preventDefault();btn.setPointerCapture(e.pointerId);startFan(mode,e.pointerId);});
 for(const event of ['pointerup','pointercancel','lostpointercapture'])btn.addEventListener(event,e=>stopFan(mode,e.pointerId));
}
const isSpace=e=>e.code==='Space'||e.key===' ';
const fanKeyForEvent=e=>e?.code==='KeyZ'?'suction':e?.code==='KeyX'?'blow':null;
document.addEventListener('keydown',e=>{
 if(e.key==='Escape'){e.preventDefault();if(!e.repeat)pause();return;}
 if(e.ctrlKey||e.altKey||e.metaKey)return;
 if(!shouldSwallowSpace(e.target))return; // typing in a text field
 if(isSpace(e)){
  // Let Space toggle the Enable checkbox natively until controls are enabled.
  if(e.target===$('enable')&&!enabled&&!view().autoish)return;
  e.preventDefault(); // never activates a focused button
  if(e.repeat)return;
  if(view().autoish)takeover();else startDeadman('keyboard');
  return;
 }
 const fmode=fanKeyForEvent(e);
 if(fmode&&enabled&&!view().autoish){e.preventDefault();if(!e.repeat)startFan(fmode,'key:'+fmode);return;}
 const key=keyForEvent(e);
 if(!key)return;
 if(view().autoish){e.preventDefault();renderPad();return;} // ignored in Auto
 if(enabled){e.preventDefault();if(!e.repeat)press(key,'key:'+key);}
});
document.addEventListener('keyup',e=>{
 if(isSpace(e)){if(shouldSwallowSpace(e.target))e.preventDefault();stopDeadman('keyboard');return;}
 const fmode=fanKeyForEvent(e);
 if(fmode){stopFan(fmode,'key:'+fmode);return;}
 const key=keyForEvent(e); // physical key: Option/Shift variants still release
 if(key)releaseKey(key,'key:'+key);
});
window.addEventListener('blur',()=>disable());document.addEventListener('visibilitychange',()=>{if(document.hidden){disable();if(capturesTimer!==null){clearTimeout(capturesTimer);capturesTimer=null;}}else if(capturesConfigured&&capturesTimer===null){captures();}});window.addEventListener('pagehide',()=>disable());
function safety(path){localRequested=null;takeoverReady=false;disable(false);text('receipt','Pending Pi receipt; local input cleared.');stream.stop(path,{},()=>refreshStateNow());}
function pause(){paused=true;inhibited=true;safety('/api/pause');}
$('pause').onclick=pause;
$('resume').onclick=()=>{if(fresh&&paused&&!anyEstop())safety('/api/resume');};
$('estop').onclick=()=>{paused=true;estopped=true;inhibited=true;safety('/api/estop');};
$('reset-estop').onclick=()=>{if(fresh&&anyEstop())safety('/api/estop/reset');};
$('disarm').onclick=()=>safety('/api/disarm');
$('mode-manual').onclick=()=>takeover();
$('mode-auto').onclick=()=>{
 // autoEnabled is false while input is held or a release is still queued.
 const v=view();if(!v.autoEnabled||streamBusy())return;
 requestMode('auto');takeoverReady=false;clearActive();stream.axes=null;
 stream.stop('/api/mode',{mode:'auto'},modeResult('auto'));renderButtons();
};

function display(value,unit=''){
 if(value===null||value===undefined)return 'Unavailable';
 const digits=unit===' ms'||unit===' errors'?0:(unit===' fps'||unit===' °C'||unit===' °'?1:unit===' V'?2:3);
 const format=x=>typeof x==='number'?x.toLocaleString(undefined,{maximumFractionDigits:digits}):x;
 return `${Array.isArray(value)?value.map(format).join(', '):format(value)}${unit}`;
}
const yesNo=(value,yes='Yes',no='No')=>value===true?yes:value===false?no:'Unavailable';
const OWNER={none:'None',local_pilot:'Local pilot',remote_manual:'Remote manual (laptop)',vision:'Vision (autonomous)'};
function ackText(esp){
 if(!esp||!esp.ack_magic||esp.ack_magic==='NONE')return 'None';
 const reason=esp.reject_reason&&esp.reject_reason!=='NONE'?` (${esp.reject_reason})`:'';
 return `${esp.ack_magic} #${esp.ack_seq} ${esp.ack_result}${reason}`;
}
function row(label,value){const d=document.createElement('div'),dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=label;dd.textContent=value;d.append(dt,dd);return d;}
function renderList(id,pairs){
 let map=telemetryNodes.get(id);
 if(!map||map.size!==pairs.length){
  map=new Map();const nodes=[];
  for(const [label,value] of pairs){const d=row(label,value);map.set(label,d.children[1]);nodes.push(d);}
  $(id).replaceChildren(...nodes);telemetryNodes.set(id,map);return;
 }
 for(const [label,value] of pairs){const dd=map.get(label);if(dd&&dd.textContent!==value)dd.textContent=value;}
}
function renderSpatial(s,v){
 const snap=tracker.update(s,v,fresh);
 const st=snap.stage;
 const banner=$('mission-banner');
 if(banner)banner.dataset.stage=snap.recentlyScored&&st.stage==='search'?'scored':st.stage;
 text('mission-headline',snap.recentlyScored&&st.stage==='search'?'GOAL SCORED! Hunting next balloon':st.label);
 text('mission-detail',st.detail);
 text('caught-count',`Caught: ${snap.capturedCount}`);
 text('scored-count',`Scored: ${snap.scoredCount}`);
 const order=['search','track','capture','caught','goal_track','enter'];
 const activeIdx=order.indexOf(st.stage);
 const stepsEl=$('mission-steps');
 if(stepsEl&&stepsEl.children){
  for(const li of [...stepsEl.children]){
   const idx=order.indexOf(li.dataset?.step);
   if(idx<0)continue;
   if(li.dataset)li.dataset.state=activeIdx<0?'idle':idx<activeIdx?'done':idx===activeIdx?'active':'idle';
  }
 }
 const tgt=snap.target,pos=snap.pos;
 const scorePct=tgt?.score!=null?` (${Math.round(tgt.score*100)}%)`:'';
 text('coord-target',tgt?`Target: ${targetStyle(tgt.label).name}${scorePct}`:'Target: None in view');
 if(pos){
  const sg=n=>`${n>=0?'+':''}${n.toFixed(2)}`;
  text('coord-xyz',`Fwd ${pos.fwd.toFixed(2)} m · Right ${sg(pos.right)} m · Up ${sg(pos.up)} m${pos.rayOnly?' (bearing)':''}`);
 }else{
  text('coord-xyz','XYZ: Waiting for target lock');
 }
 const boxPct=Array.isArray(tgt?.box)&&tgt.box.length===4?`${Math.round(((tgt.box[2]-tgt.box[0])/320)*100)}% wide`:'—';
 const fanText=st.fanActive?'Fan: ESP32 ON':st.fanRequested?'Fan: Pi ON':'Fan: Off';
 text('coord-box',`Box: ${boxPct} · ${fanText}`);
 spatialView.render(snap);
 const list=$('mission-events');
 const sig=snap.events.length?`${snap.events.length}:${snap.events[0].time}:${snap.events[0].title}`:'empty';
 if(list&&sig!==lastEventSig){
  lastEventSig=sig;
  if(!snap.events.length){
   const li=document.createElement('li');li.className='ev-empty';li.textContent='Waiting for live telemetry events…';list.replaceChildren(li);
  }else{
   const nodes=snap.events.map(ev=>{
    const li=document.createElement('li');li.className=`ev ev-${ev.kind}`;
    const tm=document.createElement('time');tm.textContent=ev.time;
    const ttl=document.createElement('strong');ttl.textContent=ev.title;
    li.append(tm,ttl);
    if(ev.detail){const sp=document.createElement('span');sp.textContent=ev.detail;li.append(sp);}
    return li;
   });
   list.replaceChildren(...nodes);
  }
 }
}
for(const [id,preset] of [['view-iso','iso'],['view-top','top'],['view-side','side']]){
 const btn=$(id);
 if(btn)btn.onclick=()=>{
  spatialView.setPreset(preset);
  for(const [bid,bp] of [['view-iso','iso'],['view-top','top'],['view-side','side']]){
   const b=$(bid);if(b)setAttr(b,'aria-pressed',bp===preset);
  }
 };
}
if($('clear-trail'))$('clear-trail').onclick=()=>{tracker.clearTrail();if(spatialView.lastSnap)spatialView.render({...spatialView.lastSnap,trail:[]});};
if($('clear-events'))$('clear-events').onclick=()=>{tracker.clearEvents();lastEventSig='';renderSpatial(lastState,view());};
function renderTelemetry(s,v){
 const t=fresh?s.telemetry:null,vis=t?.vision,esp=fresh?espOf(s):null;
 const visionFresh=vis?.ready===true&&vis.age_ms!=null&&vis.age_ms<=2000,target=visionFresh?vis.target:null;
 const intent=visionFresh&&vis.intent?String(vis.intent).toUpperCase():null;
 renderList('telemetry-flight',[
  ['Pi mode',t?`${display(t.mode??s.mode_requested)} · ${s.mode_status||'unknown'}`:'Unavailable'],
  ['Auto active',yesNo(t?.auto_active)],
  ['ESP32 connected',fresh?yesNo(v.espConnected):'Unavailable'],
  ['ESP32 actual mode',esp?display(esp.mode):'Unavailable'],
  ['ESP32 owner',esp?OWNER[esp.owner]||display(esp.owner):'Unavailable'],
  ['ESP32 armed',yesNo(esp?.armed,'Armed','Disarmed')],
  ['Capture fan active',yesNo(esp?.fan_active,'Active','Off')],
  ['Physical D9 switch',yesNo(esp?.physical_enable,'Closed / Enabled','Open / Disabled')],
  ['Switch cycle needed',yesNo(esp?.needs_switch_cycle,'Yes · cycle D9 switch','No')],
  ['Failsafe',yesNo(esp?.failsafe,'Active','Clear')],
  ['E-stop latch',yesNo(esp?.estop_latched,'Latched','Clear')],
  ['Last ESP32 ACK',esp?ackText(esp):'Unavailable'],
  ['ESP32 frame age',esp?`${display(esp.age_ms,' ms')} · E1 ${display(esp.e1_age_ms,' ms')} · E2 ${display(esp.e2_age_ms,' ms')}`:'Unavailable'],
  ['Battery',display(esp?.battery_v??t?.battery_v,' V')],
  ['Bus errors',esp?`${display(esp.bus_errors)}${esp.last_error?' · '+esp.last_error:''}`:'Unavailable'],
  ['Controller',t?.controller_status||'Unavailable'],
  ['Manual input',t?`${t.manual?.hold?'Held':'Released'} / ${display(t.manual?.age_ms,' ms old')}`:'Unavailable'],
 ]);
 renderList('telemetry-vision',[
  ['Source ready',vis?`${visionFresh?'Ready':'Not ready'}${vis.error?' / '+vis.error:''}`:'Unavailable'],
  ['Frame age',display(vis?.age_ms,' ms')],
  ['Phase / Goal color',vis?`${display(vis.phase)} / ${display(vis.goal)}`:'Unavailable'],
  ['Vision intent',intent||'Unavailable'],
  ['Fan requested',visionFresh?yesNo(vis.fan):'Unavailable'],
  ['Target',target?.label||'Unavailable'],
  ['Yaw',display(target?.yaw_deg,' °')],
  ['Elevation',display(target?.elev_m,' m')],
  ['Travel',display(target?.travel_m,' m')],
  ['FPS',display(visionFresh?vis?.fps:null,' fps')],
  ['Pi CPU temp',display(t?.cpu_temp_c,' °C')],
  ['Mapping',vis?`Lens: ${vis.lens_calibrated===true?'fitted':vis.lens_calibrated===false?'not calibrated':'unavailable'} / mount: ${vis.mount_calibrated===true?'measured':vis.mount_pose_estimated===true?'estimated':vis.mount_calibrated===false?'not measured':'unavailable'} / range: ${vis.range_qualified===true?'qualified':'unqualified'}`:'Unavailable'],
  ['Journals',`Laptop: ${s.local_journal_ok==null?'unavailable':s.local_journal_ok?'healthy':'error'} / Pi: ${t==null?'unavailable':t.journal_ok?'healthy':'error'}`],
 ]);
}
async function pollState(){
 const seq=++pollSeq;
 const ctrl=typeof AbortController==='function'?new AbortController():null;
 stateAbort=ctrl;
 try{
  const s=await request('/api/state',undefined,ctrl?{signal:ctrl.signal}:undefined);
  if(seq!==pollSeq)return;
  const nextGeneration=s.input_generation||'';if(inputGeneration&&nextGeneration!==inputGeneration)disable(false);inputGeneration=nextGeneration;lastState=s;lastStateAt=Date.now();fresh=s.connected===true&&s.age_ms!=null&&s.age_ms<=750;inhibited=s.input_inhibited!==false;paused=s.pause_requested!==false;estopped=s.estop_requested!==false;if(!fresh||inhibited)disable();const t=fresh?s.telemetry:null;if(t?.controller_status?.includes('input_reset_required=true'))disable();
  syncGoal(t?.vision?.goal,t?.vision?.phase);
  let v=modeView(s,localRequested,heldCount(),streamBusy());
  if(localRequested&&(v.mode===localRequested||Date.now()-localRequestedAt>5000)){localRequested=null;v=modeView(s,null,heldCount(),streamBusy());}
  if(v.autoish&&heldCount()>0){clearActive();stream.release();}
  if(v.mode==='paused'||v.mode==='estop'||v.mode==='failsafe')takeoverReady=false;
  else if(takeoverReady&&fresh&&!inhibited&&!v.autoish){takeoverReady=false;enabled=true;$('enable').checked=true;}
  const conn=$('connection');if(conn)conn.dataset.state=fresh?'connected':'offline';
  text('connection',fresh?'Pi link connected':'Pi link unavailable / stale: join DTR-Drone-Bench Wi-Fi');text('age',`Link age: ${display(s.age_ms,' ms')}`);text('source',`Source: ${t?.vision?.source||'Unavailable'}`);text('inhibition',`Pause: ${s.pause_status||'unavailable'} / E-stop: ${s.estop_status||'unavailable'}${inhibited?' · Manual input inhibited':''}`);
  renderTelemetry(s,v);renderSpatial(s,v);renderButtons();
 }catch(error){
  if(seq!==pollSeq||ctrl?.signal.aborted)return;
  const conn=$('connection');if(conn)conn.dataset.state='offline';
  fresh=false;inhibited=true;disable();text('connection','Pi link unavailable: check DTR-Drone-Bench Wi-Fi and the laptop station');text('source','Source unavailable');text('age','Age unavailable');telemetryNodes.clear();$('telemetry-flight').replaceChildren(row('Telemetry','Unavailable: '+error.message));$('telemetry-vision').replaceChildren(row('Vision','Unavailable'));renderSpatial(null,view());renderButtons();
 }finally{
  if(stateAbort===ctrl)stateAbort=null;
  if(seq===pollSeq)pollTimer=setTimeout(pollState,200);
 }
}
function localLink(url,label){if(typeof url!=='string'||!/^\/captures\/[A-Za-z0-9_-]+\//.test(url))return null;const a=document.createElement('a');a.href=url;a.textContent=label;return a;}
async function captures(){
 if(capturesInFlight)return;
 capturesInFlight=true;
 if(capturesTimer!==null){clearTimeout(capturesTimer);capturesTimer=null;}
 try{
  const s=await request('/api/captures');
  capturesConfigured=s.configured!==false;
  syncGoal(s.lab?.goal_color,s.lab?.phase);
  renderGoal();
  text('capture-status',`${s.configured?'Capture service':'Capture service not configured'}: ${s.status||'idle'}${s.total_bytes?` (${s.bytes_downloaded||0} / ${s.total_bytes} bytes)`:''}${s.error?' / '+s.error:''}${s.lab?` · Pi phase: ${s.lab.phase??'unavailable'} / ${s.lab.goal_color??'unavailable'}`:''}`);
  $('start-capture').disabled=!s.configured||s.busy||!s.lab?.ready||['capturing','exporting'].includes(s.lab?.capture?.state);
  const remoteKey=JSON.stringify([Boolean(s.busy),s.remote||[]]);
  if(remoteKey!==lastRemoteKey){
   lastRemoteKey=remoteKey;
   const remote=$('remote-captures');remote.replaceChildren();
   for(const item of s.remote||[]){const d=document.createElement('div');d.className='captureitem';const info=document.createElement('span');info.textContent=item.id;const small=document.createElement('small');small.textContent=`${display(item.frames)} frames / ${display(item.bytes,' bytes')} / ${item.source||'source unavailable'}`;info.append(small);const b=document.createElement('button');b.textContent='Transfer & process';b.disabled=s.busy;b.onclick=()=>captureAction('/api/captures/collect',{id:item.id});d.append(info,b);remote.append(d);}
   if(!remote.children.length)remote.textContent='No finished raw takes available.';
  }
  const localKey=JSON.stringify(s.local||[]);
  if(localKey!==lastLocalKey){
   lastLocalKey=localKey;
   const local=$('local-captures');local.replaceChildren();
   for(const item of s.local||[]){const d=document.createElement('div');d.className='captureitem';const info=document.createElement('span');info.textContent=item.id;const small=document.createElement('small');small.textContent=`${item.status||'unknown'}${item.capture_complete===false?' · Incomplete take':''} / ${item.source||'source unavailable'}${item.error?' / '+item.error:''}`;info.append(small);d.append(info);if(item.status==='ready'){const a=localLink(item.review_url,'Open review');if(a)d.append(a);}local.append(d);}
   if(!local.children.length)local.textContent='No transferred captures yet.';
  }
 }catch(e){
  text('capture-status','Capture service unavailable: '+e.message);$('start-capture').disabled=true;
 }finally{
  capturesInFlight=false;
  if(capturesConfigured&&!document.hidden)capturesTimer=setTimeout(captures,2000);
 }
}
async function captureAction(path,payload){$('start-capture').disabled=true;try{await request(path,payload);await captures();}catch(e){text('capture-status','Capture request failed: '+e.message);}}
$('capture-form').onsubmit=e=>{e.preventDefault();const f=new FormData(e.target),payload={distance_m:Number(f.get('distance_m')),target_label:f.get('target_label'),data_purpose:f.get('data_purpose')};if(f.get('diagnostic')){payload.diagnostic=true;payload.distance_m=null;payload.data_purpose='development';}else if(!Number.isFinite(payload.distance_m)||payload.distance_m<=0)return;if(f.get('session_group').trim())payload.session_group=f.get('session_group').trim();if(f.get('scene').trim())payload.scene=f.get('scene').trim();if(f.get('expected_count')!=='')payload.expected_count=Number(f.get('expected_count'));captureAction('/api/captures/start',payload);};$('refresh-captures').onclick=captures;
setInterval(()=>{if(Date.now()-lastStateAt>1000&&fresh){fresh=false;disable();text('connection','Pi link stale; controls disabled. Check DTR-Drone-Bench Wi-Fi.');}stream.tick();},80);renderButtons();pollState();captures();

$('goal-yellow').onclick=()=>selectGoalColor('yellow');
$('goal-orange').onclick=()=>selectGoalColor('orange');
$('lab-config').onsubmit=e=>{e.preventDefault();const f=new FormData(e.target);captureAction('/api/captures/config',{phase:f.get('phase'),goal_color:f.get('goal_color')});};
$('mission-captured').onclick=()=>captureAction('/api/captures/mission-event',{event:'captured'});
$('mission-scored').onclick=()=>captureAction('/api/captures/mission-event',{event:'scored'});

const diagnostic=$('capture-form').elements.namedItem('diagnostic');diagnostic.onchange=()=>{const input=$('capture-form').elements.namedItem('distance_m');input.required=!diagnostic.checked;input.disabled=diagnostic.checked;};
