import {ManualStream} from './manual.js';
import {KEYMAP, STEP_OPTIONS, axesFor, keyForEvent, modeView, shouldSwallowSpace, espOf} from './mode.js';
import {MissionTracker, SpatialGridView, targetStyle} from './spatial.js';
import {deriveStatus} from './status.js';
import {MOTORS, MotorBench, spinVerdict, pulseUs, LinkTest, linkTestSummary, ImuCheck, imuBlock} from './bench.js';

const $=id=>document.getElementById(id);
const motionButtons=[...document.querySelectorAll('.motion')];
const spinButtons=[...document.querySelectorAll('.spin')];
const tabs=[...document.querySelectorAll('[role=tab]')];
let fresh=false,inhibited=true,enabled=false,paused=true,estopped=true,lastState=null,lastStateAt=0,inputGeneration='';
let stationOk=true,stationError='',polled=false,status=null;
// Operator mode request not yet confirmed by Pi/ESP32 state ('manual' | 'auto' | null).
let localRequested=null,localRequestedAt=0,takeoverReady=false;
let step=STEP_OPTIONS[0],activeStep=STEP_OPTIONS[0],deadmanSource=null,deadmanSince=0,fanHeld=null,fanSource=null;
let pollTimer=null,pollSeq=0,stateAbort=null,capturesTimer=null,capturesInFlight=false,capturesConfigured=true,lastRemoteKey='',lastLocalKey='';
let currentLabPhase='balloon',currentGoalColor=null,goalPending=null,goalPendingAt=0;
let currentTab='check',noteNextReceipt=false;
const tracker=new MissionTracker();
const spatialView=new SpatialGridView($('spatial-canvas'));
const bench=new MotorBench(),linkTest=new LinkTest(),imuCheck=new ImuCheck();
let lastEventSig='';
const telemetryNodes=new Map();
const held=new Map(); // motion token -> owning source (pointer id or 'key:<token from e.code>')
const text=(id,value)=>{const el=$(id);if(el&&el.textContent!==value)el.textContent=value;};
const setData=(el,key,value)=>{const v=String(value);if(el&&el.dataset[key]!==v)el.dataset[key]=v;};
const setVar=(el,name,value)=>el?.style?.setProperty?.(name,String(value));
const setHidden=(el,hidden)=>{if(el&&el.hidden!==hidden)el.hidden=hidden;};
const setDisabled=(el,disabled)=>{if(el&&el.disabled!==disabled)el.disabled=disabled;};
function setAttr(el,name,val){if(!el)return;const s=String(val);if(typeof el.getAttribute!=='function'||el.getAttribute(name)!==s)el.setAttribute(name,s);}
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
// The motor test and the Fly controls share one held /api/manual stream.
const stream=new ManualStream(request,
 value=>{text('receipt',value);if(noteNextReceipt){noteNextReceipt=false;bench.note=value;renderButtons();}},
 ()=>{if(bench.active)noteNextReceipt=true;if(localRequested==='auto')localRequested=null;disable(false);},
 ()=>renderButtons());
// Keyboard / Fly-tab input only. The motor test is tracked separately.
const keyboardHeld=()=>held.size+(deadmanSource!==null?1:0);
const heldCount=()=>keyboardHeld()+(bench.active?1:0);
// A manual hold or its queued release is still on the wire: Auto would discard it.
const streamBusy=()=>stream.busy||stream.releasePending;
// Either latch counts: the Pi's E-stop request or the ESP32's own report (controller-only E-stop).
const anyEstop=(v=view())=>estopped||v.anyEstop||v.esp?.estop_latched===true;
const view=()=>modeView(lastState&&fresh?lastState:{...(lastState||{}),connected:false},localRequested,heldCount(),streamBusy());
function requestMode(mode){localRequested=mode;localRequestedAt=Date.now();}
function refreshStateNow(){if(pollTimer!==null){clearTimeout(pollTimer);pollTimer=null;}if(stateAbort){stateAbort.abort();stateAbort=null;}pollState();}
// HTTP 200 with a REJECTED/BUSY receipt: the request is over, stop waiting for it.
function modeResult(mode){return result=>{const status=result?.receipt?.status;if((status==='REJECTED'||status==='BUSY')&&localRequested===mode){localRequested=null;if(mode==='manual')takeoverReady=false;}renderButtons();refreshStateNow();};}

function computeStatus(){
 const now=Date.now();
 const neutralDeadman=deadmanSource!==null&&held.size===0&&fanHeld===null;
 // At least 1 ms so the lights show "Arming" from the first frame of a hold.
 const armLocalMs=bench.arm?Math.max(1,now-bench.arm.since):neutralDeadman?Math.max(1,now-deadmanSince):0;
 const s=lastState?(fresh?lastState:{...lastState,connected:false}):null;
 status=deriveStatus(stationOk?s:null,{stationOk,stationError,keyboardOn:enabled,benchReady:bench.confirmed,view:view(),armLocalMs});
 return status;
}
const benchCtx=st=>({status:st,autoish:view().autoish,inputBusy:keyboardHeld()>0});

function clearActive(){
 held.clear();deadmanSource=null;fanHeld=null;fanSource=null;bench.cancel();
 motionButtons.forEach(b=>b.classList.remove('active'));
 $('deadman').classList.remove('active');
 $('fan-suction').classList.remove('active');
 $('fan-blow').classList.remove('active');
}
function disable(release=true){const wasActive=enabled||deadmanSource!==null||stream.axes!==null||bench.active;enabled=false;stream.axes=null;$('enable').checked=false;clearActive();if(release&&wasActive)stream.release();renderButtons();}
const canFly=()=>enabled&&fresh&&!inhibited&&!view().autoish&&!bench.active&&currentTab==='fly';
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
 deadmanSource=source;deadmanSince=Date.now();$('deadman').classList.toggle('active',true);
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
 if(currentTab!=='fly')selectTab('fly'); // keyboard control lives on the Fly tab
 requestMode('manual');takeoverReady=true;
 clearActive();stream.axes=null;
 enabled=fresh&&!inhibited;$('enable').checked=enabled;
 stream.stop('/api/mode',{mode:'manual'},modeResult('manual'));
 renderButtons();
}

// ---------- motor test (Test tab) ----------
function benchSend(){const p=bench.payload();if(p){stream.hold(p);stream.tick();}}
function benchStartArm(source){
 const st=computeStatus();
 if(!bench.startArm(source,Date.now(),benchCtx(st))){renderButtons();return false;}
 benchSend();renderButtons();return true;
}
function benchStopArm(source){if(bench.stopArm(source))stream.release();renderButtons();}
function benchStartSpin(ch,dir,source){
 const st=computeStatus();
 if(!bench.startSpin(ch,dir,source,Date.now(),benchCtx(st))){renderButtons();return false;}
 benchSend();renderButtons();return true;
}
function benchStopSpin(source){if(bench.stopSpin(source))stream.release();renderButtons();}
function benchTarget(t){
 if(!t)return null;
 if(t.id==='bench-arm')return {kind:'arm'};
 if(t.classList?.contains?.('spin'))return {kind:'spin',ch:Number(t.dataset.ch),dir:Number(t.dataset.dir)};
 return null;
}

function renderPad(v=view()){
 if(v.autoish){text('pad-center','Press Space or Take Over to fly manually');return;}
 if(deadmanSource===null){text('pad-center',`Hold Space to fly · ${Math.round(step*100)}% per key`);return;}
 const a=axesFor(held.keys(),activeStep),f=x=>`${x>0?'+':''}${Math.round(x*100)}`;
 text('pad-center',`F ${f(a.forward)} · R ${f(a.right)} · U ${f(a.up)} · Yaw ${f(a.yaw)}${fanHeld?' · Fan '+fanHeld.toUpperCase():''}`);
}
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

// ---------- status: lights, next step, cards, flight state ----------
const LEVEL_WORD={ok:'OK',warn:'Check',bad:'Problem',off:'Unknown',live:'Armed'};
const NEXT_LABEL={reload:'Reload page','reset-estop':'Reset E-stop',resume:'Resume',keyboard:'Open Fly controls'};
const canResume=()=>fresh&&paused&&!anyEstop();
const canReset=()=>fresh&&anyEstop();
function renderStatus(st){
 for(const [k,l] of Object.entries(st.lights)){setData($('light-'+k),'level',l.level);text(`light-${k}-word`,l.word);}
 setData($('next'),'level',st.next.level);
 text('next-title',st.next.title);text('next-detail',st.next.detail);text('next-warn',st.warnings.join(' '));
 const act=$('next-action'),a=st.next.action;
 setHidden(act,!a);
 if(a){text('next-action',NEXT_LABEL[a]||a);setDisabled(act,a==='resume'?!canResume():a==='reset-estop'?!canReset():false);}
 for(const [k,c] of Object.entries(st.cards)){
  setData($('card-'+k),'level',c.level);text(`card-${k}-lvl`,LEVEL_WORD[c.level]||'Unknown');text(`card-${k}-state`,c.state);
  setHidden($(`card-${k}-help`),!c.means&&!c.fix);text(`card-${k}-means`,c.means);text(`card-${k}-fix`,c.fix);
  renderList(`card-${k}-details`,c.details);
 }
 setData($('flight-state'),'level',st.flight.level);text('flight-title',st.flight.title);text('flight-sub',st.flight.sub);
 const order=['resume','arm','fly'],cur=order.indexOf(st.rail);
 order.forEach((r,i)=>setData($('rail-'+r),'state',i<cur?'done':i===cur?'current':'todo'));
 text('cam-vision',`Vision: ${st.cards.camera.state}`);
}
function renderFlyHelp(st,v){
 const estop=anyEstop(v);
 text('resume-why',!fresh?'No signal from the drone.':estop?'E-stop is on. Press Reset E-stop first.':'');
 text('arm-why',st.rail==='arm'?st.manualBlock:'');
 text('enable-state',enabled?'On':'Off');setData($('enable-state'),'on',enabled);
 text('enable-why',enabled?'':!fresh?'No signal from the drone.':estop?'E-stop is on. Reset it, then Resume.':inhibited?'Paused. Press Resume first.':v.autoish?'Autonomous is flying. Press Take over first.':bench.active?'A motor test is running.':'');
 text('pad-why',fresh&&!enabled&&!v.autoish?'Turn on Keyboard control above to use these buttons.':'');
}

function renderButtons(){
 const v=view(),blocked=!enabled||!fresh||inhibited||v.autoish;
 const st=computeStatus();
 $('enable').disabled=!fresh||inhibited||v.autoish||bench.active;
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
 auto.disabled=!v.autoEnabled||Boolean(st.autoBlock);if(auto.textContent!==v.autoLabel)auto.textContent=v.autoLabel;setAttr(auto,'aria-pressed',v.mode==='auto');
 setData($('flight-title'),'mode',v.mode);
 const modeHint=v.pendingHint||(v.autoConfirmed?'Autonomous in control. Press Space or Take Over to fly manually.':v.autoish?'Autonomous requested · waiting for confirmation. Press Space or Take Over to fly manually.':v.autoReason&&v.autoReason!=='Autonomous active'?`Autonomous unavailable: ${v.autoReason}.`:st.autoBlock?`Autonomous unavailable: ${st.autoBlock}`:'Autonomous ready.');
 text('mode-hint',modeHint);
 // Amber only when something blocks or is pending; plain text when Autonomous is ready or flying.
 const calm=modeHint==='Autonomous ready.'||v.autoConfirmed;$('mode-hint').classList.toggle('why',!calm);$('mode-hint').classList.toggle('hint',calm);
 const padMode=v.autoish?'auto':'manual';if($('pad').dataset.mode!==padMode)$('pad').dataset.mode=padMode;
 renderGoal();
 renderPad(v);
 if(polled)renderStatus(st);
 renderFlyHelp(st,v);
 renderBench(st);
 renderImu(st);
 renderLinkTest();
}

// ---------- motor test rendering ----------
function renderBench(st){
 const now=Date.now(),ctx=benchCtx(st);
 const confirmed=bench.confirmed,armed=st.armed===true,block=st.manualBlock;
 setData($('mt-s1'),'state',confirmed?'done':'current');
 setData($('mt-s2'),'state',!confirmed?'todo':block?'current':'done');
 setData($('mt-s3'),'state',armed?'done':confirmed&&!block?'current':'todo');
 setData($('mt-s4'),'state',bench.spun.size===MOTORS.length?'done':armed&&confirmed?'current':'todo');
 if($('bench-confirm').checked!==confirmed)$('bench-confirm').checked=confirmed;
 setDisabled($('bench-resume'),!canResume());
 text('bench-resume-why',confirmed?block:'');
 // Never disable a button while it is held, or its pointerup could be lost.
 const armBtn=$('bench-arm');
 setDisabled(armBtn,!bench.arm&&Boolean(bench.armBlock(ctx)));
 armBtn.classList.toggle('active',Boolean(bench.arm));
 text('bench-arm',armed?'Armed':bench.arm?'Keep holding…':'Hold to arm (2 s)');
 // The blocker is shown once, at step 2; later steps only add their own reasons.
 text('bench-arm-why',confirmed&&!armed&&!block?bench.armBlock(ctx):'');
 const ring=$('bench-ring'),pct=Math.round(bench.armProgress(now,st)*100);
 if(ring){if(ring.value!==pct)ring.value=pct;setVar(ring,'--value',pct);ring.classList.toggle('done',armed);}
 text('bench-ring-text',armed?'✓':`${pct}%`);
 const d=st.diagUsable?st.diag:null,esc=d?.esc==='1d'?'1d':'3d';
 for(const m of MOTORS){
  const raw=d&&Array.isArray(d.m)?Number(d.m[m.ch]):null,out=Number.isFinite(raw)?raw:null;
  const sign=out==null?0:Math.sign(out),active=bench.spin?.ch===m.ch;
  const bar=$(`motor-${m.ch}-bar`);setData(bar,'sign',sign);setVar(bar,'--v',out==null?0:Math.min(1,Math.abs(out)/1000));
  text(`motor-${m.ch}-out`,out==null?(!st.espConnected?'No board':st.diagState==='old'?'Firmware too old':'No data')
   :out===0?`Stopped · ${pulseUs(0,esc)} µs`:`${Math.round(Math.abs(out)/10)}% ${out>0?m.pos.toLowerCase():m.neg.toLowerCase()} · ${pulseUs(out,esc)} µs`);
  setData($(`motor-${m.ch}`),'active',active);
  const fan=$(`fan-${m.ch}`);setAttr(fan,'data-out',sign);setAttr(fan,'data-active',active);
 }
 for(const b of spinButtons){
  const ch=Number(b.dataset.ch),dir=Number(b.dataset.dir),mine=bench.spin?.ch===ch&&bench.spin.dir===dir;
  setDisabled(b,!mine&&(bench.active||Boolean(bench.spinBlock(ctx,ch,dir))));
  b.classList.toggle('active',mine);
 }
 for(const box of document.querySelectorAll('.spun')){const on=bench.spun.has(Number(box.dataset.ch));if(box.checked!==on)box.checked=on;}
 text('bench-spin-why',bench.note||(confirmed&&!bench.active&&!block?bench.spinBlock(ctx,0,1):''));
 const verdict=bench.spin?spinVerdict(bench.spin,st,now)
  :bench.arm?{level:'warn',text:'Arming… keep holding.'}
  :armed&&confirmed?{level:'ok',text:'Armed. Hold a fan button to test it.'}
  :{level:'off',text:'Hold a fan button to see what the ESP32 sends.'};
 setData($('bench-verdict'),'level',verdict.level);text('bench-verdict',verdict.text);
}

// ---------- IMU turn check ----------
function imuReading(st){
 const d=st?.diagUsable?st.diag:null;
 return d&&d.imu_ok===true&&Array.isArray(d.gpr)?d.gpr.map(Number):null;
}
function renderImu(st){
 const gpr=imuReading(st),gz=gpr?gpr[0]:null,block=imuBlock(st);
 if(block&&(imuCheck.step==='right'||imuCheck.step==='left'))imuCheck.reset();
 setVar($('imu-needle'),'--a',gz==null?0:Math.max(-80,Math.min(80,gz*80/60)).toFixed(1));
 text('imu-gz',gz==null?'—':`${gz.toFixed(1)} °/s${gz>2?' right':gz<-2?' left':''}`);
 text('imu-pitch',gpr?`${gpr[1].toFixed(1)} °`:'—');
 text('imu-roll',gpr?`${gpr[2].toFixed(1)} °`:'—');
 text('imu-prompt',imuCheck.prompt());setData($('imu-prompt'),'step',imuCheck.step);
 text('imu-note',imuCheck.note||block);
 setDisabled($('imu-start'),Boolean(block));
 text('imu-start',imuCheck.step==='idle'?'Start turn check':'Start again');
}

// ---------- link test ----------
function renderLinkTest(){
 const p=$('linktest-progress'),v=linkTest.progress(Date.now());
 if(p&&p.value!==v)p.value=v;
 setDisabled($('linktest-run'),linkTest.running);
 text('linktest-run',linkTest.running?'Testing…':linkTest.result?'Run again':'Run link test');
 const sum=linkTest.running?{level:'off',text:'Watching the link for 5 seconds…'}:linkTestSummary(linkTest.result);
 setData($('linktest-summary'),'level',sum.level);text('linktest-summary',sum.text);
}
function renderLinkRows(rows){
 const nodes=(rows||[]).map(r=>{
  const li=document.createElement('li');li.className='checkrow';li.dataset.level=r.pass===true?'ok':r.pass===false?'bad':'off';
  const lbl=document.createElement('span');lbl.className='lbl';lbl.textContent=r.label;
  const val=document.createElement('span');val.className='val';val.textContent=r.pass===null?`Not available: ${r.note}`:r.value;
  li.append(lbl,val);
  if(r.pass!==null){const note=document.createElement('span');note.className='note';note.textContent=r.note;li.append(note);}
  return li;
 });
 $('linktest-rows').replaceChildren(...nodes);
}
function finishLinkTest(){renderLinkRows(linkTest.finish());renderLinkTest();}
$('linktest-run').onclick=()=>{if(linkTest.running)return;linkTest.start(Date.now());$('linktest-rows').replaceChildren();renderLinkTest();};

// ---------- camera test ----------
const camImg=$('cam-img');
let camLive=false,camBusy=false,camTimer=null,camAt=0,camSeq=0,camOk=false,camWake=0;
// The Pi keeps frames only while someone is asking, so the first request after a
// pause usually finds none yet. Retry quietly for about three seconds.
const CAM_WAKE_TRIES=6;
const camWaiting=detail=>/waiting for a camera frame/i.test(detail);
// Plain words for the reasons the laptop and Pi give.
function camWords(detail){
 const d=String(detail||'');
 if(camWaiting(d))return 'the Pi camera has not sent a frame yet';
 if(/upstream request failed/i.test(d))return 'the Pi camera service is not answering';
 if(/HTTP 404/.test(d))return 'the Pi software is too old to send pictures. Install the current Pi bundle';
 if(/camera loop stopped/i.test(d))return 'the Pi camera program has stopped';
 if(/export in progress/i.test(d))return 'the Pi is saving a capture. Try again in a moment';
 return d||'the image could not be shown';
}
const camNote=(level,msg)=>{setData($('cam-status'),'level',level);text('cam-status',msg);};
function camRequest(){
 if(camBusy)return;
 camBusy=true;camAt=Date.now();camSeq++;
 setData($('cam-view'),'state','loading');
 camImg.src=`/api/camera.jpg?t=${camAt}`;
}
function stopCamTimer(){if(camTimer!==null){clearTimeout(camTimer);camTimer=null;}}
function scheduleCam(delay,wake=false){
 stopCamTimer();
 if((camLive||wake)&&currentTab==='test'&&!document.hidden)camTimer=setTimeout(()=>{camTimer=null;camRequest();},delay);
}
function setCamLive(on){
 if(camLive===on)return;
 camLive=on;setAttr($('cam-live'),'aria-pressed',on);
 if(on){camWake=0;camNote('off','Live view on: a new picture about twice a second.');camRequest();}
 else{stopCamTimer();camNote('off','Live view off.');}
}
camImg.addEventListener('load',()=>{
 camBusy=false;camOk=true;camWake=0;setHidden(camImg,false);setHidden($('cam-empty'),true);setData($('cam-view'),'state','ok');
 camNote('ok',camLive?'Live view on: a new picture about twice a second.':`Picture taken at ${new Date().toLocaleTimeString()} (${Date.now()-camAt} ms).`);
 scheduleCam(500);
});
camImg.addEventListener('error',async()=>{
 const seq=camSeq;
 camBusy=false;camOk=false;
 let detail='',ready=false;
 try{const r=await fetch(`/api/camera.jpg?t=${Date.now()}`,{cache:'no-store'});if(r.ok)ready=true;else{const j=await r.json().catch(()=>null);detail=j?.detail||`HTTP ${r.status}`;}}catch(e){detail=e.message;}
 if(seq!==camSeq)return; // A newer request owns the view now.
 if((ready||camWaiting(detail))&&camWake<CAM_WAKE_TRIES){camWake++;camNote('off','Waking the camera…');scheduleCam(500,true);return;}
 camWake=0;setData($('cam-view'),'state','error');
 camNote('bad',`No picture: ${camWords(detail)}. See the Camera card on the Check tab.`);
 scheduleCam(2000);
});
$('cam-snap').onclick=()=>{setCamLive(false);stopCamTimer();camWake=0;camRequest();};
$('cam-live').onclick=()=>setCamLive(!camLive);

// ---------- tabs: selection on activation; focusgroup with a roving-tabindex fallback ----------
const TAB_KEY='dtr-console-tab';
const hasFocusgroup=typeof HTMLElement!=='undefined'&&Object.hasOwn(HTMLElement.prototype,'focusGroup');
const syncTabIndex=()=>{if(!hasFocusgroup)tabs.forEach(t=>{t.tabIndex=t.getAttribute('aria-selected')==='true'?0:-1;});};
function selectTab(name,{save=true}={}){
 const tab=$('tab-'+name);if(!tab)return;
 const prev=currentTab;currentTab=name;
 for(const t of tabs){
  const on=t===tab,panel=$('panel-'+t.id.slice(4));
  setAttr(t,'aria-selected',on);t.toggleAttribute?.('focusgroupstart',on);
  if(on)panel?.removeAttribute?.('hidden');else if(panel&&panel.getAttribute('hidden')!=='until-found')panel.setAttribute('hidden','until-found');
 }
 syncTabIndex();
 if(save){try{localStorage.setItem(TAB_KEY,name);}catch{}}
 tab.scrollIntoView?.({block:'nearest',inline:'nearest',container:'nearest'});
 // Leaving the Test tab stops any motor test and the camera feed.
 if(prev==='test'&&name!=='test'){if(bench.cancel())stream.release();setCamLive(false);stopCamTimer();}
 // Leaving the Fly tab lets go of any held keys and turns keyboard control off.
 if(prev==='fly'&&name!=='fly'){takeoverReady=false;if(enabled||keyboardHeld())disable();}
 renderButtons();
}
for(const t of tabs){
 const name=t.id.slice(4);
 t.addEventListener('click',()=>selectTab(name));
 $('panel-'+name)?.addEventListener('beforematch',()=>selectTab(name));
}
if(!hasFocusgroup){
 const list=$('tablist');
 list?.addEventListener('keydown',e=>{
  const i=tabs.indexOf(e.target);if(i<0)return;
  const j=e.key==='ArrowRight'?(i+1)%tabs.length:e.key==='ArrowLeft'?(i-1+tabs.length)%tabs.length:e.key==='Home'?0:e.key==='End'?tabs.length-1:null;
  if(j===null)return;
  e.preventDefault();tabs.forEach((t,k)=>{t.tabIndex=k===j?0:-1;});tabs[j].focus();
 });
 // Tabbing back into the list lands on the selected tab (nomemory).
 list?.addEventListener('focusout',e=>{if(!list.contains?.(e.relatedTarget))syncTabIndex();});
 syncTabIndex();
}
for(const light of document.querySelectorAll('.light')){
 light.addEventListener('click',()=>{
  selectTab('check');
  const card=$('card-'+light.dataset.card);if(!card)return;
  card.focus?.();card.classList.add('flash');setTimeout(()=>card.classList.remove('flash'),1600);
 });
}
$('next-action').onclick=()=>{
 const a=status?.next?.action;
 if(a==='reload')globalThis.location?.reload();
 else if(a==='reset-estop')resetEstop();
 else if(a==='resume')resume();
 else if(a==='keyboard'){selectTab('fly');$('enable').focus?.();}
};

// ---------- input wiring ----------
$('enable').addEventListener('change',()=>{enabled=$('enable').checked&&fresh&&!inhibited&&!view().autoish&&!bench.active&&currentTab==='fly';if(!enabled)disable();renderButtons();});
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
// Motor test hold buttons: capture the pointer only after the hold really started.
const armButton=$('bench-arm');
// If capture fails the release could be missed, so let go of the hold at once.
const capture=(el,e,stop)=>{try{el.setPointerCapture(e.pointerId);}catch{stop(e.pointerId);}};
armButton.addEventListener('pointerdown',e=>{e.preventDefault();if(bench.active)return;if(benchStartArm(e.pointerId))capture(armButton,e,benchStopArm);});
for(const event of ['pointerup','pointercancel','lostpointercapture'])armButton.addEventListener(event,e=>benchStopArm(e.pointerId));
for(const b of spinButtons){
 const ch=Number(b.dataset.ch),dir=Number(b.dataset.dir);
 b.addEventListener('pointerdown',e=>{e.preventDefault();if(bench.active)return;if(benchStartSpin(ch,dir,e.pointerId))capture(b,e,benchStopSpin);});
 for(const event of ['pointerup','pointercancel','lostpointercapture'])b.addEventListener(event,e=>benchStopSpin(e.pointerId));
}
$('bench-confirm').addEventListener('change',()=>{if(bench.setConfirmed($('bench-confirm').checked))stream.release();renderButtons();});
$('bench-power').addEventListener('change',e=>{bench.setPower(Number(e.target.value));});
for(const box of document.querySelectorAll('.spun'))box.addEventListener('change',()=>{bench.markSpun(Number(box.dataset.ch),box.checked);renderButtons();});
$('bench-resume').onclick=()=>resume();
$('bench-disarm').onclick=()=>safety('/api/disarm');
$('imu-start').onclick=()=>{if(!imuBlock(computeStatus())){imuCheck.start();renderButtons();}};

const isSpace=e=>e.code==='Space'||e.key===' ';
// Space on one of these presses it at once, even while flying: stopping wins.
const STOP_IDS=new Set(['estop','pause','disarm','bench-disarm']);
let spaceSwallowed=false;
const fanKeyForEvent=e=>e?.code==='KeyZ'?'suction':e?.code==='KeyX'?'blow':null;
document.addEventListener('keydown',e=>{
 if(e.key==='Escape'){e.preventDefault();if(!e.repeat)pause();return;}
 if(e.ctrlKey||e.altKey||e.metaKey)return;
 if(!shouldSwallowSpace(e.target))return; // typing in a text field
 if(isSpace(e)){
  if(STOP_IDS.has(e.target?.id)){e.preventDefault();spaceSwallowed=true;if(!e.repeat&&!e.target.disabled)e.target.click();return;}
  if(view().autoish){e.preventDefault();spaceSwallowed=true;if(!e.repeat)takeover();return;}
  // Space on a focused motor-test button holds that button.
  const hb=!enabled&&benchTarget(e.target);
  if(hb){e.preventDefault();spaceSwallowed=true;if(!e.repeat&&!bench.active){if(hb.kind==='arm')benchStartArm('key:space');else benchStartSpin(hb.ch,hb.dir,'key:space');}return;}
  // Until keyboard control is on, Space works as usual on tabs, switches and buttons.
  if(!enabled)return;
  e.preventDefault();spaceSwallowed=true; // Space is the deadman: it never activates a focused button
  if(e.repeat)return;
  startDeadman('keyboard');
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
 if(isSpace(e)){if(spaceSwallowed)e.preventDefault();spaceSwallowed=false;stopDeadman('keyboard');benchStopArm('key:space');benchStopSpin('key:space');return;}
 const fmode=fanKeyForEvent(e);
 if(fmode){stopFan(fmode,'key:'+fmode);return;}
 const key=keyForEvent(e); // physical key: Option/Shift variants still release
 if(key)releaseKey(key,'key:'+key);
});
window.addEventListener('blur',()=>disable());
document.addEventListener('visibilitychange',()=>{
 if(document.hidden){disable();setCamLive(false);if(capturesTimer!==null){clearTimeout(capturesTimer);capturesTimer=null;}}
 else if(capturesConfigured&&capturesTimer===null){captures();}
});
window.addEventListener('pagehide',()=>{
 // Owed while input is held, a hold is in flight, or a release is still queued
 // (for example by the visibilitychange that came just before this event).
 const owed=enabled||deadmanSource!==null||stream.axes!==null||bench.active||stream.busy||stream.releasePending;
 disable();
 // The queued release may never leave a page that is unloading, so send one that outlives it.
 if(owed)try{fetch('/api/manual',{method:'POST',keepalive:true,cache:'no-store',headers:{'Content-Type':'application/json','X-DTR-Request':'1'},body:JSON.stringify({forward:0,right:0,up:0,yaw:0,hold:false})});}catch{}
});
function safety(path){localRequested=null;takeoverReady=false;disable(false);text('receipt','Pending Pi receipt; local input cleared.');stream.stop(path,{},()=>refreshStateNow());}
function pause(){paused=true;inhibited=true;safety('/api/pause');}
function resume(){if(fresh&&paused&&!anyEstop())safety('/api/resume');}
function resetEstop(){if(fresh&&anyEstop())safety('/api/estop/reset');}
$('pause').onclick=pause;
$('resume').onclick=resume;
$('estop').onclick=()=>{paused=true;estopped=true;inhibited=true;safety('/api/estop');};
$('reset-estop').onclick=resetEstop;
$('disarm').onclick=()=>safety('/api/disarm');
$('mode-manual').onclick=()=>takeover();
$('mode-auto').onclick=()=>{
 // autoEnabled is false while input is held or a release is still queued.
 const v=view();if(!v.autoEnabled||streamBusy()||computeStatus().autoBlock)return;
 requestMode('auto');takeoverReady=false;clearActive();stream.axes=null;
 stream.stop('/api/mode',{mode:'auto'},modeResult('auto'));renderButtons();
};

// ---------- engineering details + map ----------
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
 const el=$(id);if(!el)return;
 let map=telemetryNodes.get(id);
 if(!map||map.size!==pairs.length||pairs.some(([label])=>!map.has(label))){
  map=new Map();const nodes=[];
  for(const [label,value] of pairs){const d=row(label,value);map.set(label,d.children[1]);nodes.push(d);}
  el.replaceChildren(...nodes);telemetryNodes.set(id,map);return;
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

// ---------- polling ----------
async function pollState(){
 const seq=++pollSeq;
 const ctrl=typeof AbortController==='function'?new AbortController():null;
 stateAbort=ctrl;
 try{
  const s=await request('/api/state',undefined,ctrl?{signal:ctrl.signal}:undefined);
  if(seq!==pollSeq)return;
  stationOk=true;stationError='';polled=true;
  const nextGeneration=s.input_generation||'';if(inputGeneration&&nextGeneration!==inputGeneration)disable(false);inputGeneration=nextGeneration;lastState=s;lastStateAt=Date.now();fresh=s.connected===true&&s.age_ms!=null&&s.age_ms<=750;inhibited=s.input_inhibited!==false;paused=s.pause_requested!==false;estopped=s.estop_requested!==false;if(!fresh||inhibited)disable();const t=fresh?s.telemetry:null;if(t?.controller_status?.includes('input_reset_required=true'))disable();
  syncGoal(t?.vision?.goal,t?.vision?.phase);
  let v=modeView(s,localRequested,heldCount(),streamBusy());
  if(localRequested&&(v.mode===localRequested||Date.now()-localRequestedAt>5000)){localRequested=null;v=modeView(s,null,heldCount(),streamBusy());}
  if(v.autoish&&heldCount()>0){clearActive();stream.release();}
  if(v.mode==='paused'||v.mode==='estop'||v.mode==='failsafe')takeoverReady=false;
  else if(takeoverReady&&fresh&&!inhibited&&!v.autoish&&currentTab==='fly'){takeoverReady=false;enabled=true;$('enable').checked=true;}
  const st=computeStatus();
  linkTest.sample(s,st,Date.now());
  // A motor test stops the moment a safety gate appears or the board disarms mid-spin.
  if(bench.active){
   const ctx=benchCtx(st);
   const why=bench.commonBlock(ctx)||(bench.spin&&!st.armed?'the flight board is not armed.':'')||(bench.spin?bench.spinBlock(ctx,bench.spin.ch,bench.spin.dir):'');
   if(why){bench.cancel();bench.note=`Stopped: ${why}`;stream.release();}
  }
  if(bench.arm&&st.armed){bench.stopArm(bench.arm.source);stream.release();}
  if(imuCheck.step==='right'||imuCheck.step==='left'){const gpr=imuReading(st);if(gpr)imuCheck.update(gpr[0]);}
  renderTelemetry(s,v);renderSpatial(s,v);renderButtons();
 }catch(error){
  if(seq!==pollSeq||ctrl?.signal.aborted)return;
  stationOk=false;stationError=error.message;polled=true;linkTest.fail();
  fresh=false;inhibited=true;disable();telemetryNodes.clear();$('telemetry-flight').replaceChildren(row('Telemetry','Unavailable: '+error.message));$('telemetry-vision').replaceChildren(row('Vision','Unavailable'));renderSpatial(null,view());renderButtons();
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

// 80 ms: stale-link check, motor-test auto-release, live progress, and the held-input stream.
function uiTick(){
 const now=Date.now();
 if(now-lastStateAt>1000&&fresh){fresh=false;disable();}
 if(bench.tick(now))stream.release();
 if(linkTest.due(now))finishLinkTest();
 if(bench.active||linkTest.running||deadmanSource!==null)renderButtons();
 stream.tick();
}
setInterval(uiTick,80);

$('goal-yellow').onclick=()=>selectGoalColor('yellow');
$('goal-orange').onclick=()=>selectGoalColor('orange');
$('lab-config').onsubmit=e=>{e.preventDefault();const f=new FormData(e.target);captureAction('/api/captures/config',{phase:f.get('phase'),goal_color:f.get('goal_color')});};
$('mission-captured').onclick=()=>captureAction('/api/captures/mission-event',{event:'captured'});
$('mission-scored').onclick=()=>captureAction('/api/captures/mission-event',{event:'scored'});

const diagnostic=$('capture-form').elements.namedItem('diagnostic');diagnostic.onchange=()=>{const input=$('capture-form').elements.namedItem('distance_m');input.required=!diagnostic.checked;input.disabled=diagnostic.checked;};

// ---------- progressive enhancement ----------
if(typeof HTMLInputElement!=='undefined'&&!('switch' in HTMLInputElement.prototype))document.documentElement?.classList.add('no-switch');
// Status-row edge fades where scroll-driven animations are missing.
if(typeof CSS!=='undefined'&&!CSS.supports?.('animation-timeline','scroll()')&&typeof IntersectionObserver==='function'){
 for(const scroller of document.querySelectorAll('.lights')){
  const first=scroller.firstElementChild,last=scroller.lastElementChild;
  if(!first||!last)continue;
  const observer=new IntersectionObserver(entries=>{
   for(const {target,intersectionRatio} of entries)scroller.classList.toggle(target===first?'more-start':'more-end',intersectionRatio<1);
  },{root:scroller,threshold:1});
  observer.observe(first);observer.observe(last);
 }
}
try{const saved=localStorage.getItem(TAB_KEY);if(saved&&saved!==currentTab&&$('tab-'+saved))selectTab(saved,{save:false});}catch{}
renderButtons();pollState();captures();
