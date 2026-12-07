// One in-flight command; holds are sampled, never queued.
export class ManualStream {
 // settled(): called once a manual exchange ends with nothing left queued.
 constructor(send, report, cancel, settled = () => {}) {
  this.send=send; this.report=report; this.cancel=cancel; this.settled=settled;
  this.axes=null; this.busy=false; this.dirty=false; this.releasePending=false;
  this.generation=0; this.inFlightStopKey=null; this.manualAbort=null; this.inFlightHold=false; this.lastStatus=null;
 }
 hold(axes) { this.axes=axes; this.dirty=true; }
 release() {
  this.axes=null; this.dirty=false; this.releasePending=true;
  if(this.inFlightHold&&this.manualAbort)this.manualAbort.abort();
  this.tick();
 }
 // onResult(result): called with the HTTP 200 result unless a later stop superseded it.
 stop(path, body = {}, onResult = null) {
  const stopKey=body&&typeof body.mode==='string'?`${path}:${body.mode}`:path;
  if(this.inFlightStopKey===stopKey)return;
  this.axes=null; this.dirty=false; this.releasePending=false; this.lastStatus=null;
  if(this.manualAbort)this.manualAbort.abort();
  const generation=++this.generation;
  this.inFlightStopKey=stopKey;
  // Safety bypasses an outstanding manual HTTP exchange so the backend can
  // interrupt it. A late manual receipt cannot overwrite the safety result.
  this.report('Pending Pi receipt; local input cleared.');
  Promise.resolve(this.send(path,{...body})).then(result=>{
   if(generation!==this.generation)return;
   this.report(`Pi receipt: ${result.receipt?.status??'received'}. Pi receipt only; ESP32 status is shown in telemetry.`);
   onResult?.(result);
  }).catch(error=>{
   if(generation===this.generation){this.cancel();this.report(`Safety receipt unknown: ${error.message}. Local input remains cleared.`);}
  }).finally(()=>{
   if(generation===this.generation&&this.inFlightStopKey===stopKey)this.inFlightStopKey=null;
  });
 }
 async tick() {
  if(this.busy) return;
  let path='/api/manual', payload, isHold=false;
  if(this.releasePending) {this.releasePending=false; payload={forward:0,right:0,up:0,yaw:0,hold:false};}
  else if(this.axes) {this.dirty=false; isHold=true; payload={forward:0,right:0,up:0,yaw:0,...this.axes,hold:true};}
  else return;
  const generation=this.generation;
  const ctrl=typeof AbortController==='function'?new AbortController():null;
  this.busy=true; this.manualAbort=ctrl; this.inFlightHold=isHold;
  try {
   if(!(isHold&&this.lastStatus==='QUEUED_BENCH'))this.report('Pending Pi receipt');
   const result=await this.send(path,payload,ctrl?{signal:ctrl.signal}:undefined);
   if(generation!==this.generation||ctrl?.signal.aborted)return;
   if(payload.hold&&result.receipt?.status!=='QUEUED_BENCH')throw Error(`Pi did not accept held input: ${result.receipt?.status??'missing receipt'}`);
   this.lastStatus=isHold?(result.receipt?.status??null):null;
   this.report(`Pi receipt: ${result.receipt?.status ?? 'received'}${result.receipt?.code ? ' / '+result.receipt.code : ''}. Pi receipt only; ESP32 status is shown in telemetry.`);
  } catch(error) {
   if(generation!==this.generation||ctrl?.signal.aborted)return;
   this.axes=null; this.dirty=false; this.lastStatus=null; this.cancel();
   this.report(`Receipt error: ${error.message}. Controls disabled; no automatic resume.`);
   if(payload.hold) this.releasePending=true;
  } finally {
   if(this.manualAbort===ctrl){this.manualAbort=null;this.inFlightHold=false;}
   this.busy=false;
   if(this.releasePending||(this.dirty&&this.axes)) this.tick();
   else {this.dirty=false; this.settled();}
  }
 }
}
