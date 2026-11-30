// One in-flight command; holds are sampled, never queued.
export class ManualStream {
 // settled(): called once a manual exchange ends with nothing left queued.
 constructor(send, report, cancel, settled = () => {}) { this.send=send; this.report=report; this.cancel=cancel; this.settled=settled; this.axes=null; this.busy=false; this.releasePending=false; this.safety=null; this.generation=0; }
 hold(axes) { this.axes=axes; }
 release() { this.axes=null; this.releasePending=true; this.tick(); }
 // onResult(result): called with the HTTP 200 result unless a later stop superseded it.
 stop(path, body = {}, onResult = null) {
  this.axes=null; this.releasePending=false; this.safety=null;
  const generation=++this.generation;
  // Safety bypasses an outstanding manual HTTP exchange so the backend can
  // interrupt it. A late manual receipt cannot overwrite the safety result.
  this.report('Pending Pi receipt; local input cleared.');
  Promise.resolve(this.send(path,{...body})).then(result=>{
   if(generation!==this.generation)return;
   this.report(`Pi receipt: ${result.receipt?.status??'received'}. Pi receipt only; ESP32 status is shown in telemetry.`);
   onResult?.(result);
  }).catch(error=>{if(generation===this.generation){this.cancel();this.report(`Safety receipt unknown: ${error.message}. Local input remains cleared.`);}});
 }
 async tick() {
  if(this.busy) return;
  let path='/api/manual', payload;
  if(this.safety) { path=this.safety; this.safety=null; payload={}; }
  else if(this.releasePending) {this.releasePending=false; payload={forward:0,right:0,up:0,yaw:0,hold:false};}
  else if(this.axes) payload={forward:0,right:0,up:0,yaw:0,...this.axes,hold:true};
  else return;
  const generation=this.generation; this.busy=true;
  try { this.report('Pending Pi receipt'); const result=await this.send(path,payload); if(generation!==this.generation)return; if(payload.hold&&result.receipt?.status!=='QUEUED_BENCH')throw Error(`Pi did not accept held input: ${result.receipt?.status??'missing receipt'}`); this.report(`Pi receipt: ${result.receipt?.status ?? 'received'}${result.receipt?.code ? ' / '+result.receipt.code : ''}. Pi receipt only; ESP32 status is shown in telemetry.`); }
  catch(error) { if(generation!==this.generation)return; this.axes=null; this.cancel(); this.report(`Receipt error: ${error.message}. Controls disabled; no automatic resume.`); if(payload.hold) this.releasePending=true; }
  finally { this.busy=false; if(this.safety || this.releasePending) this.tick(); else this.settled(); }
 }
}
