// Pure test-bench logic: motor test state machine, link test maths and the
// guided IMU turn check. No DOM access here.

// m[i] channel order from the flight board (diag.m).
export const MOTORS = Object.freeze([
 Object.freeze({ch: 0, id: 'lift', name: 'Lift fan', color: 'Black', where: 'centre deck', pin: 'D0', axis: 'up', pos: 'Up', neg: 'Down', keys: 'R / F'}),
 Object.freeze({ch: 1, id: 'yaw', name: 'Yaw fan', color: 'Yellow', where: 'tail boom', pin: 'D1', axis: 'yaw', pos: 'Turn right', neg: 'Turn left', keys: 'E / Q'}),
 Object.freeze({ch: 2, id: 'forward', name: 'Forward fan', color: 'Yellow', where: 'mid-aft', pin: 'D3', axis: 'forward', pos: 'Forward', neg: 'Back', keys: 'W / S'}),
 Object.freeze({ch: 3, id: 'capture', name: 'Capture fan', color: 'White', where: 'nose', pin: 'D8', axis: null, pos: 'Suction', neg: 'Blow', keys: 'Z / X'}),
]);
export const TEST_POWERS = Object.freeze([0.15, 0.3]);
export const SPIN_LIMIT_MS = 3000;
export const ARM_HOLD_MS = 2000;
export const VERDICT_GRACE_MS = 900;
const ZERO = Object.freeze({forward: 0, right: 0, up: 0, yaw: 0});

// Approximate ESC pulse for a signed milli-throttle output.
export function pulseUs(m, esc = '3d') {
 const v = Math.max(-1000, Math.min(1000, Number(m) || 0));
 return Math.round(esc === '1d' ? 1000 + Math.max(0, v) * 1000 / 1000 : 1500 + v * 500 / 1000);
}

// Manual hold payload that spins one motor. The capture fan has its own fixed level.
export function spinPayload(ch, dir, power = TEST_POWERS[0]) {
 const motor = MOTORS[ch];
 if (!motor || (dir !== 1 && dir !== -1)) return null;
 if (!motor.axis) return {...ZERO, fan: dir > 0 ? 'suction' : 'blow'};
 const p = TEST_POWERS.includes(power) ? power : TEST_POWERS[0];
 return {...ZERO, [motor.axis]: dir * p};
}

// One motor at a time; every spin stops on release, blur, safety action or after SPIN_LIMIT_MS.
export class MotorBench {
 constructor() {
  this.confirmed = false; this.power = TEST_POWERS[0];
  this.spin = null; this.arm = null; this.note = ''; this.spun = new Set();
 }
 setPower(p) { if (TEST_POWERS.includes(p)) this.power = p; }
 // Returns true when an active hold was cleared (caller must release it).
 setConfirmed(on) { this.confirmed = on === true; return on === true ? false : this.cancel(); }
 get active() { return this.spin !== null || this.arm !== null; }
 // ctx: {status (deriveStatus), autoish, inputBusy}
 commonBlock(ctx) {
  if (!this.confirmed) return 'Tick the safety box first.';
  if (ctx.status?.manualBlock) return ctx.status.manualBlock;
  if (ctx.autoish) return 'Autonomous is flying. Take over first.';
  if (ctx.inputBusy) return 'Let go of the keyboard controls first.';
  return '';
 }
 armBlock(ctx) {
  const common = this.commonBlock(ctx);
  if (common) return common;
  if (ctx.status?.armed) return 'Already armed.';
  if (this.spin) return 'Let go of the motor button first.';
  return '';
 }
 spinBlock(ctx, ch, dir) {
  const common = this.commonBlock(ctx);
  if (common) return common;
  if (!ctx.status?.armed) return 'Arm first: hold the Arm button for 2 seconds.';
  // The fan map above is the 4-fan airframe. The 2-fan mixer routes these commands to other
  // channels, so a spin needs a current health report that names the airframe.
  if (!ctx.status?.diagUsable) return ctx.status?.diagState === 'stale'
   ? 'No recent health report from the flight board, so the console cannot check which fans these buttons drive.'
   : 'Waiting for the flight board’s health report. If this does not clear, update pi-link on the Pi.';
  if (ctx.status.diag.air !== '4fan') return 'The ESP32 runs the old 2-fan build, so these buttons would drive the wrong fans. Reflash the 4-fan flight build.';
  if (dir < 0 && ctx.status?.diagUsable && ctx.status.diag.esc === '1d') return 'These ESCs only spin one way.';
  if (this.spin && this.spin.ch !== ch) return 'One motor at a time.';
  if (this.arm) return 'Let go of the Arm button first.';
  return '';
 }
 startArm(source, now, ctx) {
  if (this.active || this.armBlock(ctx)) return false;
  this.arm = {source, since: now}; this.note = '';
  return true;
 }
 stopArm(source) {
  if (!this.arm || this.arm.source !== source) return false;
  this.arm = null; return true;
 }
 startSpin(ch, dir, source, now, ctx) {
  if (this.active || this.spinBlock(ctx, ch, dir)) return false;
  this.spin = {ch, dir, source, since: now}; this.note = '';
  return true;
 }
 stopSpin(source) {
  if (!this.spin || this.spin.source !== source) return false;
  this.spin = null; return true;
 }
 // Blur, hidden page, stale link or any safety action.
 cancel() {
  const had = this.active;
  this.spin = null; this.arm = null;
  return had;
 }
 // Auto-release. Returns true when the caller must release the hold.
 tick(now) {
  if (this.spin && now - this.spin.since >= SPIN_LIMIT_MS) {
   this.note = `Stopped after ${SPIN_LIMIT_MS / 1000} seconds. Press again to keep testing.`;
   this.spin = null;
   return true;
  }
  return false;
 }
 payload() {
  if (this.spin) return spinPayload(this.spin.ch, this.spin.dir, this.power);
  if (this.arm) return {...ZERO, arm_hold: true};
  return null;
 }
 armProgress(now, status) {
  if (status?.armed) return 1;
  const d = status?.diagUsable ? status.diag : null;
  if (d?.arming && typeof d.arm_ms === 'number') return Math.min(1, d.arm_ms / ARM_HOLD_MS);
  if (this.arm) return Math.min(1, Math.max(0, (now - this.arm.since) / ARM_HOLD_MS));
  return 0;
 }
 markSpun(ch, ok) { if (ok) this.spun.add(ch); else this.spun.delete(ch); }
}

// What the flight board is doing while a spin is held.
export function spinVerdict(spin, status, now) {
 if (!spin) return null;
 const motor = MOTORS[spin.ch];
 const name = motor.name.toLowerCase();
 if (status?.dryRun) return {level: 'bad', text: 'DRY-RUN firmware: the ESP32 is not sending pulses, so motors cannot spin. Reflash the flight build.'};
 if (!status?.diagUsable) {
  const why = status?.diagState === 'old' ? 'its firmware is too old' : status?.diagState === 'stale' ? 'no recent health report' : 'no health report yet';
  return {level: 'warn', text: `Command sent. The console cannot see the ESP32 outputs (${why}). Watch the ${name}.`};
 }
 const m = Array.isArray(status.diag.m) ? status.diag.m : [0, 0, 0, 0];
 const out = Number(m[spin.ch]) || 0;
 const esc = status.diag.esc === '1d' ? '1d' : '3d';
 const pct = Math.round(Math.abs(out) / 10);
 if (out !== 0 && Math.sign(out) === spin.dir) return {level: 'ok', text: `The ESP32 is driving the ${name}: ${pct}% ${spin.dir > 0 ? motor.pos.toLowerCase() : motor.neg.toLowerCase()}, about ${pulseUs(out, esc)} µs.`};
 if (now - spin.since < VERDICT_GRACE_MS) return {level: 'off', text: `Starting the ${name}…`};
 if (out !== 0) return {level: 'warn', text: `The ESP32 is driving the ${name} the other way (${pct}%).`};
 // The capture fan adds a small counter-thrust on the forward fan; that is expected.
 const other = m.findIndex((x, i) => i !== spin.ch && Number(x) !== 0 && !(spin.ch === 3 && i === 2));
 if (other >= 0) return {level: 'bad', text: `The ESP32 is driving the ${MOTORS[other].name.toLowerCase()} instead. Check the motor wiring map.`};
 const gate = status.manualBlock || (status.armed ? 'Check the ESP32 serial status line.' : 'The board is not armed.');
 return {level: 'bad', text: `The ESP32 is not driving the ${name}. ${gate}`};
}

// ---------- link test ----------
export const LINK_TEST_MS = 5000;
export const LINK_RULES = Object.freeze({pollAgeMs: 300, minAnswered: 0.95, minAckRate: 12, espAgeMs: 300, diagAgeMs: 1500, imuFresh: 0.9, minFps: 5, frameAgeMs: 1000});

// Forward distance between two 16-bit sequence numbers (handles wrap).
export function seqDelta(a, b) { return (((Number(b) - Number(a)) % 65536) + 65536) % 65536; }

const median = xs => {
 const v = xs.filter(x => typeof x === 'number' && Number.isFinite(x)).sort((a, b) => a - b);
 if (!v.length) return null;
 const mid = v.length >> 1;
 return v.length % 2 ? v[mid] : (v[mid - 1] + v[mid]) / 2;
};

export class LinkTest {
 constructor() { this.running = false; this.samples = []; this.failures = 0; this.started = 0; this.result = null; }
 start(now) { this.running = true; this.samples = []; this.failures = 0; this.started = now; this.result = null; }
 // s: /api/state body; status: deriveStatus(s)
 sample(s, status, now) { if (this.running) this.samples.push({at: now, s, status}); }
 fail() { if (this.running) this.failures++; }
 progress(now) { return this.running ? Math.min(1, (now - this.started) / LINK_TEST_MS) : this.result ? 1 : 0; }
 due(now) { return this.running && now - this.started >= LINK_TEST_MS; }
 finish() { this.running = false; this.result = linkTestRows(this.samples, this.failures); return this.result; }
}

// rows: {id, label, pass: true|false|null, value, note}
export function linkTestRows(samples, failures = 0) {
 const rows = [];
 const total = samples.length + failures;
 const fresh = samples.filter(x => x.status?.fresh);
 const ages = samples.map(x => x.s?.age_ms);
 const ageMed = median(ages);
 if (!total) rows.push({id: 'poll', label: 'Laptop → Pi replies', pass: null, value: 'Not available', note: 'No replies during the test.'});
 else {
  const answered = fresh.length / total;
  rows.push({id: 'poll', label: 'Laptop → Pi replies', pass: answered >= LINK_RULES.minAnswered && ageMed != null && ageMed < LINK_RULES.pollAgeMs,
   value: `${fresh.length} of ${total} fresh, typical age ${ageMed == null ? '?' : Math.round(ageMed)} ms`, note: `Needs 95% fresh and under ${LINK_RULES.pollAgeMs} ms.`});
 }
 const withEsp = fresh.filter(x => x.status?.espConnected);
 // The board checks below use only samples where it answered, so its answer rate is a check of its own.
 rows.push(fresh.length
  ? {id: 'esp', label: 'Pi → ESP32 replies', pass: withEsp.length / fresh.length >= LINK_RULES.minAnswered, value: `${withEsp.length} of ${fresh.length} samples`,
   note: withEsp.length ? 'Needs 95% of samples.' : fresh.at(-1).status?.next?.title || 'Flight board not answering.'}
  : {id: 'esp', label: 'Pi → ESP32 replies', pass: null, value: 'Not available', note: 'No signal from the Pi.'});
 if (withEsp.length < 2) {
  const why = fresh.length ? fresh.at(-1).status?.next?.title || 'Flight board not answering.' : 'No signal from the Pi.';
  rows.push({id: 'ack', label: 'Pi → ESP32 commands acknowledged', pass: null, value: 'Not available', note: why});
  rows.push({id: 'bus', label: 'I2C bus errors', pass: null, value: 'Not available', note: why});
  rows.push({id: 'esp_age', label: 'ESP32 reply age', pass: null, value: 'Not available', note: why});
 } else {
  let acks = 0;
  for (let i = 1; i < withEsp.length; i++) {
   const d = seqDelta(withEsp[i - 1].status.esp.last_e1_seq, withEsp[i].status.esp.last_e1_seq);
   if (d < 1000) acks += d; // a bigger jump is a Pi restart, not traffic
  }
  const secs = (withEsp.at(-1).at - withEsp[0].at) / 1000;
  const rate = secs > 0 ? acks / secs : 0;
  rows.push({id: 'ack', label: 'Pi → ESP32 commands acknowledged', pass: rate >= LINK_RULES.minAckRate, value: `${rate.toFixed(1)} per second`, note: `Expect about 20. Needs ${LINK_RULES.minAckRate} or more.`});
  const busOf = x => (x.status?.link?.busErrors != null ? x.status.link.busErrors : Number(x.status?.esp?.bus_errors) || 0);
  const newErrors = Math.max(0, busOf(withEsp.at(-1)) - busOf(withEsp[0]));
  rows.push({id: 'bus', label: 'I2C bus errors', pass: newErrors === 0, value: `${newErrors} new`, note: newErrors ? 'Check the SDA/SCL wires, ground and pull-ups.' : 'Needs 0.'});
  const espAges = withEsp.map(x => x.status.esp.age_ms).filter(x => typeof x === 'number');
  const worst = espAges.length ? Math.max(...espAges) : null;
  rows.push({id: 'esp_age', label: 'ESP32 reply age', pass: worst != null && worst < LINK_RULES.espAgeMs, value: worst == null ? 'Not available' : `worst ${Math.round(worst)} ms`, note: `Needs under ${LINK_RULES.espAgeMs} ms.`});
 }
 const withDiag = withEsp.filter(x => x.status?.diagUsable);
 if (!withDiag.length) {
  const last = withEsp.at(-1)?.status;
  const why = !withEsp.length ? 'Flight board not answering.' : last?.diagState === 'old' ? 'Firmware too old: reflash the ESP32.' : 'No health reports. Update pi-link or reflash the ESP32.';
  rows.push({id: 'diag', label: 'ESP32 health reports', pass: null, value: 'Not available', note: why});
  rows.push({id: 'imu', label: 'IMU readings', pass: null, value: 'Not available', note: why});
 } else {
  const diagAges = withDiag.map(x => x.status.diag.age).filter(x => typeof x === 'number');
  const worstDiag = diagAges.length ? Math.max(...diagAges) : null;
  rows.push({id: 'diag', label: 'ESP32 health reports', pass: withDiag.length === withEsp.length && worstDiag != null && worstDiag < LINK_RULES.diagAgeMs,
   value: `${withDiag.length} of ${withEsp.length} samples, worst age ${worstDiag == null ? '?' : Math.round(worstDiag)} ms`, note: `Needs under ${LINK_RULES.diagAgeMs} ms.`});
  if (withDiag.every(x => x.status.diag.imu === 'disabled')) rows.push({id: 'imu', label: 'IMU readings', pass: null, value: 'Not available', note: 'The IMU is not built into this firmware.'});
  else {
   const ok = withDiag.filter(x => x.status.diag.imu_ok === true && Array.isArray(x.status.diag.gpr));
   const keys = new Set(ok.map(x => x.status.diag.gpr.join(',')));
   const freshShare = ok.length / withDiag.length;
   rows.push({id: 'imu', label: 'IMU readings', pass: freshShare >= LINK_RULES.imuFresh && keys.size > 1,
    value: `${Math.round(freshShare * 100)}% fresh, ${keys.size > 1 ? 'changing' : 'not changing'}`, note: keys.size > 1 ? 'Needs 90% fresh and changing.' : 'Nudge the drone during the test so the readings move.'});
  }
 }
 const vis = fresh.map(x => x.s?.telemetry?.vision).filter(Boolean);
 if (!vis.length) rows.push({id: 'camera', label: 'Camera frames', pass: null, value: 'Not available', note: fresh.length ? 'The Pi sent no camera data.' : 'No signal from the Pi.'});
 else {
  const fps = median(vis.map(x => x.fps));
  const age = median(vis.map(x => x.age_ms));
  const ready = vis.filter(x => x.ready === true).length / vis.length;
  rows.push({id: 'camera', label: 'Camera frames', pass: ready >= 0.9 && fps != null && fps >= LINK_RULES.minFps && age != null && age < LINK_RULES.frameAgeMs,
   value: `${fps == null ? '?' : fps.toFixed(1)} fps, frame age ${age == null ? '?' : Math.round(age)} ms`, note: `Needs ${LINK_RULES.minFps} fps or more and under ${LINK_RULES.frameAgeMs} ms.`});
 }
 return rows;
}

export function linkTestSummary(rows) {
 if (!rows) return {level: 'off', text: 'Not run yet.'};
 const failed = rows.filter(r => r.pass === false).length;
 const missing = rows.filter(r => r.pass === null).length;
 if (failed) return {level: 'bad', text: `${failed} check${failed > 1 ? 's' : ''} failed${missing ? `, ${missing} not available` : ''}.`};
 if (missing) return {level: 'warn', text: `Passed what it could. ${missing} check${missing > 1 ? 's' : ''} not available.`};
 return {level: 'ok', text: 'All checks passed.'};
}

// ---------- IMU turn check ----------
export const IMU_TURN_DPS = 15;

export function imuBlock(status) {
 if (!status?.espConnected) return 'The flight board is not answering.';
 if (status.diagState === 'old') return 'The firmware is too old to report the IMU. Reflash the ESP32.';
 if (!status.diagUsable) return 'Waiting for the flight board’s health report.';
 if (status.diag.imu === 'disabled') return 'The IMU is not built into this firmware.';
 if (status.diag.imu_ok !== true || !Array.isArray(status.diag.gpr)) return `The IMU is not working yet (${status.diag.imu || 'unknown'}).`;
 return '';
}

export class ImuCheck {
 constructor() { this.reset(); }
 reset() { this.step = 'idle'; this.note = ''; }
 start() { this.step = 'right'; this.note = ''; }
 // gz: yaw rate in deg/s, positive = nose turning right (clockwise seen from above).
 update(gz) {
  if (typeof gz !== 'number' || !Number.isFinite(gz)) return this.step;
  if (this.step === 'right') {
   if (gz > IMU_TURN_DPS) { this.step = 'left'; this.note = ''; }
   else if (gz < -IMU_TURN_DPS) this.note = 'That reads as a LEFT turn. If you turned right, the IMU is mounted or wired reversed.';
  } else if (this.step === 'left') {
   if (gz < -IMU_TURN_DPS) { this.step = 'done'; this.note = ''; }
  }
  return this.step;
 }
 prompt() {
  return {
   idle: 'Press Start, then turn the drone by hand.',
   right: 'Turn the nose RIGHT (clockwise, seen from above).',
   left: 'Good. Now turn the nose LEFT.',
   done: 'Pass: the IMU saw both turns the right way.',
  }[this.step];
 }
}
