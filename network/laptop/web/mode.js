// Pure mode and input helpers for the laptop console. No DOM access here.

// Key -> [axis, sign]. Right and yaw are positive to the right.
export const KEYMAP = Object.freeze({
 w: Object.freeze(['forward', 1]), s: Object.freeze(['forward', -1]),
 a: Object.freeze(['right', -1]), d: Object.freeze(['right', 1]),
 q: Object.freeze(['yaw', -1]), e: Object.freeze(['yaw', 1]),
 r: Object.freeze(['up', 1]), f: Object.freeze(['up', -1]),
});
// Physical key (KeyboardEvent.code) -> KEYMAP token. Tracking by code means a
// key pressed as 'w' and released as Option+W ('∑') or Shift+W still matches.
export const CODEMAP = Object.freeze({
 KeyW: 'w', KeyS: 's', KeyA: 'a', KeyD: 'd', KeyQ: 'q', KeyE: 'e', KeyR: 'r', KeyF: 'f',
});

// Motion token for a keyboard event, or null. Uses e.code; falls back to
// e.key only when the event carries no code (minimal synthetic events).
export function keyForEvent(e) {
 if (!e) return null;
 if (typeof e.code === 'string' && e.code !== '') return CODEMAP[e.code] ?? null;
 const key = String(e.key ?? '').toLowerCase();
 return Object.hasOwn(KEYMAP, key) ? key : null;
}
export const STEP_OPTIONS = Object.freeze([0.2, 0.4, 0.6]);
export const LINK_FRESH_MS = 750;

// Combine held keys into one axis sample. Opposite keys cancel.
export function axesFor(held, step) {
 const scale = STEP_OPTIONS.includes(step) ? step : STEP_OPTIONS[0];
 const sum = {forward: 0, right: 0, up: 0, yaw: 0};
 for (const key of held || []) {
  const entry = KEYMAP[String(key).toLowerCase()];
  if (entry) sum[entry[0]] += entry[1];
 }
 const axes = {};
 for (const axis of Object.keys(sum)) axes[axis] = Math.sign(sum[axis]) * scale || 0;
 return axes;
}

// Space is ours unless the operator is typing into a text-entry control.
export function shouldSwallowSpace(target) {
 if (!target) return true;
 if (target.isContentEditable) return false;
 const tag = String(target.tagName || '').toUpperCase();
 if (tag === 'TEXTAREA' || tag === 'SELECT') return false;
 if (tag === 'INPUT') {
  const type = String(target.type || 'text').toLowerCase();
  return ['checkbox', 'radio', 'button', 'submit', 'reset', 'range', 'color'].includes(type);
 }
 return true;
}

const MODE_TEXT = {estop: 'E-stop', failsafe: 'Failsafe', paused: 'Paused', auto: 'Autonomous', manual: 'Manual'};
const ESP_MODE = {estop: 'estop', failsafe: 'failsafe', pause: 'paused', paused: 'paused', manual: 'manual', auto: 'auto'};

export function espOf(state) {
 const esp = state?.esp_status ?? state?.telemetry?.esp_status ?? null;
 return esp && typeof esp === 'object' ? esp : null;
}

// Derive everything the mode bar needs from one /api/state snapshot.
// streamBusy: a manual request (or its queued release) is still in flight.
export function modeView(state, localRequested = null, heldCount = 0, streamBusy = false) {
 const s = state || {};
 const t = s.telemetry || null;
 const fresh = s.connected === true && s.age_ms != null && s.age_ms <= LINK_FRESH_MS;
 const paused = s.pause_requested !== false;
 const estopped = s.estop_requested !== false;
 const esp = espOf(s);
 const espConnected = fresh && (s.esp_connected === true || t?.esp_connected === true) && esp?.connected === true;
 const espState = espConnected ? 'connected' : esp ? 'stale' : 'none';
 const armed = espConnected && esp.armed === true;
 const piMode = t?.mode === 'auto' || t?.mode === 'manual' ? t.mode : s.mode_requested === 'auto' ? 'auto' : 'manual';

 let mode;
 if (!fresh) mode = 'paused';
 else if (espConnected) {
  if (esp.estop_latched === true) mode = 'estop';
  else if (esp.failsafe === true) mode = 'failsafe';
  else mode = ESP_MODE[esp.mode] || 'paused';
 } else if (estopped) mode = 'estop';
 else if (paused) mode = 'paused';
 else mode = piMode;
 const bench = fresh && !espConnected;
 const modeText = !fresh ? 'Unknown · Pi link stale' : `${MODE_TEXT[mode]}${bench ? ' (Bench)' : ''}`;

 let espText;
 if (espConnected) espText = `ESP32: Connected · ${MODE_TEXT[ESP_MODE[esp.mode]] || 'Unknown'} · ${armed ? 'Armed' : 'Disarmed'}`;
 else if (espState === 'stale') espText = 'ESP32: Stale';
 else espText = 'ESP32: Not connected (bench only)';

 const headerState = !espConnected ? 'bench' : armed ? 'armed' : 'disarmed';
 const headerText = headerState === 'bench' ? 'Bench only · No motor ACK' : headerState === 'armed' ? 'ESP32 · ARMED' : 'ESP32 · Disarmed';

 const autoish = mode === 'auto' || localRequested === 'auto' || (fresh && (s.mode_requested === 'auto' || t?.auto_active === true));
 // With an ESP32 attached only its own mode report confirms Autonomous.
 const autoConfirmed = espConnected ? esp.mode === 'auto' && mode === 'auto' : mode === 'auto';
 const anyEstop = estopped || esp?.estop_latched === true;
 let autoReason = '';
 if (!fresh) autoReason = 'Pi link stale';
 else if (anyEstop || mode === 'estop') autoReason = 'E-stop latched';
 else if (paused || mode === 'paused') autoReason = 'Paused · Resume first';
 else if (mode === 'failsafe') autoReason = 'ESP32 failsafe';
 else if (espState === 'stale') autoReason = 'ESP32 link stale';
 else if (heldCount > 0 || streamBusy) autoReason = 'Release manual input first';
 else if (espConnected && !armed) autoReason = 'Arm the ESP32 first';
 else if (mode === 'auto') autoReason = 'Autonomous active';
 const autoEnabled = autoReason === '';

 let pendingHint = '';
 if (espConnected && autoish && !autoConfirmed && localRequested !== 'manual') pendingHint = 'Waiting for ESP32 Autonomous confirmation…';
 else if (localRequested === 'auto' && mode !== 'auto') pendingHint = 'Autonomous requested · waiting for confirmation';
 else if (localRequested === 'manual' && mode === 'auto') pendingHint = 'Manual takeover requested · waiting for confirmation';
 else if (fresh && s.mode_status === 'requested') pendingHint = `${s.mode_requested === 'auto' ? 'Autonomous' : 'Manual'} requested · waiting for confirmation`;
 else if (fresh && s.mode_status === 'unknown') pendingHint = 'Mode unconfirmed · check ESP32 status';

 return {
  fresh, paused, estopped, anyEstop, autoConfirmed, esp, espConnected, espState, armed, bench, mode, modeText, espText, headerState, headerText,
  autoish, autoEnabled, autoReason, autoLabel: bench ? 'Autonomous (Bench)' : 'Autonomous',
  takeoverUrgent: autoish, manualLabel: autoish ? 'Take Over · Manual (Space)' : 'Manual', pendingHint,
 };
}
