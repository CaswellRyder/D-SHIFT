import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';

const source = await readFile(new URL('./mode.js', import.meta.url), 'utf8');
const {KEYMAP, CODEMAP, STEP_OPTIONS, axesFor, keyForEvent, modeView, shouldSwallowSpace} = await import('data:text/javascript;base64,' + Buffer.from(source).toString('base64'));

const esp = (over = {}) => ({connected: true, age_ms: 20, mode: 'manual', owner: 'remote_manual', armed: true, failsafe: false, estop_latched: false,
 manual_fresh: true, vision_fresh: false, fan_active: false, physical_enable: true, needs_switch_cycle: false, e1_age_ms: 20, e2_age_ms: null,
 last_e1_seq: 5, last_e2_seq: 0, ack_magic: 'E1', ack_seq: 5, ack_result: 'APPLIED', reject_reason: 'NONE', battery_v: 7.4, bus_errors: 0, last_error: '', ...over});
const pi = (over = {}) => ({connected: true, age_ms: 10, pause_requested: false, estop_requested: false, input_inhibited: false,
 mode_requested: 'manual', mode_status: 'confirmed', esp_connected: false, esp_status: null, telemetry: {mode: 'manual', auto_active: false}, ...over});

test('keymap and step options match the frozen contract', () => {
 assert.deepEqual(STEP_OPTIONS, [0.2, 0.4, 0.6]);
 assert.deepEqual({...KEYMAP}, {w: ['forward', 1], s: ['forward', -1], a: ['right', -1], d: ['right', 1], q: ['yaw', -1], e: ['yaw', 1], r: ['up', 1], f: ['up', -1]});
 assert.ok(Object.isFrozen(KEYMAP) && Object.isFrozen(STEP_OPTIONS));
});

test('axesFor maps each key, combines axes and cancels opposites', () => {
 const zero = {forward: 0, right: 0, up: 0, yaw: 0};
 assert.deepEqual(axesFor([], 0.2), zero);
 for (const [key, axis, sign] of [['w', 'forward', 1], ['s', 'forward', -1], ['a', 'right', -1], ['d', 'right', 1], ['q', 'yaw', -1], ['e', 'yaw', 1], ['r', 'up', 1], ['f', 'up', -1]])
  assert.deepEqual(axesFor(new Set([key]), 0.4), {...zero, [axis]: sign * 0.4}, key);
 assert.deepEqual(axesFor(new Set(['w', 'd', 'e', 'r']), 0.6), {forward: 0.6, right: 0.6, up: 0.6, yaw: 0.6});
 assert.deepEqual(axesFor(['w', 's', 'q', 'e', 'a', 'd', 'r', 'f'], 0.6), zero);
 assert.deepEqual(axesFor(['W', 'a', 'x', 'space'], 0.2), {...zero, forward: 0.2, right: -0.2});
 // Unknown step falls back to the 20% default; never exceeds the largest option.
 assert.deepEqual(axesFor(['w'], 1), {...zero, forward: 0.2});
 assert.deepEqual(axesFor(['w'], 0.4), {...zero, forward: 0.4});
 assert.ok(Object.is(axesFor(['a', 'd'], 0.2).right, 0));
});

test('shouldSwallowSpace protects buttons but not text entry', () => {
 assert.equal(shouldSwallowSpace({tagName: 'BUTTON'}), true);
 assert.equal(shouldSwallowSpace({tagName: 'BODY'}), true);
 assert.equal(shouldSwallowSpace(null), true);
 assert.equal(shouldSwallowSpace({tagName: 'INPUT', type: 'checkbox'}), true);
 assert.equal(shouldSwallowSpace({tagName: 'INPUT', type: 'radio'}), true);
 assert.equal(shouldSwallowSpace({tagName: 'INPUT', type: 'text'}), false);
 assert.equal(shouldSwallowSpace({tagName: 'INPUT', type: 'number'}), false);
 assert.equal(shouldSwallowSpace({tagName: 'INPUT'}), false);
 assert.equal(shouldSwallowSpace({tagName: 'SELECT'}), false);
 assert.equal(shouldSwallowSpace({tagName: 'TEXTAREA'}), false);
 assert.equal(shouldSwallowSpace({tagName: 'DIV', isContentEditable: true}), false);
});

test('bench-only modes are labelled and Auto is a bench preview', () => {
 let v = modeView(pi());
 assert.equal(v.mode, 'manual'); assert.equal(v.modeText, 'Manual (Bench)'); assert.equal(v.bench, true);
 assert.equal(v.espText, 'ESP32: Not connected (bench only)'); assert.equal(v.espState, 'none');
 assert.equal(v.headerText, 'Bench only · No motor ACK'); assert.equal(v.headerState, 'bench');
 assert.equal(v.autoEnabled, true); assert.equal(v.autoLabel, 'Autonomous (Bench)');
 assert.equal(v.takeoverUrgent, false); assert.equal(v.manualLabel, 'Manual');
 v = modeView(pi({pause_requested: true}));
 assert.equal(v.mode, 'paused'); assert.equal(v.modeText, 'Paused (Bench)'); assert.equal(v.autoEnabled, false);
 v = modeView(pi({pause_requested: true, estop_requested: true}));
 assert.equal(v.mode, 'estop'); assert.equal(v.modeText, 'E-stop (Bench)'); assert.equal(v.autoEnabled, false);
 v = modeView(pi({mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true}}));
 assert.equal(v.mode, 'auto'); assert.equal(v.modeText, 'Autonomous (Bench)'); assert.equal(v.takeoverUrgent, true);
 assert.equal(v.manualLabel, 'Take Over · Manual (Space)'); assert.equal(v.autoEnabled, false);
});

test('ESP32 confirmed mode wins when connected', () => {
 let v = modeView(pi({esp_connected: true, esp_status: esp({mode: 'auto', owner: 'vision'}), telemetry: {mode: 'manual'}}));
 assert.equal(v.mode, 'auto'); assert.equal(v.modeText, 'Autonomous'); assert.equal(v.bench, false);
 assert.equal(v.espText, 'ESP32: Connected · Autonomous · Armed'); assert.equal(v.headerText, 'ESP32 · ARMED'); assert.equal(v.headerState, 'armed');
 assert.equal(v.takeoverUrgent, true);
 v = modeView(pi({esp_connected: true, esp_status: esp({mode: 'pause', armed: false})}));
 assert.equal(v.mode, 'paused'); assert.equal(v.espText, 'ESP32: Connected · Paused · Disarmed'); assert.equal(v.headerText, 'ESP32 · Disarmed');
 v = modeView(pi({esp_connected: true, esp_status: esp({mode: 'failsafe', failsafe: true})}));
 assert.equal(v.mode, 'failsafe'); assert.equal(v.autoEnabled, false);
 v = modeView(pi({esp_connected: true, esp_status: esp({mode: 'manual', estop_latched: true})}));
 assert.equal(v.mode, 'estop');
 v = modeView(pi({esp_connected: false, esp_status: esp({connected: false})}));
 assert.equal(v.espText, 'ESP32: Stale'); assert.equal(v.espState, 'stale'); assert.equal(v.autoEnabled, false);
 assert.equal(v.headerState, 'bench');
 // A stale Pi link never reports ESP32 connected.
 v = modeView(pi({age_ms: 2000, esp_connected: true, esp_status: esp()}));
 assert.equal(v.espConnected, false); assert.equal(v.modeText, 'Unknown · Pi link stale');
});

test('Auto button gating', () => {
 const ok = pi({esp_connected: true, esp_status: esp()});
 assert.equal(modeView(ok).autoEnabled, true); assert.equal(modeView(ok).autoLabel, 'Autonomous');
 assert.equal(modeView({...ok, pause_requested: true}).autoEnabled, false);
 assert.equal(modeView({...ok, estop_requested: true}).autoEnabled, false);
 assert.equal(modeView({...ok, connected: false}).autoEnabled, false);
 assert.equal(modeView({...ok, age_ms: 900}).autoEnabled, false);
 assert.equal(modeView({...ok, age_ms: null}).autoEnabled, false);
 assert.equal(modeView({...ok, esp_status: esp({armed: false})}).autoEnabled, false);
 assert.equal(modeView({...ok, esp_status: esp({armed: false})}).autoReason, 'Arm the ESP32 first');
 assert.equal(modeView(ok, null, 1).autoEnabled, false);
 assert.equal(modeView(ok, null, 1).autoReason, 'Release manual input first');
 assert.equal(modeView(null).autoEnabled, false);
});

test('pending transitions and takeover urgency', () => {
 let v = modeView(pi(), 'auto');
 assert.equal(v.pendingHint, 'Autonomous requested · waiting for confirmation');
 assert.equal(v.takeoverUrgent, true); assert.equal(v.autoish, true);
 v = modeView(pi({mode_requested: 'auto', telemetry: {mode: 'auto'}}), 'manual');
 assert.equal(v.pendingHint, 'Manual takeover requested · waiting for confirmation');
 assert.equal(v.takeoverUrgent, true);
 v = modeView(pi(), 'manual');
 assert.equal(v.pendingHint, ''); assert.equal(v.takeoverUrgent, false);
 v = modeView(pi({mode_status: 'requested', mode_requested: 'auto', telemetry: {mode: 'manual'}}));
 assert.equal(v.pendingHint, 'Autonomous requested · waiting for confirmation');
 assert.equal(v.takeoverUrgent, true);
});

test('keyForEvent tracks the physical key by e.code', () => {
 assert.ok(Object.isFrozen(CODEMAP));
 for (const [code, token] of Object.entries({KeyW: 'w', KeyS: 's', KeyA: 'a', KeyD: 'd', KeyQ: 'q', KeyE: 'e', KeyR: 'r', KeyF: 'f'}))
  assert.equal(keyForEvent({code, key: token}), token, code);
 // Pressed as 'w', released as Option+W ('∑') or Shift+W: same token.
 assert.equal(keyForEvent({code: 'KeyW', key: '∑'}), 'w');
 assert.equal(keyForEvent({code: 'KeyW', key: 'W'}), 'w');
 // A code that is not a motion key wins over a motion-looking e.key.
 assert.equal(keyForEvent({code: 'Digit1', key: 'w'}), null);
 assert.equal(keyForEvent({code: 'KeyX', key: 'x'}), null);
 // Fallback to e.key only without a code (minimal synthetic events).
 assert.equal(keyForEvent({key: 'W'}), 'w');
 assert.equal(keyForEvent({code: '', key: 'd'}), 'd');
 assert.equal(keyForEvent({key: 'x'}), null);
 assert.equal(keyForEvent({key: 'constructor'}), null);
 assert.equal(keyForEvent(null), null);
});

test('controller-only E-stop counts as E-stop', () => {
 const v = modeView(pi({pause_requested: true, esp_connected: true, esp_status: esp({mode: 'estop', estop_latched: true, armed: false})}));
 assert.equal(v.estopped, false); assert.equal(v.anyEstop, true);
 assert.equal(v.mode, 'estop'); assert.equal(v.autoEnabled, false); assert.equal(v.autoReason, 'E-stop latched');
 assert.equal(modeView(pi({esp_connected: true, esp_status: esp()})).anyEstop, false);
 assert.equal(modeView(pi({estop_requested: true})).anyEstop, true);
});

test('Auto is disabled while a manual exchange or queued release is in flight', () => {
 const ok = pi({esp_connected: true, esp_status: esp()});
 assert.equal(modeView(ok, null, 0, false).autoEnabled, true);
 const v = modeView(ok, null, 0, true);
 assert.equal(v.autoEnabled, false); assert.equal(v.autoReason, 'Release manual input first');
});

test('Autonomous is confirmed only by the ESP32 when one is connected', () => {
 const waiting = 'Waiting for ESP32 Autonomous confirmation…';
 // Pi says auto, ESP32 still manual.
 let v = modeView(pi({mode_requested: 'auto', esp_connected: true, esp_status: esp({mode: 'manual'}), telemetry: {mode: 'auto', auto_active: true}}));
 assert.equal(v.autoConfirmed, false); assert.equal(v.pendingHint, waiting);
 assert.equal(v.mode, 'manual'); assert.equal(v.modeText, 'Manual');
 assert.equal(v.takeoverUrgent, true); assert.equal(v.manualLabel, 'Take Over · Manual (Space)');
 // Local request pending, ESP32 still manual.
 v = modeView(pi({esp_connected: true, esp_status: esp()}), 'auto');
 assert.equal(v.autoConfirmed, false); assert.equal(v.pendingHint, waiting); assert.equal(v.takeoverUrgent, true);
 // ESP32 confirms.
 v = modeView(pi({mode_requested: 'auto', esp_connected: true, esp_status: esp({mode: 'auto', owner: 'vision'}), telemetry: {mode: 'auto', auto_active: true}}));
 assert.equal(v.autoConfirmed, true); assert.equal(v.pendingHint, ''); assert.equal(v.modeText, 'Autonomous');
 // A takeover request in flight keeps its own hint.
 v = modeView(pi({mode_requested: 'auto', esp_connected: true, esp_status: esp({mode: 'auto'}), telemetry: {mode: 'auto'}}), 'manual');
 assert.equal(v.pendingHint, 'Manual takeover requested · waiting for confirmation');
 // Bench only: the Pi's mode is the best confirmation available.
 assert.equal(modeView(pi({mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true}})).autoConfirmed, true);
});
