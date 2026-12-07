import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';

const load = async name => import('data:text/javascript;base64,' + Buffer.from(await readFile(new URL(name, import.meta.url), 'utf8')).toString('base64'));
const {ManualStream} = await load('./manual.js');
const mode = await load('./mode.js');
const spatial = await load('./spatial.js');
const source = (await readFile(new URL('./app.js', import.meta.url), 'utf8')).replace(/^import .*;\n/gm, '');
const flush = () => new Promise(resolve => setImmediate(resolve));
const MOTION_KEYS = ['q', 'w', 'e', 'a', 'd', 's', 'r', 'f'];

// Minimal DOM + backend simulator. `opts.esp` attaches a connected ESP32.
async function dashboard(opts = {}) {
 const nodes = new Map(), documentEvents = {}, windowEvents = {}, requests = [], manualGates = [];
 // opts.slowManual: /api/manual answers only when the test calls openManual().
 // opts.modeReceipt: /api/mode answers HTTP 200 with this receipt status.
 function element(tagName = 'DIV') {
  const classes = new Set();
  return {tagName, listeners: {}, children: [], attributes: {}, dataset: {}, checked: false, disabled: false, textContent: '',
   classList: {remove: c => classes.delete(c), toggle: (c, on) => (on ?? !classes.has(c)) ? classes.add(c) : classes.delete(c), contains: c => classes.has(c)},
   addEventListener(n, f) { this.listeners[n] = f; }, setAttribute(n, v) { this.attributes[n] = String(v); }, getAttribute(n) { return this.attributes[n] ?? null; },
   append(...v) { this.children.push(...v); }, replaceChildren(...v) { this.children = v; },
   setPointerCapture() {}, elements: {namedItem: id => get('form-' + id)}};
 }
 function get(id) { if (!nodes.has(id)) nodes.set(id, element(id === 'enable' ? 'INPUT' : 'BUTTON')); return nodes.get(id); }
 get('enable').type = 'checkbox';
 const motions = MOTION_KEYS.map(key => { const n = element('BUTTON'); n.dataset = {key}; return n; });
 const state = {input_generation: '100', connected: true, age_ms: 0, input_inhibited: false, pause_requested: false, estop_requested: false,
  mode_requested: 'manual', mode_status: 'confirmed', esp_connected: false, esp_status: null,
  telemetry: {mode: 'manual', auto_active: false, esp_connected: false, esp_status: null, vision: {source: 'camera', ready: true, age_ms: 40, phase: 'balloon', goal: 'yellow', intent: 'track', fan: false, fps: 19.6, target: {label: 'green_balloon', yaw_deg: -4.25, elev_m: 0.5, travel_m: 2.75}}}, ...opts.state};
 if (opts.esp) {
  state.esp_connected = true;
  state.esp_status = {connected: true, age_ms: 15, mode: 'manual', owner: 'remote_manual', armed: true, failsafe: false, estop_latched: false, manual_fresh: true, vision_fresh: false,
   fan_active: false, physical_enable: true, needs_switch_cycle: false, e1_age_ms: 15, e2_age_ms: null, last_e1_seq: 9, last_e2_seq: 0, ack_magic: 'E1', ack_seq: 9,
   ack_result: 'REJECTED', reject_reason: 'DEADMAN', battery_v: 7.4, bus_errors: 2, last_error: '', ...opts.esp};
 }
 const setMode = m => { state.mode_requested = m; state.telemetry.mode = m; state.telemetry.auto_active = m === 'auto'; if (state.esp_status) state.esp_status.mode = m; };
 const backend = {
  '/api/pause': () => { state.pause_requested = true; state.input_inhibited = true; if (state.esp_status) state.esp_status.mode = 'pause'; },
  '/api/resume': () => { state.pause_requested = false; state.input_inhibited = false; setMode('manual'); },
  '/api/estop': () => { state.estop_requested = true; state.pause_requested = true; state.input_inhibited = true; if (state.esp_status) state.esp_status.mode = 'estop'; },
  '/api/estop/reset': () => { state.estop_requested = false; },
  '/api/disarm': () => { if (state.esp_status) state.esp_status.armed = false; },
  '/api/mode': body => {
   if (body.mode === 'auto' && (state.pause_requested || state.estop_requested)) return {ok: false, text: 'auto unavailable while paused'};
   setMode(body.mode);
  },
 };
 const c = vm.createContext({ManualStream, ...mode, ...spatial, Date, AbortController, AbortSignal,
  document: {getElementById: get, querySelectorAll: sel => sel === '.motion' ? motions : [], createElement: () => element(), addEventListener(n, f) { documentEvents[n] = f; }, hidden: false},
  window: {addEventListener(n, f) { windowEvents[n] = f; }}, setTimeout() { return 1; }, clearTimeout() {}, setInterval() { return 1; },
  fetch: async (path, options) => {
   requests.push([path, options]);
   if (path === '/api/manual' && opts.slowManual) await new Promise(r => manualGates.push(r));
   if (path === '/api/mode' && opts.modeReceipt) return {ok: true, json: async () => ({receipt: {status: opts.modeReceipt}})};
   if (path === '/api/state') return {ok: true, json: async () => structuredClone(state)};
   if (path === '/api/captures') return {ok: true, json: async () => opts.captures ?? {configured: false}};
   const result = backend[path]?.(JSON.parse(options.body));
   if (result?.ok === false) return {ok: false, status: 409, text: async () => result.text};
   return {ok: true, json: async () => ({receipt: {status: path === '/api/manual' ? 'QUEUED_BENCH' : 'SAFETY'}})};
  }});
 vm.runInContext(source + '\nglobalThis.inspect=()=>({enabled,axes:stream.axes,inputGeneration,deadmanSource,held:[...held.keys()],localRequested,step,view:view()});globalThis.poll=pollState;', c);
 await flush();
 const poll = async () => { await c.poll(); await flush(); };
 function enable() { get('enable').checked = true; get('enable').listeners.change(); }
 async function openManual() { while (manualGates.length) { manualGates.shift()(); await flush(); await flush(); } }
 function key(type, k, extra = {}) {
  const event = {key: k, code: k === ' ' ? 'Space' : 'Key' + k.toUpperCase(), target: {tagName: 'BODY'}, prevented: false, preventDefault() { this.prevented = true; }, ...extra};
  documentEvents[type](event); return event;
 }
 const pointer = (node, event, id) => node.listeners[event]({pointerId: id, preventDefault() {}});
 const motion = k => motions.find(n => n.dataset.key === k);
 const body = ([, o]) => JSON.parse(o.body);
 const payloads = () => requests.filter(([p]) => p === '/api/manual').map(body);
 const posts = path => requests.filter(([p]) => p === path);
 return {c, get, motions, motion, state, requests, enable, key, pointer, payloads, posts, body, poll, windowEvents, documentEvents, setMode, openManual, manualGates};
}

test('a service generation change clears held input before using the new token', async () => {
 const d = await dashboard(); d.enable(); d.key('keydown', ' '); d.key('keydown', 'w'); await flush();
 assert.equal(d.c.inspect().axes.forward, .2);
 await d.poll(); assert.equal(d.c.inspect().enabled, true);
 d.state.input_generation = '200'; await d.poll();
 assert.equal(d.c.inspect().enabled, false); assert.equal(d.c.inspect().axes, null);
 assert.equal(d.c.inspect().deadmanSource, null); assert.ok(d.motions.every(n => n.disabled));
 const count = d.payloads().length; await vm.runInContext('stream.tick()', d.c); assert.equal(d.payloads().length, count);
});

test('continuous deadman supports neutral arm hold -> movement -> neutral -> disarm', async () => {
 const d = await dashboard(); d.enable();
 d.key('keydown', 'r'); await flush(); assert.equal(d.payloads().length, 0);
 d.key('keydown', ' '); await flush();
 d.key('keydown', 'r'); await flush();
 d.key('keyup', 'r'); await flush();
 d.key('keyup', ' '); await flush();
 assert.deepEqual(d.payloads().map(p => [p.hold, p.up, p.arm_hold === true]), [[true, 0, true], [true, .2, false], [true, 0, true], [false, 0, false]]);
 assert.equal(d.c.inspect().axes, null); assert.ok(d.motions.every(n => n.disabled));
 for (const [path, o] of d.requests.filter(([p]) => p === '/api/manual')) assert.equal('X-DTR-Control-Generation' in o.headers, JSON.parse(o.body).hold, path);
});

test('Space in MANUAL holds the neutral arm request', async () => {
 const d = await dashboard({esp: {armed: false}}); d.enable();
 const e = d.key('keydown', ' ', {target: {tagName: 'BUTTON'}}); await flush();
 assert.equal(e.prevented, true);
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: 0, yaw: 0, arm_hold: true, hold: true});
 assert.ok(d.get('deadman').classList.contains('active'));
 assert.equal(d.posts('/api/mode').length, 0);
 d.key('keyup', ' '); await flush(); assert.equal(d.payloads().at(-1).hold, false);
});

test('independent pointer ownership preserves deadman during direction release', async () => {
 const d = await dashboard(); d.enable(); const arm = d.get('deadman'), up = d.motion('r');
 d.pointer(arm, 'pointerdown', 1); await flush(); d.pointer(up, 'pointerdown', 2); await flush();
 assert.equal(d.c.inspect().axes.up, .2);
 d.pointer(up, 'lostpointercapture', 3); assert.deepEqual([...d.c.inspect().held], ['r']);
 d.pointer(up, 'pointerup', 2); await flush(); assert.equal(d.c.inspect().deadmanSource, 1); assert.equal(d.c.inspect().axes.up, 0);
 d.pointer(arm, 'lostpointercapture', 1); await flush(); assert.equal(d.payloads().at(-1).hold, false);
 d.pointer(up, 'pointerup', 2); await flush(); assert.equal(d.c.inspect().axes, null);
});

test('Q/E yaw, W/A/S/D, R/F and combined axes at 20/40/60% steps', async () => {
 const d = await dashboard(); d.enable(); d.key('keydown', ' '); await flush();
 const expected = {q: ['yaw', -1], e: ['yaw', 1], w: ['forward', 1], s: ['forward', -1], a: ['right', -1], d: ['right', 1], r: ['up', 1], f: ['up', -1]};
 for (const [k, [axis, sign]] of Object.entries(expected)) {
  d.key('keydown', k); await flush();
  assert.equal(d.c.inspect().axes[axis], sign * .2, k);
  assert.ok(d.motion(k).classList.contains('active'), k);
  d.key('keyup', k); await flush();
  assert.equal(d.c.inspect().axes[axis], 0, k);
 }
 // Step applies on the next press, not to keys already held.
 d.key('keydown', 'w'); await flush();
 d.get('step').listeners.change({target: {value: '0.4'}});
 assert.equal(d.c.inspect().axes.forward, .2);
 d.key('keydown', 'e'); await flush();
 assert.deepEqual({...d.c.inspect().axes}, {forward: .4, right: 0, up: 0, yaw: .4});
 d.get('step').listeners.change({target: {value: '0.6'}});
 d.key('keydown', 'd'); d.key('keydown', 'r'); await flush();
 assert.deepEqual({...d.c.inspect().axes}, {forward: .6, right: .6, up: .6, yaw: .6});
 d.key('keydown', 's'); d.key('keydown', 'q'); await flush();
 assert.deepEqual({...d.c.inspect().axes}, {forward: 0, right: .6, up: .6, yaw: 0});
 d.get('step').listeners.change({target: {value: '0.9'}}); assert.equal(d.c.inspect().step, .6);
 // Pointer pad buttons combine with keyboard keys.
 d.key('keyup', 's'); d.key('keyup', 'q'); d.key('keyup', 'd'); d.key('keyup', 'r'); d.key('keyup', 'e'); d.key('keyup', 'w'); await flush();
 d.pointer(d.motion('a'), 'pointerdown', 7); d.key('keydown', 'f'); await flush();
 assert.deepEqual({...d.c.inspect().axes}, {forward: 0, right: -.6, up: -.6, yaw: 0});
 assert.equal(d.payloads().at(-1).arm_hold, undefined);
 d.key('keyup', ' '); await flush();
 assert.equal(d.payloads().at(-1).hold, false); assert.deepEqual([...d.c.inspect().held], []);
});

test('blur, hidden page and controller faults disable controls and require a fresh deadman press', async () => {
 const d = await dashboard(); d.enable(); d.key('keydown', ' '); d.key('keydown', 'w'); await flush();
 d.windowEvents.blur(); await flush(); assert.equal(d.payloads().at(-1).hold, false);
 d.enable(); d.key('keydown', ' ', {repeat: true}); assert.equal(d.c.inspect().axes, null);
 d.key('keyup', ' '); d.key('keydown', ' '); await flush(); assert.ok(d.c.inspect().axes);
 d.c.document.hidden = true; d.documentEvents.visibilitychange(); await flush();
 assert.equal(d.c.inspect().axes, null); assert.equal(d.payloads().at(-1).hold, false);
 d.c.document.hidden = false; d.enable(); d.key('keyup', ' '); d.key('keydown', ' '); await flush();
 d.windowEvents.pagehide(); await flush(); assert.equal(d.c.inspect().enabled, false);
 d.enable(); d.key('keyup', ' '); d.key('keydown', ' '); await flush();
 d.state.telemetry.controller_status = 'status_unavailable input_reset_required=true'; await d.poll();
 assert.equal(d.c.inspect().enabled, false); assert.equal(d.payloads().at(-1).hold, false);
});

test('Pause bypasses held input and Resume never restores it', async () => {
 const d = await dashboard(); d.enable(); d.key('keydown', ' '); d.key('keydown', 'w'); await flush();
 d.get('pause').onclick(); await flush(); assert.equal(d.c.inspect().axes, null); assert.equal(d.c.inspect().enabled, false);
 assert.ok(d.posts('/api/pause').length);
 await d.poll();
 d.get('resume').onclick(); await flush(); assert.equal(d.c.inspect().axes, null);
 assert.ok(d.posts('/api/resume').length);
 assert.equal(d.posts('/api/resume')[0][1].headers['X-DTR-Control-Generation'], '100');
});

test('keyboard deadman works immediately after clicking Enable controls', async () => {
 const d = await dashboard(); d.enable(); const target = d.get('enable');
 d.key('keydown', ' ', {target}); await flush(); d.key('keydown', 'r', {target}); await flush();
 assert.equal(d.c.inspect().axes.up, .2);
 d.key('keyup', ' ', {target}); await flush(); assert.equal(d.payloads().at(-1).hold, false);
 const typing = d.key('keydown', ' ', {target: {tagName: 'INPUT', type: 'text'}}); await flush();
 assert.equal(d.c.inspect().axes, null); assert.equal(typing.prevented, false);
 d.key('keydown', 'w', {target: {tagName: 'SELECT'}}); assert.equal(d.c.inspect().axes, null);
});

test('full flow: PAUSED -> RESUME -> MANUAL -> AUTO -> Space takeover -> MANUAL -> AUTO -> Pause -> E-stop', async () => {
 const d = await dashboard({state: {pause_requested: true, input_inhibited: true}});
 await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'paused'); assert.equal(d.get('mode-badge').textContent, 'Paused (Bench)');
 assert.equal(d.get('mode-auto').disabled, true); assert.equal(d.get('resume').disabled, false);
 // Resume -> Manual.
 d.get('resume').onclick(); await flush(); await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'manual'); assert.equal(d.get('mode-auto').disabled, false);
 assert.equal(d.get('mode-auto').textContent, 'Autonomous (Bench)'); assert.equal(d.get('mode-manual').textContent, 'Manual');
 // Manual -> Auto (needs generation header).
 d.get('mode-auto').onclick(); await flush();
 const autoReq = d.posts('/api/mode').at(-1);
 assert.deepEqual(d.body(autoReq), {mode: 'auto'}); assert.equal(autoReq[1].headers['X-DTR-Control-Generation'], '100');
 assert.equal(d.get('mode-manual').textContent, 'Take Over · Manual (Space)'); assert.ok(d.get('mode-manual').classList.contains('urgent'));
 await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'auto'); assert.equal(d.c.inspect().localRequested, null);
 assert.equal(d.get('mode-manual').disabled, false); assert.equal(d.get('mode-auto').disabled, true);
 assert.equal(d.get('pad-center').textContent, 'Press Space or Take Over to fly manually');
 // Motion keys are ignored in Auto.
 const before = d.payloads().length; d.key('keydown', 'w'); await flush(); assert.equal(d.payloads().length, before);
 // Space takeover with a focused button never clicks it and sends safety-class manual mode.
 const focused = d.get('mode-auto');
 const down = d.key('keydown', ' ', {target: focused}); await flush();
 const up = d.key('keyup', ' ', {target: focused}); await flush();
 assert.equal(down.prevented, true); assert.equal(up.prevented, true);
 const takeReq = d.posts('/api/mode').at(-1);
 assert.deepEqual(d.body(takeReq), {mode: 'manual'}); assert.equal('X-DTR-Control-Generation' in takeReq[1].headers, false);
 assert.equal(d.payloads().length, before); assert.equal(d.c.inspect().deadmanSource, null);
 await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'manual'); assert.equal(d.c.inspect().enabled, true);
 assert.equal(d.get('mode-manual').textContent, 'Manual'); assert.equal(d.get('deadman').disabled, false);
 // Ready to fly immediately with a fresh deadman press.
 d.key('keydown', ' '); d.key('keydown', 'q'); await flush();
 assert.equal(d.c.inspect().axes.yaw, -.2);
 assert.equal(d.get('mode-auto').disabled, true); // held input blocks Auto
 d.key('keyup', 'q'); d.key('keyup', ' '); await flush();
 // Manual -> Auto again.
 d.get('mode-auto').onclick(); await flush(); await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'auto');
 // Pause and E-stop stay active in Auto.
 assert.equal(d.get('pause').disabled, false); assert.equal(d.get('estop').disabled, false);
 d.key('keydown', 'Escape'); await flush(); await d.poll();
 assert.ok(d.posts('/api/pause').length >= 1); assert.equal(d.get('mode-badge').dataset.mode, 'paused');
 assert.equal(d.get('mode-auto').disabled, true);
 d.get('estop').onclick(); await flush(); await d.poll();
 assert.equal(d.get('mode-badge').dataset.mode, 'estop'); assert.equal(d.get('reset-estop').disabled, false);
 assert.equal(d.get('mode-auto').disabled, true); assert.equal(d.get('resume').disabled, true);
});

test('Take Over click bypasses a pending held manual request and refreshes state immediately', async () => {
 const d = await dashboard({state: {mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true, vision: null}}}); await d.poll();
 assert.ok(d.get('mode-manual').classList.contains('urgent'));
 d.get('mode-manual').onclick();
 assert.equal(d.c.inspect().localRequested, 'manual');
 await flush(); await flush();
 assert.deepEqual(d.body(d.posts('/api/mode').at(-1)), {mode: 'manual'});
 assert.equal(d.c.inspect().axes, null);
 assert.equal(d.c.inspect().localRequested, null);
 assert.equal(d.get('mode-badge').dataset.mode, 'manual');
 assert.equal(d.c.inspect().enabled, true);
});

test('Escape key repeat does not flood or preempt Pause', async () => {
 const d = await dashboard(); await d.poll();
 d.key('keydown', 'Escape');
 d.key('keydown', 'Escape', {repeat: true});
 d.key('keydown', 'Escape', {repeat: true});
 await flush();
 assert.equal(d.posts('/api/pause').length, 1);
});

test('Auto request rejected while paused reports the error and clears the local request', async () => {
 const d = await dashboard(); await d.poll();
 d.state.pause_requested = true; // backend paused before the console notices
 d.get('mode-auto').onclick(); await flush(); await flush();
 assert.match(d.get('receipt').textContent, /auto unavailable while paused/);
 assert.equal(d.c.inspect().localRequested, null);
});

test('Disarm is safety-class and always available', async () => {
 const d = await dashboard({esp: {}}); d.enable(); d.key('keydown', ' '); await flush();
 assert.equal(d.get('disarm').disabled, false);
 d.get('disarm').onclick(); await flush();
 const req = d.posts('/api/disarm').at(-1);
 assert.deepEqual(d.body(req), {}); assert.equal('X-DTR-Control-Generation' in req[1].headers, false);
 assert.equal(d.c.inspect().axes, null);
 await d.poll(); assert.equal(d.get('bench-pill').textContent, 'ESP32 · Disarmed');
 assert.equal(d.get('mode-auto').disabled, true);
});

test('Auto gating: stale link, ESP32 disarmed vs armed', async () => {
 let d = await dashboard({esp: {armed: false}}); await d.poll();
 assert.equal(d.get('mode-auto').disabled, true); assert.equal(d.get('mode-auto').textContent, 'Autonomous');
 assert.match(d.get('mode-hint').textContent, /Arm the ESP32 first/);
 d.state.esp_status.armed = true; await d.poll(); assert.equal(d.get('mode-auto').disabled, false);
 d.state.age_ms = 5000; await d.poll(); assert.equal(d.get('mode-auto').disabled, true);
 assert.equal(d.get('mode-manual').disabled, false);
 d = await dashboard({state: {estop_requested: true, pause_requested: true}}); await d.poll();
 assert.equal(d.get('mode-auto').disabled, true);
});

test('ESP32 connected vs bench-only badges and telemetry', async () => {
 const rows = id => Object.fromEntries(id.children.map(r => [r.children[0].textContent, r.children[1].textContent]));
 let d = await dashboard(); await d.poll();
 assert.equal(d.get('esp-badge').textContent, 'ESP32: Not connected (bench only)'); assert.equal(d.get('esp-badge').dataset.state, 'none');
 assert.equal(d.get('bench-pill').textContent, 'Bench only · No motor ACK'); assert.equal(d.get('bench-pill').dataset.state, 'bench');
 let flight = rows(d.get('telemetry-flight')), vision = rows(d.get('telemetry-vision'));
 assert.equal(flight['ESP32 connected'], 'No'); assert.equal(flight['ESP32 armed'], 'Unavailable');
 assert.equal(vision['Vision intent'], 'TRACK'); assert.equal(vision['Fan requested'], 'No'); assert.equal(vision.Target, 'green_balloon');
 assert.equal(vision.Yaw, '-4.3 °'); assert.equal(vision.Travel, '2.75 m'); assert.equal(vision['Phase / Goal color'], 'balloon / yellow');
 d = await dashboard({esp: {mode: 'auto', owner: 'vision', physical_enable: false, needs_switch_cycle: true}}); d.setMode('auto'); await d.poll();
 assert.equal(d.get('esp-badge').textContent, 'ESP32: Connected · Autonomous · Armed'); assert.equal(d.get('esp-badge').dataset.state, 'connected');
 assert.equal(d.get('bench-pill').textContent, 'ESP32 · ARMED'); assert.equal(d.get('bench-pill').dataset.state, 'armed');
 assert.equal(d.get('mode-badge').textContent, 'Autonomous');
 flight = rows(d.get('telemetry-flight'));
 assert.equal(flight['ESP32 actual mode'], 'auto'); assert.equal(flight['ESP32 owner'], 'Vision (autonomous)');
 assert.equal(flight['Physical D9 switch'], 'Open / Disabled'); assert.equal(flight['Switch cycle needed'], 'Yes · cycle D9 switch');
 assert.equal(flight['Last ESP32 ACK'], 'E1 #9 REJECTED (DEADMAN)'); assert.equal(flight.Battery, '7.4 V');
 assert.equal(flight['Bus errors'], '2'); assert.equal(flight['Auto active'], 'Yes');
 d.state.esp_connected = false; d.state.esp_status.connected = false; await d.poll();
 assert.equal(d.get('esp-badge').textContent, 'ESP32: Stale'); assert.equal(d.get('mode-auto').disabled, true);
});

test('motion keys are tracked by physical e.code: w pressed, Option+W (∑) released', async () => {
 const d = await dashboard(); d.enable(); d.key('keydown', ' '); await flush();
 d.key('keydown', 'w'); await flush();
 assert.equal(d.c.inspect().axes.forward, .2); assert.deepEqual([...d.c.inspect().held], ['w']);
 d.key('keyup', '∑', {code: 'KeyW', altKey: true}); await flush();
 assert.equal(d.c.inspect().axes.forward, 0); assert.deepEqual([...d.c.inspect().held], []);
 assert.equal(d.motion('w').classList.contains('active'), false);
 // Shift+D released as 'D' also releases.
 d.key('keydown', 'd'); await flush(); assert.equal(d.c.inspect().axes.right, .2);
 d.key('keyup', 'D', {code: 'KeyD', shiftKey: true}); await flush();
 assert.equal(d.c.inspect().axes.right, 0);
 // A non-motion physical key with a motion-looking e.key does nothing.
 d.key('keydown', 'w', {code: 'Comma'}); await flush(); assert.deepEqual([...d.c.inspect().held], []);
 // Minimal synthetic events without e.code still work via e.key.
 d.key('keydown', 'r', {code: undefined}); await flush(); assert.equal(d.c.inspect().axes.up, .2);
 d.key('keyup', 'r', {code: undefined}); await flush(); assert.equal(d.c.inspect().axes.up, 0);
 d.key('keyup', ' '); await flush(); assert.equal(d.payloads().at(-1).hold, false);
});

test('controller-only E-stop enables Reset and blocks Resume', async () => {
 const d = await dashboard({esp: {mode: 'estop', estop_latched: true, armed: false}, state: {pause_requested: true, input_inhibited: true}});
 await d.poll();
 assert.equal(d.state.estop_requested, false);
 assert.equal(d.get('mode-badge').dataset.mode, 'estop');
 assert.equal(d.get('reset-estop').disabled, false); assert.equal(d.get('resume').disabled, true);
 d.get('resume').onclick(); await flush(); assert.equal(d.posts('/api/resume').length, 0);
 d.get('reset-estop').onclick(); await flush(); assert.equal(d.posts('/api/estop/reset').length, 1);
 // Once the ESP32 clears its latch, Resume becomes available and Reset goes away.
 d.state.esp_status.estop_latched = false; d.state.esp_status.mode = 'pause'; await d.poll();
 assert.equal(d.get('reset-estop').disabled, true); assert.equal(d.get('resume').disabled, false);
 // A stale link never enables Reset.
 d.state.esp_status.estop_latched = true; d.state.age_ms = 5000; await d.poll();
 assert.equal(d.get('reset-estop').disabled, true); assert.equal(d.get('resume').disabled, true);
});

test('Autonomous stays disabled until the queued deadman release has gone out', async () => {
 const d = await dashboard({slowManual: true}); await d.poll(); d.enable();
 assert.equal(d.get('mode-auto').disabled, false);
 d.key('keydown', ' '); await flush();
 d.key('keyup', ' '); await flush(); // release queued behind the in-flight hold
 assert.equal(d.c.inspect().deadmanSource, null);
 assert.equal(d.get('mode-auto').disabled, true);
 d.get('mode-auto').onclick(); await flush();
 assert.equal(d.posts('/api/mode').length, 0); // the click never discards the release
 await d.poll(); assert.equal(d.get('mode-auto').disabled, true);
 await d.openManual();
 assert.deepEqual(d.payloads().map(p => p.hold), [true, false]);
 assert.equal(d.get('mode-auto').disabled, false);
 d.get('mode-auto').onclick(); await flush();
 assert.deepEqual(d.body(d.posts('/api/mode').at(-1)), {mode: 'auto'});
});

test('HTTP 200 REJECTED or BUSY mode receipt clears the pending Autonomous request at once', async () => {
 for (const status of ['REJECTED', 'BUSY']) {
  const d = await dashboard({modeReceipt: status}); await d.poll();
  d.get('mode-auto').onclick();
  assert.equal(d.c.inspect().localRequested, 'auto');
  await flush(); await flush();
  assert.equal(d.c.inspect().localRequested, null, status);
  assert.equal(d.get('mode-manual').textContent, 'Manual', status);
  assert.doesNotMatch(d.get('mode-hint').textContent, /waiting/i, status);
  assert.equal(d.get('mode-auto').disabled, false, status);
  assert.match(d.get('receipt').textContent, new RegExp(status));
 }
});

test('Autonomous badge waits for the ESP32 to confirm', async () => {
 const d = await dashboard({esp: {}, state: {mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true, vision: null}}});
 await d.poll();
 assert.equal(d.state.esp_status.mode, 'manual');
 assert.equal(d.get('mode-hint').textContent, 'Waiting for ESP32 Autonomous confirmation…');
 assert.equal(d.get('mode-badge').textContent, 'Manual'); assert.equal(d.get('mode-badge').dataset.mode, 'manual');
 assert.equal(d.get('mode-manual').disabled, false); assert.ok(d.get('mode-manual').classList.contains('urgent'));
 assert.equal(d.get('mode-auto').attributes['aria-pressed'], 'false');
 // Take Over still works while waiting.
 d.get('mode-manual').onclick(); await flush();
 assert.deepEqual(d.body(d.posts('/api/mode').at(-1)), {mode: 'manual'});
 // Confirmed only once the ESP32 itself reports auto.
 const e = await dashboard({esp: {mode: 'auto', owner: 'vision'}, state: {mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true, vision: null}}});
 await e.poll();
 assert.equal(e.get('mode-hint').textContent, 'Autonomous in control. Press Space or Take Over to fly manually.');
 assert.equal(e.get('mode-badge').textContent, 'Autonomous'); assert.equal(e.get('mode-auto').attributes['aria-pressed'], 'true');
});

test('Z/X capture fan suction and blow require deadman, clear on release, and mission buttons post events', async () => {
 const d = await dashboard({esp: {fan_active: true}}); await d.poll(); d.enable();
 // Telemetry shows Capture fan active row.
 const rows = d.get('telemetry-flight').children.map(r => r.children.map(c => c.textContent));
 assert.ok(rows.some(([k, v]) => k === 'Capture fan active' && v === 'Active'));
 // Without deadman, Z does nothing.
 d.key('keydown', 'z'); await flush();
 assert.equal(d.payloads().length, 0);
 // Hold deadman -> neutral arm_hold, then Z -> suction, then X -> blow, then release deadman -> hold:false.
 d.key('keydown', ' '); await flush();
 d.key('keydown', 'z'); await flush();
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: 0, yaw: 0, fan: 'suction', hold: true});
 assert.ok(d.get('fan-suction').classList.contains('active'));
 assert.match(d.get('pad-center').textContent, /Fan SUCTION/);
 d.key('keydown', 'x'); await flush();
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: 0, yaw: 0, fan: 'blow', hold: true});
 assert.ok(d.get('fan-blow').classList.contains('active'));
 assert.equal(d.get('fan-suction').classList.contains('active'), false);
 d.key('keyup', 'z'); await flush(); // releasing stale Z does not cancel X blow
 assert.equal(d.get('fan-blow').classList.contains('active'), true);
 d.key('keyup', ' '); await flush();
 assert.equal(d.payloads().at(-1).hold, false);
 assert.equal(d.get('fan-blow').classList.contains('active'), false);
 // Mission buttons forward captured / scored events.
 d.get('mission-captured').onclick(); await flush();
 d.get('mission-scored').onclick(); await flush();
 assert.deepEqual(d.posts('/api/captures/mission-event').map(d.body), [{event: 'captured'}, {event: 'scored'}]);
});

test('scoring goal buttons switch yellow/orange while preserving active phase', async () => {
 const d = await dashboard({
  captures: {configured: true, status: 'idle', lab: {ready: true, phase: 'goal', goal_color: 'yellow'}},
  state: {telemetry: {mode: 'manual', auto_active: false, vision: {source: 'camera', ready: true, age_ms: 20, phase: 'goal', goal: 'yellow', intent: 'track', fan: false, fps: 18}}},
 });
 assert.equal(d.get('goal-yellow').getAttribute('aria-pressed'), 'true');
 assert.equal(d.get('goal-orange').getAttribute('aria-pressed'), 'false');
 d.get('goal-orange').onclick(); await flush();
 assert.deepEqual(d.posts('/api/captures/config').map(d.body), [{phase: 'goal', goal_color: 'orange'}]);
 // Pending state keeps Orange pressed even before Pi telemetry frame catches up.
 assert.equal(d.get('goal-orange').getAttribute('aria-pressed'), 'true');
 assert.equal(d.get('goal-yellow').getAttribute('aria-pressed'), 'false');
 assert.match(d.get('goal-status').textContent, /Orange Goal/);
 // Once Pi telemetry confirms Orange, status shows Active: Orange Goal.
 d.state.telemetry.vision.goal = 'orange';
 await d.poll();
 assert.equal(d.get('goal-orange').getAttribute('aria-pressed'), 'true');
 assert.match(d.get('goal-status').textContent, /Active: Orange Goal \(phase: goal\)/);
});

test('3D spatial map and mission timeline track target XYZ, balloon capture, and goal score', async () => {
 // Verify 3D coordinate extraction (exact body_m + yaw/travel/elev fallback).
 assert.deepEqual(spatial.targetPosition3D({body_m: [2.4, -0.5, 0.35]}), {fwd: 2.4, right: -0.5, up: 0.35, estimated: false, rayOnly: false});
 const est = spatial.targetPosition3D({yaw_deg: 30, travel_m: 2.0, elev_m: 0.0});
 assert.ok(est && est.estimated && !est.rayOnly && Math.abs(est.fwd - Math.sqrt(3)) < 0.01 && Math.abs(est.right - 1.0) < 0.01);

 // Live dashboard progression: TRACK balloon -> FAN_ON (capture) -> BALLOON CAUGHT (phase=goal) -> ENTER -> SCORED (phase=balloon).
 const d = await dashboard({
  state: {
   telemetry: {
    mode: 'auto', auto_active: true,
    vision: {
     source: 'camera', ready: true, age_ms: 25, phase: 'balloon', goal: 'yellow', intent: 'TRACK', fan: false, fps: 20,
     target: {label: 'green_balloon', score: 0.91, box: [120, 80, 180, 140], body_m: [2.1, -0.3, 0.4], yaw_deg: -8, elev_m: 0.4, travel_m: 2.15},
    },
   },
  },
 });
 assert.equal(d.get('mission-banner').dataset.stage, 'track');
 assert.match(d.get('coord-target').textContent, /Green balloon \(91%\)/);
 assert.match(d.get('coord-xyz').textContent, /Fwd 2\.10 m · Right -0\.30 m · Up \+0\.40 m/);
 assert.equal(d.get('caught-count').textContent, 'Caught: 0');

 // Capture engaged (FAN_ON).
 d.state.telemetry.vision.intent = 'FAN_ON';
 d.state.telemetry.vision.fan = true;
 await d.poll();
 assert.equal(d.get('mission-banner').dataset.stage, 'capture');
 assert.match(d.get('mission-headline').textContent, /CAPTURING BALLOON/);

 // Balloon caught! (phase transitions balloon -> goal).
 d.state.telemetry.vision.phase = 'goal';
 d.state.telemetry.vision.intent = 'SEARCH';
 d.state.telemetry.vision.target = null;
 await d.poll();
 assert.equal(d.get('mission-banner').dataset.stage, 'caught');
 assert.match(d.get('mission-headline').textContent, /BALLOON CAUGHT/);
 assert.equal(d.get('caught-count').textContent, 'Caught: 1');
 assert.ok(d.get('mission-events').children.some(li => li.children.some(ch => /BALLOON CAUGHT/.test(ch.textContent))));

 // Goal entry -> scored reset (phase transitions goal -> balloon).
 d.state.telemetry.vision.intent = 'ENTER';
 await d.poll();
 assert.equal(d.get('mission-banner').dataset.stage, 'enter');
 d.state.telemetry.vision.phase = 'balloon';
 d.state.telemetry.vision.intent = 'SEARCH';
 d.state.telemetry.vision.fan = false;
 await d.poll();
 assert.equal(d.get('scored-count').textContent, 'Scored: 1');
 assert.ok(d.get('mission-events').children.some(li => li.children.some(ch => /GOAL SCORED/.test(ch.textContent))));
});
