import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';
import vm from 'node:vm';

// data: modules cannot import relative paths, so inline sibling imports as data: URLs too.
async function dataUrl(name) {
 let src = await readFile(new URL(name, import.meta.url), 'utf8');
 for (const [whole, dep] of [...src.matchAll(/from '(\.\/[a-z]+\.js)'/g)]) src = src.replace(whole, `from '${await dataUrl(dep)}'`);
 return 'data:text/javascript;base64,' + Buffer.from(src).toString('base64');
}
const load = async name => import(await dataUrl(name));
const {ManualStream} = await load('./manual.js');
const mode = await load('./mode.js');
const spatial = await load('./spatial.js');
const status = await load('./status.js');
const bench = await load('./bench.js');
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
  return {tagName, listeners: {}, children: [], attributes: {}, dataset: {}, checked: false, disabled: false, hidden: false, textContent: '', value: '', tabIndex: 0, focused: 0,
   classList: {add: c => classes.add(c), remove: c => classes.delete(c), toggle: (c, on) => (on ?? !classes.has(c)) ? classes.add(c) : classes.delete(c), contains: c => classes.has(c)},
   style: {props: {}, setProperty(n, v) { this.props[n] = v; }},
   addEventListener(n, f) { this.listeners[n] = f; }, setAttribute(n, v) { this.attributes[n] = String(v); }, getAttribute(n) { return this.attributes[n] ?? null; },
   removeAttribute(n) { delete this.attributes[n]; }, toggleAttribute(n, on) { if (on) this.attributes[n] = ''; else delete this.attributes[n]; },
   append(...v) { this.children.push(...v); }, replaceChildren(...v) { this.children = v; }, contains() { return false; },
   focus() { this.focused++; }, click() { this.onclick?.(); }, scrollIntoView() {}, setPointerCapture() {}, elements: {namedItem: id => get('form-' + id)}};
 }
 const INPUTS = new Set(['enable', 'bench-confirm']);
 function get(id) { if (!nodes.has(id)) { const n = element(INPUTS.has(id) ? 'INPUT' : 'BUTTON'); n.id = id; nodes.set(id, n); } return nodes.get(id); }
 get('enable').type = 'checkbox'; get('bench-confirm').type = 'checkbox';
 const motions = MOTION_KEYS.map(key => { const n = element('BUTTON'); n.dataset = {key}; return n; });
 // Motor test buttons (data-ch / data-dir) and "spun the right way" boxes, as in index.html.
 const spins = [[3, 1], [3, -1], [0, 1], [0, -1], [2, 1], [2, -1], [1, 1], [1, -1]].map(([ch, dir]) => { const n = get(`spin-${ch}-${dir}`); n.dataset = {ch: String(ch), dir: String(dir)}; n.classList.add('spin'); return n; });
 const spuns = [3, 0, 2, 1].map(ch => { const n = get(`spun-${ch}`); n.tagName = 'INPUT'; n.dataset = {ch: String(ch)}; return n; });
 const TABS = ['check', 'test', 'fly', 'captures'];
 const tabs = TABS.map((name, i) => { const t = get('tab-' + name); t.setAttribute('aria-selected', String(i === 0)); if (i) get('panel-' + name).setAttribute('hidden', 'until-found'); return t; });
 const lights = ['pi', 'camera', 'esp', 'firmware', 'imu', 'd9', 'motors'].map(k => { const n = get('light-' + k); n.dataset = {card: k === 'motors' ? 'flight' : k}; return n; });
 const SELECTORS = {'.motion': motions, '.spin': spins, '.spun': spuns, '[role=tab]': tabs, '.light': lights};
 const state = {input_generation: '100', connected: true, age_ms: 0, input_inhibited: false, pause_requested: false, estop_requested: false,
  mode_requested: 'manual', mode_status: 'confirmed', esp_connected: false, esp_status: null,
  telemetry: {mode: 'manual', auto_active: false, esp_connected: false, esp_status: null, vision: {source: 'camera', ready: true, age_ms: 40, phase: 'balloon', goal: 'yellow', intent: 'track', fan: false, fps: 19.6, target: {label: 'green_balloon', yaw_deg: -4.25, elev_m: 0.5, travel_m: 2.75}}}, ...opts.state};
 if (opts.esp) {
  state.esp_connected = true;
  state.esp_status = {connected: true, age_ms: 15, mode: 'manual', owner: 'remote_manual', armed: true, failsafe: false, estop_latched: false, manual_fresh: true, vision_fresh: false,
   fan_active: false, physical_enable: true, needs_switch_cycle: false, e1_age_ms: 15, e2_age_ms: null, last_e1_seq: 9, last_e2_seq: 0, ack_magic: 'E1', ack_seq: 9,
   ack_result: 'REJECTED', reject_reason: 'DEADMAN', battery_v: 7.4, bus_errors: 2, last_error: '', ...opts.esp};
  // opts.diag: E5 health report (pi-link DiagJSON) riding on esp_status.diag.
  if (opts.diag) state.esp_status.diag = {ok: true, age: 120, rev: 1, build: 'flight', air: '4fan', esc: '3d', rdy: true, hwf: false, imu: 'ok', imu_ok: true,
   gpr: [0, 0.5, -1.2], m: [0, 0, 0, 0], arm_ms: 0, arming: false, release: false, stop: 0, up: 42, err: 0, ...opts.diag};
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
 const c = vm.createContext({ManualStream, ...mode, ...spatial, ...status, ...bench, Date, AbortController, AbortSignal,
  document: {getElementById: get, querySelectorAll: sel => SELECTORS[sel] ?? [], createElement: () => element(), addEventListener(n, f) { documentEvents[n] = f; }, hidden: false},
  window: {addEventListener(n, f) { windowEvents[n] = f; }}, setTimeout() { return 1; }, clearTimeout() {}, setInterval() { return 1; },
  fetch: async (path, options) => {
   requests.push([path, options]);
   if (path === '/api/manual' && opts.slowManual) await new Promise(r => manualGates.push(r));
   if (path === '/api/mode' && opts.modeReceipt) return {ok: true, json: async () => ({receipt: {status: opts.modeReceipt}})};
   if (path === '/api/state') return {ok: true, json: async () => structuredClone(state)};
   if (path === '/api/captures') return {ok: true, json: async () => opts.captures ?? {configured: false}};
  if (path.startsWith('/api/camera.jpg') && opts.camReady) return {ok: true, status: 200, json: async () => ({})};
  if (path.startsWith('/api/camera.jpg')) return {ok: false, status: 503, json: async () => ({error: 'camera_unavailable', detail: opts.camDetail ?? 'pi-link camera not running'})};
   const result = backend[path]?.(JSON.parse(options.body));
   if (result?.ok === false) return {ok: false, status: 409, text: async () => result.text};
   return {ok: true, json: async () => ({receipt: {status: path === '/api/manual' ? 'QUEUED_BENCH' : 'SAFETY'}})};
  }});
 vm.runInContext(source + '\nglobalThis.inspect=()=>({enabled,axes:stream.axes,inputGeneration,deadmanSource,held:[...held.keys()],localRequested,step,view:view(),bench,linkTest,imuCheck,currentTab,camLive});globalThis.poll=pollState;globalThis.uiTick=uiTick;', c);
 await flush();
 const poll = async () => { await c.poll(); await flush(); };
 // Keyboard control lives on the Fly tab.
 function enable() { get('tab-fly').listeners.click(); get('enable').checked = true; get('enable').listeners.change(); }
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
 const spin = (ch, dir) => get(`spin-${ch}-${dir}`);
 return {c, get, motions, motion, spin, spuns, tabs, state, requests, enable, key, pointer, payloads, posts, body, poll, windowEvents, documentEvents, setMode, openManual, manualGates};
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
 assert.equal(d.get('flight-title').dataset.mode, 'paused'); assert.equal(d.get('flight-title').textContent, 'PAUSED');
 assert.equal(d.get('mode-auto').disabled, true); assert.equal(d.get('resume').disabled, false);
 // Resume -> Manual.
 d.get('resume').onclick(); await flush(); await d.poll();
 assert.equal(d.get('flight-title').dataset.mode, 'manual'); assert.equal(d.get('mode-auto').disabled, false);
 assert.equal(d.get('mode-auto').textContent, 'Autonomous (Bench)'); assert.equal(d.get('mode-manual').textContent, 'Manual');
 // Manual -> Auto (needs generation header).
 d.get('mode-auto').onclick(); await flush();
 const autoReq = d.posts('/api/mode').at(-1);
 assert.deepEqual(d.body(autoReq), {mode: 'auto'}); assert.equal(autoReq[1].headers['X-DTR-Control-Generation'], '100');
 assert.equal(d.get('mode-manual').textContent, 'Take Over · Manual (Space)'); assert.ok(d.get('mode-manual').classList.contains('urgent'));
 await d.poll();
 assert.equal(d.get('flight-title').dataset.mode, 'auto'); assert.equal(d.c.inspect().localRequested, null);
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
 assert.equal(d.get('flight-title').dataset.mode, 'manual'); assert.equal(d.c.inspect().enabled, true);
 assert.equal(d.get('mode-manual').textContent, 'Manual'); assert.equal(d.get('deadman').disabled, false);
 // Ready to fly immediately with a fresh deadman press.
 d.key('keydown', ' '); d.key('keydown', 'q'); await flush();
 assert.equal(d.c.inspect().axes.yaw, -.2);
 assert.equal(d.get('mode-auto').disabled, true); // held input blocks Auto
 d.key('keyup', 'q'); d.key('keyup', ' '); await flush();
 // Manual -> Auto again.
 d.get('mode-auto').onclick(); await flush(); await d.poll();
 assert.equal(d.get('flight-title').dataset.mode, 'auto');
 // Pause and E-stop stay active in Auto.
 assert.equal(d.get('pause').disabled, false); assert.equal(d.get('estop').disabled, false);
 d.key('keydown', 'Escape'); await flush(); await d.poll();
 assert.ok(d.posts('/api/pause').length >= 1); assert.equal(d.get('flight-title').dataset.mode, 'paused');
 assert.equal(d.get('mode-auto').disabled, true);
 d.get('estop').onclick(); await flush(); await d.poll();
 assert.equal(d.get('flight-title').dataset.mode, 'estop'); assert.equal(d.get('reset-estop').disabled, false);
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
 assert.equal(d.get('flight-title').dataset.mode, 'manual');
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
 await d.poll(); assert.equal(d.get('light-motors-word').textContent, 'Disarmed'); assert.equal(d.get('light-motors').dataset.level, 'off');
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

test('ESP32 connected vs bench-only status lights and telemetry', async () => {
 const rows = id => Object.fromEntries(id.children.map(r => [r.children[0].textContent, r.children[1].textContent]));
 let d = await dashboard(); await d.poll();
 assert.equal(d.get('light-esp-word').textContent, 'Not answering'); assert.equal(d.get('light-esp').dataset.level, 'bad');
 assert.equal(d.get('light-motors-word').textContent, 'No board'); assert.equal(d.get('flight-title').textContent, 'MANUAL (BENCH)');
 assert.equal(d.get('next-title').textContent, 'The flight board (ESP32) is not answering.');
 let flight = rows(d.get('telemetry-flight')), vision = rows(d.get('telemetry-vision'));
 assert.equal(flight['ESP32 connected'], 'No'); assert.equal(flight['ESP32 armed'], 'Unavailable');
 assert.equal(vision['Vision intent'], 'TRACK'); assert.equal(vision['Fan requested'], 'No'); assert.equal(vision.Target, 'green_balloon');
 assert.equal(vision.Yaw, '-4.3 °'); assert.equal(vision.Travel, '2.75 m'); assert.equal(vision['Phase / Goal color'], 'balloon / yellow');
 d = await dashboard({esp: {mode: 'auto', owner: 'vision', physical_enable: false, needs_switch_cycle: true}}); d.setMode('auto'); await d.poll();
 assert.equal(d.get('light-esp-word').textContent, 'Connected'); assert.equal(d.get('light-esp').dataset.level, 'ok');
 assert.equal(d.get('light-motors-word').textContent, 'ARMED'); assert.equal(d.get('light-motors').dataset.level, 'live');
 assert.equal(d.get('light-d9-word').textContent, 'Flip off/on'); assert.equal(d.get('flight-title').textContent, 'AUTONOMOUS');
 flight = rows(d.get('telemetry-flight'));
 assert.equal(flight['ESP32 actual mode'], 'auto'); assert.equal(flight['ESP32 owner'], 'Vision (autonomous)');
 assert.equal(flight['Physical D9 switch'], 'Open / Disabled'); assert.equal(flight['Switch cycle needed'], 'Yes · cycle D9 switch');
 assert.equal(flight['Last ESP32 ACK'], 'E1 #9 REJECTED (DEADMAN)'); assert.equal(flight.Battery, '7.4 V');
 assert.equal(flight['Bus errors'], '2'); assert.equal(flight['Auto active'], 'Yes');
 d.state.esp_connected = false; d.state.esp_status.connected = false; await d.poll();
 assert.equal(d.get('light-esp-word').textContent, 'Not answering'); assert.equal(d.get('mode-auto').disabled, true);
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
 assert.equal(d.get('flight-title').dataset.mode, 'estop');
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
 assert.equal(d.get('flight-title').textContent, 'ARMED · MANUAL'); assert.equal(d.get('flight-title').dataset.mode, 'manual');
 assert.equal(d.get('mode-manual').disabled, false); assert.ok(d.get('mode-manual').classList.contains('urgent'));
 assert.equal(d.get('mode-auto').attributes['aria-pressed'], 'false');
 // Take Over still works while waiting.
 d.get('mode-manual').onclick(); await flush();
 assert.deepEqual(d.body(d.posts('/api/mode').at(-1)), {mode: 'manual'});
 // Confirmed only once the ESP32 itself reports auto.
 const e = await dashboard({esp: {mode: 'auto', owner: 'vision'}, state: {mode_requested: 'auto', telemetry: {mode: 'auto', auto_active: true, vision: null}}});
 await e.poll();
 assert.equal(e.get('mode-hint').textContent, 'Autonomous in control. Press Space or Take Over to fly manually.');
 assert.equal(e.get('flight-title').textContent, 'AUTONOMOUS'); assert.equal(e.get('mode-auto').attributes['aria-pressed'], 'true');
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

// ---------- Test tab: motor test, link test, IMU check, camera ----------
const confirmBench = d => { d.get('bench-confirm').checked = true; d.get('bench-confirm').listeners.change(); };

test('motor test: safety box -> hold Arm -> one motor at a time -> auto stop after 3 s', async () => {
 const d = await dashboard({esp: {armed: false}, diag: {}}); await d.poll();
 assert.equal(d.get('mt-s1').dataset.state, 'current');
 assert.equal(d.get('bench-arm').disabled, true); assert.equal(d.spin(0, 1).disabled, true);
 confirmBench(d);
 assert.equal(d.get('mt-s1').dataset.state, 'done'); assert.equal(d.get('mt-s3').dataset.state, 'current');
 assert.equal(d.get('bench-arm').disabled, false); assert.equal(d.spin(0, 1).disabled, true);
 assert.match(d.get('bench-spin-why').textContent, /Arm first/);
 // Hold Arm: neutral arm hold, and the held button is never disabled under the pointer.
 d.pointer(d.get('bench-arm'), 'pointerdown', 7); await flush();
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: 0, yaw: 0, arm_hold: true, hold: true});
 assert.equal(d.get('bench-arm').disabled, false); assert.equal(d.get('light-motors-word').textContent.startsWith('Arming'), true);
 // The board reports armed: the console lets go of the arm hold by itself.
 d.state.esp_status.armed = true; await d.poll(); await flush();
 assert.equal(d.payloads().at(-1).hold, false); assert.equal(d.c.inspect().bench.arm, null);
 assert.equal(d.get('bench-ring-text').textContent, '✓'); assert.equal(d.get('mt-s3').dataset.state, 'done');
 const count = d.payloads().length;
 d.pointer(d.get('bench-arm'), 'pointerup', 7); await flush(); assert.equal(d.payloads().length, count);
 // Spin the lift fan up at the low test power.
 d.pointer(d.spin(0, 1), 'pointerdown', 8); await flush();
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: .15, yaw: 0, hold: true});
 assert.equal(d.get('motor-0').dataset.active, 'true'); assert.equal(d.get('fan-0').attributes['data-active'], 'true');
 assert.equal(d.spin(0, 1).disabled, false); assert.equal(d.spin(2, 1).disabled, true);
 // A second motor cannot start while one is held.
 d.pointer(d.spin(2, 1), 'pointerdown', 9); await flush(); assert.equal(d.payloads().at(-1).up, .15);
 assert.equal(d.get('mode-auto').disabled, true); // a motor test blocks Autonomous
 // The ESP32 reports what it drives.
 d.state.esp_status.diag.m = [150, 0, 0, 0]; await d.poll();
 assert.equal(d.get('bench-verdict').dataset.level, 'ok'); assert.match(d.get('bench-verdict').textContent, /driving the lift fan: 15% up, about 1575 µs/);
 assert.equal(d.get('motor-0-bar').dataset.sign, '1'); assert.equal(d.get('motor-0-bar').style.props['--v'], '0.15');
 assert.equal(d.get('motor-0-out').textContent, '15% up · 1575 µs');
 // Auto stop after 3 s even if the button is still held.
 vm.runInContext('bench.spin.since -= 3500; uiTick()', d.c); await flush();
 assert.equal(d.payloads().at(-1).hold, false); assert.equal(d.c.inspect().bench.spin, null);
 assert.match(d.get('bench-spin-why').textContent, /Stopped after 3 seconds/);
 const after = d.payloads().length;
 d.pointer(d.spin(0, 1), 'pointerup', 8); await flush(); assert.equal(d.payloads().length, after);
 // Capture fan uses the fan field, not an axis.
 d.pointer(d.spin(3, -1), 'pointerdown', 10); await flush();
 assert.deepEqual(d.payloads().at(-1), {forward: 0, right: 0, up: 0, yaw: 0, fan: 'blow', hold: true});
 d.pointer(d.spin(3, -1), 'pointerup', 10); await flush(); assert.equal(d.payloads().at(-1).hold, false);
 // Medium power applies to the next press.
 d.get('bench-power').listeners.change({target: {value: '0.3'}});
 d.pointer(d.spin(1, -1), 'pointerdown', 11); await flush(); assert.equal(d.payloads().at(-1).yaw, -.3);
 d.pointer(d.spin(1, -1), 'lostpointercapture', 11); await flush(); assert.equal(d.payloads().at(-1).hold, false);
});

test('motor test stops on blur, leaving the tab, unticking the box, Disarm and a new safety gate', async () => {
 const d = await dashboard({esp: {}, diag: {}}); await d.poll(); confirmBench(d);
 d.tabs[1].listeners.click(); assert.equal(d.c.inspect().currentTab, 'test');
 const start = () => { d.pointer(d.spin(2, -1), 'pointerdown', 1); return flush(); };
 const stopped = why => { assert.equal(d.payloads().at(-1).hold, false, why); assert.equal(d.c.inspect().bench.active, false, why); };
 // Safety actions skip the release: the Pi's stop request itself drops the hold.
 const safetyStopped = (why, path) => { assert.equal(d.c.inspect().axes, null, why); assert.equal(d.c.inspect().bench.active, false, why); assert.equal(d.posts(path).length, 1, why); };
 await start(); assert.equal(d.payloads().at(-1).forward, -.15);
 d.windowEvents.blur(); await flush(); stopped('blur');
 await start(); d.tabs[2].listeners.click(); await flush(); stopped('tab');
 d.tabs[1].listeners.click();
 await start(); d.get('bench-confirm').checked = false; d.get('bench-confirm').listeners.change(); await flush(); stopped('untick');
 confirmBench(d);
 await start(); d.get('bench-disarm').onclick(); await flush(); safetyStopped('disarm', '/api/disarm');
 d.state.esp_status.armed = true; await d.poll();
 await start(); d.state.esp_status.physical_enable = false; await d.poll(); await flush(); stopped('gate');
 assert.equal(d.get('bench-spin-why').textContent, 'Stopped: Turn the safety switch on.');
 assert.equal(d.spin(2, -1).disabled, true);
 // E-stop clears everything too.
 d.state.esp_status.physical_enable = true; await d.poll();
 await start(); d.get('estop').onclick(); await flush(); safetyStopped('estop', '/api/estop');
});

test('motor test and keyboard control never drive at the same time', async () => {
 const d = await dashboard({esp: {armed: false}, diag: {}}); await d.poll(); confirmBench(d);
 // Space on a focused motor-test button holds that button while keyboard control is off.
 const e = d.key('keydown', ' ', {target: d.get('bench-arm')}); await flush();
 assert.equal(e.prevented, true); assert.equal(d.c.inspect().bench.arm.source, 'key:space');
 assert.equal(d.payloads().at(-1).arm_hold, true); assert.equal(d.c.inspect().deadmanSource, null);
 assert.equal(d.get('enable').disabled, true); // keyboard control is locked during a motor test
 d.key('keyup', ' ', {target: d.get('bench-arm')}); await flush();
 assert.equal(d.payloads().at(-1).hold, false); assert.equal(d.c.inspect().bench.active, false);
 // A held keyboard deadman blocks the motor test.
 d.state.esp_status.armed = true; await d.poll(); d.enable(); d.key('keydown', ' '); await flush();
 const count = d.payloads().length;
 d.pointer(d.spin(0, 1), 'pointerdown', 4); await flush();
 assert.equal(d.c.inspect().bench.spin, null); assert.equal(d.payloads().length, count);
 assert.equal(d.spin(0, 1).disabled, true); assert.match(d.get('bench-spin-why').textContent, /Let go of the keyboard/);
 d.key('keyup', ' '); await flush();
});

test('DRY-RUN firmware is named as the reason motors cannot spin', async () => {
 const d = await dashboard({esp: {armed: false}, diag: {build: 'dry_run'}}); await d.poll(); confirmBench(d);
 assert.match(d.get('next-title').textContent, /DRY-RUN test firmware/);
 assert.equal(d.get('light-firmware-word').textContent, 'DRY-RUN'); assert.equal(d.get('light-firmware').dataset.level, 'bad');
 assert.equal(d.get('bench-arm').disabled, true); assert.match(d.get('bench-resume-why').textContent, /DRY-RUN/); assert.equal(d.get('bench-arm-why').textContent, ''); // said once, at step 2
 assert.equal(d.get('mt-s2').dataset.state, 'current');
 assert.equal(d.get('card-firmware').dataset.level, 'bad'); assert.equal(d.get('card-firmware-help').hidden, false);
 assert.match(d.get('card-firmware-fix').textContent, /without DTR_BENCH_DRY_RUN/);
 // Old firmware without health reports says so instead of guessing.
 const o = await dashboard({esp: {}, diag: {ok: false}}); await o.poll();
 assert.equal(o.get('light-firmware-word').textContent, 'Too old'); assert.equal(o.get('motor-0-out').textContent, 'Firmware too old');
});

test('status lights, next step and cards guide a newcomer', async () => {
 const d = await dashboard({esp: {armed: false, needs_switch_cycle: true}, diag: {}, state: {pause_requested: true, input_inhibited: true}}); await d.poll();
 assert.equal(d.get('next-title').textContent, 'Flip the safety switch off, then on again.'); assert.equal(d.get('next-action').hidden, true);
 assert.equal(d.get('light-d9').dataset.level, 'warn'); assert.equal(d.get('light-imu-word').textContent, 'Working');
 assert.equal(d.get('card-imu').dataset.level, 'ok'); assert.equal(d.get('card-imu-help').hidden, true); assert.equal(d.get('card-imu-lvl').textContent, 'OK');
 d.state.esp_status.needs_switch_cycle = false; await d.poll();
 assert.equal(d.get('next-title').textContent, 'Flight is paused.'); assert.equal(d.get('next-action').hidden, false);
 assert.equal(d.get('next-action').textContent, 'Resume'); assert.equal(d.get('rail-resume').dataset.state, 'current');
 d.get('next-action').onclick(); await flush(); assert.equal(d.posts('/api/resume').length, 1);
 await d.poll();
 assert.equal(d.get('next-title').textContent, 'Turn on keyboard control to fly.'); assert.equal(d.get('next-action').textContent, 'Open Fly controls');
 d.get('next-action').onclick(); assert.equal(d.c.inspect().currentTab, 'fly'); assert.equal(d.get('enable').focused, 1);
 d.enable(); await d.poll();
 assert.match(d.get('next-title').textContent, /Hold Space/); assert.equal(d.get('rail-arm').dataset.state, 'current');
 assert.equal(d.get('enable-state').textContent, 'On');
 // A light click jumps to its card on the Check tab.
 d.get('light-imu').listeners.click();
 assert.equal(d.c.inspect().currentTab, 'check'); assert.equal(d.get('card-imu').focused, 1); assert.ok(d.get('card-imu').classList.contains('flash'));
 // Lost laptop-link.
 const off = await dashboard(); off.c.fetch = async () => { throw Error('Failed to fetch'); }; await off.poll();
 assert.equal(off.get('next-title').textContent, 'This page lost the laptop link program.'); assert.equal(off.get('next-action').textContent, 'Reload page');
 assert.equal(off.get('card-station').dataset.level, 'bad');
});

test('tabs select on click, keep one tab stop and reveal panels found by search', async () => {
 const d = await dashboard(); await d.poll();
 const sel = () => d.tabs.map(t => t.attributes['aria-selected']);
 assert.deepEqual(sel(), ['true', 'false', 'false', 'false']); assert.deepEqual(d.tabs.map(t => t.tabIndex), [0, -1, -1, -1]);
 d.tabs[2].listeners.click();
 assert.deepEqual(sel(), ['false', 'false', 'true', 'false']); assert.deepEqual(d.tabs.map(t => t.tabIndex), [-1, -1, 0, -1]);
 assert.equal(d.get('panel-fly').attributes.hidden, undefined); assert.equal(d.get('panel-check').attributes.hidden, 'until-found');
 assert.equal('focusgroupstart' in d.tabs[2].attributes, true); assert.equal('focusgroupstart' in d.tabs[0].attributes, false);
 // Arrow keys move focus without selecting (selection follows activation).
 const ev = {key: 'ArrowRight', target: d.tabs[2], preventDefault() { this.prevented = true; }};
 d.get('tablist').listeners.keydown(ev);
 assert.equal(ev.prevented, true); assert.equal(d.tabs[3].focused, 1); assert.equal(d.tabs[3].tabIndex, 0); assert.deepEqual(sel(), ['false', 'false', 'true', 'false']);
 d.get('tablist').listeners.keydown({key: 'Home', target: d.tabs[3], preventDefault() {}}); assert.equal(d.tabs[0].focused, 1);
 d.get('tablist').listeners.focusout({relatedTarget: null}); assert.deepEqual(d.tabs.map(t => t.tabIndex), [-1, -1, 0, -1]);
 // Find-in-page reveals a hidden="until-found" panel and selects its tab.
 d.get('panel-captures').listeners.beforematch(); assert.deepEqual(sel(), ['false', 'false', 'false', 'true']);
});

test('link test samples the Pi and ESP32 for 5 seconds and lists each check', async () => {
 const d = await dashboard({esp: {}, diag: {}}); await d.poll();
 d.get('linktest-run').onclick();
 assert.equal(d.get('linktest-run').disabled, true); assert.equal(d.get('linktest-summary').textContent, 'Watching the link for 5 seconds…');
 for (let i = 0; i < 4; i++) { d.state.esp_status.last_e1_seq += 4; d.state.esp_status.diag.gpr = [i, 0, 0]; await d.poll(); }
 vm.runInContext('linkTest.started -= 6000; uiTick()', d.c);
 const rows = d.get('linktest-rows').children;
 assert.deepEqual(rows.map(r => r.children[0].textContent), ['Laptop → Pi replies', 'Pi → ESP32 replies', 'Pi → ESP32 commands acknowledged', 'I2C bus errors', 'ESP32 reply age', 'ESP32 health reports', 'IMU readings', 'Camera frames']);
 assert.equal(rows[1].dataset.level, 'ok'); assert.equal(rows[3].dataset.level, 'ok'); assert.equal(rows[6].dataset.level, 'ok'); assert.equal(rows[6].children[1].textContent, '100% fresh, changing');
 assert.equal(d.get('linktest-run').disabled, false); assert.equal(d.get('linktest-run').textContent, 'Run again');
 assert.notEqual(d.get('linktest-summary').dataset.level, 'off');
 // Without an ESP32 the answer check fails and the board rows say why they could not run.
 const b = await dashboard(); await b.poll(); b.get('linktest-run').onclick(); await b.poll(); await b.poll();
 vm.runInContext('linkTest.started -= 6000; uiTick()', b.c);
 const brows = b.get('linktest-rows').children;
 assert.equal(brows[1].dataset.level, 'bad'); assert.match(brows[1].children[1].textContent, /^0 of \d+ samples$/); assert.equal(brows[1].children[2].textContent, 'The flight board (ESP32) is not answering.');
 assert.equal(brows[2].dataset.level, 'off'); assert.match(brows[2].children[1].textContent, /^Not available: The flight board \(ESP32\) is not answering\./);
 assert.equal(b.get('linktest-summary').dataset.level, 'bad');
});

test('IMU turn check walks right then left and catches a reversed sensor', async () => {
 const d = await dashboard({esp: {}, diag: {}}); await d.poll();
 assert.equal(d.get('imu-start').disabled, false); assert.equal(d.get('imu-prompt').dataset.step, 'idle');
 d.get('imu-start').onclick(); assert.match(d.get('imu-prompt').textContent, /Turn the nose RIGHT/);
 d.state.esp_status.diag.gpr = [-30, 0, 0]; await d.poll();
 assert.match(d.get('imu-note').textContent, /reads as a LEFT turn/); assert.equal(d.get('imu-gz').textContent, '-30.0 °/s left');
 assert.equal(d.get('imu-needle').style.props['--a'], '-40.0');
 d.state.esp_status.diag.gpr = [30, 2, -3]; await d.poll(); assert.equal(d.get('imu-prompt').dataset.step, 'left');
 assert.equal(d.get('imu-pitch').textContent, '2.0 °'); assert.equal(d.get('imu-roll').textContent, '-3.0 °');
 d.state.esp_status.diag.gpr = [-25, 0, 0]; await d.poll(); assert.equal(d.get('imu-prompt').dataset.step, 'done');
 assert.match(d.get('imu-prompt').textContent, /^Pass/);
 // A missing sensor blocks the check and says why.
 d.state.esp_status.diag.imu_ok = false; d.state.esp_status.diag.imu = 'retry'; await d.poll();
 assert.equal(d.get('imu-start').disabled, true); assert.match(d.get('imu-note').textContent, /not working yet \(retry\)/);
 assert.equal(d.get('light-imu').dataset.level, 'warn');
});

test('camera test takes a picture, explains a failure and stops live view off the Test tab', async () => {
 const d = await dashboard(); await d.poll();
 d.get('cam-snap').onclick();
 assert.match(d.get('cam-img').src, /^\/api\/camera\.jpg\?t=\d+$/); assert.equal(d.get('cam-view').dataset.state, 'loading');
 await d.get('cam-img').listeners.error(); await flush();
 assert.equal(d.get('cam-view').dataset.state, 'error'); assert.match(d.get('cam-status').textContent, /No picture: pi-link camera not running/);
 d.get('cam-snap').onclick(); d.get('cam-img').listeners.load();
 assert.equal(d.get('cam-view').dataset.state, 'ok'); assert.equal(d.get('cam-empty').hidden, true); assert.match(d.get('cam-status').textContent, /^Picture taken at/);
 d.tabs[1].listeners.click(); d.get('cam-live').onclick();
 assert.equal(d.get('cam-live').attributes['aria-pressed'], 'true'); assert.equal(d.c.inspect().camLive, true);
 d.tabs[0].listeners.click(); assert.equal(d.c.inspect().camLive, false); assert.equal(d.get('cam-live').attributes['aria-pressed'], 'false');
});

test('a motor-test hold is released at once if pointer capture fails', async () => {
 const d = await dashboard({esp: {}, diag: {}}); await d.poll(); confirmBench(d);
 d.spin(0, 1).setPointerCapture = () => { throw Error('NotFoundError'); };
 d.pointer(d.spin(0, 1), 'pointerdown', 3); await flush();
 assert.equal(d.c.inspect().bench.active, false); assert.equal(d.payloads().at(-1).hold, false);
});

test('Space presses a focused stop button, even while flying', async () => {
 const d = await dashboard({esp: {}}); await d.poll(); d.enable();
 const down = d.key('keydown', ' ', {target: d.get('estop')}); await flush();
 d.key('keyup', ' ', {target: d.get('estop')}); await flush();
 assert.equal(down.prevented, true); assert.equal(d.posts('/api/estop').length, 1);
 assert.equal(d.payloads().filter(p => p.hold).length, 0); assert.equal(d.c.inspect().deadmanSource, null);
 // Pause and Disarm too.
 await d.poll(); d.key('keydown', ' ', {target: d.get('disarm')}); await flush(); assert.equal(d.posts('/api/disarm').length, 1);
 d.key('keydown', ' ', {target: d.get('pause')}); await flush(); assert.equal(d.posts('/api/pause').length, 1);
});

test('until keyboard control is on, Space works as usual on tabs and checkboxes', async () => {
 const d = await dashboard({esp: {}}); await d.poll();
 const onTab = d.key('keydown', ' ', {target: d.tabs[1]}); const upTab = d.key('keyup', ' ', {target: d.tabs[1]});
 assert.equal(onTab.prevented, false); assert.equal(upTab.prevented, false);
 const box = d.get('bench-confirm'); box.tagName = 'INPUT'; box.type = 'checkbox';
 assert.equal(d.key('keydown', ' ', {target: box}).prevented, false);
 assert.equal(d.payloads().length, 0);
 // Once on, Space is the deadman and never activates a focused button.
 d.enable(); assert.equal(d.key('keydown', ' ', {target: d.tabs[1]}).prevented, true);
 assert.equal(d.key('keyup', ' ', {target: d.tabs[1]}).prevented, true);
});

test('leaving the Fly tab lets go of held keys and turns keyboard control off', async () => {
 const d = await dashboard({esp: {}}); await d.poll(); d.enable();
 d.key('keydown', ' '); d.key('keydown', 'r'); await flush();
 assert.equal(d.c.inspect().axes.up, .2);
 d.tabs[1].listeners.click(); await flush();
 assert.equal(d.c.inspect().enabled, false); assert.equal(d.c.inspect().axes, null); assert.equal(d.payloads().at(-1).hold, false);
 // Keyboard control cannot be switched on away from the Fly tab.
 d.get('enable').checked = true; d.get('enable').listeners.change(); assert.equal(d.c.inspect().enabled, false);
 // Taking over from Auto opens the Fly tab so Space can fly.
 d.tabs[0].listeners.click(); d.setMode('auto'); await d.poll();
 d.key('keydown', ' '); await flush(); assert.equal(d.c.inspect().currentTab, 'fly');
});

test('page exit sends a release that outlives the page', async () => {
 const d = await dashboard({esp: {}, slowManual: true}); await d.poll(); d.enable();
 d.key('keydown', ' '); await flush(); // hold request still in flight
 d.windowEvents.pagehide(); await flush();
 const out = d.requests.filter(([p, o]) => p === '/api/manual' && o.keepalive);
 assert.equal(out.length, 1); assert.equal(d.body(out[0]).hold, false);
});

test('camera snapshot waits quietly while the Pi wakes its camera, then explains in plain words', async () => {
 const d = await dashboard({camDetail: 'Waiting for a camera frame'}); await d.poll(); d.tabs[1].listeners.click();
 d.get('cam-snap').onclick();
 await d.get('cam-img').listeners.error(); await flush();
 assert.equal(d.get('cam-status').textContent, 'Waking the camera…'); assert.equal(d.get('cam-view').dataset.state, 'loading');
 for (let i = 0; i < 5; i++) { await d.get('cam-img').listeners.error(); await flush(); }
 assert.equal(d.get('cam-status').textContent, 'Waking the camera…');
 await d.get('cam-img').listeners.error(); await flush();
 assert.equal(d.get('cam-view').dataset.state, 'error'); assert.match(d.get('cam-status').textContent, /No picture: the Pi camera has not sent a frame yet\./);
 // A failure check that returns after a newer picture loaded is ignored.
 const e = await dashboard({camDetail: 'upstream request failed'}); await e.poll();
 e.get('cam-snap').onclick(); const late = e.get('cam-img').listeners.error();
 e.get('cam-snap').onclick(); e.get('cam-img').listeners.load(); await late; await flush();
 assert.equal(e.get('cam-view').dataset.state, 'ok'); assert.match(e.get('cam-status').textContent, /^Picture taken at/);
 e.get('cam-snap').onclick(); await e.get('cam-img').listeners.error(); await flush();
 assert.match(e.get('cam-status').textContent, /No picture: the Pi camera service is not answering\./);
});

test('page exit still sends the release after the page was hidden first', async () => {
 const d = await dashboard({esp: {}, slowManual: true}); await d.poll(); d.enable();
 d.key('keydown', ' '); await flush(); // hold request still in flight
 d.c.document.hidden = true; d.documentEvents.visibilitychange(); await flush();
 d.windowEvents.pagehide(); await flush();
 const out = d.requests.filter(([p, o]) => p === '/api/manual' && o.keepalive);
 assert.equal(out.length, 1); assert.equal(d.body(out[0]).hold, false);
 // Nothing owed, nothing sent.
 const e = await dashboard(); await e.poll(); e.windowEvents.pagehide(); await flush();
 assert.equal(e.requests.filter(([, o]) => o?.keepalive).length, 0);
});

test('a spin needs a current health report from a 4-fan board, and stops if that changes', async () => {
 const d = await dashboard({esp: {}, diag: {}}); await d.poll(); confirmBench(d); d.tabs[1].listeners.click();
 const start = () => { d.pointer(d.spin(0, 1), 'pointerdown', 1); return flush(); };
 await start(); assert.equal(d.payloads().at(-1).up, .15);
 d.state.esp_status.diag.air = 'legacy'; await d.poll(); await flush();
 assert.equal(d.c.inspect().bench.active, false); assert.equal(d.payloads().at(-1).hold, false);
 assert.match(d.get('bench-spin-why').textContent, /^Stopped: The ESP32 runs the old 2-fan build/);
 d.state.esp_status.diag.air = '4fan'; await d.poll();
 await start(); d.state.esp_status.diag.age = 9000; await d.poll(); await flush();
 assert.equal(d.c.inspect().bench.active, false); assert.match(d.get('bench-spin-why').textContent, /^Stopped: No recent health report/);
 // Still blocked while the report is stale.
 const before = d.payloads().length; await start(); assert.equal(d.payloads().length, before);
 // No report at all: the spin cannot start.
 const e = await dashboard({esp: {}}); await e.poll(); confirmBench(e); e.tabs[1].listeners.click();
 e.pointer(e.spin(0, 1), 'pointerdown', 1); await flush();
 assert.equal(e.c.inspect().bench.active, false); assert.equal(e.payloads().length, 0);
});

test('a takeover confirmed after leaving Fly does not turn keyboard control back on', async () => {
 const d = await dashboard({esp: {}, modeReceipt: 'QUEUED'}); await d.poll();
 d.setMode('auto'); await d.poll();
 d.key('keydown', ' '); d.key('keyup', ' '); await flush(); // takeover opens Fly
 assert.equal(d.c.inspect().currentTab, 'fly');
 d.tabs[1].listeners.click(); d.setMode('manual'); await d.poll();
 assert.equal(d.c.inspect().enabled, false);
 d.tabs[2].listeners.click(); await d.poll(); assert.equal(d.c.inspect().enabled, false);
 d.key('keydown', ' '); await flush(); assert.equal(d.c.inspect().deadmanSource, null);
});

test('camera retry treats a ready frame on the follow-up check as waking, not failure', async () => {
 const d = await dashboard({camReady: true}); await d.poll(); d.tabs[1].listeners.click();
 d.get('cam-snap').onclick(); await d.get('cam-img').listeners.error(); await flush();
 assert.equal(d.get('cam-status').textContent, 'Waking the camera…'); assert.notEqual(d.get('cam-view').dataset.state, 'error');
});
