import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';

// data: modules cannot import relative paths, so inline sibling imports as data: URLs too.
async function dataUrl(name) {
 let src = await readFile(new URL(name, import.meta.url), 'utf8');
 for (const [whole, dep] of [...src.matchAll(/from '(\.\/[a-z]+\.js)'/g)]) src = src.replace(whole, `from '${await dataUrl(dep)}'`);
 return 'data:text/javascript;base64,' + Buffer.from(src).toString('base64');
}
const {deriveStatus, rejectText, controllerLink, diagOf, DIAG_STALE_MS} = await import(await dataUrl('./status.js'));

const DIAG = {ok: true, age: 100, rev: 1, build: 'flight', air: '4fan', esc: '3d', rdy: true, hwf: false, imu: 'ok', imu_ok: true, gpr: [1.5, 0, 0], m: [0, 0, 0, 0], arm_ms: 0, arming: false, release: false, stop: 0, up: 10, err: 0};
// A healthy, resumed, disarmed drone with the ESP32 attached.
function state({esp = {}, diag = {}, noEsp = false, ...over} = {}) {
 const s = {input_generation: '1', connected: true, age_ms: 20, input_inhibited: false, pause_requested: false, estop_requested: false, mode_requested: 'manual', mode_status: 'confirmed',
  esp_connected: !noEsp, esp_status: null, telemetry: {mode: 'manual', auto_active: false, controller_status: noEsp ? 'disconnected' : 'esp mode=manual', vision: {ready: true, age_ms: 40, fps: 19.6}}};
 if (!noEsp) s.esp_status = {connected: true, age_ms: 15, mode: 'manual', owner: 'remote_manual', armed: false, failsafe: false, estop_latched: false, physical_enable: true, needs_switch_cycle: false,
  last_e1_seq: 3, bus_errors: 0, diag: diag === null ? undefined : {...DIAG, ...diag}, ...esp};
 return {...s, ...over, telemetry: {...s.telemetry, ...over.telemetry}};
}
const gate = (s, ctx = {keyboardOn: true}) => deriveStatus(s, ctx).next.gate;

test('next step follows the gates in order, one at a time', () => {
 assert.equal(gate(null, {stationOk: false}), 'station');
 assert.equal(gate(state({age_ms: 5000})), 'pi');
 assert.equal(gate(state({noEsp: true, telemetry: {controller_status: 'unavailable'}})), 'bus');
 assert.equal(gate(state({noEsp: true})), 'esp');
 assert.equal(gate(state({diag: {ok: false}})), 'fw_old');
 assert.equal(gate(state({diag: {build: 'dry_run'}})), 'dry_run');
 assert.equal(gate(state({diag: {rdy: false}})), 'outputs');
 assert.equal(gate(state({diag: {hwf: true}})), 'outputs');
 assert.equal(gate(state({estop_requested: true})), 'estop');
 assert.equal(gate(state({esp: {estop_latched: true, mode: 'estop'}})), 'estop');
 assert.equal(gate(state({esp: {needs_switch_cycle: true, physical_enable: false}})), 'cycle');
 assert.equal(gate(state({esp: {physical_enable: false}})), 'd9');
 assert.equal(gate(state({pause_requested: true})), 'paused');
 assert.equal(gate(state({esp: {failsafe: true}})), 'paused');
 assert.equal(gate(state(), {keyboardOn: false}), 'controls');
 assert.equal(gate(state(), {benchReady: true}), 'arm');
 assert.equal(gate(state({diag: {release: true}})), 'release');
 assert.equal(gate(state()), 'arm');
 assert.equal(gate(state({esp: {armed: true}})), 'armed');
 assert.equal(gate(state({esp: {armed: true, mode: 'auto'}, mode_requested: 'auto', telemetry: {mode: 'auto'}})), 'auto');
 // Earlier gates win when several are wrong at once.
 assert.equal(gate(state({diag: {build: 'dry_run'}, esp: {physical_enable: false}, pause_requested: true})), 'dry_run');
});

test('next step carries plain words and the right one-click action', () => {
 const station = deriveStatus(null, {stationOk: false, stationError: 'Failed to fetch'});
 assert.equal(station.next.action, 'reload'); assert.equal(station.cards.station.details[0][1], 'Failed to fetch');
 const bus = deriveStatus(state({noEsp: true, telemetry: {controller_status: 'disconnected; last_error=EREMOTEIO; bus_errors=12'}}), {keyboardOn: true});
 assert.match(bus.next.detail, /Last error: EREMOTEIO, 12 bus errors\.$/); assert.equal(bus.lights.esp.word, 'Not answering');
 assert.equal(deriveStatus(state({estop_requested: true}), {}).next.action, 'reset-estop');
 assert.equal(deriveStatus(state({pause_requested: true}), {}).next.action, 'resume');
 assert.equal(deriveStatus(state(), {}).next.action, 'keyboard');
 const arming = deriveStatus(state(), {keyboardOn: true, armLocalMs: 1000});
 assert.equal(arming.next.title, 'Arming… keep holding.'); assert.match(arming.next.detail, /^50%/); assert.equal(arming.lights.motors.word, 'Arming 50%');
 // The board's own arm timer wins over the local estimate.
 assert.equal(deriveStatus(state({diag: {arming: true, arm_ms: 1500}}), {keyboardOn: true, armLocalMs: 100}).lights.motors.word, 'Arming 75%');
});

test('lights show each part of the chain separately', () => {
 const ok = deriveStatus(state({esp: {armed: true}}), {keyboardOn: true});
 assert.deepEqual(Object.fromEntries(Object.entries(ok.lights).map(([k, l]) => [k, [l.level, l.word]])), {
  pi: ['ok', 'Connected'], camera: ['ok', '20 fps'], esp: ['ok', 'Connected'], firmware: ['ok', 'Flight build'], imu: ['ok', 'Working'], d9: ['ok', 'On'], motors: ['live', 'ARMED']});
 assert.equal(ok.flight.title, 'ARMED · MANUAL'); assert.equal(ok.rail, 'fly'); assert.equal(ok.manualBlock, ''); assert.equal(ok.autoBlock, '');
 const old = deriveStatus(state({diag: {ok: false}}), {});
 assert.equal(old.lights.firmware.word, 'Too old'); assert.equal(old.lights.imu.level, 'off'); assert.equal(old.diagState, 'old');
 const missing = deriveStatus(state({diag: null}), {});
 assert.equal(missing.lights.firmware.word, 'Checking'); assert.equal(missing.diagState, 'missing');
 const stale = deriveStatus(state({diag: {age: DIAG_STALE_MS + 1}}), {});
 assert.equal(stale.lights.firmware.word, 'No report'); assert.equal(stale.diagUsable, false);
 const noImu = deriveStatus(state({diag: {imu: 'retry', imu_ok: false, gpr: null}}), {keyboardOn: true});
 assert.deepEqual(noImu.lights.imu, {level: 'warn', word: 'Not answering'});
 assert.match(noImu.warnings.join(' '), /IMU not working/); assert.equal(noImu.next.gate, 'arm'); // manual flight still allowed
 assert.match(noImu.cards.imu.fix, /SCL to ESP32 D6/);
 const disabled = deriveStatus(state({diag: {imu: 'disabled', imu_ok: false}}), {});
 assert.deepEqual(disabled.lights.imu, {level: 'off', word: 'Not built in'});
 const offline = deriveStatus(state({age_ms: 5000}), {});
 assert.equal(offline.lights.pi.level, 'bad'); for (const k of ['camera', 'esp', 'firmware', 'imu', 'd9']) assert.equal(offline.lights[k].level, 'off', k);
 assert.equal(offline.flight.title, 'NO LINK');
});

test('camera gates Autonomous but not manual flight', () => {
 const noCam = deriveStatus(state({esp: {armed: true}, telemetry: {vision: {ready: false, age_ms: 40, error: 'camera busy'}}}), {keyboardOn: true});
 assert.equal(noCam.lights.camera.word, 'Not ready'); assert.equal(noCam.autoBlock, 'Camera not ready.'); assert.equal(noCam.manualBlock, '');
 assert.match(noCam.cards.camera.state, /camera busy/);
 const old = deriveStatus(state({telemetry: {vision: {ready: true, age_ms: 5000}}}), {});
 assert.equal(old.lights.camera.level, 'warn');
 const none = deriveStatus(state({telemetry: {vision: null}}), {});
 assert.equal(none.lights.camera.word, 'No data');
});

test('bench-only (no ESP32) and manualBlock reasons', () => {
 const bench = deriveStatus(state({noEsp: true}), {keyboardOn: true});
 assert.equal(bench.flight.title, 'MANUAL (BENCH)'); assert.equal(bench.lights.motors.word, 'No board');
 assert.equal(bench.manualBlock, 'The flight board (ESP32) is not answering.');
 assert.equal(deriveStatus(state({esp: {physical_enable: false}}), {}).manualBlock, 'Turn the safety switch on.');
 assert.equal(deriveStatus(state(), {}).manualBlock, ''); // keyboard off is not a motor-test block
 assert.equal(deriveStatus(state({pause_requested: true}), {}).flight.title, 'PAUSED');
 assert.equal(deriveStatus(state({estop_requested: true}), {}).flight.title, 'E-STOP');
});

test('cards hide help when OK and explain what to do otherwise', () => {
 const st = deriveStatus(state({esp: {physical_enable: false}}), {});
 assert.equal(st.cards.d9.level, 'bad'); assert.match(st.cards.d9.fix, /D9 to ground/);
 assert.equal(st.cards.esp.level, 'ok'); assert.equal(st.cards.esp.means, ''); assert.equal(st.cards.esp.fix, '');
 for (const [k, c] of Object.entries(st.cards)) { assert.ok(Array.isArray(c.details), k); for (const row of c.details) assert.equal(row.length, 2, k); }
 const armed = deriveStatus(state({esp: {armed: true}}), {keyboardOn: true});
 assert.equal(armed.cards.flight.level, 'live');
});

test('controller_status parsing, diag states and rejection text', () => {
 assert.deepEqual(controllerLink('disconnected; last_error=EIO; bus_errors=3'), {kind: 'disconnected', lastError: 'EIO', busErrors: 3, resetRequired: false});
 assert.equal(controllerLink('unavailable').kind, 'unavailable');
 assert.equal(controllerLink('esp mode=manual input_reset_required=true').resetRequired, true);
 assert.equal(controllerLink(undefined).kind, 'unknown');
 assert.equal(diagOf({diag: DIAG}, false).state, 'none');
 assert.equal(diagOf({}, true).state, 'missing');
 assert.equal(diagOf({diag: {ok: false, err: 'unsupported'}}, true).state, 'old');
 assert.equal(rejectText('DEADMAN'), REJECT_DEADMAN);
 assert.equal(rejectText('NEW_THING'), 'Rejected (NEW_THING).');
 assert.equal(rejectText(''), 'No reply yet.');
});
const REJECT_DEADMAN = 'Movement was sent without the hold button held, so the board ignored it.';

test('armed without a health report does not claim the motors are ready', () => {
 const st = deriveStatus(state({esp: {armed: true}, diag: null}), {keyboardOn: true});
 assert.equal(st.next.gate, 'armed'); assert.match(st.next.title, /cannot confirm the motors get signals/);
 assert.equal(deriveStatus(state({esp: {armed: true}, diag: {age: 9000}}), {keyboardOn: true}).next.title, 'Armed. The console cannot confirm the motors get signals.');
 assert.equal(deriveStatus(state({esp: {armed: true}}), {keyboardOn: true}).next.title, 'Armed and ready.');
});

test('the Fly banner does not promise motor response without a health report', () => {
 assert.equal(deriveStatus(state({esp: {armed: true}, diag: null}), {keyboardOn: true}).flight.sub, 'Motor signals not confirmed: no health report');
 assert.equal(deriveStatus(state({esp: {armed: true}}), {keyboardOn: true}).flight.sub, 'Motors respond to your keys');
});
