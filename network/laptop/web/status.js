// Pure status logic for the laptop console: status lights, Check-tab cards,
// the big flight-state title and the single "next step". No DOM access here.
import {LINK_FRESH_MS, espOf, modeView} from './mode.js';

// Levels: ok (green), warn (amber), bad (red), off (grey / unknown), live (motors armed).
export const DIAG_STALE_MS = 5000;
export const CAMERA_STALE_MS = 2000;

export const REJECT_TEXT = Object.freeze({
 NONE: 'Accepted.',
 BAD_FRAME: 'The flight board got a damaged message. Check the I2C wires.',
 BAD_OP: 'The flight board did not recognise the command.',
 DEADMAN: 'Movement was sent without the hold button held, so the board ignored it.',
 PILOT_OVERRIDE: 'Autonomous was blocked because the pilot took over. Ask for it again.',
 STALE: 'The command arrived too late and was dropped.',
 SESSION: 'The flight board saw a new connection from the Pi. Flip the safety switch off and on.',
 CONTROLLER_GATE: 'The flight board is paused or stopped, so it ignored the command.',
 EPOCH: 'The command was older than the last Pause or E-stop.',
 SOURCE: 'The command came from a source that is not allowed right now.',
});

export function rejectText(reason) {
 if (!reason) return 'No reply yet.';
 return REJECT_TEXT[reason] || `Rejected (${reason}).`;
}

const IMU_TEXT = {off: 'Off', probe: 'Looking for sensor', cfg: 'Setting up', init: 'Starting', ok: 'Working', retry: 'Not answering', disabled: 'Not built in'};

// telemetry.controller_status prefix contract (pi-link):
// "unavailable" = no motor bus; "disconnected; last_error=..; bus_errors=.." = bus set up, ESP32 silent; "esp ..." = connected.
export function controllerLink(status) {
 const text = typeof status === 'string' ? status.trim() : '';
 const field = name => {
  const m = text.match(new RegExp(`${name}=([^;,\\s]+)`));
  return m ? m[1] : null;
 };
 let kind = 'unknown';
 if (text.startsWith('unavailable')) kind = 'unavailable';
 else if (text.startsWith('disconnected')) kind = 'disconnected';
 else if (text.startsWith('esp ')) kind = 'connected';
 const errors = field('bus_errors');
 return {kind, lastError: field('last_error'), busErrors: errors == null ? null : Number(errors), resetRequired: text.includes('input_reset_required=true')};
}

const pct = ms => Math.max(0, Math.min(100, Math.round((Number(ms) || 0) / 20)));
const round1 = x => (typeof x === 'number' && Number.isFinite(x) ? Math.round(x * 10) / 10 : null);
const yes = (v, a = 'Yes', b = 'No') => (v === true ? a : v === false ? b : 'Not available');
const num = (v, unit = '') => (typeof v === 'number' && Number.isFinite(v) ? `${Math.round(v).toLocaleString()}${unit}` : 'Not available');

// Usable diagnostics, or a reason they are not.
export function diagOf(esp, espConnected) {
 const d = espConnected ? esp?.diag : null;
 if (!d || typeof d !== 'object') return {diag: null, state: espConnected ? 'missing' : 'none'};
 if (d.ok === false) return {diag: d, state: 'old'};
 if (typeof d.age === 'number' && d.age > DIAG_STALE_MS) return {diag: d, state: 'stale'};
 return {diag: d, state: 'ok'};
}

function card(level, state, means = '', fix = '', details = []) {
 return {level, state, means: level === 'ok' ? '' : means, fix: level === 'ok' ? '' : fix, details};
}

// s: last /api/state body (or null). ctx: {stationOk, stationError, keyboardOn, benchReady, view, armLocalMs}
export function deriveStatus(s, ctx = {}) {
 const stationOk = ctx.stationOk !== false && s != null;
 const v = ctx.view || modeView(s || {connected: false});
 const t = s?.telemetry || null;
 const fresh = stationOk && s.connected === true && s.age_ms != null && s.age_ms <= LINK_FRESH_MS;
 const esp = fresh ? espOf(s) : null;
 const espConnected = fresh && v.espConnected === true;
 const link = controllerLink(t?.controller_status);
 const {diag, state: diagState} = diagOf(esp, espConnected);
 const diagUsable = diagState === 'ok';
 const vis = fresh ? t?.vision || null : null;
 const camOk = vis?.ready === true && vis.age_ms != null && vis.age_ms <= CAMERA_STALE_MS;
 const estop = fresh && (v.anyEstop === true || esp?.estop_latched === true);
 const failsafe = espConnected && esp.failsafe === true;
 const paused = fresh && (s.pause_requested !== false || v.mode === 'paused' || v.mode === 'failsafe');
 const armed = espConnected && esp.armed === true;
 const arming = !armed && ((diagUsable && diag.arming === true) || ctx.armLocalMs > 0);
 const armMs = diagUsable && diag.arming ? diag.arm_ms : ctx.armLocalMs || 0;
 const dryRun = diagUsable && diag.build === 'dry_run';
 const outputsBad = diagUsable && (diag.rdy === false || diag.hwf === true);
 const busDown = fresh && !espConnected && link.kind === 'unavailable';
 const keyboardOn = ctx.keyboardOn === true || ctx.benchReady === true;

 // ---------- lights ----------
 const lights = {};
 lights.pi = !stationOk ? {level: 'off', word: 'Unknown'} : fresh ? {level: 'ok', word: 'Connected'} : {level: 'bad', word: 'No signal'};
 lights.camera = !fresh ? {level: 'off', word: 'Unknown'} : !vis ? {level: 'warn', word: 'No data'} : camOk
  ? {level: 'ok', word: typeof vis.fps === 'number' ? `${Math.round(vis.fps)} fps` : 'Live'} : {level: 'warn', word: 'Not ready'};
 lights.esp = !fresh ? {level: 'off', word: 'Unknown'} : espConnected ? {level: 'ok', word: 'Connected'}
  : busDown ? {level: 'bad', word: 'Not set up'} : {level: 'bad', word: 'Not answering'};
 lights.firmware = !espConnected ? {level: 'off', word: 'Unknown'}
  : diagState === 'missing' ? {level: 'off', word: 'Checking'}
  : diagState === 'old' ? {level: 'bad', word: 'Too old'}
  : diagState === 'stale' ? {level: 'warn', word: 'No report'}
  : dryRun ? {level: 'bad', word: 'DRY-RUN'}
  : outputsBad ? {level: 'bad', word: 'Fault'} : {level: 'ok', word: 'Flight build'};
 lights.imu = !diagUsable ? {level: 'off', word: 'Unknown'}
  : diag.imu === 'disabled' ? {level: 'off', word: 'Not built in'}
  : diag.imu_ok === true ? {level: 'ok', word: 'Working'} : {level: 'warn', word: IMU_TEXT[diag.imu] || 'Not ready'};
 lights.d9 = !espConnected ? {level: 'off', word: 'Unknown'}
  : esp.needs_switch_cycle === true ? {level: 'warn', word: 'Flip off/on'}
  : esp.physical_enable === true ? {level: 'ok', word: 'On'} : {level: 'bad', word: 'Off'};
 lights.motors = !espConnected ? {level: 'off', word: 'No board'}
  : estop ? {level: 'bad', word: 'E-STOP'}
  : armed ? {level: 'live', word: 'ARMED'}
  : arming ? {level: 'warn', word: `Arming ${pct(armMs)}%`} : {level: 'off', word: 'Disarmed'};

 // ---------- next step: first failing gate ----------
 const busDetail = link.kind === 'disconnected' && (link.lastError || link.busErrors != null)
  ? ` Last error: ${link.lastError || 'none'}, ${link.busErrors ?? 0} bus errors.` : '';
 let next;
 if (!stationOk) next = {gate: 'station', level: 'bad', title: 'This page lost the laptop link program.', detail: 'Start laptop-link again on this laptop, then reload this page.', action: 'reload'};
 else if (!fresh) next = {gate: 'pi', level: 'bad', title: 'No signal from the drone’s Pi.', detail: 'Join the DTR-Drone-Bench Wi-Fi on this laptop. Check the Pi has power, and give it a minute after switching on.', action: null};
 else if (busDown) next = {gate: 'bus', level: 'bad', title: 'The Pi is not connected to the flight board.', detail: 'pi-link started without its I2C motor link. On the Pi, turn on I2C (raspi-config), then restart pi-link.', action: null};
 else if (!espConnected) next = {gate: 'esp', level: 'bad', title: 'The flight board (ESP32) is not answering.', detail: `Check the ESP32 has power. Check the wires: D4 to Pi pin 3, D5 to Pi pin 5, and a shared ground.${busDetail}`, action: null};
 else if (diagState === 'old') next = {gate: 'fw_old', level: 'bad', title: 'The flight board firmware is too old for this console.', detail: 'Reflash the ESP32 with the current flight build.', action: null};
 else if (dryRun) next = {gate: 'dry_run', level: 'bad', title: 'The flight board runs the DRY-RUN test firmware. Motors cannot spin.', detail: 'Reflash the ESP32 with the flight build (without DTR_BENCH_DRY_RUN).', action: null};
 else if (outputsBad) next = {gate: 'outputs', level: 'bad', title: 'The flight board’s motor outputs did not start.', detail: 'Unplug the ESP32 for 5 seconds and plug it back in.', action: null};
 else if (estop) next = {gate: 'estop', level: 'bad', title: 'E-stop is on.', detail: 'Make sure everyone is clear of the propellers, then press Reset E-stop.', action: 'reset-estop'};
 else if (esp.needs_switch_cycle === true) next = {gate: 'cycle', level: 'warn', title: 'Flip the safety switch off, then on again.', detail: 'The flight board saw a new Pi connection and needs a person to confirm with the switch (D9).', action: null};
 else if (esp.physical_enable !== true) next = {gate: 'd9', level: 'warn', title: 'Turn the safety switch on.', detail: 'The switch (D9 to ground) cuts all motor signals while it is off.', action: null};
 else if (paused || failsafe) next = {gate: 'paused', level: 'warn', title: failsafe ? 'The flight board paused itself after losing commands.' : 'Flight is paused.', detail: 'Press Resume when the area is clear.', action: 'resume'};
 else if (!keyboardOn && v.mode !== 'auto') next ={gate: 'controls', level: 'warn', title: 'Turn on keyboard control to fly.', detail: 'Or open the Test tab to spin one motor at a time.', action: 'keyboard'};
 else if (diagUsable && diag.release === true && !armed) next = {gate: 'release', level: 'warn', title: 'Let go of Space or the Arm button, then hold it again.', detail: 'The board ignores an arm hold that started before the last stop.', action: null};
 else if (!armed) next = arming
  ? {gate: 'arm', level: 'warn', title: 'Arming… keep holding.', detail: `${pct(armMs)}% of the 2-second hold. Do not press other keys.`, action: null}
  : {gate: 'arm', level: 'warn', title: 'Hold Space (or the Arm button) for 2 seconds to arm.', detail: 'Do not press other keys while arming.', action: null};
 else if (v.mode === 'auto') next = {gate: 'auto', level: 'live', title: 'Autonomous is flying.', detail: 'Press Space or Take over to fly by hand. Esc pauses.', action: null};
 else if (!diagUsable) next = {gate: 'armed', level: 'live', title: 'Armed. The console cannot confirm the motors get signals.', detail: 'The flight board sent no recent health report, so a DRY-RUN build cannot be ruled out. Run the motor test and watch the fans.', action: null};
 else next = {gate: 'armed', level: 'live', title: 'Armed and ready.', detail: 'Hold Space and use W A S D, Q E, R F to fly. Or run the motor test.', action: null};

 const warnings = [];
 if (fresh && lights.imu.level === 'warn') warnings.push('IMU not working: autonomous turns will be less steady.');
 if (fresh && lights.camera.level !== 'ok') warnings.push('Camera not ready: Autonomous is unavailable.');

 // ---------- flight title (Fly tab) ----------
 let flight;
 if (!stationOk || !fresh) flight = {title: 'NO LINK', level: 'off', sub: 'Waiting for the drone'};
 else if (estop) flight = {title: 'E-STOP', level: 'bad', sub: 'All motors off'};
 else if (v.mode === 'failsafe') flight = {title: 'PAUSED', level: 'warn', sub: 'Failsafe: commands were lost'};
 else if (v.mode === 'paused' || paused) flight = {title: 'PAUSED', level: 'warn', sub: 'Motors held at neutral'};
 else if (v.mode === 'auto') flight = {title: 'AUTONOMOUS', level: 'live', sub: v.bench ? 'Bench only: no flight board' : 'The drone is flying itself'};
 else if (!espConnected) flight = {title: 'MANUAL (BENCH)', level: 'warn', sub: 'No flight board: commands reach the Pi only'};
 else if (armed) flight = {title: 'ARMED · MANUAL', level: 'live', sub: diagUsable ? 'Motors respond to your keys' : 'Motor signals not confirmed: no health report'};
 else flight = {title: 'DISARMED', level: 'off', sub: 'Motors will not spin until armed'};

 // Rail: 1 Resume -> 2 Arm -> 3 Fly.
 const rail = !fresh || estop ? 'resume' : paused ? 'resume' : !armed ? 'arm' : 'fly';

 // ---------- cards (Check tab) ----------
 const cards = {};
 cards.station = stationOk
  ? card('ok', 'laptop-link is running.', '', '', [['Control generation', s.input_generation || 'Not available'], ['Laptop journal', yes(s.local_journal_ok, 'Healthy', 'Error')]])
  : card('bad', 'Not answering.', 'This page cannot reach the laptop-link program on this laptop.', 'Start laptop-link again, then reload this page.', [['Error', ctx.stationError || 'No reply']]);
 cards.pi = card(lights.pi.level === 'off' ? 'off' : lights.pi.level, fresh ? `Connected. Last message ${num(s.age_ms, ' ms')} ago.` : stationOk ? 'No signal.' : 'Unknown until the laptop link is back.',
  'The laptop is not hearing from the drone’s Raspberry Pi.',
  'Join the DTR-Drone-Bench Wi-Fi. Check the Pi has power. It needs about a minute after switching on.',
  [['Message age', num(s?.age_ms, ' ms')], ['Pause', s?.pause_status || 'Not available'], ['E-stop', s?.estop_status || 'Not available'], ['Input blocked', yes(s?.input_inhibited)], ['Pi journal', t ? yes(t.journal_ok, 'Healthy', 'Error') : 'Not available']]);
 cards.camera = card(lights.camera.level, !fresh ? 'Unknown until the Pi link is back.' : !vis ? 'No camera data from the Pi.' : camOk ? `Live at ${vis.fps != null ? round1(vis.fps) : '?'} fps.` : `Not ready${vis.error ? `: ${vis.error}` : ''}.`,
  'The Pi is not sending fresh camera results. Manual flight still works. Autonomous does not.',
  'Check the camera ribbon cable and that the camera service is running on the Pi. Try the camera test on the Test tab.',
  [['Source', vis?.source || 'Not available'], ['Frame age', num(vis?.age_ms, ' ms')], ['Frames per second', vis?.fps != null ? String(round1(vis.fps)) : 'Not available'], ['Error', vis?.error || 'None']]);
 cards.esp = card(lights.esp.level, !fresh ? 'Unknown until the Pi link is back.' : espConnected ? `Answering. Last reply ${num(esp.age_ms, ' ms')} ago.` : busDown ? 'The Pi has no motor link set up.' : 'Not answering.',
  busDown ? 'The Pi started without its I2C link to the flight board, so no motor commands can go out.' : 'The Pi sends commands, but the flight board (ESP32) does not reply.',
  busDown ? 'On the Pi, turn on I2C (sudo raspi-config, Interface Options, I2C), then restart pi-link.' : 'Check the ESP32 has power. Check the wires: ESP32 D4 to Pi pin 3, D5 to Pi pin 5, and a shared ground. Then press the ESP32 reset button.',
  [['Link status', t?.controller_status || 'Not available'], ['Bus errors', link.busErrors != null ? String(link.busErrors) : esp ? String(esp.bus_errors ?? 0) : 'Not available'], ['Last bus error', link.lastError || esp?.last_error || 'None'],
   ['Last command result', esp ? `${esp.ack_magic || 'none'} #${esp.ack_seq ?? '-'} ${esp.ack_result || ''}`.trim() : 'Not available'], ['Why', esp ? rejectText(esp.reject_reason) : 'Not available'],
   ['Commands acknowledged (sequence)', esp ? String(esp.last_e1_seq ?? 'Not available') : 'Not available'], ['Owner', esp?.owner || 'Not available']]);
 cards.firmware = card(lights.firmware.level,
  !espConnected ? 'Unknown until the flight board answers.' : diagState === 'missing' ? 'Waiting for the board’s health report.' : diagState === 'old' ? 'Too old to report its health.'
   : diagState === 'stale' ? 'No recent health report.' : dryRun ? 'DRY-RUN test build. Motors cannot spin.' : outputsBad ? 'Motor outputs not ready.' : `Flight build, ${diag.air === '4fan' ? '4-fan airframe' : 'legacy airframe'}, ${diag.esc === '1d' ? 'one-way' : 'two-way (3D)'} ESCs.`,
  diagState === 'old' ? 'This firmware cannot tell the console which build it is or what it sends to the motors.'
   : dryRun ? 'The test build never sends pulses to the motors. The ESCs beep and then sit still.'
   : outputsBad ? 'The flight board could not start its motor outputs.' : 'The console has not heard a health report from the flight board.',
  diagState === 'old' || dryRun ? 'Reflash the ESP32 with the current flight build (compile without DTR_BENCH_DRY_RUN).' : outputsBad ? 'Unplug the ESP32 for 5 seconds and plug it back in. If it stays, reflash it.' : 'Wait a few seconds. If it stays, update pi-link on the Pi or reflash the ESP32.',
  diag && diag.ok !== false ? [['Build', diag.build || 'Not available'], ['Airframe', diag.air || 'Not available'], ['ESC type', diag.esc || 'Not available'], ['Outputs ready', yes(diag.rdy)], ['Hardware fault', yes(diag.hwf)],
   ['Board up for', num(diag.up, ' s')], ['Report age', num(diag.age, ' ms')], ['Report errors', String(diag.err ?? 0)]] : [['Report errors', String(diag?.err ?? 'Not available')]]);
 const gpr = diagUsable && Array.isArray(diag.gpr) ? diag.gpr : null;
 cards.imu = card(lights.imu.level, !diagUsable ? 'Unknown until the flight board reports.' : diag.imu === 'disabled' ? 'Not built into this firmware.' : diag.imu_ok ? `Working. Turning ${round1(gpr?.[0]) ?? 0}°/s.` : `${IMU_TEXT[diag.imu] || 'Not ready'}.`,
  'The motion sensor (BNO055) is not giving readings. Manual flight still works. Autonomous turns are less steady.',
  'Check the BNO055 wires: its SCL to ESP32 D6, its SDA to ESP32 D7, 3V and GND, and PS1 to 3V. Then press the ESP32 reset button.',
  [['Sensor state', diagUsable ? diag.imu || 'Not available' : 'Not available'], ['Yaw rate', gpr ? `${round1(gpr[0])} °/s` : 'Not available'], ['Pitch', gpr ? `${round1(gpr[1])} °` : 'Not available'], ['Roll', gpr ? `${round1(gpr[2])} °` : 'Not available']]);
 cards.d9 = card(lights.d9.level, !espConnected ? 'Unknown until the flight board answers.' : esp.needs_switch_cycle ? 'Needs one off-then-on flip.' : esp.physical_enable ? 'On. Motor signals allowed.' : 'Off. All motor signals are cut.',
  esp?.needs_switch_cycle ? 'The flight board saw a new Pi connection and wants a person to confirm with the switch.' : 'The safety switch cuts all motor signals while it is off.',
  esp?.needs_switch_cycle ? 'Flip the safety switch off, wait a second, then turn it on again.' : 'Turn the safety switch on. It connects ESP32 pin D9 to ground.',
  [['Switch', espConnected ? yes(esp.physical_enable, 'On (closed)', 'Off (open)') : 'Not available'], ['Flip needed', espConnected ? yes(esp.needs_switch_cycle) : 'Not available']]);
 const flightLevel = flight.level === 'live' ? 'ok' : flight.level;
 cards.flight = card(flightLevel, `${flight.title[0]}${flight.title.slice(1).toLowerCase()}. ${flight.sub}.`,
  estop ? 'E-stop cut all motors and stays on until reset.' : paused ? 'Pause holds the motors at neutral. It does not hold height or position.' : 'The motors will not spin until the board is armed.',
  estop ? 'Press Reset E-stop, then Resume.' : paused ? 'Press Resume.' : 'Hold Space or the Arm button for 2 seconds.',
  [['Mode (Pi)', t ? `${t.mode ?? s.mode_requested ?? 'unknown'} (${s.mode_status || 'unknown'})` : 'Not available'], ['Mode (flight board)', esp?.mode || 'Not available'], ['Armed', espConnected ? yes(esp.armed) : 'Not available'],
   ['Failsafe', espConnected ? yes(esp.failsafe, 'Active', 'Clear') : 'Not available'], ['E-stop latch', espConnected ? yes(esp.estop_latched, 'On', 'Clear') : 'Not available'],
   ['Hold progress', diagUsable ? `${pct(diag.arm_ms)}%` : 'Not available'], ['Battery', typeof esp?.battery_v === 'number' ? `${esp.battery_v.toFixed(2)} V` : 'Not measured']]);
 if (flight.level === 'live') cards.flight.level = 'live';

 // Short reason a manual / motor action cannot run, for "why" text next to controls.
 const manualBlock = ['station', 'pi', 'bus', 'esp', 'fw_old', 'dry_run', 'outputs', 'estop', 'cycle', 'd9', 'paused'].includes(next.gate) ? next.title : '';
 const autoBlock = !fresh ? 'No signal from the Pi.' : !camOk ? 'Camera not ready.' : '';

 return {fresh, stationOk, esp, espConnected, diag, diagState, diagUsable, link, lights, next, warnings, flight, rail, cards, manualBlock, autoBlock, armed, arming, armMs, dryRun, estop, paused};
}
