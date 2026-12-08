import test from 'node:test';
import assert from 'node:assert/strict';
import {readFile} from 'node:fs/promises';

const src = await readFile(new URL('./bench.js', import.meta.url), 'utf8');
const {MOTORS, TEST_POWERS, SPIN_LIMIT_MS, pulseUs, spinPayload, MotorBench, spinVerdict, seqDelta, LinkTest, linkTestRows, linkTestSummary, ImuCheck, imuBlock, IMU_TURN_DPS} =
 await import('data:text/javascript;base64,' + Buffer.from(src).toString('base64'));

const DIAG = {ok: true, age: 100, build: 'flight', air: '4fan', esc: '3d', rdy: true, hwf: false, imu: 'ok', imu_ok: true, gpr: [0, 0, 0], m: [0, 0, 0, 0], arming: false, arm_ms: 0};
const status = (over = {}) => ({fresh: true, espConnected: true, armed: true, manualBlock: '', diagUsable: true, diagState: 'ok', dryRun: false, diag: {...DIAG, ...over.diag}, ...over, ...(over.diag ? {diag: {...DIAG, ...over.diag}} : {})});
const ctx = (over = {}) => ({status: status(over.status), autoish: false, inputBusy: false, ...over, status: status(over.status)});

test('motor map matches the flight board channel order', () => {
 assert.deepEqual(MOTORS.map(m => [m.ch, m.id, m.pin, m.axis]), [[0, 'lift', 'D0', 'up'], [1, 'yaw', 'D1', 'yaw'], [2, 'forward', 'D3', 'forward'], [3, 'capture', 'D8', null]]);
 assert.deepEqual(spinPayload(0, 1), {forward: 0, right: 0, up: .15, yaw: 0});
 assert.deepEqual(spinPayload(1, -1, .3), {forward: 0, right: 0, up: 0, yaw: -.3});
 assert.deepEqual(spinPayload(2, 1, .9), {forward: .15, right: 0, up: 0, yaw: 0}); // only the listed test powers
 assert.deepEqual(spinPayload(3, 1), {forward: 0, right: 0, up: 0, yaw: 0, fan: 'suction'});
 assert.deepEqual(spinPayload(3, -1), {forward: 0, right: 0, up: 0, yaw: 0, fan: 'blow'});
 assert.equal(spinPayload(4, 1), null); assert.equal(spinPayload(0, 0), null);
 assert.deepEqual(TEST_POWERS, [.15, .3]);
 assert.equal(pulseUs(0), 1500); assert.equal(pulseUs(1000), 2000); assert.equal(pulseUs(-1000), 1000); assert.equal(pulseUs(150), 1575);
 assert.equal(pulseUs(0, '1d'), 1000); assert.equal(pulseUs(1000, '1d'), 2000); assert.equal(pulseUs(-500, '1d'), 1000);
});

test('motor test needs the safety box and an armed board, and runs one motor at a time', () => {
 const b = new MotorBench();
 assert.equal(b.armBlock(ctx()), 'Tick the safety box first.');
 assert.equal(b.startSpin(0, 1, 1, 0, ctx()), false);
 b.setConfirmed(true);
 assert.equal(b.armBlock(ctx()), 'Already armed.');
 assert.equal(b.spinBlock(ctx({status: {armed: false}}), 0, 1), 'Arm first: hold the Arm button for 2 seconds.');
 assert.equal(b.spinBlock(ctx({status: {manualBlock: 'Turn the safety switch on.'}}), 0, 1), 'Turn the safety switch on.');
 assert.equal(b.spinBlock(ctx({autoish: true}), 0, 1), 'Autonomous is flying. Take over first.');
 assert.equal(b.spinBlock(ctx({inputBusy: true}), 0, 1), 'Let go of the keyboard controls first.');
 assert.equal(b.spinBlock(ctx({status: {diag: {esc: '1d'}}}), 0, -1), 'These ESCs only spin one way.');
 // The 2-fan mixer would route these commands to other channels.
 assert.match(b.spinBlock(ctx({status: {diag: {air: 'legacy'}}}), 1, 1), /old 2-fan build/);
 assert.match(b.spinBlock(ctx({status: {diagUsable: false, diagState: 'stale'}}), 1, 1), /No recent health report/);
 assert.match(b.spinBlock(ctx({status: {diagUsable: false, diagState: 'missing'}}), 1, 1), /Waiting for the flight board/);
 assert.equal(b.startSpin(0, 1, 'p1', 0, ctx()), true);
 assert.equal(b.active, true); assert.deepEqual(b.payload(), spinPayload(0, 1));
 assert.equal(b.startSpin(2, 1, 'p2', 0, ctx()), false); // one at a time
 assert.equal(b.spinBlock(ctx(), 2, 1), 'One motor at a time.');
 assert.equal(b.stopSpin('p2'), false); assert.equal(b.active, true); // only the owner releases
 assert.equal(b.stopSpin('p1'), true); assert.equal(b.active, false); assert.equal(b.payload(), null);
 // Arm hold.
 const arming = ctx({status: {armed: false}});
 assert.equal(b.startArm('k', 1000, arming), true); assert.deepEqual(b.payload(), {forward: 0, right: 0, up: 0, yaw: 0, arm_hold: true});
 assert.equal(b.armProgress(2000, arming.status), .5); assert.equal(b.armProgress(5000, arming.status), 1);
 assert.equal(b.armProgress(2000, status({armed: false, diag: {arming: true, arm_ms: 1500}})), .75); // the board's timer wins
 assert.equal(b.armProgress(0, status()), 1);
 assert.equal(b.stopArm('other'), false); assert.equal(b.stopArm('k'), true);
 // Unticking the box cancels a held test and reports it.
 b.startSpin(1, 1, 'p', 0, ctx());
 assert.equal(b.setConfirmed(false), true); assert.equal(b.active, false);
 assert.equal(b.setConfirmed(false), false);
 b.setPower(.3); assert.equal(b.power, .3); b.setPower(.9); assert.equal(b.power, .3);
});

test('a held motor stops by itself after the time limit', () => {
 const b = new MotorBench(); b.setConfirmed(true);
 b.startSpin(0, 1, 'p', 1000, ctx());
 assert.equal(b.tick(1000 + SPIN_LIMIT_MS - 1), false); assert.equal(b.active, true);
 assert.equal(b.tick(1000 + SPIN_LIMIT_MS), true); assert.equal(b.active, false);
 assert.match(b.note, /Stopped after 3 seconds/);
 assert.equal(b.tick(99999), false);
 // The arm hold has no time limit: the board needs the full 2 s.
 b.startArm('k', 0, ctx({status: {armed: false}})); assert.equal(b.tick(10000), false); assert.equal(b.cancel(), true); assert.equal(b.cancel(), false);
 b.markSpun(2, true); b.markSpun(3, true); b.markSpun(2, false); assert.deepEqual([...b.spun], [3]);
});

test('spin verdict reads what the ESP32 actually drives', () => {
 const spin = {ch: 0, dir: 1, since: 0};
 assert.match(spinVerdict(spin, status({dryRun: true}), 5000).text, /DRY-RUN/);
 assert.equal(spinVerdict(spin, status({diagUsable: false, diagState: 'old'}), 5000).level, 'warn');
 assert.match(spinVerdict(spin, status({diagUsable: false, diagState: 'old'}), 5000).text, /firmware is too old/);
 assert.match(spinVerdict(spin, status({diagUsable: false, diagState: 'stale'}), 5000).text, /no recent health report/);
 assert.deepEqual(spinVerdict(spin, status({diag: {m: [200, 0, 0, 0]}}), 100), {level: 'ok', text: 'The ESP32 is driving the lift fan: 20% up, about 1600 µs.'});
 assert.equal(spinVerdict(spin, status(), 100).level, 'off'); // grace period
 assert.match(spinVerdict(spin, status({diag: {m: [-200, 0, 0, 0]}}), 5000).text, /the other way/);
 assert.match(spinVerdict(spin, status({diag: {m: [0, 0, 300, 0]}}), 5000).text, /driving the forward fan instead/);
 assert.match(spinVerdict(spin, status({armed: false}), 5000).text, /not driving the lift fan\. The board is not armed\./);
 // The capture fan's counter-thrust on the forward fan is expected, not a wiring fault.
 const fan = {ch: 3, dir: 1, since: 0};
 assert.match(spinVerdict(fan, status({diag: {m: [0, 0, -100, 0]}}), 5000).text, /not driving the capture fan/);
 assert.equal(spinVerdict(fan, status({diag: {m: [0, 0, -100, 600]}}), 5000).level, 'ok');
 assert.equal(spinVerdict(null, status(), 0), null);
});

test('link test maths: sequence wrap, ack rate, bus errors and missing parts', () => {
 assert.equal(seqDelta(65530, 4), 10); assert.equal(seqDelta(3, 3), 0); assert.equal(seqDelta(10, 30), 20);
 const sample = (i, over = {}) => ({at: i * 250, s: {age_ms: 30, telemetry: {vision: {ready: true, fps: 19, age_ms: 60}}},
  status: {fresh: true, espConnected: true, esp: {last_e1_seq: (65530 + i * 5) % 65536, age_ms: 20, bus_errors: 1}, diagUsable: true, diag: {age: 200, imu: 'ok', imu_ok: true, gpr: [i, 0, 0]}, ...over}});
 const rows = linkTestRows(Array.from({length: 21}, (_, i) => sample(i)));
 const by = Object.fromEntries(rows.map(r => [r.id, r]));
 assert.equal(by.ack.pass, true); assert.equal(by.ack.value, '20.0 per second'); // wraps 65535 -> 0
 assert.equal(by.bus.value, '0 new'); assert.equal(by.poll.pass, true); assert.equal(by.imu.pass, true); assert.equal(by.camera.pass, true);
 assert.deepEqual(linkTestSummary(rows), {level: 'ok', text: 'All checks passed.'});
 // New bus errors and a frozen IMU fail.
 const bad = linkTestRows([sample(0), sample(4, {esp: {last_e1_seq: 0, age_ms: 20, bus_errors: 4}, diag: {age: 200, imu: 'ok', imu_ok: true, gpr: [0, 0, 0]}})]);
 const badBy = Object.fromEntries(bad.map(r => [r.id, r]));
 assert.equal(badBy.bus.pass, false); assert.equal(badBy.bus.value, '3 new'); assert.equal(badBy.imu.pass, false); assert.match(badBy.imu.note, /Nudge the drone/);
 assert.equal(linkTestSummary(bad).level, 'bad');
 // No replies at all.
 const none = linkTestRows([]);
 assert.equal(none.find(r => r.id === 'poll').pass, null); assert.equal(linkTestSummary(none).level, 'warn');
 const failed = linkTestRows([], 5); // every poll failed
 assert.equal(failed.find(r => r.id === 'poll').pass, false); assert.equal(failed.find(r => r.id === 'poll').value, '0 of 5 fresh, typical age ? ms');
 assert.deepEqual(linkTestSummary(null), {level: 'off', text: 'Not run yet.'});
 // Old firmware: the board rows run, the health rows say why not.
 const old = linkTestRows([0, 1, 2].map(i => sample(i, {diagUsable: false, diagState: 'old'})));
 assert.equal(old.find(r => r.id === 'diag').note, 'Firmware too old: reflash the ESP32.');
 // Losing the ESP32 after two good samples fails, even though those two look healthy.
 const lost = linkTestRows(Array.from({length: 25}, (_, i) => i < 2 ? sample(i) : sample(i, {espConnected: false, next: {title: 'The flight board (ESP32) is not answering.'}})));
 assert.equal(lost.find(r => r.id === 'esp').pass, false); assert.equal(lost.find(r => r.id === 'esp').value, '2 of 25 samples');
 assert.equal(linkTestSummary(lost).level, 'bad');
 assert.equal(by.esp.pass, true); assert.equal(by.esp.value, '21 of 21 samples');
 // Lifecycle.
 const lt = new LinkTest(); lt.sample({}, {}, 0); assert.equal(lt.samples.length, 0);
 lt.start(1000); assert.equal(lt.progress(3500), .5); assert.equal(lt.due(5999), false); assert.equal(lt.due(6000), true);
 lt.fail(); lt.finish(); assert.equal(lt.running, false); assert.equal(lt.progress(0), 1); assert.ok(Array.isArray(lt.result));
});

test('IMU turn check: right then left, reversed sensor and blocks', () => {
 const c = new ImuCheck();
 assert.equal(c.update(50), 'idle'); // ignored until started
 c.start(); assert.match(c.prompt(), /RIGHT/);
 c.update(IMU_TURN_DPS); assert.equal(c.step, 'right'); // must exceed the threshold
 c.update(-40); assert.equal(c.step, 'right'); assert.match(c.note, /mounted or wired reversed/);
 c.update(40); assert.equal(c.step, 'left'); assert.equal(c.note, '');
 c.update(NaN); c.update(10); assert.equal(c.step, 'left');
 c.update(-40); assert.equal(c.step, 'done'); assert.match(c.prompt(), /^Pass/);
 c.reset(); assert.equal(c.step, 'idle');
 assert.equal(imuBlock(null), 'The flight board is not answering.');
 assert.match(imuBlock(status({diagState: 'old', diagUsable: false})), /too old/);
 assert.match(imuBlock(status({diagState: 'missing', diagUsable: false})), /Waiting/);
 assert.equal(imuBlock(status({diag: {imu: 'disabled'}})), 'The IMU is not built into this firmware.');
 assert.match(imuBlock(status({diag: {imu: 'probe', imu_ok: false}})), /not working yet \(probe\)/);
 assert.equal(imuBlock(status()), '');
});
