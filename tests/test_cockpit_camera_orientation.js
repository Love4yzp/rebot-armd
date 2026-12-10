// Run with node; unit-checks the cockpit's camera image orientation module (cockpit/panels/vision/camera_orientation.js)
// against the API contract with amendments 1 and 2 (GET/POST /api/v1/vision/orientation, observation.camera_orientation):
// 1. state machine: idle, pending, applying (save -> restart -> new generation ready -> first image), success, deadline
//    from armd's deadline_ms (no fixed 30 s), write failed / durability unknown, busy (live action, MOTION_BUSY race,
//    CAMERA_ORIENTATION_BUSY, VISION_BUSY), mixed, changed elsewhere, a newer revision superseding ours, Restart camera
//    correlated by the reply revision and a new vision instance; negatives: out-of-order snapshots;
// 2. OPERATOR_REQUIRED -> operator dialog -> the POST is sent again after the unlock (once), not after Cancel;
// 3. compensation math: grip_pixel_norm 0 <-> 180 (x' = 1 - x, y' = 1 - y) and the camera-view jog frame R * Rz(180);
// 4. camera generation: box submissions, CAMERA_GENERATION_CHANGED, calibration samples (a change mid-calibration drops
//    the views, device sessions of another orientation refused, apply carries the samples' stamp), one conversion per jog path.
'use strict';
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
function fnSource(name) {
  const at = html.search(new RegExp('(async )?function ' + name + '\\('));
  assert.notEqual(at, -1, 'missing function ' + name);
  return html.slice(at, html.indexOf('\n}', at) + 2);
}
// a one-line function declaration
function lineFn(name) {
  const at = html.indexOf('function ' + name + '(');
  assert.notEqual(at, -1, 'missing function ' + name);
  return html.slice(at, html.indexOf('\n', at) + 1);
}
function constSource(name) {
  const at = html.indexOf('const ' + name + ' =');
  assert.notEqual(at, -1, 'missing const ' + name);
  return html.slice(at, html.indexOf('\n', at) + 1); // one-line constants
}

const ctx = vm.createContext({ console, assert });
vm.runInContext(`
  ${['CAMO_GRACE_MS', 'CAMO_SAFETY_MS', 'CAMO_RACE_MS'].map(constSource).join('')}
  ${['camoDeg', 'camoMixedOf', 'camoFixKeep', 'camoActionKind', 'camoGripMap', 'camoRec', 'camoOlder', 'camoGenReady', 'camoReduce', 'camoView'].map(fnSource).join('\n')}
  const fresh = () => ({ srv: null, epoch: 0, pending: null, apply: null, result: null, note: null, out: [] });
`, ctx);
const run = (code) => vm.runInContext('{' + code + '\n}', ctx); // a block per case: its let/const stay local
const NOW = 1_000_000;
let passed = 0;
const pass = (n) => { passed++; console.log('PASS ' + n); };

// Model helpers: a fresh model with a baseline snapshot (vision instance "i1"); gen(inst, seq) builds a generation.
vm.runInContext(`
  var m;
  var gen = (instance_id, frame_seq) => ({ instance_id, frame_seq });
  var snap = (eff, rev, extra = {}, now = ${NOW}, epoch = 0) => camoReduce(m, { type: 'snap', now, epoch, snap: Object.assign({ effective: eff, applied: eff, revision: rev, state: 'ready', code: null, generation: gen('i1', 100), deadline_ms: null }, extra) });
  var view = (now = ${NOW}, action = null, playing = true) => camoView(m, { now, action, playing });
  var ev = (e) => camoReduce(m, Object.assign({ now: ${NOW} }, e));
  var tick = (now, playing = true, skew = 0) => camoReduce(m, { type: 'tick', now, playing, skew });
  var reset = (eff = 'deg0', rev = 1) => { m = fresh(); snap(eff, rev); m.out.length = 0; };
  // apply 180 accepted as revision 2 with armd's deadline 40 s ahead
  var applied = () => { reset(); ev({ type: 'post', target: 180, playing: true }); ev({ type: 'postOk', revision: 2, state: 'restarting', deadline_ms: ${NOW} + 40000 }); };
`, ctx);

// --- 1. state machine ---
run(`reset(); assert.equal(view().state, 'idle'); assert.equal(view().cur, 0);`);
run(`m = fresh(); assert.equal(view().state, 'loading');`);
pass('idle and loading');

run(`reset();
  ev({ type: 'select', deg: 180 }); assert.equal(view().state, 'pending'); assert.equal(view().target, 180);
  ev({ type: 'cancel' }); assert.equal(view().state, 'idle');
  ev({ type: 'select', deg: 0 }); assert.equal(view().state, 'idle', 'choosing the current value is no change');`);
pass('pending: select, cancel (Escape), current value');

run(`reset();
  ev({ type: 'select', deg: 180 });
  ev({ type: 'post', target: 180, playing: true });
  assert.equal(m.pending, null); assert.equal(m.apply.preInst, 'i1');
  let v = view(); assert.equal(v.state, 'applying'); assert.equal(v.phase, 'save');
  ev({ type: 'postOk', revision: 2, state: 'restarting', deadline_ms: ${NOW} + 40000 });
  assert.equal(view().phase, 'restart');
  snap('deg180', 2, { applied: null, state: 'restarting', generation: gen(null, null) }, ${NOW} + 1000);
  v = view(${NOW} + 4200); assert.equal(v.phase, 'restart'); assert.equal(v.secs, 4);
  assert.equal(m.out.length, 0, 'our own revision is not a change elsewhere');
  // the old instance still reporting at revision 2 is not completion
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i1', 140) }, ${NOW} + 5000);
  tick(${NOW} + 5000, true); assert.equal(view(${NOW} + 5000).state, 'applying', 'old vision instance: not the new generation');
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 3) }, ${NOW} + 6000);
  tick(${NOW} + 6000, false);
  v = view(${NOW} + 6000, null, false); assert.equal(v.phase, 'frame', 'new generation ready, waiting for the first image here');
  tick(${NOW} + 7000, true);
  v = view(${NOW} + 7000); assert.equal(v.state, 'success'); assert.equal(v.target, 180); assert.equal(v.from, 0);
  assert.ok(m.out.some((e) => e.checked), 'success counts as the orientation check');
  ev({ type: 'dismiss' }); v = view(); assert.equal(v.state, 'idle'); assert.equal(v.cur, 180);`);
pass('applying: save -> restart -> new generation ready -> first image -> success (old instance does not count)');

run(`applied();
  // the restarting state passed between two updates: never seen, the new generation alone completes
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 1) });
  tick(${NOW} + 500, true);
  assert.equal(view().state, 'success', 'completion = new generation ready, not a transient state');`);
pass('completion does not need the transient restarting state');

run(`reset(); ev({ type: 'post', target: 180, playing: false }); ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 1) }); tick(${NOW} + 100, false);
  assert.equal(view().state, 'success', 'no video before the change: armd ready is enough');`);
pass('success without a video stream');

run(`m = fresh(); camoReduce(m, { type: 'snap', now: ${NOW}, snap: { effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' } });
  ev({ type: 'post', target: 0, restart: true }); ev({ type: 'postOk' });
  camoReduce(m, { type: 'snap', now: ${NOW}, snap: { effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' } });
  tick(${NOW} + 10, true); assert.equal(view().state, 'applying', 'armd without generation: a restart must be seen');
  camoReduce(m, { type: 'snap', now: ${NOW}, snap: { effective: 'deg0', applied: null, revision: 1, state: 'restarting' } });
  camoReduce(m, { type: 'snap', now: ${NOW}, snap: { effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' } });
  tick(${NOW} + 20, true); assert.equal(view().state, 'idle');`);
pass('armd without generation (before amendment 2): restart completes after a seen restart');

run(`applied();
  snap('deg180', 2, { applied: null, state: 'restarting', generation: gen(null, null), deadline_ms: ${NOW} + 40000 });
  tick(${NOW} + 31000, false); assert.equal(view(${NOW} + 31000).state, 'applying', 'no fixed 30 s: armd allows 40 s');
  tick(${NOW} + 40000 + CAMO_GRACE_MS - 1, false); assert.equal(view().state, 'applying');
  tick(${NOW} + 40000 + CAMO_GRACE_MS + 1, false);
  let v = view(); assert.equal(v.state, 'failed'); assert.equal(v.code, 'VISION_RESTART_TIMEOUT'); assert.equal(v.from, 0);
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 9) });
  tick(${NOW} + 60000, true); assert.equal(view().state, 'idle', 'a late image clears the page timeout');
  // armd clock 10 s ahead of the page: the deadline moves with the skew
  applied(); tick(${NOW} + 40000 + CAMO_GRACE_MS - 10000 + 1, false, 10000); assert.equal(view().state, 'failed', 'skew applied');
  // no deadline_ms (older armd): the safety limit
  reset(); ev({ type: 'post', target: 180 }); ev({ type: 'postOk', revision: 2, state: 'restarting' });
  tick(${NOW} + 60000, false); assert.equal(view().state, 'applying');
  tick(${NOW} + CAMO_SAFETY_MS + 1, false); assert.equal(view().state, 'failed');`);
pass('deadline from armd deadline_ms (+ grace, clock skew), safety limit without it');

run(`applied();
  snap('deg180', 2, { applied: null, state: 'failed', code: 'VISION_RESTART_TIMEOUT', generation: gen(null, null) });
  tick(${NOW} + 2000, false);
  let v = view(); assert.equal(v.state, 'failed'); assert.equal(v.code, 'VISION_RESTART_TIMEOUT');
  // Restart camera: the reply names the revision; completion = a new instance after the request
  ev({ type: 'post', target: 180, restart: true, playing: false, failCode: v.code });
  ev({ type: 'postOk', revision: 2, state: 'restarting', deadline_ms: ${NOW} + 50000 });
  assert.equal(m.apply.rev, 2); assert.equal(m.apply.preInst, null);
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i3', 2) });
  tick(${NOW} + 3000, true);
  assert.equal(view().state, 'idle', 'Restart camera ends in idle, no success box');
  // Restart camera refused: still failed, the setting is saved, the reason is shown
  applied(); snap('deg180', 2, { applied: null, state: 'failed', code: 'VISION_RESTART_TIMEOUT' }); tick(${NOW} + 1, false);
  ev({ type: 'post', target: 180, restart: true, failCode: 'VISION_RESTART_TIMEOUT' }); ev({ type: 'postErr', code: 'CAMERA_ORIENTATION_BUSY', status: 409 });
  ev({ type: 'post', target: 180, restart: true, failCode: 'VISION_RESTART_TIMEOUT' }); ev({ type: 'postErr', code: 'VISION_UNAVAILABLE', status: 503 });
  v = view(); assert.equal(v.state, 'failed'); assert.equal(v.restartErr, 'VISION_UNAVAILABLE'); assert.equal(v.target, 180);`);
pass('armd failed state, Restart camera correlated by reply revision + new instance; refused restart keeps the setting');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postErr', code: 'CAMERA_CONFIG_WRITE_FAILED', status: 500 });
  let v = view(); assert.equal(v.state, 'writeFailed'); assert.equal(v.e, 'CAMERA_CONFIG_WRITE_FAILED'); assert.equal(v.cur, 0);
  ev({ type: 'select', deg: 180 }); assert.equal(view().state, 'pending', 'try again');
  ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'CAMERA_CONFIG_DURABILITY_UNKNOWN', status: 500 });
  assert.equal(view().state, 'durability', 'committed, durability unknown: not "unchanged"');`);
pass('write failed: nothing changed, try again; durability unknown has its own state');

run(`reset();
  let v = view(${NOW}, { kind: 'grasp', state: 'running' }); assert.equal(v.state, 'busy'); assert.equal(v.a, 'grasp'); assert.equal(v.live, true);
  assert.equal(view(${NOW}, { kind: 'measure_multiview', state: 'running' }).a, 'measure');
  assert.equal(view(${NOW}, { kind: 'run_sequence', state: 'running' }).a, 'sequence');
  assert.equal(view(${NOW}, { kind: 'move_to', state: 'running' }).a, 'motion');
  assert.equal(view(${NOW}, { kind: 'grasp', state: 'succeeded' }).state, 'idle');
  ev({ type: 'select', deg: 180 });
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postErr', code: 'MOTION_BUSY', status: 409, kind: 'measure' });
  v = view(); assert.equal(v.state, 'busy'); assert.equal(v.a, 'measure'); assert.equal(v.live, false);
  assert.equal(m.pending, null, 'pending dropped');
  assert.deepEqual(m.out.map((e) => e.toast), ['busy']);
  tick(${NOW} + CAMO_RACE_MS + 1);
  assert.equal(view(${NOW} + CAMO_RACE_MS + 1).state, 'idle');
  ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'CAMERA_ORIENTATION_BUSY', status: 409 });
  assert.equal(view().why, 'other');
  ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'VISION_BUSY', status: 409 });
  v = view(); assert.equal(v.state, 'busy'); assert.equal(v.why, 'vision', 'VISION_BUSY is its own message, not a write failure');`);
pass('busy: live action, MOTION_BUSY race (pending dropped, toast), CAMERA_ORIENTATION_BUSY, VISION_BUSY');

run(`reset('mirrored', 1);
  let v = view(); assert.equal(v.state, 'mixed'); assert.equal(v.mixed, true); assert.equal(v.cur, null);
  assert.equal(camoFixKeep('mirrored'), 0); assert.equal(camoFixKeep('flipped'), 180);
  reset('flipped', 1); assert.equal(view().state, 'mixed');
  ev({ type: 'select', deg: 180 }); v = view(); assert.equal(v.state, 'pending'); assert.equal(v.target, 180, 'a fix goes through the confirm box');
  reset(); snap('deg0', 1, { code: 'VISION_TOO_OLD' }); assert.equal(view().tooOld, true);`);
pass('mixed: mirrored / flipped, fix keeps top and bottom; VISION_TOO_OLD noted');

run(`reset();
  ev({ type: 'select', deg: 180 });
  snap('deg180', 2, { applied: null, state: 'restarting', changed_at_ms: 1700000000000, source: 'external' });
  assert.equal(m.pending, null, 'pending dropped');
  assert.deepEqual(m.out.map((e) => e.toast), ['drop', 'ext']);
  assert.equal(view().state, 'applying', 'external restart shows the camera restarting');
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 1) });
  let v = view(); assert.equal(v.state, 'ext'); assert.equal(v.dropped, 180);
  reset(); snap('deg180', 2); v = view(); assert.equal(v.state, 'ext'); assert.equal(v.cur, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['ext']);
  reset(); snap('deg0', 2); assert.equal(view().state, 'idle'); assert.equal(m.out.length, 0, 'same orientation: no visible change');`);
pass('changed elsewhere: segment follows, note, pending dropped (ext.drop), toast');

run(`applied();
  snap('deg0', 3, { applied: null, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result.kind, 'drop'); assert.equal(m.result.d, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['drop']);
  reset(); ev({ type: 'post', target: 180 }); snap('deg0', 5); ev({ type: 'postOk', revision: 2, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result.kind, 'drop');
  reset(); ev({ type: 'post', target: 0 }); ev({ type: 'postOk', revision: 1, state: 'ready' }); assert.equal(view().state, 'idle');`);
pass('newer revision supersedes ours; 200 already');

// negatives: out-of-order snapshots
run(`applied();
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 50) });
  // a GET answered late: revision 1, the old orientation
  snap('deg0', 1, { applied: 'deg0', state: 'ready', generation: gen('i1', 200) });
  assert.equal(m.srv.revision, 2); assert.equal(m.srv.effective, 'deg180', 'older revision ignored');
  assert.equal(m.apply && m.apply.target, 180, 'our apply is not dropped by an old reply');
  assert.equal(m.out.filter((e) => e.toast).length, 0, 'no false "changed elsewhere"');
  // same revision and instance, older frame_seq: ignored
  snap('deg180', 2, { applied: null, state: 'restarting', generation: gen('i2', 40) });
  assert.equal(m.srv.state, 'ready', 'older frame of the same instance ignored');
  tick(${NOW} + 100, true); assert.equal(view().state, 'success');
  // armd restarted (new telemetry socket): its revision may start again lower
  reset('deg0', 9); snap('deg180', 1, { generation: gen('j1', 1) }, ${NOW}, 1);
  assert.equal(m.srv.revision, 1); assert.equal(m.srv.effective, 'deg180'); assert.equal(view().state, 'ext');
  assert.equal(camoOlder({ revision: 3 }, { revision: 4 }, 0, 0), true);
  // amendment 5: camera_orientation.seq orders publications (it wins over revision); a new socket resets it
  assert.equal(camoOlder({ revision: 5, seq: 9 }, { revision: 4, seq: 10 }, 0, 0), true, 'lower seq is older even with a higher revision');
  assert.equal(camoOlder({ revision: 4, seq: 11 }, { revision: 4, seq: 10 }, 0, 0), false);
  assert.equal(camoOlder({ revision: 1, seq: 1 }, { revision: 4, seq: 10 }, 1, 0), false, 'new socket: armd restarted');
  reset(); snap('deg0', 1, { seq: 20 }); snap('deg180', 2, { seq: 19 }); assert.equal(m.srv.effective, 'deg0', 'a lower seq is not applied');
  assert.equal(camoOlder({ revision: 4, generation: gen('a', 5) }, { revision: 4, generation: gen('b', 9) }, 0, 0), false, 'another instance: not ordered by frame_seq');`);
pass('out-of-order snapshots: older revision / older frame_seq ignored, new socket may reset the revision');

// --- 2. OPERATOR_REQUIRED -> op-modal -> retry ---
async function opFlow(unlock) {
  const calls = [], dialogs = [];
  const replies = [{ status: 403, body: { code: 'OPERATOR_REQUIRED', message: 'unlock' } }, { status: 202, body: { revision: 2, state: 'restarting' } }];
  const c = vm.createContext({ console, assert, JSON, Promise });
  c.fetch = async (path, init) => {
    if (!init || init.method !== 'POST') return { ok: true, status: 200, headers: { get: () => null }, json: async () => ({ effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' }) };
    calls.push([path, JSON.parse(init.body)]);
    const r = replies.shift();
    return { ok: r.status < 300, status: r.status, json: async () => r.body };
  };
  c.opRequire = (path, body, opt) => { dialogs.push([path, opt && opt.retry]); return Promise.resolve(unlock); };
  vm.runInContext(`
    ${['CAMO_GRACE_MS', 'CAMO_SAFETY_MS', 'CAMO_RACE_MS', 'CAMO_PATH'].map(constSource).join('')}
    ${['camoDeg', 'camoMixedOf', 'camoOlder', 'camoGenReady', 'camoReduce', 'camoPost', 'camoApply', 'camoGet', 'camoDispatch'].map(fnSource).join('\n')}
    const CAMO = { srv: { effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' }, epoch: 0, pending: 180, apply: null, result: null, note: null, out: [], getting: false, pollAt: 0, skew: 0, wsSeq: 0 };
    const camoNow = () => ${NOW}, camoPlaying = () => true, camoFlush = () => {};
    let downs = 0; const camoVideoDown = () => { downs++; };
  `, c);
  await vm.runInContext('camoApply(180)', c);
  return { calls, dialogs, CAMO: vm.runInContext('CAMO', c), downs: vm.runInContext('downs', c) };
}
(async () => {
  let r = await opFlow(true);
  assert.equal(r.calls.length, 2, 'sent again after the unlock');
  assert.deepEqual(r.calls[0], ['/api/v1/vision/orientation', { rotation: 180 }]);
  assert.deepEqual(r.calls[1], ['/api/v1/vision/orientation', { rotation: 180 }]);
  assert.deepEqual(r.dialogs, [['/api/v1/vision/orientation', true]], 'one dialog, says it continues after the unlock');
  assert.equal(r.CAMO.apply.rev, 2); assert.equal(r.CAMO.apply.target, 180); assert.equal(r.downs, 1, 'video placeholder while restarting');
  pass('OPERATOR_REQUIRED -> operator dialog -> unlock -> POST again -> applying');
  r = await opFlow(false);
  assert.equal(r.calls.length, 1, 'Cancel: not sent again');
  assert.equal(r.CAMO.pending, 180, 'the choice stays pending');
  assert.equal(r.CAMO.apply, null);
  pass('OPERATOR_REQUIRED -> Cancel keeps the pending choice');

  // --- 3. compensation math ---
  const map = (p, a, b) => run(`camoGripMap(${JSON.stringify(p)}, ${a}, ${b})`);
  const close = (a, b) => assert.ok(a.every((x, i) => Math.abs(x - b[i]) < 1e-12), JSON.stringify([a, b]));
  close(map([0.3, 0.8], 0, 180), [0.7, 0.2]);
  close(map([0.3, 0.8], 180, 0), [0.7, 0.2]);
  close(map([0.3, 0.8], 180, 180), [0.3, 0.8]);
  close(map([0.3, 0.8], 0, 0), [0.3, 0.8]);
  close(run(`camoGripMap(camoGripMap([0.12, 0.9], 0, 180), 180, 0)`), [0.12, 0.9]);
  close(map([0.5, 0.5], 0, 180), [0.5, 0.5]);
  pass('grip_pixel_norm: x\' = 1 - x, y\' = 1 - y across 0 <-> 180, identity otherwise');

  // R_end_cam: columns are the camera x (image right), y (image down), z (optical axis) in the end frame
  const J = (x) => JSON.parse(JSON.stringify(x)); // same realm, -0 -> 0
  const R = [[0, -1, 0], [0, 0, -1], [1, 0, 0]];
  const R180 = J(run(`camoRec(${JSON.stringify(R)}, 180)`));
  const col = (M, c) => M.map((r) => r[c]);
  assert.deepEqual(col(R180, 2), col(R, 2), 'optical axis unchanged');
  assert.deepEqual(col(R180, 0), J(col(R, 0).map((x) => -x)), 'image right flips');
  assert.deepEqual(col(R180, 1), J(col(R, 1).map((x) => -x)), 'image down flips');
  assert.deepEqual(J(run(`camoRec(camoRec(${JSON.stringify(R)}, 180), 180)`)), R, 'two turns = identity');
  assert.deepEqual(J(run(`camoRec(${JSON.stringify(R)}, 0)`)), R);
  assert.deepEqual(J(run(`camoRec(${JSON.stringify(R)}, 360)`)), R);
  assert.deepEqual(J(run(`camoRec(${JSON.stringify(R)}, -180)`)), R180);
  // a jog "right in the image" maps to the opposite end-frame direction after the turn, so the arm still moves image-right
  const dirEnd = (M, cam) => J(M.map((r) => r[0] * cam[0] + r[1] * cam[1] + r[2] * cam[2]));
  assert.deepEqual(dirEnd(R180, [1, 0, 0]), dirEnd(R, [-1, 0, 0]));
  assert.deepEqual(dirEnd(R180, [0, 1, 0]), dirEnd(R, [0, -1, 0]));
  pass('camera-view jog frame: R * Rz(180) flips image x/y, keeps the optical axis');

  // --- 4. camera generation: box submissions, CAMERA_GENERATION_CHANGED, calibration samples ---
  const g = vm.createContext({ console, assert });
  vm.runInContext(`
    ${['camoDeg', 'camoMixedOf', 'camoFrameGen', 'camoStampGen', 'camoGenBody', 'camoGenChanged', 'camoSampleStale', 'camoCalibSamples', 'camoCalibGuard', 'camoSessionStale', 'camoCaptureBody'].map(fnSource).join('\n')}
    var CAMO = { srv: { effective: 'deg180', applied: 'deg180', revision: 4, state: 'ready', generation: { instance_id: 'i2', frame_seq: 77 } } };
    var avail = true; const camoAvail = () => avail; const camoImageDeg = () => camoDeg(CAMO.srv.applied) ?? 0;
    const t = (k) => k; var toasts = []; const toast = (m, kind) => toasts.push([m, kind]);
    var status = null; const cwSetStatus = (m) => { status = m; }; var renders = 0; const cwRender = () => { renders++; };
    var stopped = 0; const cwStop = () => { stopped++; }; var vreset = 0; const cwvReset = () => { vreset++; };
    var CWZ = { open: true, running: false, step: 'capture', views: [], loaded: null }; var CWV = { tip: null, generation: null };
    var GR = { sel: { label: 'cup' } }; var MS = { state: 'confirm' }; var closed = 0; const msClose = () => { closed++; MS.state = null; }; var gr = 0; const renderGrasp = () => { gr++; };
  `, g);
  const G = (c) => JSON.parse(JSON.stringify(vm.runInContext('(() => {' + c + '})()', g) ?? null));
  assert.deepEqual(G(`return camoFrameGen({ instance_id: 'i2', frame_seq: 75, boxes: [] })`), { instance_id: 'i2', frame_seq: 75, rotation_deg: 180, revision: 4 });
  assert.deepEqual(G(`return camoFrameGen({ instance_id: 'i2', frame_id: 74 })`).frame_seq, 74, 'frame_id when frame_seq is absent');
  assert.deepEqual(G(`return camoFrameGen([])`), { instance_id: 'i2', frame_seq: 77, rotation_deg: 180, revision: 4 }, 'frame without fields: the generation armd reports');
  assert.deepEqual(G(`const h = { get: (k) => ({ 'x-vision-instance-id': 'i2', 'x-vision-frame-seq': '80' })[k] ?? null }; return camoFrameGen(null, h)`).frame_seq, 80);
  assert.deepEqual(G(`const l = camoStampGen([{ label: 'cup' }], { instance_id: 'i2', frame_seq: 70 }); return l.gen`), { instance_id: 'i2', frame_seq: 70, rotation_deg: 180, revision: 4 });
  assert.deepEqual(G(`return camoGenBody({ instance_id: 'i2', frame_seq: 70, rotation_deg: 180 })`), { generation: { instance_id: 'i2', frame_seq: 70 } }, 'body carries {instance_id, frame_seq}');
  assert.deepEqual(G(`return camoGenBody(null)`), { generation: { instance_id: 'i2', frame_seq: 77 } });
  assert.deepEqual(G(`avail = false; const b = camoGenBody(null); avail = true; return b`), {}, 'older armd: no field');
  assert.deepEqual(G(`camoGenChanged(); return [GR.sel, closed, gr]`), [null, 1, 1], 'CAMERA_GENERATION_CHANGED drops the selection: detect again');
  // the grasp and measure submissions use it (source check: the call sites)
  assert.match(html, /box_norm: b, ts_ms: Date\.now\(\), tag: 'cockpit', [^\n]*camoGenBody\(s\.gen\)/);
  assert.match(html, /target: \{ box_norm: b \}, [^\n]*camoGenBody\(MS\.sel\.gen\)/);
  assert.match(html, /api\('\/api\/v1\/grasp\/measure', \{ label: MS\.sel\.label, [^\n]*camoGenBody\(MS\.sel\.gen\)/, 'quick estimate (single-view measure) carries the generation too');
  assert.match(html, /gen: \(S\.detections && S\.detections\.gen\) \|\| null/);
  assert.match(html, /if \(code === 'CAMERA_GENERATION_CHANGED' && typeof camoGenChanged === 'function'\) camoGenChanged\(\)/);
  pass('box submissions carry the frame generation; CAMERA_GENERATION_CHANGED drops the selection');

  // calibration: a generation change mid-calibration drops the captured views
  const v1 = { instance_id: 'i2', frame_seq: 70, rotation_deg: 180, revision: 4 };
  assert.equal(G(`CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); return CWZ.views.length`), 1, 'same generation: kept');
  assert.deepEqual(G(`CAMO.srv.generation = { instance_id: 'i3', frame_seq: 2 }; camoCalibGuard(); return [CWZ.views.length, CWZ.step, status, vreset, toasts.length]`), [0, 'place', 'camo.cw.dropped', 1, 1], 'new vision instance: views dropped with a message');
  assert.equal(G(`CAMO.srv.generation = { instance_id: 'i2', frame_seq: 90 }; CAMO.srv.revision = 5; CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); return CWZ.views.length`), 0, 'revision change: dropped');
  assert.equal(G(`CAMO.srv.revision = 4; CAMO.srv.state = 'restarting'; CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); CAMO.srv.state = 'ready'; return CWZ.views.length`), 0, 'camera restarting: dropped');
  assert.equal(G(`CWZ.running = true; CWZ.views = [{ generation: ${JSON.stringify({ ...v1, rotation_deg: 0 })} }]; camoCalibGuard(); CWZ.running = false; return [CWZ.views.length, stopped]`).join(), '0,1', 'orientation change during a run stops it');
  assert.equal(G(`CWV.tip = { ok: true }; CWV.generation = ${JSON.stringify({ ...v1, instance_id: 'old' })}; camoCalibGuard(); return [CWV.generation, vreset]`)[0], null, 'fingertip sample of another instance: reset');
  assert.equal(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, instance_id: 'gone', revision: 1 })}, loaded: true }]; camoCalibGuard(); return CWZ.views.length`), 1, 'loaded session: checked by orientation only');
  // Load from device: a session captured in the other orientation is refused (no stamp = 0°)
  assert.equal(G(`return camoSessionStale({ views: [{ generation: { rotation_deg: 0 } }] })`), true);
  assert.equal(G(`return camoSessionStale({ views: [{}] })`), true, 'legacy session (0°) while the image is 180°');
  assert.equal(G(`return camoSessionStale({ views: [{ generation: { rotation_deg: 180 } }] })`), false);
  assert.match(html, /if \(typeof camoSessionStale === 'function' && camoSessionStale\(s\)\) throw new Error\(t\('ec\.capture_stale'\)\)/);
  // apply body: the samples' orientation, never the current one
  assert.deepEqual(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, rotation_deg: 0 })} }, { generation: ${JSON.stringify({ ...v1, rotation_deg: 0, frame_seq: 71 })} }]; CWV.tip = null; return camoCaptureBody({ K: 1 })`),
    { K: 1, capture: { rotation_deg: 0, generations: [{ instance_id: 'i2', frame_seq: 70 }, { instance_id: 'i2', frame_seq: 71 }] } });
  // CO-D2: every sample's generation is listed (loaded views + live fingertip: mixed instances at one orientation are
  // valid, armd derives the stamp from its instance record)
  assert.deepEqual(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, instance_id: 'old', rotation_deg: 0 })}, loaded: true }]; CWV.tip = { ok: true }; CWV.generation = ${JSON.stringify({ ...v1, rotation_deg: 0 })}; return camoCaptureBody({}).capture.generations`),
    [{ instance_id: 'old', frame_seq: 70 }, { instance_id: 'i2', frame_seq: 70 }]);
  assert.match(html, /return \{ markers, G: calGripper\(pos\), [^\n]*generation: camoFrameGen\(data\)/, 'views carry their generation');
  assert.match(html, /CWV\.generation = camoFrameGen\(null, r\.headers\)/, 'fingertip snapshots carry their generation');
  pass('calibration: samples carry generation, a change drops views, stale device sessions refused, apply sends the samples\' stamp');

  // grip write stamp, jog paths, texts
  assert.match(html, /grip_pixel_norm: \(st \? camoGripStore\(pt\) : pt\)[^\n]*capture_rotation_deg: camoGripStamp\(\)/, 'graspSetGrip sends capture_rotation_deg');
  // WASM camera-frame jog (amendment 4: armd's r_end_cam and frame-2 twists stay in the mount frame): exactly one turn
  const w = vm.createContext({ console });
  vm.runInContext(`
    ${['camoRec', 'wjRpyR', 'wjCamR', 'wjHorizFwd', 'wjTwist'].map(fnSource).join('\n')}
    ${lineFn('camoViewSign')}${lineFn('camoTwistToMount')}
    var deg = 0; const camoViewDeg = () => deg;
    var WJ = { caps: { linear_mps: 0.1, angular_rps: 0.5 }, body: { snapshot: { r_end_cam: [[0, -1, 0], [0, 0, -1], [1, 0, 0]] } } };
    const viewActive = () => true, wjSimpleTurn = () => false, wjBaseAxis = () => ({ x: 0, y: 0, zSign: 1 });
    // what the page sends: wjTwist, then the frame-2 conversion at the call site
    var send = (v, tcp, d, rec) => { deg = d; WJ.body.snapshot.r_end_cam = rec; let { frame, tw } = wjTwist(v, tcp); if (frame === 2) tw = camoTwistToMount(tw); return { frame, tw: tw.map((x) => x + 0) }; };
  `, w);
  const W = (c) => JSON.parse(JSON.stringify(vm.runInContext(c, w)));
  const rec = [[0, -1, 0], [0, 0, -1], [1, 0, 0]], tcp = [0.25, 0, 0.2, 0, Math.PI / 2, 0];
  const near = (a, b, msg) => assert.ok(a.every((x, i) => Math.abs(x - b[i]) < 1e-12), msg + ' ' + JSON.stringify([a, b]));
  // no r_end_cam: the twist is in camera-frame terms; image-left at 180 = mount-right (one turn), at 0 unchanged
  const left0 = W(`send({ x: 0, y: 1, z: 0, p: 0, r: 0 }, null, 0, null)`), left180 = W(`send({ x: 0, y: 1, z: 0, p: 0, r: 0 }, null, 180, null)`);
  assert.equal(left0.frame, 2);
  near(left180.tw, [-left0.tw[0], -left0.tw[1], left0.tw[2], -left0.tw[3], -left0.tw[4], left0.tw[5]], 'image-left at 180 = turned once');
  const look0 = W(`send({ x: 0, y: 0, z: 0, p: 1, r: 1 }, null, 0, null)`), look180 = W(`send({ x: 0, y: 0, z: 0, p: 1, r: 1 }, null, 180, null)`);
  near(look180.tw, [0, 0, 0, -look0.tw[3], -look0.tw[4], 0], 'look rates turned once');
  // with r_end_cam: lift is world up (no turn), forward along the optical axis (no turn), image-left turned once
  const lift0 = W(`send({ x: 0, y: 0, z: 1, p: 0, r: 0 }, ${JSON.stringify(tcp)}, 0, ${JSON.stringify(rec)})`);
  const lift180 = W(`send({ x: 0, y: 0, z: 1, p: 0, r: 0 }, ${JSON.stringify(tcp)}, 180, ${JSON.stringify(rec)})`);
  near(lift180.tw, lift0.tw, 'world-up lift: same mount twist at 0 and 180');
  const fl0 = W(`send({ x: 1, y: 1, z: 0, p: 0, r: 0 }, ${JSON.stringify(tcp)}, 0, ${JSON.stringify(rec)})`);
  const fl180 = W(`send({ x: 1, y: 1, z: 0, p: 0, r: 0 }, ${JSON.stringify(tcp)}, 180, ${JSON.stringify(rec)})`);
  near(fl180.tw, [-fl0.tw[0], -fl0.tw[1], fl0.tw[2], 0, 0, 0], 'image-left turned once, forward kept');
  // a second turn would cancel: with deg 360 nothing turns
  near(W(`send({ x: 0, y: 1, z: 0, p: 0, r: 0 }, null, 360, null)`).tw, left0.tw, '360 = none');
  assert.match(html, /if \(frame === 2 && typeof camoTwistToMount === 'function'\) tw = camoTwistToMount\(tw\)/);
  assert.match(html, /rem: s \* rad \* ls/, 'look taps steer in the image frame');
  assert.match(html, /let wp = inp\.v\.p \* ls, wr = inp\.v\.r \* ls/, 'continuous look steers in the image frame');
  assert.doesNotMatch(html, /frame: 'camera'/, 'the page sends no move_relative(frame="camera") (armd converts that one)');
  assert.match(html, /CFG\.view\.Rec = typeof camoRec !== 'function' \? R : camoViewReady\(\) \? camoRec\(R, camoViewDeg\(\)\) : null/, 'browser-IK view jog: one conversion (imageDeg - mount stamp), null unless ready');
  assert.match(html, /const errWhy = \(code\) => \(code === 'CAMERA_ORIENTATION_UNSUPPORTED' && typeof camoUnsupportedWhy === 'function' \? camoUnsupportedWhy\(\)/);
  assert.match(html, /id="camo-banner" role="alert"/);
  const enGrp = html.slice(html.indexOf('/* Camera image orientation (ux-spec'));
  assert.doesNotMatch(enGrp.slice(0, enGrp.indexOf('});')), /'camo\.state\.(mirrored|flipped)': '(mirrored|flipped)'/, 'no enum spellings as labels');
  assert.match(html, /st\.className = 'calib-live vh'; txt = camoProgressText\(v\)/, 'progress stays in the live region while applying');
  pass('grip write stamp, WASM jog: one turn at 180 / none at 0 (amendment 4), browser jog one conversion, flipped UNSUPPORTED text, alert banner, labels, progress live region');

  // --- 5. CO-D2: camera-view jog fence, unconfirmed calibration, translated errors ---
  const r5 = vm.createContext({ console, assert, JSON, Promise });
  vm.runInContext(`
    ${['camoDeg', 'camoGripMap', 'camoViewReady', 'camoCandidates', 'camoCandidatesSame', 'camoPost', 'camoConfirm'].map(fnSource).join('\n')}
    ${constSource('CAMO_PATH')}
    var avail = true; const camoAvail = () => avail;
    var CAMO = { srv: { state: 'ready', applied: 'deg180', effective: 'deg180', code: null, generation: { instance_id: 'i2', frame_seq: 5 } }, apply: null };
    const camoImageDeg = () => camoDeg(CAMO.srv.applied) ?? 0;
    var GR = { setup: { grip_pixel_norm: [0.3, 0.8] } };
    var toasts = []; const toast = (m) => toasts.push(m); const t = (k) => k; var gets = 0; const camoGet = () => { gets++; };
    const graspLoadSetup = () => Promise.resolve(); var flushes = 0; const camoFlush = () => { flushes++; };
    var calls = [], replies = [], dialogs = 0, unlock = true;
    const fetch = async (path, init) => { calls.push([path, JSON.parse(init.body)]); const r = replies.shift(); return { ok: r.status < 300, status: r.status, json: async () => r.body }; };
    const opRequire = async () => { dialogs++; return unlock; };
  `, r5);
  const R5 = (c) => JSON.parse(JSON.stringify(vm.runInContext('(() => {' + c + '})()', r5) ?? null));
  assert.equal(R5(`return camoViewReady()`), true, 'ready generation at 180');
  for (const [c, why] of [
    [`CAMO.srv.state = 'restarting'`, 'restarting'], [`CAMO.srv.applied = null`, 'applied null'], [`CAMO.srv.applied = 'mirrored'`, 'mirrored'],
    [`CAMO.apply = { target: 0 }`, 'apply in progress'], [`CAMO.srv.code = 'CALIBRATION_ORIENTATION_UNCONFIRMED'`, 'unconfirmed'],
    [`CAMO.srv.generation = { instance_id: null, frame_seq: null }`, 'no generation yet']]) {
    assert.equal(R5(`const keep = JSON.stringify([CAMO.srv, CAMO.apply]); ${c}; const r = camoViewReady(); [CAMO.srv, CAMO.apply] = JSON.parse(keep); return r`), false, why);
  }
  assert.equal(R5(`avail = false; CAMO.srv.state = 'failed'; const r = camoViewReady(); avail = true; CAMO.srv.state = 'ready'; return r`), true, 'no capability: camera-view jog as before');
  // camMountNow: Rec null unless ready, else turned once
  const cm = vm.createContext({ console });
  vm.runInContext(`
    var CFG = { view: { camFlip: false, camRotDeg: 0, qEndCam: null, Rec: 'x' } }; var ready = true;
    const VIK = { camMount: () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]] }; const toModel6 = (q) => q; const restJoints = () => [];
    const camoViewReady = () => ready; const camoViewDeg = () => 180;
    ${fnSource('camoRec')}
    ${constSource('camMountNow')}
  `, cm);
  assert.deepEqual(JSON.parse(JSON.stringify(vm.runInContext('camMountNow(); CFG.view.Rec', cm))).map((r) => r.map((x) => x + 0)), [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]);
  assert.equal(vm.runInContext('ready = false; camMountNow(); CFG.view.Rec', cm), null, 'not ready: Rec null');
  // browser-IK path refuses on null (tap and stick), WASM guard and active gesture refuse
  assert.match(html, /if \(!CFG\.view\.Rec\) \{ toast\(t\('camo\.jog\.off'\), 'warn'\); return; \}/, 'browser IK tap refuses');
  assert.match(html, /if \(!CFG\.view\.Rec\) \{ C\.wq = \[0, 0\]; if \(motion\) \{ cartSync\(pos\); C\.tailUntil = 0; C\.status = 'blocked'; C\.msg = 'camo\.jog\.off'; return; \} \}/, 'browser IK stick refuses');
  assert.match(html, /if \(viewActive\(\) && typeof camoViewReady === 'function' && !camoViewReady\(\)\) \{ wjEnd\('stopped'\); wjReason\('camo\.jog\.off'\); return; \}/, 'WASM active gesture ends');
  const wg = vm.createContext({ console });
  vm.runInContext(`
    ${fnSource('wjGuard')}
    var WJ = { load: 'ready', endedAt: null, modelRev: 1 }; var S = { leaseGeneration: 1, epoch: 1, ws: { readyState: 1 }, presetRunning: false };
    const leaseModalOrPending = () => false, isLive = () => true, obsFresh = () => true, canMove = () => true, gcOn = () => false, wjStopOutstanding = () => false;
    var view = true, ready = false; const viewActive = () => view; const camoViewReady = () => ready;
    var o = { model_rev: 1, jog_gen: 1, stop_generation: 1 };
  `, wg);
  assert.equal(vm.runInContext('wjGuard(o)', wg), 'camo.jog.off', 'WASM view jog refuses while not ready');
  assert.equal(vm.runInContext('ready = true; wjGuard(o)', wg), '');
  assert.equal(vm.runInContext('ready = false; view = false; wjGuard(o)', wg), '', 'base frame (Expert) still moves');
  assert.match(html, /const ls = typeof camoViewSign === 'function' \? camoViewSign\(\) : 1; \/\/ look in the image frame\n  let wp = v\.p \* ls, wr = v\.r \* ls;/, 'browser-IK look stick in the image frame');
  assert.match(html, /C\.wq\[ax === 'p' \? 0 : 1\] \+= ls \* s \* n \/ DEG/, 'browser-IK look taps in the image frame');
  pass('CO-D2 jog fence: camoViewReady, camMountNow null unless ready, both jog paths refuse; browser-IK look in the image frame');

  // unconfirmed calibration: the two candidate grip points, confirm with operator retry
  assert.deepEqual(R5(`return camoCandidates()`).map((c) => [c.n, c.rot, c.p.map((x) => +x.toFixed(6))]), [[1, 180, [0.3, 0.8]], [2, 0, [0.7, 0.2]]]);
  assert.equal(R5(`return camoCandidatesSame(camoCandidates())`), false);
  assert.equal(R5(`GR.setup.grip_pixel_norm = [0.5, 0.5]; const r = camoCandidatesSame(camoCandidates()); GR.setup.grip_pixel_norm = [0.3, 0.8]; return r`), true, 'centre: undecidable, recalibrate only');
  await vm.runInContext(`replies.push({ status: 403, body: { code: 'OPERATOR_REQUIRED' } }, { status: 200, body: {} }); camoConfirm(0)`, r5);
  assert.deepEqual(R5(`return [calls, dialogs, gets, toasts]`), [[['/api/v1/vision/orientation/confirm', { calibration_rotation: 0 }], ['/api/v1/vision/orientation/confirm', { calibration_rotation: 0 }]], 1, 1, ['camo.unc.ok']]);
  await vm.runInContext(`unlock = false; calls.length = 0; replies.push({ status: 403, body: { code: 'OPERATOR_REQUIRED' } }); camoConfirm(180)`, r5);
  assert.deepEqual(R5(`return [calls.length, CAMO.uncErr]`), [1, 'OPERATOR_REQUIRED'], 'Cancel: not sent again, reason shown');
  // view + gate + banner wiring
  run(`reset('deg180', 1); snap('deg180', 1, { code: 'CALIBRATION_ORIENTATION_UNCONFIRMED' }); assert.equal(view().state, 'unconfirmed');`);
  assert.match(html, /if \(CAMO\.srv\.code === 'CALIBRATION_ORIENTATION_UNCONFIRMED'\) return t\('camo\.unc\.gate'\)/);
  assert.match(html, /CALIBRATION_ORIENTATION_UNCONFIRMED: 'camo\.unc\.gate'/);
  pass('unconfirmed calibration: state, two candidate markers (or recalibrate only), confirm {calibration_rotation} with operator retry, gate');

  // every contract code has words in both languages (restart and write errors are never shown as raw codes)
  for (const c of ['INVALID_CAMERA_ORIENTATION', 'OPERATOR_REQUIRED', 'MOTION_BUSY', 'CAMERA_ORIENTATION_BUSY', 'VISION_UNAVAILABLE', 'CAMERA_CONFIG_WRITE_FAILED',
    'CAMERA_CONFIG_DURABILITY_UNKNOWN', 'VISION_BUSY', 'VISION_RESTART_TIMEOUT', 'CONNECTION', 'VISION_TOO_OLD', 'CALIBRATION_ORIENTATION_UNCONFIRMED', 'other']) {
    assert.equal((html.match(new RegExp(`'camo\\.e\\.${c}': '`, 'g')) || []).length, 2, 'EN + ZH camo.e.' + c);
  }
  assert.match(html, /function camoErrText\(code\) \{ const k = 'camo\.e\.' \+ code; return I18N\.zh\[k\] !== undefined \? t\(k\) : t\('camo\.e\.other', \{ c: code \}\); \}/);
  pass('restart / write error codes translated (EN + ZH), unknown codes worded');

  // capability gate: the module code is wired through typeof guards, older armd hides everything
  assert.match(html, /\$\('btn-sset'\)\.hidden = !colAvail\(\) && !toolsAvail\(\) && !\(typeof camoAvail === 'function' && camoAvail\(\)\)/);
  assert.match(html, /const camoAvail = \(\) => !!\(S\.caps && S\.caps\.camera_orientation\)/);
  for (const id of ['camo-set', 'gset-camo', 'camo-chip', 'camo-banner', 'vhint-camo']) assert.match(html, new RegExp(`id="${id}"[^>]*hidden`), id + ' hidden by default');
  pass('capability camera_orientation gates every entry point');

  // i18n: every camo.* key in both languages
  const keys = (lang) => new Set([...html.matchAll(new RegExp(`Object\\.assign\\(I18N\\.${lang}, \\{[\\s\\S]*?\\n\\}\\);`, 'g'))].flatMap((m) => [...m[0].matchAll(/'(camo\.[^']+)'/g)].map((x) => x[1])));
  const en = keys('en'), zh = keys('zh');
  assert.ok(en.size > 40);
  assert.deepEqual([...en].sort(), [...zh].sort());
  const used = new Set([...html.matchAll(/t\('(camo\.[a-z.]+)'[,)]/g)].map((m) => m[1]));
  for (const k of used) assert.ok(en.has(k), 'missing key ' + k);
  pass('i18n: EN and ZH keys match, every used key exists');

  console.log(`${passed} passed`);
})().catch((e) => { console.error(e); process.exit(1); });
