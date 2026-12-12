// Run with node; unit-checks the cockpit's camera image orientation module (cockpit/panels/vision/camera_orientation.js)
// against the API contract (amendments 1-6; CO-D3: no 0 <-> 180 conversion):
// 1. state machine: idle, pending, applying (save -> restart -> new generation ready -> first image), success, deadline
//    from armd's deadline_ms, write failed / durability unknown, busy (live action, MOTION_BUSY race,
//    CAMERA_ORIENTATION_BUSY, VISION_BUSY), mixed, changed elsewhere, a newer revision superseding ours, Restart camera;
//    negatives: out-of-order snapshots (seq, revision, frame_seq);
// 2. OPERATOR_REQUIRED -> operator dialog -> the POST is sent again after the unlock (once), not after Cancel;
// 3. CO-D3: no conversion code left (grip marker, browser-IK and WASM camera-frame jog as armd sends them);
// 4. camera generation: box submissions (frame provenance only, no cached fallback), CAMERA_GENERATION_CHANGED,
//    calibration samples (a change drops the views, fingertip set from one instance, device sessions of another
//    orientation refused, apply lists the samples' generations);
// 5. camera-view jog fence (restart, mirrored, calibration mismatch) on both jog paths, view change drops goals and
//    gestures, the mismatch state with Recalibrate / Turn image back, error codes worded.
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
  ${['camoDeg', 'camoMixedOf', 'camoFixKeep', 'camoActionKind', 'camoCal', 'camoOlder', 'camoGenReady', 'camoReduce', 'camoView'].map(fnSource).join('\n')}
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
  v = view(); assert.equal(v.state, 'busy'); assert.equal(v.why, 'vision', 'VISION_BUSY is its own message, not a write failure');
  ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'CALIBRATION_BUSY', status: 409 });
  v = view(); assert.equal(v.state, 'busy'); assert.equal(v.why, 'calib', 'CALIBRATION_BUSY (camera-setup reservation) is busy, not a write failure');`);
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
  assert.equal(m.pending, null, 'pending cleared');
  assert.deepEqual(m.out.map((e) => e.toast), ['ext'], 'the console set the value the user chose: no "not applied"');
  assert.equal(view().state, 'applying', 'external restart shows the camera restarting');
  snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 1) });
  let v = view(); assert.equal(v.state, 'ext'); assert.equal(v.dropped, undefined);
  // a pending 180 and the console sets a mirrored image: that choice was not applied
  reset(); ev({ type: 'select', deg: 180 }); snap('mirrored', 2);
  assert.deepEqual(m.out.map((e) => e.toast), ['drop', 'ext']); assert.equal(m.result.d, 180);
  reset(); snap('deg180', 2); v = view(); assert.equal(v.state, 'ext'); assert.equal(v.cur, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['ext']);
  reset(); snap('deg0', 2); assert.equal(view().state, 'idle'); assert.equal(m.out.length, 0, 'same orientation: no visible change');`);
pass('changed elsewhere: segment follows, note, ext.drop only when the choice differs from the new value, toast');

run(`applied();
  snap('deg0', 3, { applied: null, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result.kind, 'drop'); assert.equal(m.result.d, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['drop']);
  reset(); ev({ type: 'post', target: 180 }); snap('deg0', 5); ev({ type: 'postOk', revision: 2, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result.kind, 'drop');
  reset(); ev({ type: 'post', target: 0 }); ev({ type: 'postOk', revision: 1, state: 'ready' }); assert.equal(view().state, 'idle');
  // our apply superseded by another writer that set the same value: no loss
  applied(); snap('deg180', 3, { applied: null, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result, null); assert.deepEqual(m.out.map((e) => e.toast), ['ext']);`);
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

  // --- 3. CO-D3: no 0 <-> 180 conversion anywhere in the page ---
  for (const name of ['camoGripMap', 'camoRec', 'camoViewDeg', 'camoViewSign', 'camoTwistToMount', 'camoGripView', 'camoGripStore', 'camoConfirm', 'camoCandidates'])
    assert.doesNotMatch(html, new RegExp('function ' + name + '\\(|const ' + name + ' ='), name + ' removed');
  assert.doesNotMatch(html, /orientation\/confirm|qEndCamRot|CALIBRATION_ORIENTATION_UNCONFIRMED/, 'no confirm call, no mount stamp conversion, no unconfirmed state');
  assert.match(html, /const gp = GR\.camDown !== true && GR\.setup && GR\.setup\.grip_pixel_norm;/, 'grip marker shows the stored point as is');
  assert.match(html, /gsetWrite\(\{ grip_pixel_norm: pt\.map\(\(v\) => Math\.round\(v \* 10000\) \/ 10000\) \}, gen\)/, 'grip write unconverted');
  assert.match(html, /return R\.map\(\(row\) => \[0, 1, 2\]\.map\(\(j\) => row\[0\] \* rec\[0\]\[j\] \+ row\[1\] \* rec\[1\]\[j\] \+ row\[2\] \* rec\[2\]\[j\]\)\);/, 'WASM r_end_cam as armd sends it');
  pass('CO-D3: grip marker, browser-IK and WASM camera-frame jog unconverted; no confirm / unconfirmed');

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
  assert.deepEqual(G(`return camoFrameGen({ instance_id: 'i2', frame_id: 74 })`).frame_seq, null, 'never frame_id for frame_seq (fix 7: 10)');
  assert.deepEqual(G(`return camoFrameGen([])`), { instance_id: null, frame_seq: null, rotation_deg: 180, revision: 4 }, 'frame without fields: no provenance (no cached fallback)');
  assert.deepEqual(G(`const h = { get: (k) => ({ 'x-vision-instance-id': 'i2', 'x-vision-frame-seq': '80' })[k] ?? null }; return camoFrameGen(null, h)`).frame_seq, 80);
  assert.deepEqual(G(`return camoFrameGen({ instance_id: 'x', frame_seq: 1 }, { get: () => null })`).instance_id, null, 'snapshot: armd headers only, body fields ignored');
  assert.deepEqual(G(`return camoFrameGen(null, { get: () => null })`).instance_id, null, 'snapshot without headers: none');
  assert.deepEqual(G(`const l = camoStampGen([{ label: 'cup' }], { instance_id: 'i2', frame_seq: 70 }); return l.gen`), { instance_id: 'i2', frame_seq: 70, rotation_deg: 180, revision: 4 });
  assert.deepEqual(G(`return camoGenBody({ instance_id: 'i2', frame_seq: 70, rotation_deg: 180 })`), { generation: { instance_id: 'i2', frame_seq: 70 } }, 'body carries {instance_id, frame_seq}');
  assert.deepEqual(G(`return camoGenBody(null)`), {}, 'no frame provenance: untagged');
  assert.deepEqual(G(`return camoGenBody({ instance_id: null, frame_seq: null })`), {}, 'frame without instance: untagged');
  assert.deepEqual(G(`avail = false; const b = camoGenBody(null); avail = true; return b`), {}, 'older armd: no field');
  assert.deepEqual(G(`camoGenChanged(); return [GR.sel, closed, gr]`), [null, 1, 1], 'CAMERA_GENERATION_CHANGED drops the selection: detect again');
  // the grasp and measure submissions use it (source check: the call sites)
  assert.match(html, /box_norm: b, ts_ms: Date\.now\(\), tag: 'cockpit', [^\n]*camoGenBody\(s\.gen\)/);
  assert.match(html, /target: \{ box_norm: b \}, [^\n]*camoGenBody\(MS\.sel\.gen\)/);
  assert.match(html, /api\('\/api\/v1\/grasp\/measure', \{ label: MS\.sel\.label, [^\n]*camoGenBody\(MS\.sel\.gen\)/, 'quick estimate (single-view measure) carries the generation too');
  assert.match(html, /gen: \(S\.detections && S\.detections\.gen\) \|\| null/);
  assert.match(html, /if \(\(code === 'CAMERA_GENERATION_CHANGED' \|\| code === 'CAMERA_GENERATION_REQUIRED'\) && typeof camoGenChanged === 'function'\) camoGenChanged\(\)/, 'GENERATION_CHANGED / REQUIRED drop the selection');
  assert.match(html, /CAMERA_GENERATION_REQUIRED: 'ec\.gen_required'/, 'CAMERA_GENERATION_REQUIRED worded (fix 5 C)');
  pass('box submissions carry the frame generation; CAMERA_GENERATION_CHANGED drops the selection');

  // calibration: a generation change mid-calibration drops the captured views
  const v1 = { instance_id: 'i2', frame_seq: 70, rotation_deg: 180, revision: 4 };
  assert.equal(G(`CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); return CWZ.views.length`), 1, 'same generation: kept');
  assert.deepEqual(G(`CAMO.srv.generation = { instance_id: 'i3', frame_seq: 2 }; camoCalibGuard(); return [CWZ.views.length, CWZ.step, status, vreset, toasts.length]`), [0, 'place', 'camo.cw.dropped', 1, 1], 'new vision instance: views dropped with a message');
  assert.equal(G(`CAMO.srv.generation = { instance_id: 'i2', frame_seq: 90 }; CAMO.srv.revision = 5; CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); return CWZ.views.length`), 0, 'revision change: dropped');
  assert.equal(G(`CAMO.srv.revision = 4; CAMO.srv.state = 'restarting'; CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; camoCalibGuard(); CAMO.srv.state = 'ready'; return CWZ.views.length`), 0, 'camera restarting: dropped');
  assert.equal(G(`CWZ.running = true; CWZ.views = [{ generation: ${JSON.stringify({ ...v1, rotation_deg: 0 })} }]; camoCalibGuard(); CWZ.running = false; return [CWZ.views.length, stopped]`).join(), '0,1', 'orientation change during a run stops it');
  assert.equal(G(`CWV.tip = { ok: true }; CWV.tipGens = [${JSON.stringify({ ...v1, instance_id: 'old' })}]; camoCalibGuard(); return [CWV.tipGens, vreset]`)[0], null, 'fingertip sample of another instance: reset');
  assert.equal(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, instance_id: 'gone', revision: 1 })}, loaded: true }]; camoCalibGuard(); return CWZ.views.length`), 1, 'loaded session: checked by orientation only');
  // Load from device: a session captured in the other orientation is refused (no stamp = 0°)
  assert.equal(G(`return camoSessionStale({ orientation: 0, views: [{}] })`), true);
  assert.equal(G(`return camoSessionStale({ views: [{}] })`), true, 'legacy session (0°) while the image is 180°');
  assert.equal(G(`return camoSessionStale({ orientation: 180, views: [{}] })`), false, 'orientation armd persisted in the session');
  assert.match(html, /if \(typeof camoSessionStale === 'function' && camoSessionStale\(s\)\) throw new Error\(t\('ec\.capture_stale'\)\)/);
  // apply body: the samples' orientation, never the current one
  assert.deepEqual(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, rotation_deg: 0 })} }, { generation: ${JSON.stringify({ ...v1, rotation_deg: 0, frame_seq: 71 })} }]; CWV.tip = null; return camoCaptureBody({ K: 1 })`),
    { K: 1, capture: { orientation: 0, generations: [{ instance_id: 'i2', frame_seq: 70 }, { instance_id: 'i2', frame_seq: 71 }] } });
  // CO-D2: every sample's generation is listed (loaded views + live fingertip: mixed instances at one orientation are
  // valid, armd derives the stamp from its instance record)
  assert.deepEqual(G(`CWZ.views = [{ generation: ${JSON.stringify({ ...v1, instance_id: 'old', rotation_deg: 0 })}, loaded: true }]; CWV.tip = { ok: true }; CWV.tipGens = [${JSON.stringify({ ...v1, rotation_deg: 0 })}]; return camoCaptureBody({}).capture.generations`),
    [{ instance_id: 'old', frame_seq: 70 }, { instance_id: 'i2', frame_seq: 70 }]);
  assert.match(html, /return \{ markers, G: calGripper\(pos\), [^\n]*generation: camoFrameGen\(data\)/, 'views carry their generation');
  // fingertip (CO-D4 R6, codex review 4 C2): every contributing frame carries its JPEG's producer provenance and the set
  // is validated before the tip is solved
  assert.match(html, /const gen = typeof camoFrameGen === 'function' && camoAvail\(\) \? camoFrameGen\(null, r\.headers\) : null;/);
  assert.equal(G(`const h = { get: (k) => ({ 'x-camera-epoch': '7', 'x-vision-instance-id': 'i2', 'x-vision-frame-seq': '3' })[k] ?? null }; return camoFrameGen(null, h).epoch`), 7, 'X-Camera-Epoch read from the snapshot as a number (armd: u64)');
  assert.equal(G(`return camoFrameGen(null, { get: (k) => ({ 'x-camera-epoch': 'x7' })[k] ?? null }).epoch`), null, 'non-numeric epoch: absent');
  assert.equal(G(`return camoFrameGen(null, { get: () => null }).epoch`), null);
  assert.deepEqual(G(`const h = { get: (k) => ({ 'x-camera-epoch': '9', 'x-camera-instance-id': 'i5' })[k] ?? null }; const g = camoFrameGen(null, h); return [g.instance_id, g.epoch]`), ['i5', 9], 'X-Camera-Instance-Id (armd d9b460e6)');
  assert.match(html, /frames\.push\(\{ key: f\.key, points: d\.points, gen: f\.gen \}\)/, 'each frame keeps its own generation');
  assert.match(html, /if \(typeof camoTipFramesOk === 'function' && !camoTipFramesOk\(frames\.map\(\(f\) => f\.gen\)\)\) \{ CWV\.tip = \{ ok: false, why: 'gen' \}/, 'validated before measureTip');
  vm.runInContext(fnSource('camoTipFramesOk'), g);
  const fg = (i, s, e = 7) => ({ instance_id: i, frame_seq: s, rotation_deg: 180, epoch: e });
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([fg('i2', 1), fg('i2', 2), fg('i2', 3)])})`), true);
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([fg('i2', 1), fg('i3', 1, 8)])})`), false, 'two camera epochs (restart mid-collection)');
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([fg('i2', 1), fg('i2', 2, null)])})`), false, 'a frame without X-Camera-Epoch');
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([fg('i2', 1), fg(null, null, 7)])})`), false, 'a frame without the instance (fix 5 F: instance + epoch)');
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([fg('i2', 1), fg('i3', 2)])})`), false, 'one epoch but two instances');
  assert.equal(G(`return camoTipFramesOk(${JSON.stringify([{ ...fg('i2', 1), rotation_deg: 0 }])})`), false, 'another orientation');
  assert.equal(G(`return camoTipFramesOk([])`), false);
  // apply: every fingertip frame's generation is listed with the views
  assert.deepEqual(G(`CWZ.views = [{ generation: ${JSON.stringify(v1)} }]; CWV.tip = { ok: true }; CWV.tipGens = ${JSON.stringify([fg('i2', 5), fg('i2', 6)])}; const b = camoCaptureBody({}); CWV.tip = null; return b.capture`),
    { orientation: 180, generations: [{ instance_id: 'i2', frame_seq: 70 }, { instance_id: 'i2', camera_epoch: 7, kind: 'snapshot' }] }, 'fingertip snapshots as {instance_id, camera_epoch, kind} (amendment 10), one per epoch');
  assert.deepEqual(G(`CWZ.views = [{ generation: { instance_id: null, frame_seq: null, rotation_deg: 180 } }, { generation: ${JSON.stringify({ ...v1 })} }]; CWV.tip = null; return camoCaptureBody({}).capture.generations`), [{ instance_id: null, frame_seq: null }, { instance_id: 'i2', frame_seq: 70 }], 'a sample without provenance is listed as such (armd refuses; no silent filtering)');
  assert.deepEqual(G(`CWZ.views = [{}, { generation: ${JSON.stringify(v1)} }, {}]; CWV.tip = null; return camoCaptureBody({}).capture`),
    { orientation: 180, generations: [{ instance_id: null, frame_seq: null }, { instance_id: 'i2', frame_seq: 70 }, { instance_id: null, frame_seq: null }] }, 'views without any generation field are sent too, one entry each (fix 6)');
  // fix 5 D: every calibration-apply body (wizard dry-run / apply, fingertip previews on both paths, hover resume
  // dry-run) goes through one provenance builder
  assert.equal((html.match(/commandRPC\('\/api\/v1\/calibration\/apply', /g) || []).length, 7, 'seven apply call sites');
  assert.equal((html.match(/commandRPC\('\/api\/v1\/calibration\/apply', (cwCaptureBody\(|\{ \.\.\.cwApplyBody\(\))/g) || []).length, 6, 'previews + resume through cwCaptureBody, wizard dry-run through cwApplyBody');
  assert.match(html, /CWZ\.applied = await commandRPC\('\/api\/v1\/calibration\/apply', \{ \.\.\.body, dry_run: false \}[^\n]*\n/);
  assert.match(html, /const body = cwApplyBody\(\);/);
  assert.match(html, /const cwApplyBody = \(\) => cwCaptureBody\(/);
  assert.match(html, /function cwCaptureBody\(b\) \{ return typeof camoCaptureBody === 'function' \? camoCaptureBody\(b\) : b; \}/);
  // fix 7 (8): hover bodies carry the board capture's generation at the root; a view change drops the pending plan
  assert.match(html, /return \{ \.\.\.\(typeof camoGenBody === 'function' \? camoGenBody\(gen\) : \{\}\), candidate_fingerprint: CWV\.fp,/);
  assert.match(html, /function cwvBody\(points, gen = CWV\.base && CWV\.base\.generation\)/);
  assert.match(html, /body = \{ resume, candidate_fingerprint: CWV\.fp, \.\.\.\(typeof camoGenBody === 'function' \? camoGenBody\(b\.generation\) : \{\}\) \};/);
  assert.match(html, /body = cwvBody\(cp\.points\); \/\/ the plan's board capture \(CWV\.base\)/, 'confirm hover: the plan board generation (executed below)');
  assert.match(html, /q: cwModelQ\(v\.joints\), generation: v\.generation \|\| null \};/, 'board capture keeps its generation');
  vm.runInContext(fnSource('camoViewChanged'), g);
  assert.deepEqual(G(`CWV.plan = { points: [] }; CWV.base = { generation: {} }; camoViewChanged(); return [CWV.plan, CWV.base]`), [null, null], 'pending hover plan dropped on a view change');
  // fix 7 (9): tracking moves box and generation together; an instance change drops the selection
  const tr = vm.createContext({ console, performance });
  vm.runInContext(`${fnSource('graspTrack')}
    const graspIou = (a, b) => { const x0 = Math.max(a[0], b[0]), y0 = Math.max(a[1], b[1]), x1 = Math.min(a[2], b[2]), y1 = Math.min(a[3], b[3]); const i = Math.max(0, x1 - x0) * Math.max(0, y1 - y0); const u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i; return u > 0 ? i / u : 0; };
    var GR = { sel: { label: 'cup', box: [0.4, 0.4, 0.5, 0.5], gen: { instance_id: 'i2', frame_seq: 5 } } };
    var S = { detections: Object.assign([{ label: 'cup', x0: 0.41, y0: 0.4, x1: 0.51, y1: 0.5, cx: 0.46, cy: 0.45, score: 0.9 }], { gen: { instance_id: 'i2', frame_seq: 9 } }) };`, tr);
  assert.deepEqual(JSON.parse(vm.runInContext('graspTrack(); JSON.stringify([GR.sel.box, GR.sel.gen])', tr)), [[0.41, 0.4, 0.51, 0.5], { instance_id: 'i2', frame_seq: 9 }], 'box and generation updated together');
  assert.equal(vm.runInContext("S.detections.gen = { instance_id: 'i3', frame_seq: 1 }; graspTrack(); GR.sel", tr), null, 'another vision instance: selection dropped');
  assert.match(html, /MS\.sel = \{ \.\.\.GR\.sel \}/, 'multiview confirmation copies box and generation');
  // fix 8 (9): the confirm-hover click runs through to the submission with the plan board's generation
  const cf = vm.createContext({ console, JSON, Promise });
  vm.runInContext(`${['cwvBody', 'cwvStart'].map(fnSource).join('\n')}
    ${constSource('CALIB_HOVER_PATH')}
    var sent = null; const commandRPC = async (path, body) => { sent = { path, body }; return { job_id: 'j1' }; };
    const requireLeaseSyncOrPrompt = () => ({ leaseGen: 1, epoch: 1 }); const isControlSnapValid = () => true; const cwvGripCheck = () => {};
    const cwvCand = () => ({ K: 1, X: 1, kCand: 1, kLive: 1, ch: 1 }); const modelLimits6 = () => ({ lo: 0, hi: 1 }); const cwBoard = () => ({});
    const cwvPoll = () => {}; const cwRender = () => {}; const cwSetStatus = () => {}; const t = (k) => k; const isCancelledErr = () => false;
    const camoGenBody = (g) => (g && g.instance_id != null ? { generation: { instance_id: g.instance_id, frame_seq: g.frame_seq } } : {});
    var S = { physicalContactEnd: [0, 0, 0.1] };
    var CWZ = { busy: false, thickMm: 0.5, CW: { HOVER_PLAN: {}, planHover: () => ({ points: [{ id: 1, approach_m: [0, 0, 0.2], hover_m: [0, 0, 0.1], rpy_rad: [0, 0, 0] }] }) } };
    var CWV = { fp: 'fp1', plan: { Tbb: [], points: [] }, base: { q: [], generation: { instance_id: 'i2', frame_seq: 41 } }, tool: { tip_cam_m: [0, 0, 0] }, edge: 0, eval: { table_z_m: 0 } };
  `, cf);
  await vm.runInContext('cwvStart(true)', cf);
  const sent = JSON.parse(vm.runInContext('JSON.stringify(sent)', cf));
  assert.equal(sent.path, '/api/v1/action/calib_hover');
  assert.deepEqual(sent.body.generation, { instance_id: 'i2', frame_seq: 41 }, 'confirm hover body carries CWV.base generation');
  assert.equal(JSON.parse(vm.runInContext('JSON.stringify(CWV.confirmJob)', cf)).id, 'j1');
  // fix 8 (11): image-space setup writes carry the generation of the frame shown
  assert.match(html, /const gen = bound \?\? null;/, 'no stamp at save time (fix 11: 7)');
  assert.equal((html.match(/camoSetupGen\(/g) || []).length, 2, 'camoSetupGen: its definition and the edit-start capture only');
  const sg = vm.createContext({ console, performance, JSON });
  vm.runInContext(`${['camoDeg', 'camoFrameGen', 'camoSetupGen'].map(fnSource).join('\n')} ${constSource('CAMO_SETUP_KEYS')}
    var avail = true; const camoAvail = () => avail; const camoImageDeg = () => 180; var CAMO = { srv: { revision: 3 } };
    var S = { detections: Object.assign([], { gen: { instance_id: 'i2', frame_seq: 12 } }), detLastReceivedAt: performance.now() };
    var hdr = { 'x-camera-instance-id': 'i2', 'x-camera-epoch': '8' };
    const fetch = async () => ({ ok: true, headers: { get: (k) => hdr[k] ?? null } });`, sg);
  const SG = async (c) => JSON.parse(JSON.stringify(await vm.runInContext(c, sg)));
  assert.deepEqual(await SG(`camoSetupGen({ camera_tilt_deg: 10 })`), { instance_id: 'i2', frame_seq: 12 }, 'fresh detection frame on screen');
  assert.equal(await SG(`camoSetupGen({ grip_pixel_norm: [0.5, 0.6] })`), null, 'grip point: never from a detection (fix 9: 8)');
  assert.deepEqual(await SG(`S.detLastReceivedAt = 0; camoSetupGen({ camera_tilt_deg: 10 })`), { instance_id: 'i2', camera_epoch: 8, kind: 'snapshot' }, 'else a snapshot provenance (camera_epoch a number)');
  assert.equal(await SG(`S.detLastReceivedAt = 0; camoSetupGen({ grip_pixel_norm: [0.5, 0.6] })`), null, 'grip point: never from a later JPEG (fix 9: 8)');
  assert.equal(await SG(`hdr = {}; camoSetupGen({ cx_px: 320 })`), null, 'no provenance: none (armd refuses)');
  assert.equal(await SG(`camoSetupGen({ approach_height_m: 0.1 })`), null, 'not image-space: none');
  pass('calibration: samples carry generation, a change drops views, stale device sessions refused, apply sends the samples\' stamp');

  // grip write stamp, jog paths, texts
  assert.doesNotMatch(html, /frame: 'camera'/, 'the page sends no move_relative(frame="camera")');
  assert.match(html, /const errWhy = \(code\) => \(code === 'CAMERA_ORIENTATION_UNSUPPORTED' && typeof camoUnsupportedWhy === 'function' \? camoUnsupportedWhy\(\)/);
  assert.match(html, /id="camo-banner" role="alert"/);
  const enGrp = html.slice(html.indexOf('/* Camera image orientation (ux-spec'));
  assert.doesNotMatch(enGrp.slice(0, enGrp.indexOf('});')), /'camo\.state\.(mirrored|flipped)': '(mirrored|flipped)'/, 'no enum spellings as labels');
  assert.match(html, /st\.className = 'calib-live vh'; txt = camoProgressText\(v\)/, 'progress stays in the live region while applying');
  pass('flipped UNSUPPORTED text, alert banner, labels, progress live region');

  // --- 5. CO-D2: camera-view jog fence, unconfirmed calibration, translated errors ---
  const r5 = vm.createContext({ console, assert, JSON, Promise });
  vm.runInContext(`
    ${['camoDeg', 'camoViewReady', 'camoMountCurrent', 'camoMismatch', 'camoViewChanged'].map(fnSource).join('\n')}
    ${fnSource('camoCal')}
    ${lineFn('camoJogWhy')}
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
    [`CAMO.apply = { target: 0 }`, 'apply in progress'], [`CAMO.srv.calibration = { present: true, orientation: 0 }`, 'calibration made at 0, image at 180'], [`CAMO.srv.calibration = { present: true, orientation: null }`, 'legacy calibration, orientation unknown'],
    [`CAMO.srv.generation = { instance_id: null, frame_seq: null }`, 'no generation yet']]) {
    assert.equal(R5(`const keep = JSON.stringify([CAMO.srv, CAMO.apply]); ${c}; const r = camoViewReady(); [CAMO.srv, CAMO.apply] = JSON.parse(keep); return r`), false, why);
  }
  assert.equal(R5(`avail = false; CAMO.srv.state = 'failed'; const r = camoViewReady(); avail = true; CAMO.srv.state = 'ready'; return r`), true, 'no capability: camera-view jog as before');
  assert.equal(R5(`CAMO.srv.calibration = { present: true, orientation: 180 }; const r = camoViewReady(); CAMO.srv.calibration = undefined; return r`), true, 'calibration at the image orientation');
  assert.equal(R5(`CAMO.srv.calibration = { present: false, orientation: null }; const r = camoViewReady(); CAMO.srv.calibration = undefined; return r`), true, 'no calibration');
  assert.equal(R5(`CAMO.srv.calibration = { present: true, orientation: 0 }; const r = camoJogWhy(); CAMO.srv.calibration = undefined; return r`), 'camo.mm.jog');
  assert.equal(R5(`CAMO.srv.state = 'restarting'; const r = camoJogWhy(); CAMO.srv.state = 'ready'; return r`), 'camo.jog.off');
  // camMountNow: Rec null unless ready, else the mount as is (no turn)
  const cm = vm.createContext({ console });
  vm.runInContext(`
    var CFG = { view: { camFlip: false, camRotDeg: 0, qEndCam: null, Rec: 'x' } }; var ready = true;
    const VIK = { camMount: () => [[1, 0, 0], [0, 1, 0], [0, 0, 1]] }; const toModel6 = (q) => q; const restJoints = () => [];
    const camoViewReady = () => ready;
    ${constSource('camMountNow')}
  `, cm);
  assert.deepEqual(JSON.parse(JSON.stringify(vm.runInContext('camMountNow(); CFG.view.Rec', cm))), [[1, 0, 0], [0, 1, 0], [0, 0, 1]], 'ready: the mount as is');
  assert.equal(vm.runInContext('ready = false; camMountNow(); CFG.view.Rec', cm), null, 'not ready: Rec null');
  // both jog paths refuse with the reason
  assert.match(html, /if \(!CFG\.view\.Rec\) \{ toast\(t\(typeof camoJogWhy === 'function' \? camoJogWhy\(\) : 'camo\.jog\.off'\), 'warn'\); return; \}/, 'browser IK tap refuses');
  assert.match(html, /if \(!CFG\.view\.Rec\) \{ C\.wq = \[0, 0\]; if \(motion\) \{ cartSync\(pos\); C\.tailUntil = 0; C\.status = 'blocked'; C\.msg = typeof camoJogWhy === 'function' \? camoJogWhy\(\) : 'camo\.jog\.off'; return; \} \}/, 'browser IK stick refuses');
  assert.match(html, /if \(viewActive\(\) && typeof camoViewReady === 'function' && !camoViewReady\(\)\) \{ wjEnd\('stopped'\); wjReason\(camoJogWhy\(\)\); return; \}/, 'WASM active gesture ends');
  const wg = vm.createContext({ console });
  vm.runInContext(`
    ${fnSource('wjGuard')}
    var WJ = { load: 'ready', endedAt: null, modelRev: 1 }; var S = { leaseGeneration: 1, epoch: 1, ws: { readyState: 1 }, presetRunning: false };
    const leaseModalOrPending = () => false, isLive = () => true, obsFresh = () => true, canMove = () => true, gcOn = () => false, wjStopOutstanding = () => false;
    var view = true, ready = false, why = 'camo.mm.jog'; const viewActive = () => view; const camoViewReady = () => ready; const camoJogWhy = () => why;
    var o = { model_rev: 1, jog_gen: 1, stop_generation: 1 };
  `, wg);
  assert.equal(vm.runInContext('wjGuard(o)', wg), 'camo.mm.jog', 'WASM view jog refuses with the reason');
  assert.equal(vm.runInContext('ready = true; wjGuard(o)', wg), '');
  assert.equal(vm.runInContext('ready = false; view = false; wjGuard(o)', wg), '', 'base frame (Expert) still moves');
  // a view change drops pending browser-IK goals / look queue and running WASM gestures / taps (review 3)
  assert.deepEqual(R5(`globalThis.C = { T: 'T', Tg: 'goal', wq: [0.1, 0.2], tailUntil: 9 }; const ended = []; globalThis.WJ = { state: 'Active', tap: null }; globalThis.wjEnd = (c) => ended.push(c); globalThis.wjClearTap = () => ended.push('tap');
    camoViewChanged(); const a = [C.Tg, C.wq, C.tailUntil, ended.slice()]; WJ.state = 'Idle'; WJ.tap = {}; camoViewChanged(); return [a, ended]`),
    [['T', [0, 0], 0, ['stopped']], ['stopped', 'tap']]);
  assert.match(html, /if \(img !== CAMO\.imgDeg\) \{ const first = CAMO\.imgDeg === 0; CAMO\.imgDeg = img; camMountNow\(\); if \(!first\) camoViewChanged\(\); \}/);
  pass('jog fence: camoViewReady (incl. calibration mismatch), Rec null unless ready, both jog paths refuse with the reason, view change drops goals/gestures');

  // CO-D3 mismatch: state, gate text, banner, actions, 409 mapping
  run(`reset('deg180', 1); snap('deg180', 1, { calibration: { present: true, orientation: 0 } }); const v = view(); assert.equal(v.state, 'mismatch'); assert.equal(v.cal, 0); assert.equal(v.cur, 180);`);
  run(`reset('deg180', 1); snap('deg180', 1, { calibration: { present: true, orientation: null } }); const v = view(); assert.equal(v.state, 'mismatch'); assert.equal(v.cal, null, 'legacy unknown');`);
  run(`reset('deg180', 1); snap('deg180', 1, { calibration: { present: true, orientation: 180 } }); assert.equal(view().state, 'idle');`);
  run(`reset('deg0', 1); snap('deg0', 1, { calibration: { present: false, orientation: null } }); assert.equal(view().state, 'idle');`);
  run(`reset('deg180', 1); snap('deg180', 1, { calibration: { present: true, orientation: 0 } }); ev({ type: 'select', deg: 0 }); assert.equal(view().state, 'pending', 'the user can still choose');`);
  // R4: a calibration exists -> the confirm says turning retires it and Apply sends retire_calibration
  // fix 7 (11): the POST goes first; the confirm asks to retire only after armd's 409 CALIBRATION_WOULD_BE_RETIRED
  run(`reset('deg0', 1); snap('deg0', 1, { calibration: { present: true, orientation: 0 } }); ev({ type: 'select', deg: 180 }); const v = view(); assert.equal(v.state, 'pending'); assert.equal(v.retire, false, 'no prediction: POST first');`);
  run(`reset('deg180', 1); snap('deg180', 1, { calibration: { present: true, orientation: null } }); ev({ type: 'select', deg: 0 }); assert.equal(view().retire, false);
    ev({ type: 'post', target: 0 }); ev({ type: 'postErr', code: 'CALIBRATION_WOULD_BE_RETIRED', status: 409 }); assert.equal(view().retire, true, 'after the 409');`);
  // committed but uncertain after a retire: the backup id stays and is shown
  run(`reset(); ev({ type: 'post', target: 180, retire: true }); ev({ type: 'retired', backup: 'b4' }); ev({ type: 'postErr', code: 'CAMERA_CONFIG_DURABILITY_UNKNOWN', status: 500, target: 180, retiredBackup: 'b4' });
    let v = view(); assert.equal(v.state, 'durability'); assert.equal(v.backup, 'b4');
    reset(); ev({ type: 'post', target: 180, retire: true }); ev({ type: 'retired', backup: 'b5' }); ev({ type: 'postOk', revision: 2, state: 'restarting', deadline_ms: ${NOW} + 1000 });
    snap('deg180', 2, { applied: null, state: 'failed', code: 'VISION_RESTART_TIMEOUT' }); tick(${NOW} + 10, false);
    v = view(); assert.equal(v.state, 'failed'); assert.equal(v.backup, 'b5', 'restart failed after a retire: backup kept');`);
  assert.match(html, /const nt = CAMO\.notice;/, 'backup / durability notice rendered outside the result states');
  // fix 8 (12): the notice survives the restart resolution (restarting, failed)
  run(`reset(); ev({ type: 'post', target: 180, retire: true }); ev({ type: 'retired', backup: 'b6' }); ev({ type: 'postErr', code: 'CAMERA_CONFIG_DURABILITY_UNKNOWN', status: 500, target: 180, retiredBackup: 'b6' });
    snap('deg180', 2, { applied: null, state: 'restarting' }); assert.equal(view().state, 'applying'); assert.deepEqual(m.notice, { backup: 'b6', durability: true }, 'kept while restarting');
    snap('deg180', 2, { applied: null, state: 'failed', code: 'VISION_RESTART_TIMEOUT' }); assert.equal(view().state, 'failed'); assert.equal(m.notice.backup, 'b6', 'kept when failed');
    ev({ type: 'select', deg: 0 }); assert.equal(m.notice, null, 'cleared by the next choice');`);
  run(`reset('deg0', 1); snap('deg0', 1, { calibration: { present: false, orientation: null } }); ev({ type: 'select', deg: 180 }); assert.equal(view().retire, false, 'no calibration: no retire');
    ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'CALIBRATION_WOULD_BE_RETIRED', status: 409 });
    const v = view(); assert.equal(v.state, 'pending'); assert.equal(v.target, 180); assert.equal(v.retire, true, '409 CALIBRATION_WOULD_BE_RETIRED shows the retire confirm');
    ev({ type: 'post', target: 180, retire: true }); assert.equal(m.apply.retired, true); assert.equal(m.retire, false);
    ev({ type: 'postErr', code: 'CANCELLED', target: 180, retireFail: true, cancelled: true }); assert.equal(view().state, 'pending', 'take-control dialog: the confirm stays'); assert.equal(view().retire, true);
    ev({ type: 'post', target: 180, retire: true }); ev({ type: 'postErr', code: 'LEASE_BUSY', target: 180, retireFail: true }); assert.equal(view().state, 'writeFailed'); assert.equal(view().retire, true, 'retire failure worded as such');`);
  assert.match(html, /const body = restart \? \{\} : \{ rotation: deg \};/, 'no retire_calibration flag (amendment 9)');
  assert.doesNotMatch(html, /retire_calibration/);
  assert.match(html, /camoBtn\(t\('camo\.apply'\), \(\) => camoApply\(v\.target, \{ retire: v\.retire \}\)/);
  assert.match(html, /if \(camoMismatch\(\)\) return camoMismatchWhy\(\);/);
  assert.match(html, /CALIBRATION_ORIENTATION_MISMATCH: 'camo\.mm\.gate'/);
  assert.match(html, /code === 'CALIBRATION_ORIENTATION_MISMATCH' && typeof camoMismatchWhy === 'function' \? camoMismatchWhy\(\)/, 'refusal toast explains with both orientations (no raw {a}/{b})');
  assert.match(html, /if \(known\) \{ \/\/ a legacy calibration of unknown orientation: never offer turning back/, 'unknown legacy: only Recalibrate');
  assert.match(html, /const back = camoBtn\(t\('camo\.mm\.back', \{ a \}\), \(\) => camoApply\(v\.cal\), 'btn', 'camo-mm-back'\);/);
  assert.match(html, /const recal = camoBtn\(t\('camo\.mm\.recal'\), \(\) => camoRetire\(\), 'btn btn-primary', 'camo-mm-recal'\);/);
  // retire: the WS command /api/v1/calibration/retire (commandRPC: lease + operator), then the wizard opens; the confirmed
  // turn retires first, then posts the rotation
  const rt = vm.createContext({ console, assert, JSON, Promise });
  vm.runInContext(`
    ${['camoRetireWs', 'camoRetire', 'camoPost', 'camoApply'].map(fnSource).join('\n')} ${constSource('CAMO_PATH')}${constSource('CAMO_RETIRE')}
    var CAMO = {}; var order = [], rpcReply = [], opened = 0, toasts = [], events = [];
    const commandRPC = async (path, body) => { order.push(['ws', path, body]); const r = rpcReply.shift(); if (r.err) throw r.err; return r.ok; };
    const isCancelledErr = (e) => !!(e && e.cancelled);
    const fetch = async (path, init) => { order.push(['post', path, JSON.parse(init.body)]); return { ok: true, status: 202, json: async () => ({ revision: 2, state: 'restarting' }) }; };
    const toast = (m) => toasts.push(m); const t = (k) => k; const camoGet = () => {}; const camoFlush = () => {}; const ssetOpen = () => {}; const cwOpen = () => { opened++; };
    const camoDispatch = (e) => events.push(e.type + (e.cancelled ? ':cancelled' : e.retireFail ? ':retireFail' : '')); const camoPlaying = () => true; const camoVideoDown = () => {}; const opRequire = async () => false;
  `, rt);
  run(`reset('deg0', 1); ev({ type: 'post', target: 180 });
    ev({ type: 'postErr', code: 'CALIBRATION_WOULD_BE_RETIRED', status: 409 });
    assert.equal(view().retire, true); ev({ type: 'cancel' });
    assert.equal(m.pending, null); assert.equal(m.retire, false); assert.equal(m.apply, null);`);
  await vm.runInContext('camoApply(180)', rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify(order)', rt)), [['post', '/api/v1/vision/orientation', { rotation: 180 }]], 'a turn without confirmation never retires');
  vm.runInContext('order.length = 0', rt);
  await vm.runInContext(`rpcReply.push({ ok: { backup_id: 'b1' } }); camoRetire()`, rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify([order, opened, toasts])', rt)), [[['ws', '/api/v1/calibration/retire', { confirm: true }]], 1, ['camo.mm.retired']]); // t() stub: key only
  await vm.runInContext(`order.length = 0; rpcReply.push({ err: { code: 'CANCELLED', cancelled: true } }); camoRetire()`, rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify([order.length, CAMO.retireErr, opened])', rt)), [1, null, 1], 'take-control dialog: no error text, no wizard');
  await vm.runInContext(`order.length = 0; rpcReply.push({ ok: { backup_id: 'b2' } }); camoApply(180, { retire: true })`, rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify(order)', rt)), [['ws', '/api/v1/calibration/retire', { confirm: true }], ['post', '/api/v1/vision/orientation', { rotation: 180 }]], 'confirm -> WS retire -> POST (no flag)');
  // fix 5 I/J: the backup id reaches the success state; a POST refused after the retire names it
  await vm.runInContext(`order.length = 0; events.length = 0; rpcReply.push({ ok: { backup_id: 'b9' } }); camoApply(180, { retire: true })`, rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify(events)', rt)), ['post', 'retired', 'postOk']);
  assert.ok(JSON.parse(vm.runInContext('JSON.stringify(toasts)', rt)).includes('camo.mm.retired'), 'backup toast right after the retire (fix 6)');
  await vm.runInContext(`order.length = 0; events.length = 0; rpcReply.push({ err: { code: 'LEASE_BUSY' } }); camoApply(180, { retire: true })`, rt);
  assert.deepEqual(JSON.parse(vm.runInContext('JSON.stringify([order, events])', rt)), [[['ws', '/api/v1/calibration/retire', { confirm: true }]], ['post', 'postErr:retireFail']], 'retire refused: the image is not turned');
  assert.match(html, /\|\| path === '\/api\/v1\/calibration\/retire';/, 'sent again after the operator unlock (opCanRetry)');
  run(`reset(); ev({ type: 'post', target: 180, retire: true }); ev({ type: 'retired', backup: 'b7' }); ev({ type: 'postOk', revision: 2, state: 'restarting' });
    snap('deg180', 2, { applied: 'deg180', state: 'ready', generation: gen('i2', 1) }); camoReduce(m, { type: 'tick', now: ${NOW} + 100, playing: true });
    const v = view(); assert.equal(v.state, 'success'); assert.equal(v.retired, true); assert.equal(v.backup, 'b7', 'backup id in the success box');`);
  run(`reset(); ev({ type: 'post', target: 180, retire: true }); ev({ type: 'retired', backup: 'b8' }); ev({ type: 'postErr', code: 'MOTION_BUSY', status: 409, target: 180, retiredBackup: 'b8' });
    const v = view(); assert.equal(v.state, 'writeFailed'); assert.equal(v.retiredBackup, 'b8', 'retire then refused turn: names the backup');`);
  assert.match(html, /txt = v\.retiredBackup \? t\('camo\.retire\.postfail', \{ b: v\.retiredBackup, e: camoErrText\(v\.e\) \}\)/);
  assert.match(html, /toast\(t\('camo\.mm\.retired', \{ b: r\.data\.backup_id \|\| '\?' \}\), 'ok'\)/, 'backup id in the retire toast');
  assert.match(html, /if \(camoMismatch\(\)\) \{\n    const box = camoEl\('div', 'tools-warn camo-cw'\); box\.id = 'camo-cw-mm';/, 'wizard under a mismatch: recalibration starts with the retire');
  assert.match(html, /const b = camoBtn\(t\('camo\.mm\.recal'\), \(\) => camoRetire\(\), 'btn btn-primary', 'camo-cw-mm-btn'\);/);
  pass('CO-D4 / amendment 9: mismatch from calibration {present, orientation} (unknown legacy: Recalibrate only), retire confirm, WS retire then POST, 409 WOULD_BE_RETIRED, take-control cancel keeps the confirm');

  // every contract code has words in both languages (restart and write errors are never shown as raw codes)
  for (const c of ['INVALID_CAMERA_ORIENTATION', 'OPERATOR_REQUIRED', 'MOTION_BUSY', 'CAMERA_ORIENTATION_BUSY', 'VISION_UNAVAILABLE', 'CAMERA_CONFIG_WRITE_FAILED',
    'CAMERA_CONFIG_DURABILITY_UNKNOWN', 'VISION_BUSY', 'VISION_RESTART_TIMEOUT', 'CONNECTION', 'VISION_TOO_OLD', 'CALIBRATION_ORIENTATION_MISMATCH', 'CALIBRATION_WOULD_BE_RETIRED', 'CALIBRATION_BUSY', 'other']) {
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

  // fix 9 (8): the grip picker shows a stamped snapshot, binds the tap to it, and never sends a stale pick
  {
    const gp = vm.createContext({ console, JSON, String, Number, Math, Error, Promise });
    vm.runInContext(`${['camoFrameGen', 'gpDrop', 'gpStart', 'gpEnd', 'gpChanged', 'gpSnap', 'gpTap', 'gpSave'].map(fnSource).join('\n')}
      ${html.slice(html.indexOf('const GP = {'), html.indexOf('\n};', html.indexOf('const GP = {')) + 3)}
      var key = 'k1', ready = true, sent = [], opened = 0, fetches = 0, snapHdr = { 'x-camera-instance-id': 'i7', 'x-camera-epoch': '21' };
      var GR = { pickGrip: false }, CAMO = { srv: { generation: { instance_id: 'i7' } } };
      var img = { hidden: true, src: null, removeAttribute(k) { this[k] = null; } };
      const $ = (id) => (id === 'grip-snap' ? img : null);
      const URL = { createObjectURL: () => 'blob:1', revokeObjectURL() {} };
      const camoAvail = () => true, camoViewKey = () => key, camoViewReady = () => ready, camoImageDeg = () => 180;
      const t = (k) => k, renderGrasp = () => {}, gsetOpen = (o) => { if (o) opened++; };
      const gsetWrite = (patch, gen) => { sent.push({ patch, gen }); return Promise.resolve(true); };
      var hold = null;
      const fetch = (u) => { fetches++; const h = Object.assign({}, snapHdr); const reply = { ok: true, headers: { get: (k) => h[k] ?? null }, blob: async () => 'jpeg' };
        return hold ? new Promise((res) => { hold = () => res(reply); }) : Promise.resolve(reply); };`, gp);
    const G = (c) => vm.runInContext(c, gp);
    const J = (c) => JSON.parse(JSON.stringify(G(c)));
    // fresh pick: the tap is sent with the shown picture's generation (camera_epoch a number)
    G('gpStart()'); await G('Promise.resolve()'); await new Promise((r) => setImmediate(r));
    assert.equal(G('GP.state'), 'shown'); assert.equal(G('img.hidden'), false, 'the picture is shown over the video');
    assert.deepEqual(J('GP.gen'), { instance_id: 'i7', camera_epoch: 21, kind: 'snapshot' });
    assert.equal(G('gpSave([0.52, 0.61], GP)'), true);
    assert.deepEqual(J('sent'), [{ patch: { grip_pixel_norm: [0.52, 0.61] }, gen: { instance_id: 'i7', camera_epoch: 21, kind: 'snapshot' } }]);
    assert.equal(G('GR.pickGrip || !img.hidden'), false, 'picker closed, picture dropped');
    // stale pick: the view changed between the picture and the save -> not sent, picture dropped, a new one asked for
    G('sent.length = 0; gpStart()'); await new Promise((r) => setImmediate(r));
    const stalePick = G('({ gen: GP.gen, view: GP.view })');
    G("key = 'k2'; snapHdr = { 'x-camera-instance-id': 'i8', 'x-camera-epoch': '22' }");
    assert.equal(G('gpSave([0.4, 0.4], GP)'), false);
    assert.equal(G('sent.length'), 0, 'stale pick not sent');
    assert.equal(G('GP.state'), 'changed'); assert.equal(G('GP.gen'), null); assert.equal(G('img.hidden'), true);
    assert.equal(G('GR.pickGrip'), true, 'still picking: asks for a new picture');
    gp.stalePick = stalePick;
    assert.equal(G('gpSave([0.4, 0.4], stalePick)'), false, 'an old pick object is refused too'); assert.equal(G('sent.length'), 0);
    // a tap while no picture is shown is ignored (no later JPEG, no re-stamp)
    const fb = G('fetches'); G('gpTap({ clientX: 1, clientY: 1 })');
    assert.equal(G('sent.length'), 0); assert.equal(G('fetches'), fb, 'no new snapshot fetched for the save');
    // view change while the picture loads: discarded, never shown
    G("hold = 1; gpSnap()"); assert.equal(G('GP.state'), 'loading');
    G("key = 'k3'"); G('hold()'); await new Promise((r) => setImmediate(r));
    assert.equal(G('GP.state'), 'changed'); assert.equal(G('img.hidden'), true);
    // camera instance of the picture differs from the current one: discarded
    G("hold = null; key = 'k4'; snapHdr = { 'x-camera-instance-id': 'old', 'x-camera-epoch': '3' }; gpSnap()"); await new Promise((r) => setImmediate(r));
    assert.equal(G('GP.state'), 'changed', 'picture of another camera instance');
    // a snapshot without armd's epoch header: no picture, the error is shown
    G("snapHdr = { 'x-camera-instance-id': 'i7' }; gpSnap()"); await new Promise((r) => setImmediate(r));
    assert.equal(G('GP.state'), 'failed'); assert.equal(G('GP.err'), 'gset.grip.snap.nogen');
    // fix 10 (9): picker opened before the capability was known (state ''), capability now on: a tap takes the picture
    G("GP.seq++; gpDrop(); GP.state = ''; GR.pickGrip = true; sent.length = 0; snapHdr = { 'x-camera-instance-id': 'i7', 'x-camera-epoch': '30' }; key = 'k5'");
    const fs0 = G('fetches'); G('gpTap({ clientX: 1, clientY: 1 })'); await new Promise((r) => setImmediate(r));
    assert.equal(G('fetches'), fs0 + 1, 'tap in state "" with the capability fetches a snapshot');
    assert.equal(G('sent.length'), 0, 'no live-video write'); assert.equal(G('GP.state'), 'shown');
    assert.deepEqual(J('GP.gen'), { instance_id: 'i7', camera_epoch: 30, kind: 'snapshot' });
    // camoViewChanged drops a shown picture
    assert.match(html, /if \(typeof GP !== 'undefined' && \(GP\.state === 'shown' \|\| GP\.state === 'loading'\)\) gpChanged\(\);/);
    assert.match(html, /if \(GR\.pickGrip\) \{ gpTap\(e\); return; \}/, 'picker taps go to the picture before any video point');
    pass('fix 9 (8): grip picker binds the tap to the stamped picture; a stale pick (view changed) is not sent');
  }
  // fix 10: apply / restore success text names the dropped image-space task overrides (EN + ZH keys checked below)
  {
    const dc = vm.createContext({ JSON });
    vm.runInContext(`${fnSource('camoDroppedText')} const t = (k, p) => k + ':' + p.l;`, dc);
    assert.equal(vm.runInContext(`camoDroppedText({ dropped_task_overrides: ['cup.grip_pixel_norm', 'box.cx_px'] })`, dc), ' camo.dropped:cup.grip_pixel_norm, box.cx_px');
    assert.equal(vm.runInContext(`camoDroppedText({ dropped_task_overrides: [] })`, dc), '', 'empty: nothing');
    assert.equal(vm.runInContext(`camoDroppedText({})`, dc), '', 'older armd: nothing');
    assert.match(html, /cwSetStatus\(t\('cw\.app\.ok'\) \+ cwDropped\(\), 'ok'\);/);
    assert.match(html, /cwSetStatus\(t\('cw\.app\.restored', \{ b: name \}\) \+ cwDropped\(r\), 'ok'\);/);
    pass('fix 10: apply / restore success names dropped_task_overrides when non-empty');
  }
  // fix 11 (7): an image-space edit (tilt) is bound to the view it was entered in; a stale edit is not sent
  {
    const te = vm.createContext({ console, JSON, Promise });
    vm.runInContext(`${['gpEditBegin', 'gpEditStale', 'gpEditSave'].map(fnSource).join('\n')}
      var avail = true, key = 'k1', ready = true, sent = [], rendered = [], captures = 0, genNow = { instance_id: 'i3', frame_seq: 40 };
      var GR = { tiltEdited: false, tiltBind: null };
      const el = { blur() {} }, gsetEl = { hidden: false };
      const $ = (id) => (id === 'gset' ? gsetEl : el), document = { activeElement: null };
      const camoAvail = () => avail, camoViewKey = () => key, camoViewReady = () => ready, t = (k) => k;
      const camoSetupGen = async () => { captures++; return genNow; };
      const gsetRender = (m) => { rendered.push(m); };
      const gsetWrite = async (patch, gen) => { sent.push({ patch, gen }); return true; };
      const edit = () => { if (!GR.tiltEdited) gpEditBegin(); GR.tiltEdited = true; };`, te);
    const T = (c) => vm.runInContext(c, te);
    const TJ = (c) => JSON.parse(JSON.stringify(T(c)));
    // entered and saved in the same view: sent with the generation captured at edit time
    T('edit(); edit()'); assert.equal(T('captures'), 1, 'captured once, when the edit starts');
    T("genNow = { instance_id: 'i9', frame_seq: 1 }"); // a later frame on screen: never used
    assert.equal(await T('gpEditSave({ approach_height_m: 0.1, camera_tilt_deg: 12 })'), true);
    assert.deepEqual(TJ('sent'), [{ patch: { approach_height_m: 0.1, camera_tilt_deg: 12 }, gen: { instance_id: 'i3', frame_seq: 40 } }], 'edit-time generation, not the later frame');
    // stale tilt edit: the view changed between entering and saving -> not sent, the stored tilt shown again
    T("sent.length = 0; GR.tiltEdited = false; genNow = { instance_id: 'i3', frame_seq: 41 }; edit()");
    assert.deepEqual(JSON.parse(JSON.stringify(await T('GR.tiltBind'))), { gen: { instance_id: 'i3', frame_seq: 41 }, view: 'k1' }, 'bound at edit time');
    T("key = 'k2'"); // the view changes after the capture, before the save
    assert.equal(await T('gpEditSave({ approach_height_m: 0.1, camera_tilt_deg: 30 })'), false);
    assert.equal(T('sent.length'), 0, 'stale tilt edit not sent');
    assert.deepEqual(TJ('rendered'), ['gset.tilt.stale'], 'asks to enter it again'); assert.equal(T('GR.tiltEdited'), false);
    // view changes while the edit-start capture is in flight: no binding
    T("rendered.length = 0; let res; GR.tiltEdited = false; key = 'k3'; edit(); key = 'k4'");
    assert.equal(await T('gpEditSave({ camera_tilt_deg: 5 })'), false); assert.equal(T('sent.length'), 0);
    // entered while the image was not ready: no binding, not sent
    T("key = 'k5'; ready = false; GR.tiltEdited = false; edit(); ready = true");
    assert.equal(await T('gpEditSave({ camera_tilt_deg: 5 })'), false); assert.equal(T('sent.length'), 0);
    // not image-space, or the capability off: written as before (unbound)
    assert.equal(await T('gpEditSave({ approach_height_m: 0.2 })'), true);
    T('avail = false'); assert.equal(await T('gpEditSave({ camera_tilt_deg: 7 })'), true);
    assert.deepEqual(TJ('sent.map((x) => x.gen ?? null)'), [null, null]);
    // camoViewChanged drops a pending tilt edit
    assert.match(html, /if \(typeof GR !== 'undefined' && GR\.tiltEdited && typeof gpEditStale === 'function'\) gpEditStale\(\);/);
    assert.match(html, /\$\('gset-tilt'\)\.addEventListener\('input', \(\) => \{ if \(!GR\.tiltEdited\) gpEditBegin\(\); GR\.tiltEdited = true; \}\);/);
    assert.match(html, /if \(GR\.tiltEdited\) patch\.camera_tilt_deg = tl;\n  gpEditSave\(patch\);/);
    pass('fix 11 (7): tilt edit bound to the view it was entered in; a stale tilt edit is not sent');
  }
  // fix 11 (8): the dropped-overrides text stays next to the read-back warning
  assert.match(html, /if \(!ok\) cwSetStatus\(t\('cw\.app\.readback'\) \+ cwDropped\(\), 'warn'\);/);
  assert.match(html, /CWZ\.readback = \{ ok: false \}; cwSetStatus\(t\('cw\.app\.readback'\) \+ cwDropped\(\), 'warn'\);/);
  {
    const dw = vm.createContext({ JSON });
    vm.runInContext(`${fnSource('camoDroppedText')} ${fnSource('cwDropped')} const t = (k, p) => k + (p ? ':' + p.l : ''); var CWZ = { applied: { dropped_task_overrides: ['cup.camera_tilt_deg'] } };`, dw);
    assert.equal(vm.runInContext(`t('cw.app.readback') + cwDropped()`, dw), 'cw.app.readback camo.dropped:cup.camera_tilt_deg');
  }
  pass('fix 11 (8): read-back warning keeps the dropped-overrides text');
  // fix 13 (8): after a calibration change the camera mount is reloaded; camera-view jog stays fenced until the mount of
  // the current calibration is installed, and Rec comes from the reloaded mount, not the cached one
  {
    const mc = vm.createContext({ JSON });
    vm.runInContext(`${['camoDeg', 'camoCal', 'camoMismatch', 'camoViewReady', 'camoJogWhy', 'camoMountReload', 'camoMountLoaded', 'camoMountCurrent', 'camoMountObs', 'camoMountFetch'].map(fnSource).join('\n')}
      ${constSource('camMountNow')}
      var CAMO = { srv: { state: 'ready', applied: 'deg180', effective: 'deg180', calibration: { present: true, orientation: 180 }, generation: { instance_id: 'i1' } }, apply: null, mountWait: null };
      const camoAvail = () => true, camoImageDeg = () => 180, camoMixed = () => false;
      const Q1 = [0.1, 0.7, 0.1, 0.7]; // a calibrated (non-preset) mount
      var CFG = { view: { camFlip: false, camRotDeg: 0, qEndCam: Q1, Rec: null } };
      const VIK = { camMount: (f, r, q, qe) => 'R' + JSON.stringify(qe) }, toModel6 = (x) => x, restJoints = () => [];
      var schemaLoadSeq = 0, loads = [], changed = 0, flushed = 0;
      const loadSchema = () => { const seq = ++schemaLoadSeq; loads.push(seq); };
      // what verify.js loadSchema does with a reply: install the mount, then tell camera_orientation.js
      const reply = (seq, qEnd) => { if (JSON.stringify(qEnd) !== JSON.stringify(CFG.view.qEndCam || null)) { CFG.view.qEndCam = qEnd; camMountNow(); } camoMountLoaded(seq); };
      const camoViewChanged = () => { changed++; }, camoFlush = () => { flushed++; };
      camMountNow();`, mc);
    const M = (c) => vm.runInContext(c, mc);
    assert.equal(M('CFG.view.Rec'), 'R[0.1,0.7,0.1,0.7]', 'before: Rec from the cached calibrated mount');
    // retire succeeded (camoRetireWs calls camoMountReload): jog fenced, a schema load started
    M('camoMountReload()');
    assert.equal(M('CFG.view.Rec'), null, 'Rec null while the reload is pending');
    assert.equal(M('camoViewReady()'), false, 'jog refused while the reload is pending (browser IK and WASM check camoViewReady / Rec)');
    assert.equal(M('camoJogWhy()'), 'camo.mount.jog');
    assert.deepEqual(JSON.parse(M('JSON.stringify(loads)')), [1]); assert.equal(M('changed'), 1, 'goals of the old mount dropped');
    // a load that started before the change answers late with the old mount: still fenced
    M('reply(0, Q1)'); assert.equal(M('CFG.view.Rec'), null, 'an older load does not lift the fence');
    // the reload answers: the retired calibration has no q_end_cam (preset mount) -> Rec from it, not from Q1
    M('reply(1, null)');
    assert.equal(M('CAMO.mountWait'), null); assert.equal(M('camoViewReady()'), true);
    assert.equal(M('CFG.view.Rec'), 'Rnull', 'Rec from the reloaded mount (preset), not the cached quaternion');
    // apply of a new calibration with another quaternion: fenced again until its mount arrives
    M('camoMountReload()'); assert.equal(M('CFG.view.Rec'), null);
    M('reply(2, [0.5, 0.5, 0.5, 0.5])'); assert.equal(M('CFG.view.Rec'), 'R[0.5,0.5,0.5,0.5]');
  }
  assert.match(html, /\n  if \(typeof camoMountReload === 'function'\) camoMountReload\(\); \/\/ the retired calibration's mount \(fix 13: 8\)\n  return \{ ok: true, data: d \|\| \{\} \};/, 'retire reloads the mount');
  assert.match(html, /if \(typeof camoMountReload === 'function'\) camoMountReload\(\); else if \(cwFine\(\)\) loadSchema\(\); \/\/ the mount/, 'wizard apply (camera-only too) reloads the mount');
  assert.match(html, /cwDropped\(r\), 'ok'\);\n    if \(typeof camoMountReload === 'function'\) camoMountReload\(\); else if \(cwFine\(\)\) loadSchema\(\);/, 'restore reloads the mount');
  assert.match(html, /CFG\.view\.qEndCam = qEnd; camMountNow\(\); V3\.key = ''; \}\n      if \(typeof camoMountLoaded === 'function'\) camoMountLoaded\(seq, sc\.calibration_revision\);/, 'loadSchema reports the installed mount and its revision');
  assert.match(html, /if \(CAMO\.srv && ck !== CAMO\.calKey\) \{ const first = CAMO\.calKey == null; CAMO\.calKey = ck; if \(!first\) camoMountReload\(\); \}/, 'a calibration change elsewhere reloads too');
  pass('fix 13 (8): calibration change -> mount reload; jog fenced until the reloaded mount is installed; Rec from it');
  // fix 14: calibration_revision, through the observation handler (renderCamo -> camoMountObs): two applies with different
  // quaternions at the same orientation (record unchanged) -> reload requested, jog refused meanwhile, Rec from the new mount
  {
    const rc = vm.createContext({ JSON, Number });
    vm.runInContext(`${['camoDeg', 'camoCal', 'camoMismatch', 'camoViewReady', 'camoJogWhy', 'camoMountCurrent', 'camoMountObs', 'camoMountFetch', 'camoMountLoaded', 'renderCamo'].map(fnSource).join('\n')}
      ${constSource('camMountNow')}
      var avail = true; const camoAvail = () => avail, camoImageDeg = () => 180, camoMixed = () => false;
      var CAMO = { srv: { state: 'ready', applied: 'deg180', effective: 'deg180', calibration: { present: true, orientation: 180 }, generation: { instance_id: 'i1' } },
        apply: null, mountWait: null, revSeen: null, revInstalled: null, revTimer: null, sock: null, epoch: 0, obsKey: '', videoDown: false };
      const QA = [0.1, 0.7, 0.1, 0.7], QB = [0.7, 0.1, 0.7, 0.1];
      var CFG = { view: { camFlip: false, camRotDeg: 0, qEndCam: QA, Rec: null } };
      const VIK = { camMount: (f, r, q, qe) => 'R' + JSON.stringify(qe) }, toModel6 = (x) => x, restJoints = () => [];
      var schemaLoadSeq = 0, loads = [], changed = 0, timers = 0;
      var schema = { calibration_revision: 5, camera_mount: { q_end_cam: QA } }; // what armd's schema answers now
      const loadSchema = () => { loads.push(++schemaLoadSeq); };
      const answer = () => { const seq = loads[loads.length - 1], sc = schema, qEnd = sc.camera_mount.q_end_cam;
        if (JSON.stringify(qEnd) !== JSON.stringify(CFG.view.qEndCam || null)) { CFG.view.qEndCam = qEnd; camMountNow(); }
        camoMountLoaded(seq, sc.calibration_revision); };
      const setTimeout = () => { timers++; return 1; }, clearTimeout = () => {};
      const camoViewChanged = () => { changed++; }, camoFlush = () => {}, camoReduce = () => {}, camoGet = () => {}, camoNow = () => 0;
      const camoPlaying = () => true, camoCalibGuard = () => {}, camoVideoDown = () => {}, camoVideoUp = () => {};
      var S = { ws: null, obs: { calibration_revision: 5 } };`, rc);
    const R = (c) => vm.runInContext(c, rc);
    // boot: observation revision 5, schema of revision 5 with QA installed
    R('renderCamo(); answer(); camMountNow()');
    assert.equal(R('camoMountCurrent()'), true); assert.equal(R('CFG.view.Rec'), 'R[0.1,0.7,0.1,0.7]');
    // an apply elsewhere with another quaternion at the same orientation: the record ({present, 180}) is unchanged,
    // only calibration_revision moves
    R("loads.length = 0; S.obs = { calibration_revision: 6, camera_orientation: null }; schema = { calibration_revision: 6, camera_mount: { q_end_cam: QB } }; renderCamo()");
    assert.equal(R('loads.length'), 1, 'reload requested by the revision');
    assert.equal(R('CFG.view.Rec'), null, 'Rec null while the mount of revision 6 is not installed');
    assert.equal(R('camoViewReady()'), false, 'jog refused meanwhile (browser IK: Rec null; WASM: camoViewReady)');
    assert.equal(R('camoJogWhy()'), 'camo.mount.jog');
    R('renderCamo()'); assert.equal(R('loads.length'), 1, 'one reload per revision, not per frame');
    // a schema still of revision 5 answers (raced the commit): stays fenced, fetched again later
    R("schema = { calibration_revision: 5, camera_mount: { q_end_cam: QA } }; answer()");
    assert.equal(R('CFG.view.Rec'), null); assert.equal(R('timers'), 1, 'another load scheduled');
    // the schema of revision 6 arrives: Rec from QB
    R("loadSchema(); schema = { calibration_revision: 6, camera_mount: { q_end_cam: QB } }; answer()");
    assert.equal(R('camoMountCurrent()'), true); assert.equal(R('camoViewReady()'), true);
    assert.equal(R('CFG.view.Rec'), 'R[0.7,0.1,0.7,0.1]', 'Rec from the new mount');
    // feature off: the same fence
    R("avail = false; loads.length = 0; S.obs = { calibration_revision: 7 }; schema = { calibration_revision: 7, camera_mount: { q_end_cam: QA } }; renderCamo()");
    assert.equal(R('loads.length'), 1); assert.equal(R('CFG.view.Rec'), null); assert.equal(R('camoViewReady()'), false);
    R('answer()'); assert.equal(R('CFG.view.Rec'), 'R[0.1,0.7,0.1,0.7]');
    // an armd without the field: no fence
    R("avail = true; CAMO.revSeen = null; CAMO.revInstalled = null; S.obs = {}; renderCamo()"); assert.equal(R('camoMountCurrent()'), true);
    pass('fix 14: calibration_revision through the observation handler: same orientation, new quaternion -> reload, jog fenced, Rec from the new mount (feature off too)');
  }
  // fix 14 backlog 2: a retire refused with CAMERA_ORIENTATION_UNSUPPORTED names the console route
  {
    const re = vm.createContext({});
    vm.runInContext(`${lineFn('camoRetireErrText')} const t = (k, p) => k + (p ? ':' + p.e : ''), camoErrText = (c) => c;`, re);
    assert.equal(vm.runInContext(`camoRetireErrText('CAMERA_ORIENTATION_UNSUPPORTED')`, re), 'camo.mm.err.unsup');
    assert.equal(vm.runInContext(`camoRetireErrText('MOTION_BUSY')`, re), 'camo.mm.err:MOTION_BUSY');
    assert.match(html, /'camo\.mm\.err\.unsup': '[^']*reCamera console \(rebot-teleop settings, group Camera, Image rotation\)/);
    assert.match(html, /'camo\.mm\.err\.unsup': '[^']*reCamera 控制台（rebot-teleop 设置，相机分组，画面旋转）/);
    pass('fix 14 backlog 2: retire refused with CAMERA_ORIENTATION_UNSUPPORTED names the reCamera console route (EN + ZH)');
  }
  // fix 9 (9): wizard mismatch text: ArUco poses off only with stamped intrinsics
  {
    const wz = vm.createContext({ console, JSON });
    vm.runInContext(`${['camoCalStamped'].map(fnSource).join('\n')}
      var CAMO = { srv: { revision: 4 }, stampKey: '', stamped: null }, CWZ = { open: true }, renders = 0, cal = null;
      const camoCal = () => ({ present: true, orientation: 0 }), cwRender = () => { renders++; };
      const fetch = async () => ({ json: async () => cal });`, wz);
    vm.runInContext(`cal = { calibration: { intrinsics: { fx: 1, capture_rotation_deg: 0 } } }`, wz);
    assert.equal(vm.runInContext('camoCalStamped()', wz), false, 'unknown until read');
    await new Promise((r) => setImmediate(r));
    assert.equal(vm.runInContext('camoCalStamped()', wz), true, 'stamped intrinsics');
    vm.runInContext(`CAMO.srv.revision = 5; cal = { calibration: { intrinsics: { fx: 1 } } }; camoCalStamped()`, wz);
    await new Promise((r) => setImmediate(r));
    assert.equal(vm.runInContext('camoCalStamped()', wz), false, 'record from the grasp setup only');
    assert.match(html, /d = !known \? 'camo\.cw\.mm\.du' : camoCalStamped\(\) \? 'camo\.cw\.mm\.d' : 'camo\.cw\.mm\.dg';/);
    pass('fix 9 (9): wizard mismatch text names ArUco poses only with stamped intrinsics');
  }

  console.log(`${passed} passed`);
})().catch((e) => { console.error(e); process.exit(1); });
