// Run with node; unit-checks the cockpit's camera image orientation module (cockpit/panels/vision/camera_orientation.js)
// against the frozen API contract (GET/POST /api/v1/vision/orientation, observation.camera_orientation):
// 1. state machine: idle, pending, applying (save -> restart -> frame), success, timeout (local 30 s and armd failed),
//    write failed, busy (live action and MOTION_BUSY race), mixed (mirrored / flipped), changed elsewhere (pending dropped),
//    a newer revision superseding ours, Restart camera;
// 2. OPERATOR_REQUIRED -> operator dialog -> the POST is sent again after the unlock (once), not after Cancel;
// 3. compensation math: grip_pixel_norm 0 <-> 180 (x' = 1 - x, y' = 1 - y) and the camera-view jog frame R * Rz(180).
'use strict';
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
function fnSource(name) {
  const at = html.search(new RegExp('(async )?function ' + name + '\\('));
  assert.notEqual(at, -1, 'missing function ' + name);
  return html.slice(at, html.indexOf('\n}', at) + 2);
}
function constSource(name) {
  const at = html.indexOf('const ' + name + ' =');
  assert.notEqual(at, -1, 'missing const ' + name);
  return html.slice(at, html.indexOf('\n', at) + 1); // one-line constants
}

const ctx = vm.createContext({ console, assert });
vm.runInContext(`
  ${constSource('CAMO_TIMEOUT_MS')}
  ${constSource('CAMO_RACE_MS')}
  ${['camoDeg', 'camoMixedOf', 'camoFixKeep', 'camoActionKind', 'camoGripMap', 'camoRec', 'camoReduce', 'camoView'].map(fnSource).join('\n')}
  const fresh = () => ({ srv: null, pending: null, apply: null, result: null, note: null, out: [] });
`, ctx);
const run = (code) => vm.runInContext('{' + code + '\n}', ctx); // a block per case: its let/const stay local
const NOW = 1_000_000;
let passed = 0;
const pass = (n) => { passed++; console.log('PASS ' + n); };

// Model helpers: a fresh model with a baseline snapshot.
vm.runInContext(`
  var m;
  var snap = (eff, rev, extra = {}, now = ${NOW}) => camoReduce(m, { type: 'snap', now, snap: Object.assign({ effective: eff, applied: eff, revision: rev, state: 'ready', code: null }, extra) });
  var view = (now = ${NOW}, action = null, playing = true) => camoView(m, { now, action, playing });
  var ev = (e) => camoReduce(m, Object.assign({ now: ${NOW} }, e));
  var reset = (eff = 'deg0', rev = 1) => { m = fresh(); snap(eff, rev); m.out.length = 0; };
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
  assert.equal(m.pending, null);
  let v = view(); assert.equal(v.state, 'applying'); assert.equal(v.phase, 'save');
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  assert.equal(view().phase, 'restart');
  snap('deg180', 2, { applied: null, state: 'restarting' }, ${NOW} + 1000);
  v = view(${NOW} + 4200); assert.equal(v.state, 'applying'); assert.equal(v.phase, 'restart'); assert.equal(v.secs, 4);
  assert.equal(m.out.length, 0, 'our own revision is not a change elsewhere');
  snap('deg180', 2, { applied: 'deg180', state: 'ready' }, ${NOW} + 6000);
  camoReduce(m, { type: 'tick', now: ${NOW} + 6000, playing: false });
  v = view(${NOW} + 6000, null, false); assert.equal(v.state, 'applying'); assert.equal(v.phase, 'frame', 'waits for the first image');
  camoReduce(m, { type: 'tick', now: ${NOW} + 7000, playing: true });
  v = view(${NOW} + 7000); assert.equal(v.state, 'success'); assert.equal(v.target, 180); assert.equal(v.from, 0);
  assert.ok(m.out.some((e) => e.checked), 'success counts as the orientation check');
  ev({ type: 'dismiss' }); v = view(); assert.equal(v.state, 'idle'); assert.equal(v.cur, 180);`);
pass('applying: save -> restart -> frame -> success -> Looks right -> idle');

run(`reset();
  ev({ type: 'post', target: 180, playing: false });
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg180', 2, { applied: 'deg180', state: 'ready' });
  camoReduce(m, { type: 'tick', now: ${NOW} + 100, playing: false });
  assert.equal(view().state, 'success', 'no video before the change: armd ready is enough');`);
pass('success without a video stream');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg180', 2, { applied: null, state: 'restarting' });
  camoReduce(m, { type: 'tick', now: ${NOW} + CAMO_TIMEOUT_MS - 1, playing: false });
  assert.equal(view(${NOW} + CAMO_TIMEOUT_MS - 1).state, 'applying');
  camoReduce(m, { type: 'tick', now: ${NOW} + CAMO_TIMEOUT_MS + 1, playing: false });
  let v = view(${NOW} + CAMO_TIMEOUT_MS + 1); assert.equal(v.state, 'failed'); assert.equal(v.code, 'VISION_RESTART_TIMEOUT'); assert.equal(v.target, 180); assert.equal(v.from, 0);
  snap('deg180', 2, { applied: 'deg180', state: 'ready' });
  camoReduce(m, { type: 'tick', now: ${NOW} + 40000, playing: true });
  assert.equal(view().state, 'idle', 'a late image clears the local timeout');`);
pass('timeout: no image after 30 s, cleared by a late image');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg180', 2, { applied: null, state: 'failed', code: 'VISION_RESTART_TIMEOUT' });
  camoReduce(m, { type: 'tick', now: ${NOW} + 2000, playing: false });
  let v = view(); assert.equal(v.state, 'failed'); assert.equal(v.code, 'VISION_RESTART_TIMEOUT');
  // Restart camera: same revision, must see the restart before a ready counts
  ev({ type: 'post', target: 180, restart: true, playing: false });
  ev({ type: 'postOk' });
  assert.equal(m.apply.rev, 2);
  assert.equal(view().state, 'applying');
  snap('deg180', 2, { applied: null, state: 'restarting' });
  snap('deg180', 2, { applied: 'deg180', state: 'ready' });
  camoReduce(m, { type: 'tick', now: ${NOW} + 3000, playing: true });
  assert.equal(view().state, 'idle', 'Restart camera ends in idle, no success box');`);
pass('armd failed state, Restart camera');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg180', 2, { applied: 'deg180', state: 'ready' });  // stale-looking ready for a restart is fine for a revision bump
  ev({ type: 'post', target: 180, restart: true, playing: false });
  ev({ type: 'postOk' });
  snap('deg180', 2, { applied: 'deg180', state: 'ready', code: null, x: 1 });
  camoReduce(m, { type: 'tick', now: ${NOW} + 500, playing: true });
  assert.equal(view().state, 'applying', 'a restart needs a restarting/applied=null snapshot first');`);
pass('restart: a ready snapshot from before the restart does not count');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postErr', code: 'CAMERA_CONFIG_WRITE_FAILED', status: 500 });
  let v = view(); assert.equal(v.state, 'writeFailed'); assert.equal(v.e, 'CAMERA_CONFIG_WRITE_FAILED'); assert.equal(v.cur, 0);
  ev({ type: 'select', deg: 180 }); assert.equal(view().state, 'pending', 'try again');`);
pass('write failed: nothing changed, try again');

run(`reset();
  let v = view(${NOW}, { kind: 'grasp', state: 'running' }); assert.equal(v.state, 'busy'); assert.equal(v.a, 'grasp'); assert.equal(v.live, true);
  assert.equal(view(${NOW}, { kind: 'measure_multiview', state: 'running' }).a, 'measure');
  assert.equal(view(${NOW}, { kind: 'run_sequence', state: 'running' }).a, 'sequence');
  assert.equal(view(${NOW}, { kind: 'move_to', state: 'running' }).a, 'motion');
  assert.equal(view(${NOW}, { kind: 'grasp', state: 'succeeded' }).state, 'idle');
  // race: armd refused with MOTION_BUSY after the click
  ev({ type: 'select', deg: 180 });
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postErr', code: 'MOTION_BUSY', status: 409, kind: 'measure' });
  v = view(); assert.equal(v.state, 'busy'); assert.equal(v.a, 'measure'); assert.equal(v.live, false);
  assert.equal(m.pending, null, 'pending dropped');
  assert.deepEqual(m.out.map((e) => e.toast), ['busy']);
  camoReduce(m, { type: 'tick', now: ${NOW} + CAMO_RACE_MS + 1 });
  assert.equal(view(${NOW} + CAMO_RACE_MS + 1).state, 'idle');
  ev({ type: 'post', target: 180 }); ev({ type: 'postErr', code: 'CAMERA_ORIENTATION_BUSY', status: 409 });
  assert.equal(view().other, true);`);
pass('busy: live action names it, MOTION_BUSY race drops pending + toast, CAMERA_ORIENTATION_BUSY');

run(`reset('mirrored', 1);
  let v = view(); assert.equal(v.state, 'mixed'); assert.equal(v.mixed, true); assert.equal(v.cur, null);
  assert.equal(camoFixKeep('mirrored'), 0); assert.equal(camoFixKeep('flipped'), 180);
  reset('flipped', 1); assert.equal(view().state, 'mixed');
  ev({ type: 'select', deg: 180 }); v = view(); assert.equal(v.state, 'pending'); assert.equal(v.target, 180, 'a fix goes through the confirm box');`);
pass('mixed: mirrored / flipped, fix keeps top and bottom');

run(`reset();
  ev({ type: 'select', deg: 180 });
  snap('deg180', 2, { applied: null, state: 'restarting', changed_at_ms: 1700000000000, source: 'external' });
  assert.equal(m.pending, null, 'pending dropped');
  assert.deepEqual(m.out.map((e) => e.toast), ['drop', 'ext']);
  assert.equal(view().state, 'applying', 'external restart shows the camera restarting');
  snap('deg180', 2, { applied: 'deg180', state: 'ready' });
  let v = view(); assert.equal(v.state, 'ext'); assert.equal(v.dropped, 180);
  reset(); snap('deg180', 2); v = view(); assert.equal(v.state, 'ext'); assert.equal(v.cur, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['ext']);
  // armd restarted by the console save (revision reset) is a change elsewhere too
  reset('deg0', 7); snap('deg180', 1); assert.equal(view().state, 'ext');
  // a revision bump with the same orientation is no visible change
  reset(); snap('deg0', 2); assert.equal(view().state, 'idle'); assert.equal(m.out.length, 0);`);
pass('changed elsewhere: segment follows, note, pending dropped (ext.drop), toast');

run(`reset();
  ev({ type: 'post', target: 180, playing: true });
  ev({ type: 'postOk', revision: 2, state: 'restarting' });
  snap('deg0', 3, { applied: null, state: 'restarting' });
  assert.equal(m.apply, null); let v = view(); assert.equal(m.result.kind, 'drop'); assert.equal(m.result.d, 180);
  assert.deepEqual(m.out.map((e) => e.toast), ['drop']);
  // a newer revision seen before our POST reply arrives
  reset(); ev({ type: 'post', target: 180 }); snap('deg0', 5); ev({ type: 'postOk', revision: 2, state: 'restarting' });
  assert.equal(m.apply, null); assert.equal(m.result.kind, 'drop');
  // 200 already: nothing restarts
  reset(); ev({ type: 'post', target: 0 }); ev({ type: 'postOk', revision: 1, state: 'ready' }); assert.equal(view().state, 'idle');`);
pass('newer revision supersedes ours; 200 already');

// --- 2. OPERATOR_REQUIRED -> op-modal -> retry ---
async function opFlow(unlock) {
  const calls = [], dialogs = [];
  const replies = [{ status: 403, body: { code: 'OPERATOR_REQUIRED', message: 'unlock' } }, { status: 202, body: { revision: 2, state: 'restarting' } }];
  const c = vm.createContext({ console, assert, JSON, Promise });
  c.fetch = async (path, init) => {
    if (!init || init.method !== 'POST') return { ok: true, status: 200, json: async () => ({ effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' }) };
    calls.push([path, JSON.parse(init.body)]);
    const r = replies.shift();
    return { ok: r.status < 300, status: r.status, json: async () => r.body };
  };
  c.opRequire = (path, body, opt) => { dialogs.push([path, opt && opt.retry]); return Promise.resolve(unlock); };
  vm.runInContext(`
    ${constSource('CAMO_TIMEOUT_MS')} ${constSource('CAMO_RACE_MS')} ${constSource('CAMO_PATH')}
    ${['camoDeg', 'camoMixedOf', 'camoReduce', 'camoPost', 'camoApply', 'camoGet', 'camoDispatch'].map(fnSource).join('\n')}
    const CAMO = { srv: { effective: 'deg0', applied: 'deg0', revision: 1, state: 'ready' }, pending: 180, apply: null, result: null, note: null, out: [], getting: false, pollAt: 0 };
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
