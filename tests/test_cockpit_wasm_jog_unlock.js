// Run with node; the WASM jog model load after an operator unlock (wasm_jog.js wjOnOperator, auth.js
// opSessionStarted), on a simulated page whose /api/v1/kinematics/model answers OPERATOR_REQUIRED until the unlock:
//   unlock: load fails wj.r.operator -> fallback to legacy -> unlock -> load retried once -> owns after the gate
//   held: a key held across the unlock keeps the legacy family; no WASM frame until a fresh press after its release
//   locked: lock before the retry finishes switching keeps the legacy family (fail closed); no retry without operator
// WJ_SRC=<file> / AUTH_SRC=<file> run against other sources (fail-before evidence); CASES=unlock,... selects.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
const jogWasmLib = require(path.join(ROOT, 'src/api/jog_wasm.js'));
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(process.env.WJ_SRC || path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');
if (!process.env.WJ_SRC) assert.ok(html.includes(wasmJogSrc.trim()), 'assembled cockpit must contain wasm_jog.js');
const authSrc = fs.readFileSync(process.env.AUTH_SRC || path.join(ROOT, 'src/api/cockpit/shared/auth.js'), 'utf8');
if (!process.env.AUTH_SRC) assert.ok(html.includes(authSrc.trim()), 'assembled cockpit must contain auth.js');

function fnSource(name) {
  const at = html.indexOf('function ' + name + '(');
  assert.notEqual(at, -1, 'missing function ' + name);
  return html.slice(at, html.indexOf('\n}', at) + 2);
}
// auth.js before the fix has no unlock hook: the page then does nothing on unlock (AUTH_SRC fail-before runs)
function fnSourceIn(src, name) {
  const at = src.indexOf('function ' + name + '(');
  return src.slice(at, src.indexOf('\n', at) + 1);
}
function constSource(name) {
  const at = html.indexOf('const ' + name + ' = {');
  assert.notEqual(at, -1, 'missing const ' + name);
  return html.slice(at, html.indexOf('\n};', at) + 3);
}

const MODEL_REV = '0123456789abcdef';
const BOOT_A = 'aaaaaaaaaaaaaaaa', BOOT_B = 'bbbbbbbbbbbbbbbb';
const PERIOD = 20;

// One simulated page: event listeners, a socket that records frames, a manual clock.
function makePage() {
  const listeners = [];
  const on = (scope) => (type, fn) => listeners.push({ scope, type, fn });
  const frames = [], stops = [];
  const mkWs = () => ({ readyState: 1, bufferedAmount: 0, send(raw) { frames.push({ t: P.now, m: JSON.parse(raw) }); } });
  const win = { addEventListener: on('window') };
  const doc = { hidden: false, addEventListener: on('document'), querySelector: () => null, querySelectorAll: () => [] };
  const P = { now: 1000, frames, stops, listeners, win, doc, mkWs, releaseAllCalls: 0, invalidateCalls: 0 };
  const ctx = {
    console, Date, Math, Float64Array, URLSearchParams, Number, Array, Object, Map, Set, JSON, Promise, Error, String,
    performance: { now: () => P.now },
    QS: new URLSearchParams('cart=wasm'),
    window: win, document: doc,
    setInterval: () => 1, clearInterval: () => {},
    fetch: (url) => P.fetch(url),
    CLIENT_ID: 'test-client', LANG: 'en', i18nHooks: [], t: (k) => k, toast: () => {}, $: () => null,
    api: (p) => { stops.push({ t: P.now, path: p }); return Promise.resolve({ stop_generation: 1 }); },
    releaseAll: () => { P.releaseAllCalls++; },
    invalidateControlIntents: () => { P.invalidateCalls++; },
    gcOn: () => false, leaseModalOrPending: () => false, canMove: () => true, viewActive: () => false,
    speedScale: () => 1, gripFrac: (x) => x, gripNoWindup: (x) => x,
    clamp: (x, lo, hi) => Math.max(lo, Math.min(hi, x)),
    shape: (x) => x, promptTakeControl: () => {}, obsFresh: () => true, isLive: () => true, canSendStop: () => true,
    lockReason: () => '', isDeliberateStopTarget: () => false,
    CFG: { gripRate: 0.5, deadzone: 0.1, cart: { holdDelay: 180, tx: 'ws' } },
    C: { wq: [0, 0], axes: {}, gripJog: 0 },
    GRIP: 6, motionIntentSeq: 0,
  };
  ctx.S = {
    dof: 7, mode: 'cart', ws: mkWs(), leaseGeneration: 1, epoch: 7, sequenceId: 0, grip: 0.5, gripCmdAt: 0,
    auth: { enforced: true, role: 'program', expiresIn: null, expiresAt: null },
    streamActive: false, lastIntentAt: 0, servoTarget: null, presetRunning: false, schemaLoaded: true, bootId: BOOT_A,
    obs: obsWith({}),
  };
  ctx.gripRad = () => ctx.S.grip;
  vm.createContext(ctx);
  vm.runInContext(`
${armUiSrc}
${constSource('CART_CODES')}
${fnSource('sendServoFrame')}
${wasmJogSrc}
${authSrc.includes('function opSessionStarted(') ? fnSourceIn(authSrc, 'opSessionStarted') : 'function opSessionStarted() {}'}
this.opSessionStarted = opSessionStarted; this.wjLoad = wjLoad;
this.setArm = (d) => { ARM = d; };
this.WJ = WJ; this.wjTick = wjTick; this.wjGuard = wjGuard; this.wjStatusText = wjStatusText;
this.callReleaseAll = (o) => releaseAll(o);
this.callInvalidate = (o) => invalidateControlIntents(o);
`, ctx);
  const limits = Array.from({ length: 7 }, () => ({ min_position: -3.0, max_position: 3.0 }));
  ctx.setArm(ctx.armUiFromSchema({
    profile_id: 'rebot_b601dm', dof: 7, joint_names: ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'j7'], limits, gripper_joint: 6,
    gripper_policy: { closed_rad: 0.0, open_rad: 1.0 }, capabilities: { gripper: true }, ui: { declared: true, cartesian: 'client_ik_b601' },
  }));
  // the model endpoint answers OPERATOR_REQUIRED until P.operator; the module is a stub that moves joint 0 per step
  const io = new Float64Array(64);
  let n = 0;
  P.operator = false; P.fetches = [];
  P.fetch = async (url) => {
    P.fetches.push(url);
    if (!P.operator) return { ok: false, status: 403, json: async () => ({ code: 'OPERATOR_REQUIRED' }) };
    return { ok: true, status: 200, json: async () => ({ kin_abi: 3, build_id: 'b1', model_rev: MODEL_REV,
      wasm_jog: { available: true, kin_abi: 3, build_id: 'b1' },
      snapshot: { caps: { linear_mps: 0.1, angular_rps: 0.5, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 }, arm_dof: 6, servo_max_lead_rad: 0.2, served_period_s: PERIOD / 1000 } }) };
  };
  Object.assign(ctx.WJ, {
    lib: jogWasmLib,
    mod: { init: () => ({ ok: true, build_id: 'b1' }), io: () => io, step() { n++; for (let i = 0; i < 6; i++) io[40 + i] = 0.0001 * n; for (let i = 48; i < 54; i++) io[i] = 0; io[55] = 0; io[56] = 1; return 0; }, commit() {} },
  });
  P.ctx = ctx;
  P.fire = (scope, type, ev) => { for (const l of listeners) if (l.scope === scope && l.type === type) l.fn(ev); };
  P.key = (type, code) => P.fire('window', type, { type, code, key: code, repeat: false, target: { tagName: 'BODY' }, ctrlKey: false, metaKey: false, altKey: false });
  const btn = { closest: (sel) => (sel === '.cbtn' ? btn : null), dataset: { ax: 'x', s: '1' } };
  P.ptr = (type, pointerId, target = btn) => P.fire(type === 'pointerdown' ? 'document' : 'window', type, { type, pointerId, target });
  // advance the clock in ticks; each tick publishes a fresh observation (optionally changed) first
  P.run = (ms, change) => {
    for (let t = 0; t < ms; t += PERIOD) {
      P.now += PERIOD;
      ctx.S.obs = obsWith({ ...(change ? change(ctx.S.obs) : {}) }, ctx.S.obs);
      ctx.wjTick();
    }
  };
  P.jogFrames = (from = 0) => frames.filter((f) => f.t > from && f.m.jog);
  P.flush = () => new Promise((r) => setImmediate(r));
  return P;
}
function obsWith(over, prev) {
  return {
    positions: [0, 0, 0, 0, 0, 0, 0.5], commanded_positions: [0, 0, 0, 0, 0, 0, 0.5],
    tcp: { xyz_m: [0.25, 0, 0.25], rpy_rad: [0, 0, 0] }, model_rev: MODEL_REV, boot_id: BOOT_A,
    jog_gen: 11, stop_generation: 3,
    ...(prev ? { positions: prev.positions, jog_gen: prev.jog_gen, stop_generation: prev.stop_generation, boot_id: prev.boot_id } : {}),
    ...over,
  };
}

const CASES = new Set((process.env.CASES || 'unlock,held,locked').split(','));
const results = [];
async function run(name, fn) {
  if (!CASES.has(name)) return;
  try { await fn(); results.push(`ok   ${name}`); } catch (e) { results.push(`FAIL ${name}: ${e.message.split('\n').slice(0, 4).join(' ')}`); }
}
// first load refused (no operator), then the fallback switch in Idle with nothing held
async function failedPage() {
  const P = makePage(), WJ = P.ctx.WJ;
  await P.ctx.wjLoad(); await P.flush();
  assert.equal(WJ.load, 'failed'); assert.equal(WJ.reason, 'wj.r.operator');
  P.run(100);
  assert.equal(WJ.owns, false, 'refused load switches to the legacy family');
  return P;
}
async function unlock(P) {
  P.operator = true; P.ctx.S.auth.role = 'operator';
  P.ctx.opSessionStarted();
  for (let i = 0; i < 5; i++) await P.flush();
}

(async () => {
  await run('unlock', async () => {
    const P = await failedPage(), WJ = P.ctx.WJ;
    const n0 = P.fetches.length;
    await unlock(P);
    assert.equal(P.fetches.filter((u) => u.includes('/kinematics/model')).length - n0, 1, 'one model load retried after the unlock');
    assert.equal(WJ.load, 'ready', `load ready after the unlock (reason ${WJ.reason})`);
    P.run(60);
    assert.equal(WJ.owns, true, 'WASM path owns again after the gate (Idle, nothing held)');
    assert.equal(P.ctx.wjStatusText().badge, 'wj.badge.ready', 'status shows WASM jog ready');
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    const f = P.jogFrames(t0);
    assert.ok(f.length > 0, `a press sends WASM jog frames (state ${WJ.state}, guard ${P.ctx.wjGuard(P.ctx.S.obs)})`);
    assert.ok(f.every((x) => x.m.model_rev === MODEL_REV && x.m.jog.armed === 11), 'frames tagged with model_rev and jog');
    P.key('keyup', 'KeyW');
    // a second unlock event does not reload a ready module
    const n1 = P.fetches.length; P.ctx.opSessionStarted(); await P.flush();
    assert.equal(P.fetches.length, n1, 'no reload when ready');
  });

  await run('held', async () => {
    const P = await failedPage(), WJ = P.ctx.WJ;
    P.key('keydown', 'KeyW'); P.run(100); // legacy family drives this press
    await unlock(P);
    assert.equal(WJ.load, 'ready');
    const t0 = P.now; P.run(400);
    assert.equal(WJ.owns, false, 'no switch while the key is held');
    assert.equal(P.jogFrames(t0).length, 0, 'no WASM frame while the key from before the unlock is held');
    assert.equal(P.ctx.wjStatusText().msg, 'wj.r.reclaim', 'status says WASM jog loaded and waits for the release');
    P.key('keyup', 'KeyW'); P.run(60);
    assert.equal(WJ.owns, true, 'switch after the release');
    assert.equal(P.jogFrames(t0).length, 0, 'the release itself sends no WASM frame');
    P.key('keydown', 'KeyW'); const t1 = P.now; P.run(200);
    assert.ok(P.jogFrames(t1).length > 0, 'a fresh press sends WASM frames');
  });

  await run('locked', async () => {
    let P = await failedPage(), WJ = P.ctx.WJ;
    // an auth status event without the operator role does not retry
    const n0 = P.fetches.length; P.ctx.opSessionStarted(); await P.flush();
    assert.equal(P.fetches.length, n0, 'no retry without the operator role');
    // unlock with a key held, lock before the release: the legacy family stays
    P.key('keydown', 'KeyW'); P.run(60);
    await unlock(P);
    assert.equal(WJ.load, 'ready');
    P.ctx.S.auth.role = 'program'; P.operator = false;
    P.key('keyup', 'KeyW'); P.run(100);
    assert.equal(WJ.owns, false, 'locked before the switch: no WASM ownership');
    assert.equal(WJ.reason, 'wj.r.operator');
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    assert.equal(P.jogFrames(t0).length, 0, 'no WASM frame after the lock');
    // a retry that is refused again keeps the legacy family and fences nothing
    P = await failedPage(); WJ = P.ctx.WJ;
    P.ctx.S.auth.role = 'operator'; P.ctx.opSessionStarted(); for (let i = 0; i < 5; i++) await P.flush();
    assert.equal(WJ.load, 'failed'); assert.equal(WJ.owns, false); assert.equal(WJ.reclaim, false);
  });

  for (const r of results) console.log(r);
  const failed = results.filter((r) => r.startsWith('FAIL')).length;
  console.log(failed ? `FAILED ${failed} case(s)` : `PASS test_cockpit_wasm_jog_unlock (${results.length} cases)`);
  process.exit(failed ? 1 : 0);
})();
