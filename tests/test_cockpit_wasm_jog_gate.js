// Run with node; WASM jog input gate and gesture bookkeeping (wasm_jog.js) on a simulated page:
//   fence: releaseAll / invalidateControlIntents while Idle fence held inputs (no motion from a key held before)
//   lostptr: a Cartesian button input ends on lostpointercapture, blur and hide (as the button's hold logic)
//   grip: a gesture end resamples S.grip, so a later translation-only gesture holds the measured jaw
//   session: a new armd boot / socket with a lower jog_gen clears the ended-gesture watermark
//   confirm: jog_gen above the ended gesture clears wj.e.stop_unconfirmed (the 3-resend rule is unchanged)
//   torque_off: TORQUE_OFF and unknown jog_cause codes end active moves cleanly and clear stop_unconfirmed
//   rsign: Expert base R right (+r) yaws about base -z (legacy J5+ turns the camera to -y)
//   thru_centre: a stick held through its centre keeps the gesture (zero twist), reverses, and ends on release
//   lift_z: view-frame lift is base +z at the B601-DM inspect pose (base-frame twist from R(tcp rpy) · r_end_cam)
// WJ_SRC=<file> runs the cases against another wasm_jog.js (fail-before evidence); CASES=fence,... selects.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(process.env.WJ_SRC || path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');
if (!process.env.WJ_SRC) assert.ok(html.includes(wasmJogSrc.trim()), 'assembled cockpit must contain wasm_jog.js');

function fnSource(name) {
  const at = html.indexOf('function ' + name + '(');
  assert.notEqual(at, -1, 'missing function ' + name);
  return html.slice(at, html.indexOf('\n}', at) + 2);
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
    setInterval: () => 0, clearInterval: () => {},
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
  // a ready module that moves joint 0 a little per step
  const io = new Float64Array(64);
  let n = 0;
  Object.assign(ctx.WJ, {
    load: 'ready', modelRev: MODEL_REV, armDof: 6, period: PERIOD, caps: { linear_mps: 0.1, angular_rps: 0.5 }, lib: { STATUS: {} },
    mod: { io: () => io, step() { n++; for (let i = 0; i < 6; i++) io[40 + i] = 0.0001 * n; for (let i = 48; i < 54; i++) io[i] = 0; io[55] = 0; io[56] = 1; return 0; }, commit() {} },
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

const CASES = new Set((process.env.CASES || 'fence,lostptr,grip,session,confirm,torque_off,rsign,thru_centre,lift_z,look_joint_rate,look_tap').split(','));
// B601-DM at the inspect pose [0, -1.167, -1.565, 1.435, 0, 0, 0]: snapshot r_end_cam from armd --follower mock
// (rebot-b601dm.json) and the TCP the jog module reports there (xyz m, rpy rad).
const DM_R_END_CAM = [[0.0, 0.0, 1.0], [-0.9999999957076562, 9.265358966236544e-05, 0.0], [-9.265358966236544e-05, -0.9999999957076562, 0.0]];
const DM_INSPECT_TCP = [0.2499855051522936, 4.40799750898594e-7, 0.30020360862617634, -0.00010354535971971736, 1.0369926535783995, -0.000006214116390618279];
const near = (a, b, tol, msg) => assert.ok(a.length === b.length && a.every((x, i) => Math.abs(x - b[i]) <= tol), `${msg}: got [${a.map((x) => x.toFixed(4))}] want [${b.map((x) => x.toFixed(4))}]`);
const V = (o) => ({ x: 0, y: 0, z: 0, p: 0, r: 0, ...o });
const results = [];
async function run(name, fn) {
  if (!CASES.has(name)) return;
  try { await fn(); results.push(`ok   ${name}`); } catch (e) { results.push(`FAIL ${name}: ${e.message.split('\n').slice(0, 4).join(' ')}`); }
}

(async () => {
  await run('fence', async () => {
    // (a) a key held in joint mode, then the mode switch (setMode calls releaseAll before S.mode changes)
    let P = makePage(), S = P.ctx.S, WJ = P.ctx.WJ;
    S.mode = 'jog';
    P.key('keydown', 'KeyW'); P.run(100);
    P.ctx.callReleaseAll(); S.mode = 'cart';
    let t0 = P.now; P.run(400);
    assert.equal(P.jogFrames(t0).length, 0, `key held across the mode switch must not move (${P.jogFrames(t0).length} jog frames, state ${WJ.state})`);
    P.key('keyup', 'KeyW'); P.run(60);
    P.key('keydown', 'KeyW'); t0 = P.now; P.run(100);
    assert.ok(P.jogFrames(t0).length > 0, 'a fresh press after the release moves');
    // (b) a key pressed in cart mode, then invalidateControlIntents in the same turn while still Idle
    P = makePage(); S = P.ctx.S; WJ = P.ctx.WJ;
    P.key('keydown', 'KeyW'); P.ctx.callInvalidate();
    assert.equal(WJ.state, 'Idle');
    t0 = P.now; P.run(300);
    assert.equal(P.jogFrames(t0).length, 0, `key held across invalidateControlIntents in Idle must not move (${P.jogFrames(t0).length} jog frames)`);
    assert.equal(WJ.gate, 'Closed', 'gate stays Closed while the fenced key is held');
    assert.ok(P.releaseAllCalls === 0 && P.invalidateCalls === 1, 'the original invalidateControlIntents still runs');
    // (c) a key pressed in joint mode with nothing else: entering cart without releaseAll does not use it either
    P = makePage(); S = P.ctx.S;
    S.mode = 'jog'; P.key('keydown', 'KeyD'); P.run(60); S.mode = 'cart';
    t0 = P.now; P.run(300);
    assert.equal(P.jogFrames(t0).length, 0, 'a press made outside Cartesian mode never drives the WASM path');
  });

  await run('lostptr', async () => {
    const errs = [];
    for (const how of ['lostpointercapture', 'blur', 'hide']) try {
      const P = makePage(), WJ = P.ctx.WJ;
      P.ptr('pointerdown', 5);
      P.run(260);
      assert.equal(WJ.state, 'Active', `${how}: held Cartesian button arms after holdDelay`);
      const n0 = P.jogFrames().length;
      assert.ok(n0 > 0, `${how}: frames while held`);
      if (how === 'lostpointercapture') P.ptr('lostpointercapture', 5);
      else if (how === 'blur') P.fire('window', 'blur', { target: P.win });
      else { P.doc.hidden = true; P.fire('document', 'visibilitychange', {}); }
      const tEv = P.now;
      P.run(PERIOD);
      assert.notEqual(WJ.state, 'Active', `${how}: gesture ended within one period (state ${WJ.state})`);
      assert.equal(P.jogFrames(tEv).length, 0, `${how}: no frame after the event`);
      assert.equal([...WJ.inputs.keys()].filter((k) => k.startsWith('btn:')).length, 0, `${how}: button input released (inputs ${[...WJ.inputs.keys()]})`);
      // focus back, pointer still physically down but the hold is over: no motion until a fresh pointerdown
      if (how !== 'lostpointercapture') { P.doc.hidden = false; P.fire('window', 'focus', { target: P.win }); P.fire('document', 'visibilitychange', {}); }
      await P.flush(); P.run(600, (o) => ({ jog_gen: o.jog_gen + 1 })); await P.flush();
      const t1 = P.now; P.run(400);
      assert.equal(P.jogFrames(t1).length, 0, `${how}: no motion without a new press`);
      P.ptr('pointerup', 5);
      P.ptr('pointerdown', 6); const t2 = P.now; P.run(300);
      assert.ok(P.jogFrames(t2).length > 0, `${how}: a fresh press moves again (state ${WJ.state}, gate ${WJ.gate}, guard ${P.ctx.wjGuard(P.ctx.S.obs)})`);
    } catch (e) { errs.push(e.message.split('\n')[0]); }
    if (errs.length) throw new Error(errs.join(' | '));
  });

  await run('grip', async () => {
    const P = makePage(), S = P.ctx.S, WJ = P.ctx.WJ;
    P.key('keydown', 'KeyZ'); P.run(300);
    assert.equal(WJ.state, 'Active');
    assert.ok(S.grip > 0.55, `jaw gesture moved the jaw target (${S.grip})`);
    P.key('keyup', 'KeyZ'); P.run(PERIOD);
    assert.notEqual(WJ.state, 'Active');
    await P.flush(); P.run(600, (o) => ({ jog_gen: 12, positions: o.positions })); await P.flush();
    assert.equal(S.grip, 0.5, `gesture end resamples the jaw target from the observation (${S.grip})`);
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    const f = P.jogFrames(t0);
    assert.ok(f.length > 0, 'translation gesture moves');
    assert.ok(f.every((x) => x.m.positions[6] === 0.5), `translation-only gesture holds the measured jaw (jaw targets ${[...new Set(f.map((x) => x.m.positions[6]))]})`);
  });

  await run('session', async () => {
    for (const variant of ['boot_id', 'lower_jog_gen']) {
      const P = makePage(), S = P.ctx.S, WJ = P.ctx.WJ;
      P.key('keydown', 'KeyW'); P.run(200); P.key('keyup', 'KeyW'); P.run(PERIOD);
      await P.flush(); P.run(600);
      assert.equal(WJ.endedAt, 11, `${variant}: watermark recorded`);
      // armd restarted: a new socket and a new boot whose jog_gen starts low
      S.ws = P.mkWs(); S.leaseGeneration = 1; S.epoch = 1;
      const boot = variant === 'boot_id' ? BOOT_B : undefined;
      P.run(100, () => ({ jog_gen: 2, stop_generation: 0, boot_id: boot }));
      await P.flush();
      P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200, () => ({ jog_gen: 2, stop_generation: 0, boot_id: boot }));
      assert.ok(P.jogFrames(t0).length > 0, `${variant}: a new press works after an armd restart (guard ${P.ctx.wjGuard(S.obs)}, endedAt ${WJ.endedAt})`);
      assert.ok(P.jogFrames(t0).every((x) => x.m.jog.armed === 2), `${variant}: armed at the new boot's jog_gen`);
      P.key('keyup', 'KeyW');
    }
    // same socket, same boot, jog_gen not advanced: still refused (fail-closed)
    const P = makePage(), WJ = P.ctx.WJ;
    P.key('keydown', 'KeyW'); P.run(200); P.key('keyup', 'KeyW'); P.run(PERIOD); await P.flush(); P.run(600);
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    assert.equal(P.jogFrames(t0).length, 0, 'same session without a higher jog_gen stays unarmed');
    await P.flush();
    assert.equal(P.ctx.wjGuard(P.ctx.S.obs), 'wj.g.gen');
    assert.equal(WJ.endedAt, 11);
  });

  await run('confirm', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    P.key('keydown', 'KeyW'); P.run(200); P.key('keyup', 'KeyW'); P.run(PERIOD);
    // the Stop and its resends are never applied (jog_gen stays at the ended gesture)
    for (let i = 0; i < 8; i++) { await P.flush(); P.run(520); }
    assert.equal(P.stops.length, 4, `1 Stop + 3 resends (got ${P.stops.length})`);
    assert.equal(WJ.reason, 'wj.e.stop_unconfirmed');
    // the arm goes Idle (torque off) but jog_gen does not advance: still unarmed, reason kept
    P.ctx.canMove = () => false; P.run(300);
    assert.equal(WJ.reason, 'wj.e.stop_unconfirmed', 'Idle without a jog_gen advance does not clear stop_unconfirmed');
    assert.equal(P.ctx.wjGuard(P.ctx.S.obs), 'wj.g.arm');
    P.ctx.canMove = () => true;
    assert.equal(P.ctx.wjGuard(P.ctx.S.obs), 'wj.g.gen', 'and the generation guard still refuses');
    // the user's Stop (or a lease / epoch change) advances jog_gen: the end is confirmed
    P.run(60, () => ({ jog_gen: 12, stop_generation: 4 }));
    assert.equal(WJ.reason, '', `jog_gen above the ended gesture clears stop_unconfirmed (reason ${WJ.reason})`);
    assert.equal(WJ.stopResends, 0);
    assert.equal(P.stops.length, 4, 'no further Stop');
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    assert.ok(P.jogFrames(t0).length > 0, 'a new press arms');
  });

  await run('torque_off', async () => {
    for (const code of ['TORQUE_OFF', 'FUTURE_NEW_CAUSE']) {
      const P = makePage(), WJ = P.ctx.WJ;
      P.key('keydown', 'KeyW'); P.run(100);
      assert.equal(WJ.state, 'Active', `${code}: armed`);
      P.run(PERIOD, (o) => ({ jog_gen: o.jog_gen + 1, jog_cause: { gen: o.jog_gen + 1, code } }));
      assert.notEqual(WJ.state, 'Active', `${code}: jog_gen advance ends active gesture`);
      assert.equal(WJ.lastEnd && WJ.lastEnd.cause, 'jog_gen', `${code}: end cause is jog_gen`);
      assert.equal(WJ.lastEnd && WJ.lastEnd.vars && WJ.lastEnd.vars.code, code, `${code}: preserves cause code`);
      P.key('keyup', 'KeyW'); await P.flush(); P.run(PERIOD);
      assert.equal(WJ.state, 'Idle', `${code}: reaches Idle after stop ack`);
      assert.equal(P.ctx.wjStatusText().msg, 'wj.e.jog_gen', `${code}: status line renders cleanly`);
    }
    // Idle after watchdog park torque-off: jog_gen advances with TORQUE_OFF while stop_generation stays unchanged.
    const P = makePage(), WJ = P.ctx.WJ;
    P.key('keydown', 'KeyW'); P.run(200); P.key('keyup', 'KeyW'); P.run(PERIOD);
    for (let i = 0; i < 8; i++) { await P.flush(); P.run(520); }
    assert.equal(WJ.reason, 'wj.e.stop_unconfirmed');
    P.ctx.canMove = () => false;
    P.run(60, (o) => ({ jog_gen: 12, stop_generation: o.stop_generation, jog_cause: { gen: 12, code: 'TORQUE_OFF' } }));
    assert.equal(WJ.reason, '', 'TORQUE_OFF jog_gen advance clears stop_unconfirmed without stop_generation change');
    P.ctx.canMove = () => true;
    P.key('keydown', 'KeyW'); const t0 = P.now; P.run(200);
    assert.ok(P.jogFrames(t0).length > 0, 'new press arms immediately after re-enable without manual Stop');
    assert.ok(P.jogFrames(t0).every((x) => x.m.jog.armed === 12));
  });

  await run('rsign', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    WJ.armDof = 6;
    const { frame, tw } = P.ctx.wjTwist(V({ r: 1 }), DM_INSPECT_TCP);
    assert.equal(frame, 0, 'Expert base frame');
    near(tw, [0, 0, 0, 0, 0, -WJ.caps.angular_rps], 1e-12, 'R right = yaw about base -z');
    assert.ok(P.ctx.wjTwist(V({ r: -1 }), DM_INSPECT_TCP).tw[5] > 0, 'R left = yaw about base +z');
  });

  await run('thru_centre', async () => {
    const P = makePage(), S = P.ctx.S, WJ = P.ctx.WJ, C = P.ctx.C;
    // record the twist each step receives
    const tws = [], step0 = WJ.mod.step.bind(WJ.mod);
    WJ.mod.step = () => { const io = WJ.mod.io(); tws.push({ t: P.now, tw: Array.from(io.subarray(24, 30)) }); return step0(); };
    const pad = { id: 'pad-cxy', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    C.axes.xy = [1, 0]; // stick right: strafe right (base -y)
    // legs stay inside the 500 ms first-echo window (this page publishes no jog_echo)
    P.ptr('pointerdown', 9, pad);
    P.run(100);
    assert.equal(WJ.state, 'Active', 'stick right arms');
    const armed = WJ.g.armed;
    assert.ok(tws.at(-1).tw[1] < 0, `right leg strafes to -y (tw ${tws.at(-1).tw})`);
    C.axes.xy = [0, 0]; // finger still down at the centre
    let t0 = P.now; P.run(120);
    assert.equal(WJ.state, 'Active', `held at the centre keeps the gesture (state ${WJ.state}, last end ${WJ.lastEnd && WJ.lastEnd.cause})`);
    assert.ok(P.jogFrames(t0).length >= 5, `frames keep flowing at the centre (${P.jogFrames(t0).length})`);
    assert.ok(tws.filter((x) => x.t > t0).every((x) => x.tw.every((c) => c === 0)), 'zero twist while held at the centre');
    C.axes.xy = [-1, 0]; // through the centre to the left
    t0 = P.now; P.run(120);
    assert.equal(WJ.state, 'Active', `left leg in the same gesture (last end ${WJ.lastEnd && WJ.lastEnd.cause})`);
    assert.equal(WJ.g.armed, armed, 'same armed generation, no re-arm');
    assert.ok(tws.filter((x) => x.t > t0).every((x) => x.tw[1] > 0), 'left leg strafes to +y');
    assert.ok(P.jogFrames(t0).length >= 5 && P.jogFrames(t0).every((f) => f.m.jog.armed === armed), 'left leg frames sent');
    // back to the centre, then the finger lifts: the gesture ends at once
    C.axes.xy = [0, 0]; P.run(60);
    assert.equal(WJ.state, 'Active');
    P.ptr('pointerup', 9);
    const tUp = P.now;
    assert.notEqual(WJ.state, 'Active', 'release after the centre ends the gesture');
    assert.equal(WJ.lastEnd.cause, 'release');
    P.run(200);
    assert.equal(P.jogFrames(tUp).length, 0, 'no frame after the release');
    assert.equal(P.stops.length, 1, 'one Stop');
    assert.ok(S.ws, 'socket kept');
  });

  await run('lift_z', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    P.ctx.viewActive = () => true;
    const L = WJ.caps.linear_mps, A = WJ.caps.angular_rps;
    // without r_end_cam in the snapshot: unchanged camera-frame twist (lift = image up)
    WJ.body = { snapshot: {} };
    let r = P.ctx.wjTwist(V({ z: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2, 'no r_end_cam: camera frame');
    near(r.tw, [0, -L, 0, 0, 0, 0], 1e-12, 'no r_end_cam: lift = -y_cam');
    WJ.body = { snapshot: { r_end_cam: DM_R_END_CAM } };
    const Rc = P.ctx.wjCamR(DM_INSPECT_TCP);
    const toBase = (v3) => [0, 1, 2].map((i) => Rc[i][0] * v3[0] + Rc[i][1] * v3[1] + Rc[i][2] * v3[2]);
    r = P.ctx.wjTwist(V({ z: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2, 'view twist stays on FRAME_CAMERA (full 6-DOF orientation hold)');
    near(toBase(r.tw.slice(0, 3)), [0, 0, L], 1e-9, 'lift = base +z');
    // forward = optical axis (59.4 deg below horizontal at this pose), left = -x_cam (base +y)
    const p = DM_INSPECT_TCP[4];
    near(toBase(P.ctx.wjTwist(V({ x: 1 }), DM_INSPECT_TCP).tw.slice(0, 3)), [L * Math.cos(p), 0, -L * Math.sin(p)], 1e-3, 'forward = +z_cam');
    near(toBase(P.ctx.wjTwist(V({ y: 1 }), DM_INSPECT_TCP).tw.slice(0, 3)), [0, L, 0], 1e-3, 'left = -x_cam');
    // angular twist in camera frame: look right = +y_cam, look down = -x_cam
    near(toBase(P.ctx.wjTwist(V({ r: 1 }), DM_INSPECT_TCP).tw.slice(3, 6)), [-A * Math.sin(p), 0, -A * Math.cos(p)], 1e-3, 'look right = +y_cam rotation');
    near(toBase(P.ctx.wjTwist(V({ p: 1 }), DM_INSPECT_TCP).tw.slice(3, 6)), [0, A, 0], 1e-3, 'look down = -x_cam rotation = pitch down about base +y');
  });

  await run('look_joint_rate', async () => {
    const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
    P.ctx.viewActive = () => true;
    WJ.caps = { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8 };
    const calls = [];
    const io = WJ.mod.io();
    WJ.mod.step = () => {
      calls.push({ mode: io[34], frame: io[30], tw: Array.from(io.subarray(24, 30)), scale: io[32] });
      for (let i = 0; i < 6; i++) io[40 + i] = io[8 + i] + (io[34] === 1 ? io[24 + i] * io[32] * io[31] : 0);
      for (let i = 48; i < 54; i++) io[i] = 0;
      io[55] = 0; io[56] = 1;
      return 0;
    };
    const pad = { id: 'pad-srot', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    // Look up: sp = +1 -> v.p = -1 -> MODE_JOINT_RATE J4 = -0.8 rad/s
    C.axes.sp = 1; C.axes.sr = 0;
    P.ptr('pointerdown', 12, pad);
    P.run(80);
    assert.equal(WJ.state, 'Active');
    assert.ok(calls.length >= 3 && calls.every((c) => c.mode === 1), 'Simple look up uses MODE_JOINT_RATE');
    near(calls.at(-1).tw, [0, 0, 0, -0.8, 0, 0], 1e-12, 'look up = J4 -0.8 rad/s');
    // Look right: sr = +1 -> v.r = +1 -> MODE_JOINT_RATE J5 = +0.8 rad/s
    C.axes.sp = 0; C.axes.sr = 1;
    const n0 = calls.length;
    P.run(80);
    assert.ok(calls.slice(n0).every((c) => c.mode === 1), 'Simple look right uses MODE_JOINT_RATE');
    near(calls.at(-1).tw, [0, 0, 0, 0, 0.8, 0], 1e-12, 'look right = J5 +0.8 rad/s');
    P.ptr('pointerup', 12);
    assert.notEqual(WJ.state, 'Active');
  });

  await run('look_tap', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    P.ctx.viewActive = () => true;
    WJ.caps = { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8 };
    const io = WJ.mod.io();
    let q = [0, 0, 0, 0, 0, 0, 0.5];
    const calls = [];
    WJ.mod.step = () => {
      if (io[33] & 1) { q = Array.from(io.subarray(0, 7)); io[33] = 0; }
      calls.push({ t: P.now, mode: io[34], tw: Array.from(io.subarray(24, 30)) });
      for (let i = 0; i < 6; i++) io[40 + i] = q[i] + (io[34] === 1 ? io[24 + i] * io[32] * io[31] : 0);
      io[46] = q[6];
      for (let i = 48; i < 54; i++) io[i] = 0;
      io[55] = 0; io[56] = 1;
      return 0;
    };
    WJ.mod.commit = () => { q = Array.from(io.subarray(40, 47)); };
    // (a) Short tap (< 350 ms): 5 deg on J4- plays out via MODE_JOINT_RATE and ends cleanly after release
    const btnP = { closest: (sel) => (sel === '.cbtn' ? btnP : null), dataset: { ax: 'p', s: '-1' } };
    const tapRad = 5 * Math.PI / 180;
    P.ptr('pointerdown', 21, btnP);
    assert.equal(P.ctx.wjQueueLookTap('p', -1, tapRad), true);
    P.run(60);
    P.ptr('pointerup', 21); // lifted well before holdDelay (180 ms)
    assert.equal(WJ.state, 'Active', 'tap continues until queued angle completes');
    P.run(200);
    assert.notEqual(WJ.state, 'Active', `tap ends once angle completes (tap=${WJ.tap})`);
    assert.ok(calls.length > 0 && calls.every((c) => c.mode === 1), 'tap uses MODE_JOINT_RATE');
    assert.ok(Math.abs(q[3] - (-tapRad)) < 1e-6, `tap moved J4 by -5 deg (got ${q[3]}, want ${-tapRad})`);
    for (const j of [0, 1, 2, 4, 5]) assert.equal(q[j], 0, `tap must leave J${j + 1} unchanged`);
    // (b) Hold past holdDelay: tap + continuous hold stay in the same gesture without fencing
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, positions: q.slice(), commanded_positions: q.slice() }));
    const btnR = { closest: (sel) => (sel === '.cbtn' ? btnR : null), dataset: { ax: 'r', s: '1' } };
    const c0 = calls.length;
    P.ptr('pointerdown', 22, btnR);
    assert.equal(P.ctx.wjQueueLookTap('r', 1, 1 * Math.PI / 180), true);
    P.run(300); // crosses holdDelay (180 ms) while finger stays down
    assert.equal(WJ.state, 'Active', 'hold past holdDelay stays Active in the same gesture');
    assert.ok(calls.slice(c0).every((c) => c.mode === 1), 'hold continues in MODE_JOINT_RATE');
    assert.ok(q[4] > 0.08, `continuous hold advanced J5 past initial 1 deg tap (got ${q[4]})`);
    P.ptr('pointerup', 22);
    assert.notEqual(WJ.state, 'Active', 'release ends continuous hold');
  });

  for (const r of results) console.log(r);
  const failed = results.filter((r) => r.startsWith('FAIL')).length;
  console.log(failed ? `FAILED ${failed} case(s)` : `PASS test_cockpit_wasm_jog_gate (${results.length} cases)`);
  process.exit(failed ? 1 : 0);
})();
