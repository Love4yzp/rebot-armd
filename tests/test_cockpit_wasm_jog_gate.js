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
const jogWasmLib = require(path.join(ROOT, 'src/api/jog_wasm.js'));
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wsSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/ws.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(process.env.WJ_SRC || path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');
if (!process.env.WJ_SRC) {
  assert.ok(html.includes(wasmJogSrc.trim()), 'assembled cockpit must contain wasm_jog.js');
  assert.ok(wsSrc.includes('wjObserveAcceptedObs(o)'), 'shared/ws.js applyObservation must forward accepted observations to wjObserveAcceptedObs');
}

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
  const P = { now: 1000, frames, stops, listeners, win, doc, mkWs, releaseAllCalls: 0, invalidateCalls: 0, stopGen: 3, deferStop: false, failNextStop: null, pendingStops: [] };
  const ctx = {
    console, Date, Math, Float64Array, URLSearchParams, Number, Array, Object, Map, Set, JSON, Promise, Error, String,
    performance: { now: () => P.now },
    QS: new URLSearchParams('cart=wasm'),
    window: win, document: doc,
    setInterval: () => 0, clearInterval: () => {},
    CLIENT_ID: 'test-client', LANG: 'en', i18nHooks: [], t: (k) => k, toast: () => {}, $: () => null,
    api: (p) => {
      stops.push({ t: P.now, path: p });
      if (p === '/api/v1/motion/stop') {
        if (P.failNextStop) {
          const err = P.failNextStop;
          P.failNextStop = null;
          return Promise.reject(err);
        }
        if (P.deferStop) {
          return new Promise((resolve, reject) => P.pendingStops.push({
            ack(sg) { const gen = sg ?? ++P.stopGen; if (gen > P.stopGen) P.stopGen = gen; resolve({ stop_generation: gen }); },
            fail(e) { reject(e || Object.assign(new Error('timeout'), { code: 'COMMAND_TIMEOUT' })); },
          }));
        }
        P.stopGen++;
        return Promise.resolve({ stop_generation: P.stopGen });
      }
      return Promise.resolve({ stop_generation: P.stopGen });
    },
    releaseAll: () => { P.releaseAllCalls++; },
    invalidateControlIntents: () => { P.invalidateCalls++; },
    gcOn: () => false, leaseModalOrPending: () => false, canMove: () => true, viewActive: () => false,
    speedScale: () => 1, gripFrac: (x) => x, gripNoWindup: (x) => x,
    clamp: (x, lo, hi) => Math.max(lo, Math.min(hi, x)),
    shape: (x) => x, promptTakeControl: () => {}, obsFresh: () => true, isLive: () => true, canSendStop: () => true,
    lockReason: () => '', isDeliberateStopTarget: () => false,
    CFG: { gripRate: 0.5, deadzone: 0.1, cart: { holdDelay: 180, steps: [1, 5, 10], tx: 'ws' } },
    C: { wq: [0, 0], axes: {}, gripJog: 0, stepIdx: 1 },
    DEG: 180 / Math.PI,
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
this.wjRearm = wjRearm; this.wjOnReply = wjOnReply;
this.wjObserveAcceptedObs = wjObserveAcceptedObs;
this.callApi = (p, b, o) => api(p, b, o);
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
    load: 'ready', modelRev: MODEL_REV, armDof: 6, period: PERIOD, caps: { linear_mps: 0.1, angular_rps: 0.5 }, lib: jogWasmLib,
    mod: { io: () => io, step() { n++; for (let i = 0; i < 6; i++) io[40 + i] = 0.0001 * n; for (let i = 48; i < 54; i++) io[i] = 0; io[55] = 0; io[56] = 1; return 0; }, commit() {} },
  });
  P.ctx = ctx;
  P.fire = (scope, type, ev) => { for (const l of listeners) if (l.scope === scope && l.type === type) l.fn(ev); };
  P.key = (type, code) => P.fire('window', type, { type, code, key: code, repeat: false, target: { tagName: 'BODY' }, ctrlKey: false, metaKey: false, altKey: false });
  const btn = { closest: (sel) => (sel === '.cbtn' ? btn : null), dataset: { ax: 'x', s: '1' } };
  P.ptr = (type, pointerId, target = btn) => P.fire(type === 'pointerdown' ? 'document' : 'window', type, { type, pointerId, target });
  // accept one observation through the production applyObservation -> wjObserveAcceptedObs hook (without ticking)
  P.acceptObs = (over) => {
    ctx.S.obs = obsWith(over || {}, ctx.S.obs);
    ctx.wjObserveAcceptedObs(ctx.S.obs);
    return ctx.S.obs;
  };
  // advance the clock in ticks; each tick publishes a fresh observation (optionally changed) first
  P.run = (ms, change) => {
    for (let t = 0; t < ms; t += PERIOD) {
      P.now += PERIOD;
      P.acceptObs(change ? change(ctx.S.obs) : {});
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

const CASES = new Set((process.env.CASES || 'fence,lostptr,grip,session,confirm,torque_off,rsign,thru_centre,lift_z,look_joint_rate,look_tap,look_tap_cancel,look_tap_stall,look_tap_single_flight,look_key_parity,expert_look_joint_rate,stall_restart_obs_gap,stall_restart_cap_4th,stall_no_restart_on_fault').split(','));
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

    // Frame 1 with different measured (o.tcp) and commanded (seed) orientations:
    // lift must project using the reseeded target orientation so base-frame twist has zero horizontal drift.
    const P2 = makePage(), WJ2 = P2.ctx.WJ, S2 = P2.ctx.S, C2 = P2.ctx.C;
    const { IO } = jogWasmLib;
    P2.ctx.viewActive = () => true;
    WJ2.body = { snapshot: { r_end_cam: DM_R_END_CAM, served_period_s: PERIOD / 1000 } };
    const measTcp = [0.20, 0.05, 0.25, 0.35, 0.25, 0.60]; // markedly different orientation from DM_INSPECT_TCP
    const seedJoints = [0, -1.167, -1.565, 1.435, 0, 0, 0.5];
    const measJoints = [0.2, -1.0, -1.4, 1.1, 0.1, 0, 0.5];
    S2.obs = obsWith({
      positions: measJoints,
      commanded_positions: seedJoints,
      tcp: { xyz_m: measTcp.slice(0, 3), rpy_rad: measTcp.slice(3, 6) },
    });
    const io2 = WJ2.mod.io();
    const liftTwists = [];
    WJ2.mod.step = () => {
      if (io2[IO.FLAGS] & 1) io2[IO.FLAGS] = 0;
      const tw = Array.from(io2.subarray(IO.TWIST, IO.TWIST + 6));
      if (tw.some((x) => x !== 0)) liftTwists.push({ frame: io2[IO.FRAME], tw });
      for (let i = 0; i < 6; i++) io2[IO.Q_TARGET + i] = seedJoints[i];
      io2[IO.Q_TARGET + 6] = seedJoints[6];
      for (let i = 0; i < 6; i++) io2[IO.TCP + i] = DM_INSPECT_TCP[i]; // FK(seed)
      io2[IO.LIMITED] = 0; io2[IO.SCALE] = 1;
      return 0;
    };
    const padZ = { id: 'pad-sz', closest: (sel) => (sel === '.cbtn' ? null : padZ) };
    C2.axes.sz = 1;
    P2.ptr('pointerdown', 77, padZ);
    P2.run(PERIOD, () => ({
      positions: measJoints,
      commanded_positions: seedJoints,
      tcp: { xyz_m: measTcp.slice(0, 3), rpy_rad: measTcp.slice(3, 6) },
    }));
    assert.equal(liftTwists.length, 1, 'one real lift step sent on frame 1');
    assert.equal(liftTwists[0].frame, 2, 'frame 1 lift stays in FRAME_CAMERA');
    near(toBase(liftTwists[0].tw.slice(0, 3)), [0, 0, WJ2.caps.linear_mps], 1e-9, 'frame 1 lift uses reseeded orientation (zero horizontal drift)');
    P2.ptr('pointerup', 77);
  });

  await run('look_joint_rate', async () => {
    const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
    const { IO, STEP_MODE } = jogWasmLib;
    P.ctx.viewActive = () => true;
    WJ.caps = { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 };
    const calls = [];
    const io = WJ.mod.io();
    WJ.mod.step = () => {
      calls.push({ mode: io[IO.MODE], frame: io[IO.FRAME], tw: Array.from(io.subarray(IO.TWIST, IO.TWIST + 6)), scale: io[IO.SPEED_SCALE] });
      for (let i = 0; i < 6; i++) io[IO.Q_TARGET + i] = io[IO.Q_MEAS + i] + (io[IO.MODE] === STEP_MODE.JOINT_RATE ? io[IO.TWIST + i] * io[IO.SPEED_SCALE] * io[IO.DT] : 0);
      for (let i = IO.TCP; i < IO.TCP + 6; i++) io[i] = 0;
      io[IO.LIMITED] = 0; io[IO.SCALE] = 1;
      return 0;
    };
    const pad = { id: 'pad-srot', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    // Look up: sp = +1 -> v.p = -1 -> MODE_JOINT_RATE J4 = -0.8 rad/s
    C.axes.sp = 1; C.axes.sr = 0;
    P.ptr('pointerdown', 12, pad);
    P.run(80);
    assert.equal(WJ.state, 'Active');
    assert.ok(calls.length >= 3 && calls.every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 2), 'Simple look up uses MODE_JOINT_RATE (FRAME_CAMERA)');
    near(calls.at(-1).tw, [0, 0, 0, -0.8, 0, 0], 1e-12, 'look up = J4 -0.8 rad/s');
    // Look right: sr = +1 -> v.r = +1 -> MODE_JOINT_RATE J5 = +0.8 rad/s
    C.axes.sp = 0; C.axes.sr = 1;
    const n0 = calls.length;
    P.run(80);
    assert.ok(calls.slice(n0).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 2), 'Simple look right uses MODE_JOINT_RATE (FRAME_CAMERA)');
    near(calls.at(-1).tw, [0, 0, 0, 0, 0.8, 0], 1e-12, 'look right = J5 +0.8 rad/s');
    P.ptr('pointerup', 12);
    assert.notEqual(WJ.state, 'Active');
  });

  function installJointRateMock(P, opts = {}) {
    const WJ = P.ctx.WJ;
    const { IO, STEP_MODE } = jogWasmLib;
    P.ctx.viewActive = () => true;
    WJ.caps = { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 };
    const io = WJ.mod.io();
    let q = [0, 0, 0, 0, 0, 0, 0.5];
    const calls = [];
    WJ.mod.step = () => {
      if (io[IO.FLAGS] & 1) { q = Array.from(io.subarray(IO.Q_RESEED, IO.Q_RESEED + 7)); io[IO.FLAGS] = 0; }
      const call = { t: P.now, mode: io[IO.MODE], frame: io[IO.FRAME], tw: Array.from(io.subarray(IO.TWIST, IO.TWIST + 6)), scale: io[IO.SPEED_SCALE], dt: io[IO.DT] };
      calls.push(call);
      if (opts.onStep) return opts.onStep(io, q, call);
      for (let i = 0; i < 6; i++) {
        const dq = io[IO.MODE] === STEP_MODE.JOINT_RATE ? io[IO.TWIST + i] * io[IO.SPEED_SCALE] * Math.min(io[IO.DT], 1.5 * PERIOD / 1000) : 0;
        io[IO.Q_TARGET + i] = q[i] + dq;
      }
      io[IO.Q_TARGET + 6] = q[6];
      for (let i = IO.TCP; i < IO.TCP + 6; i++) io[i] = 0;
      io[IO.LIMITED] = 0; io[IO.SCALE] = 1;
      return 0;
    };
    WJ.mod.commit = () => { q = Array.from(io.subarray(IO.Q_TARGET, IO.Q_TARGET + 7)); };
    return { calls, getQ: () => q.slice() };
  }

  await run('look_tap', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    const { STEP_MODE } = jogWasmLib;
    const { calls, getQ } = installJointRateMock(P);
    // (a) Short tap (< 350 ms): 5 deg on J4- waits for matching final driven echo before sending Stop,
    //     and normal pointerup followed by lostpointercapture preserves playback.
    const btnP = { closest: (sel) => (sel === '.cbtn' ? btnP : null), dataset: { ax: 'p', s: '-1' } };
    const tapRad = 5 * Math.PI / 180;
    P.ptr('pointerdown', 21, btnP);
    assert.equal(P.ctx.wjQueueLookTap('p', -1, tapRad, 'btn:p:-1:21'), true);
    P.run(60);
    P.ptr('pointerup', 21);
    P.ptr('lostpointercapture', 21); // normal browser order after pointerup: must NOT cancel tap
    assert.equal(WJ.state, 'Active', 'tap continues after pointerup + lostpointercapture');
    // Run until remainder hits 0 while echoing an earlier seq (< final tap seq, delayed RT processing) -> Stop must wait.
    let tapFinalSeq = 0;
    P.run(120, () => {
      if (!tapFinalSeq && WJ.tap.waitSeq > 0) tapFinalSeq = WJ.tap.waitSeq;
      const f = P.jogFrames().at(-1);
      const maxLagSeq = tapFinalSeq ? tapFinalSeq - 1 : (f ? f.m.jog.seq - 1 : 0);
      const lagFrame = maxLagSeq >= 1 ? P.jogFrames().find((x) => x.m.jog.seq === maxLagSeq) : null;
      return lagFrame ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: maxLagSeq, positions: lagFrame.m.positions.slice() } } : {};
    });
    assert.equal(WJ.tap.rem, 0, 'tap remainder reached 0');
    assert.ok(WJ.tap.waitSeq > 0, 'waiting for final driven echo');
    assert.equal(WJ.state, 'Active', 'must stay Active until final driven echo arrives');
    assert.equal(P.stops.length, 0, 'no premature Stop before final driven echo');
    // Now deliver the matching final driven echo: tap ends cleanly on the next tick.
    const finalFrame = P.jogFrames().find((x) => x.m.jog.seq === WJ.tap.waitSeq);
    assert.ok(finalFrame, 'final tap frame recorded');
    P.run(PERIOD, () => ({ jog_echo: { lease_generation: 1, armed: 11, driven_seq: finalFrame.m.jog.seq, positions: finalFrame.m.positions.slice() } }));
    assert.notEqual(WJ.state, 'Active', 'tap ends cleanly once final driven echo confirms target');
    assert.equal(WJ.tap, null, 'tap cleared on end');
    assert.equal(P.stops.length, 1, 'one Stop after final echo confirmation');
    assert.ok(calls.length > 0 && calls.every((c) => c.mode === STEP_MODE.JOINT_RATE), 'tap uses MODE_JOINT_RATE');
    const q = getQ();
    assert.ok(Math.abs(q[3] - (-tapRad)) < 1e-6, `tap moved J4 by -5 deg (got ${q[3]}, want ${-tapRad})`);
    for (const j of [0, 1, 2, 4, 5]) assert.equal(q[j], 0, `tap must leave J${j + 1} unchanged`);

    // (b) Short tap finishes while button is still down (< holdDelay), then releases BEFORE echo arrives:
    //     must preserve waitSeq and wait for echo instead of sending premature Stop.
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, positions: q.slice(), commanded_positions: q.slice() }));
    const stopsB0 = P.stops.length;
    const btnR = { closest: (sel) => (sel === '.cbtn' ? btnR : null), dataset: { ax: 'r', s: '1' } };
    P.ptr('pointerdown', 210, btnR);
    assert.equal(P.ctx.wjQueueLookTap('r', 1, 1 * Math.PI / 180, 'btn:r:1:210'), true);
    P.run(60); // 1 deg finishes on tick 1; ticks 2-3 run while button is still down (< holdDelay 180 ms)
    assert.equal(WJ.tap.rem, 0, '1 deg tap finished remainder');
    assert.ok(WJ.tap.waitSeq > 0, 'waitSeq preserved while button is still down before holdDelay');
    P.ptr('pointerup', 210); // release before final echo arrives
    assert.equal(WJ.state, 'Active', 'release before echo must wait for final echo');
    assert.equal(P.stops.length, stopsB0, 'no premature Stop before echo arrives');
    const fB = P.jogFrames().find((x) => x.m.jog.armed === P.ctx.S.obs.jog_gen && x.m.jog.seq === WJ.tap.waitSeq);
    P.run(PERIOD, () => ({ jog_echo: { lease_generation: 1, armed: P.ctx.S.obs.jog_gen, driven_seq: fB.m.jog.seq, positions: fB.m.positions.slice() } }));
    assert.notEqual(WJ.state, 'Active', 'ends cleanly once echo arrives');
    assert.equal(P.stops.length, stopsB0 + 1, 'Stop sent after echo confirmation');

    // (c) Hold past holdDelay: tap + continuous hold stay in the same gesture without fencing.
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, positions: getQ(), commanded_positions: getQ() }));
    const c0 = calls.length;
    P.ptr('pointerdown', 22, btnR);
    assert.equal(P.ctx.wjQueueLookTap('r', 1, 1 * Math.PI / 180, 'btn:r:1:22'), true);
    P.run(300); // crosses holdDelay (180 ms) while finger stays down
    assert.equal(WJ.state, 'Active', 'hold past holdDelay stays Active in the same gesture');
    assert.equal(WJ.tap, null, 'tap promoted into continuous hold');
    assert.ok(calls.slice(c0).every((c) => c.mode === STEP_MODE.JOINT_RATE), 'hold continues in MODE_JOINT_RATE');
    assert.ok(getQ()[4] > 0.08, `continuous hold advanced J5 past initial 1 deg tap (got ${getQ()[4]})`);
    P.ptr('pointerup', 22);
    assert.notEqual(WJ.state, 'Active', 'release ends continuous hold immediately');

    // (d) Bounded wait when final echo never catches up to waitSeq: ends within bounded interval.
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, positions: getQ(), commanded_positions: getQ() }));
    const stopsBefore = P.stops.length;
    P.ptr('pointerdown', 23, btnP);
    assert.equal(P.ctx.wjQueueLookTap('p', -1, 1 * Math.PI / 180, 'btn:p:-1:23'), true);
    P.ptr('pointerup', 23);
    P.run(PERIOD); // completes 1 deg tap in 1 tick, enters waitSeq
    assert.equal(WJ.state, 'Active', 'waiting for echo');
    // Feed echo stuck at seq 1 with mismatched target so no_echo does not fire before bounded tap wait
    P.run(300, () => ({ jog_echo: { lease_generation: 1, armed: P.ctx.S.obs.jog_gen, driven_seq: 1, positions: [0, 0, 0, 0, 0, 0, 0.5] } }));
    assert.notEqual(WJ.state, 'Active', 'bounded echo wait must end tap cleanly');
    assert.equal(WJ.lastEnd.cause, 'no_echo', 'bounded echo wait ends with no_echo');
    assert.equal(P.stops.length, stopsBefore + 1, 'Stop sent when bounded wait expires');

    // (e) Zero-motion terminal step at position limit preserves earlier unconfirmed moving waitSeq.
    const P3 = makePage(), WJ3 = P3.ctx.WJ;
    const { IO, LIMITED } = jogWasmLib;
    let tickN = 0;
    installJointRateMock(P3, {
      onStep(io, q3) {
        tickN++;
        for (let i = 0; i < 7; i++) io[IO.Q_TARGET + i] = q3[i];
        if (tickN === 1) {
          io[IO.Q_TARGET + 3] = q3[3] - 0.016; // tick 1 moves partway
          io[IO.LIMITED] = 0; io[IO.SCALE] = 1;
        } else {
          io[IO.LIMITED] = LIMITED.POSITION_LIMIT | (1 << 3); // tick 2 clamped with zero motion
          io[IO.SCALE] = 1;
        }
        for (let i = IO.TCP; i < IO.TCP + 6; i++) io[i] = 0;
        return 0;
      },
    });
    P3.ptr('pointerdown', 24, btnP);
    assert.equal(P3.ctx.wjQueueLookTap('p', -1, 5 * Math.PI / 180, 'btn:p:-1:24'), true);
    P3.ptr('pointerup', 24);
    P3.run(40); // tick 1 moves (waitSeq=1), tick 2 hits position limit (rem=0, must keep waitSeq=1)
    assert.equal(WJ3.state, 'Active', 'must still wait for tick 1 moving echo after zero-motion limit clamp');
    assert.equal(WJ3.tap.rem, 0, 'remainder cleared at position limit');
    assert.equal(WJ3.tap.waitSeq, 1, 'unconfirmed moving waitSeq preserved');
    const f1 = P3.jogFrames().find((x) => x.m.jog.seq === 1);
    P3.run(PERIOD, () => ({ jog_echo: { lease_generation: 1, armed: 11, driven_seq: 1, positions: f1.m.positions.slice() } }));
    assert.notEqual(WJ3.state, 'Active', 'ends once tick 1 moving echo arrives');
  });

  await run('look_tap_cancel', async () => {
    for (const ev of ['pointercancel', 'lostpointercapture']) {
      // (a) Cancelled BEFORE the first jog tick -> zero frames, zero wrist motion.
      const P1 = makePage(), WJ1 = P1.ctx.WJ;
      const { getQ: getQ1 } = installJointRateMock(P1);
      const btn = { closest: (sel) => (sel === '.cbtn' ? btn : null), dataset: { ax: 'p', s: '-1' } };
      P1.ptr('pointerdown', 31, btn);
      assert.equal(P1.ctx.wjQueueLookTap('p', -1, 5 * Math.PI / 180, 'btn:p:-1:31'), true);
      P1.ptr(ev, 31);
      P1.run(200);
      assert.equal(P1.jogFrames().length, 0, `${ev} before first tick must send 0 jog frames`);
      assert.equal(getQ1()[3], 0, `${ev} before first tick must produce 0 wrist motion`);
      assert.equal(WJ1.tap, null, `${ev} before first tick clears tap`);

      // (b) Cancelled DURING playback -> discards remainder immediately and sends Stop.
      const P2 = makePage(), WJ2 = P2.ctx.WJ;
      const { getQ: getQ2 } = installJointRateMock(P2);
      P2.ptr('pointerdown', 32, btn);
      assert.equal(P2.ctx.wjQueueLookTap('p', -1, 10 * Math.PI / 180, 'btn:p:-1:32'), true);
      P2.run(60); // 3 ticks into a ~218 ms tap
      assert.equal(WJ2.state, 'Active');
      const qAtCancel = getQ2()[3];
      assert.ok(qAtCancel < -0.02 && Math.abs(WJ2.tap.rem) > 0.05, `${ev}: mid-tap remainder still active`);
      const tCancel = P2.now;
      P2.ptr(ev, 32);
      assert.notEqual(WJ2.state, 'Active', `${ev} mid-tap must end gesture immediately`);
      assert.equal(WJ2.tap, null, `${ev} mid-tap must clear tap`);
      P2.run(200);
      assert.equal(P2.jogFrames(tCancel).length, 0, `${ev} mid-tap must send no frames after cancellation`);
      assert.equal(getQ2()[3], qAtCancel, `${ev} mid-tap must not move further`);
      assert.equal(P2.stops.length, 1, `${ev} mid-tap sends Stop`);
    }
  });

  await run('look_tap_stall', async () => {
    // Released tap blocked by LAG_HOLD (returns OK with dq == 0) while driven_seq advances at fixed target:
    // must cancel the tap and send Stop instead of looping forever.
    const P = makePage(), WJ = P.ctx.WJ;
    const { IO, LIMITED } = jogWasmLib;
    installJointRateMock(P, {
      onStep(io, q) {
        for (let i = 0; i < 7; i++) io[IO.Q_TARGET + i] = q[i];
        for (let i = IO.TCP; i < IO.TCP + 6; i++) io[i] = 0;
        io[IO.LIMITED] = LIMITED.LAG_HOLD | (1 << 3);
        io[IO.SCALE] = 0;
        return 0;
      },
    });
    const btn = { closest: (sel) => (sel === '.cbtn' ? btn : null), dataset: { ax: 'p', s: '-1' } };
    P.ptr('pointerdown', 41, btn);
    assert.equal(P.ctx.wjQueueLookTap('p', -1, 5 * Math.PI / 180, 'btn:p:-1:41'), true);
    P.ptr('pointerup', 41);
    P.run(2000, () => {
      const last = P.jogFrames().at(-1);
      return last ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: last.m.jog.seq, positions: [0, 0, 0, 0, 0, 0, 0.5] } } : {};
    });
    assert.notEqual(WJ.state, 'Active', 'stalled released tap must end gesture');
    assert.equal(WJ.tap, null, 'stalled released tap clears tap');
    assert.equal(P.stops.length, 1, 'stalled released tap sends Stop');
    assert.ok(P.jogFrames().length <= 2, `stalled tap must stop promptly (got ${P.jogFrames().length} frames)`);
  });

  await run('look_tap_single_flight', async () => {
    const { STEP_MODE } = jogWasmLib;
    const tapRad = 5 * Math.PI / 180;
    const btnP = { closest: (sel) => (sel === '.cbtn' ? btnP : null), dataset: { ax: 'p', s: '-1' } };
    const btnR = { closest: (sel) => (sel === '.cbtn' ? btnR : null), dataset: { ax: 'r', s: '1' } };
    const padMove = { id: 'pad-sxy', closest: (sel) => (sel === '.cbtn' ? null : padMove) };
    const padLook = { id: 'pad-srot', closest: (sel) => (sel === '.cbtn' ? null : padLook) };

    // (a) Tap during held stick -> ignored (no queue), stick continues undisturbed.
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      const { calls, getQ } = installJointRateMock(P);
      // Even a stick held at centre in Idle blocks taps (Rule 1).
      C.axes.sxy = [0, 0];
      P.ptr('pointerdown', 50, padMove);
      assert.equal(WJ.state, 'Idle');
      P.ptr('pointerdown', 51, btnP);
      assert.equal(P.ctx.wjQueueLookTap('p', -1, tapRad, 'btn:p:-1:51'), false, 'tap ignored while stick is held at centre');
      P.ptr('pointerup', 51);
      assert.equal(WJ.tap, null);
      // Deflect stick -> Active in FRAME_CAMERA; tap while Active is also ignored.
      C.axes.sxy = [1, 0];
      P.run(60);
      assert.equal(WJ.state, 'Active');
      const n0 = calls.length;
      P.key('keydown', 'KeyQ');
      P.key('keyup', 'KeyQ');
      P.ptr('pointerdown', 52, btnR);
      assert.equal(P.ctx.wjQueueLookTap('r', 1, tapRad, 'btn:r:1:52'), false, 'tap ignored while stick is Active');
      P.ptr('pointerup', 52);
      P.run(80);
      assert.equal(WJ.state, 'Active', 'stick gesture continues undisturbed');
      assert.equal(WJ.tap, null, 'no tap queued');
      assert.ok(calls.slice(n0).every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 2), 'stick stays in FRAME_CAMERA');
      assert.equal(getQ()[3], 0, 'J4 unchanged');
      assert.equal(getQ()[4], 0, 'J5 unchanged');
      P.ptr('pointerup', 50);
    }

    // (b) Stick during running tap -> tap cancelled (Stop, Stopping, normal fence); stick starts after Stop (re-grab).
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      const { calls, getQ } = installJointRateMock(P);
      P.ptr('pointerdown', 61, btnP);
      assert.equal(P.ctx.wjQueueLookTap('p', -1, 10 * Math.PI / 180, 'btn:p:-1:61'), true);
      P.ptr('pointerup', 61);
      P.run(40); // 2 ticks into tap
      assert.equal(WJ.state, 'Active');
      const qAtCancel = getQ()[3];
      assert.ok(qAtCancel < -0.02 && Math.abs(qAtCancel) < 0.08, `mid-tap J4=${qAtCancel}`);
      const tCancel = P.now;
      C.axes.sxy = [1, 0];
      P.ptr('pointerdown', 62, padMove);
      assert.equal(WJ.state, 'Stopping', 'stick during tap cancels tap into Stopping');
      assert.equal(WJ.tap, null, 'tap cleared on stick press');
      assert.equal(WJ.gate, 'Closed', 'normal fence closes gate while cancelling stick is down');
      assert.equal(P.stops.length, 1, 'one Stop sent to end cancelled tap');
      P.run(100);
      assert.equal(P.jogFrames(tCancel).length, 0, 'zero frames sent while Stopping / fenced');
      assert.equal(getQ()[3], qAtCancel, 'tap does not advance after cancellation');
      // After Stop completes and jog_gen advances, re-grabbing stick starts translation cleanly.
      P.ptr('pointerup', 62);
      await P.flush();
      P.run(60, (o) => ({ jog_gen: o.jog_gen + 1, positions: getQ(), commanded_positions: getQ() }));
      assert.equal(WJ.state, 'Idle');
      assert.equal(WJ.gate, 'Open');
      const cStick = calls.length;
      const tGrab = P.now;
      P.ptr('pointerdown', 63, padMove);
      P.run(80);
      assert.equal(WJ.state, 'Active', 'stick starts after Stop + re-grab');
      assert.ok(P.jogFrames(tGrab).length >= 3, 'stick sends frames after Stop');
      assert.ok(calls.slice(cStick).every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 2), 'stick runs in FRAME_CAMERA');
      P.ptr('pointerup', 63);
    }

    // (c) Keyboard tap then pointer tap -> second cancels first (both mid-tap Active and pre-tick Idle).
    {
      // Active mid-tap:
      const P = makePage(), WJ = P.ctx.WJ;
      const { getQ } = installJointRateMock(P);
      P.key('keydown', 'KeyQ');
      P.key('keyup', 'KeyQ');
      P.run(40); // 2 ticks into J4+ keyboard tap
      assert.equal(WJ.state, 'Active');
      const q4AtCancel = getQ()[3];
      assert.ok(q4AtCancel > 0.02 && q4AtCancel < tapRad - 0.01, `mid-tap J4=${q4AtCancel}`);
      const tCancel = P.now;
      P.ptr('pointerdown', 71, btnR);
      assert.equal(P.ctx.wjQueueLookTap('r', 1, tapRad, 'btn:r:1:71'), false, 'second tap does not start while cancelling first');
      assert.equal(WJ.state, 'Stopping', 'pointer tap cancels active keyboard tap into Stopping');
      assert.equal(WJ.tap, null, 'tap cleared');
      assert.equal(P.stops.length, 1, 'Stop sent for cancelled keyboard tap');
      P.ptr('pointerup', 71);
      P.run(200);
      assert.equal(P.jogFrames(tCancel).length, 0, 'no frames after cancellation');
      assert.equal(getQ()[3], q4AtCancel, 'first tap stopped where cancelled');
      assert.equal(getQ()[4], 0, 'second tap did not overlap or queue');

      // Pre-tick Idle (between ticks):
      const P0 = makePage(), WJ0 = P0.ctx.WJ;
      const { getQ: getQ0 } = installJointRateMock(P0);
      P0.key('keydown', 'KeyQ');
      P0.key('keyup', 'KeyQ');
      assert.ok(WJ0.tap && WJ0.state === 'Idle', 'keyboard tap pending in Idle');
      P0.ptr('pointerdown', 72, btnR);
      assert.equal(P0.ctx.wjQueueLookTap('r', 1, tapRad, 'btn:r:1:72'), false, 'second tap ignored while cancelling pending first');
      assert.equal(WJ0.tap, null, 'pending keyboard tap cancelled');
      P0.ptr('pointerup', 72);
      P0.run(200);
      assert.equal(P0.jogFrames().length, 0, 'zero frames sent when pre-tick tap cancelled');
      assert.equal(getQ0()[3], 0);
      assert.equal(getQ0()[4], 0);
    }

    // (d) Continuous held look stick + held translation: look stays on MODE_JOINT_RATE, hands off to FRAME_CAMERA on release.
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      const { calls } = installJointRateMock(P);
      C.axes.sp = 0; C.axes.sr = 1;
      P.ptr('pointerdown', 81, padLook);
      P.run(60);
      C.axes.sxy = [0, 1];
      P.ptr('pointerdown', 82, padMove);
      P.run(80);
      assert.ok(calls.every((c) => c.mode === STEP_MODE.JOINT_RATE), 'held look stays on MODE_JOINT_RATE');
      const c2 = calls.length;
      P.ptr('pointerup', 81);
      P.run(80);
      assert.ok(calls.slice(c2).every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 2), 'held translation takes over cleanly');
      P.ptr('pointerup', 82);
      assert.notEqual(WJ.state, 'Active');
    }
  });

  await run('look_key_parity', async () => {
    const P = makePage(), WJ = P.ctx.WJ;
    const { STEP_MODE } = jogWasmLib;
    const { calls, getQ } = installJointRateMock(P);
    const stepRad = P.ctx.CFG.cart.steps[P.ctx.C.stepIdx] / P.ctx.DEG; // 5 deg

    // (a) keydown + keyup BETWEEN two jog ticks: still plays out exact discrete step on J4+.
    P.key('keydown', 'KeyQ');
    P.key('keyup', 'KeyQ');
    P.run(220, () => {
      const f = P.jogFrames().at(-1);
      return f ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: f.m.jog.seq, positions: f.m.positions.slice() } } : {};
    });
    assert.ok(calls.length > 0 && calls.every((c) => c.mode === STEP_MODE.JOINT_RATE), 'key tap uses MODE_JOINT_RATE');
    assert.ok(Math.abs(getQ()[3] - stepRad) < 1e-6, `key tap between ticks moved J4 by +5 deg (got ${getQ()[3]}, want ${stepRad})`);
    assert.notEqual(WJ.state, 'Active', 'key tap ends cleanly after driven echo');

    // (b) Holding ArrowRight past holdDelay: tap + continuous hold in MODE_JOINT_RATE without replaying tap.
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, positions: getQ(), commanded_positions: getQ() }));
    const c0 = calls.length;
    P.key('keydown', 'ArrowRight');
    P.run(320, () => {
      const f = P.jogFrames().at(-1);
      return f ? { jog_echo: { lease_generation: 1, armed: P.ctx.S.obs.jog_gen, driven_seq: f.m.jog.seq, positions: f.m.positions.slice() } } : {};
    });
    assert.equal(WJ.state, 'Active', 'held look key stays Active past holdDelay');
    assert.ok(calls.slice(c0).every((c) => c.mode === STEP_MODE.JOINT_RATE), 'held look key stays on MODE_JOINT_RATE');
    assert.ok(getQ()[4] > stepRad + 0.04, `held look key advanced J5 continuously past tap (got ${getQ()[4]})`);
    P.key('keyup', 'ArrowRight');
    assert.notEqual(WJ.state, 'Active', 'keyup ends continuous look key hold immediately');
  });

  await run('expert_look_joint_rate', async () => {
    const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C, S = P.ctx.S;
    const { IO, STEP_MODE } = jogWasmLib;
    const { calls, getQ } = installJointRateMock(P);
    S.ui = 'expert';
    P.ctx.viewActive = () => false; // Expert base frame
    const padCp = { id: 'pad-cp', closest: (sel) => (sel === '.cbtn' ? null : padCp) };
    const padCxy = { id: 'pad-cxy', closest: (sel) => (sel === '.cbtn' ? null : padCxy) };

    // (a) Expert base look_right: only J5 moves (legacy joint mapping) at look_wmax_base_rps = 1.5 rad/s (FRAME_BASE = 0)
    C.axes.p = 0; C.axes.r = 1;
    P.ptr('pointerdown', 91, padCp);
    P.run(120);
    assert.equal(WJ.state, 'Active');
    assert.ok(calls.length >= 5 && calls.every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 0), 'Expert base look_right uses MODE_JOINT_RATE (FRAME_BASE)');
    near(calls.at(-1).tw, [0, 0, 0, 0, 1.5, 0], 1e-12, 'Expert look_right = J5 +1.5 rad/s');
    const qAfterRight = getQ();
    assert.ok(qAfterRight[4] > 0.10, `Expert look_right moved J5 > 0.10 rad (got ${qAfterRight[4]})`);
    for (const j of [0, 1, 2, 3, 5]) assert.equal(qAfterRight[j], 0, `Expert look_right must leave J${j + 1} at 0`);

    // (b) Expert base look_up: only J4 moves at look_wmax_base_rps = 1.5 rad/s (J4-only per design, FRAME_BASE = 0)
    const cUp0 = calls.length;
    C.axes.p = 1; C.axes.r = 0;
    P.run(120);
    assert.ok(calls.slice(cUp0).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 0), 'Expert base look_up uses MODE_JOINT_RATE (FRAME_BASE)');
    near(calls.at(-1).tw, [0, 0, 0, -1.5, 0, 0], 1e-12, 'Expert look_up = J4 -1.5 rad/s');
    const qAfterUp = getQ();
    assert.ok(qAfterUp[3] < -0.10, `Expert look_up moved J4 < -0.10 rad (got ${qAfterUp[3]})`);
    for (const j of [0, 1, 2, 5]) assert.equal(qAfterUp[j], 0, `Expert look_up must leave J${j + 1} at 0`);
    assert.equal(qAfterUp[4], qAfterRight[4], 'Expert look_up must leave J5 unchanged');

    // Custom look_wmax_base_rps from snapshot caps overrides the 1.5 rad/s default in Expert base frame
    WJ.caps.look_wmax_base_rps = 1.2;
    const cCustom0 = calls.length;
    C.axes.p = 0; C.axes.r = 1;
    P.run(40);
    assert.ok(calls.slice(cCustom0).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 0), 'custom base look uses MODE_JOINT_RATE (FRAME_BASE)');
    near(calls.at(-1).tw, [0, 0, 0, 0, 1.2, 0], 1e-12, 'Expert base look honors custom look_wmax_base_rps');
    WJ.caps.look_wmax_base_rps = 1.5;

    // (c) Translation + look held together stays Cartesian (FRAME_BASE = 0)
    const cBoth0 = calls.length;
    C.axes.xy = [0, 1]; C.axes.p = 0; C.axes.r = 1;
    P.ptr('pointerdown', 92, padCxy);
    P.run(80);
    const bothCalls = calls.slice(cBoth0);
    assert.ok(bothCalls.length >= 3 && bothCalls.every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 0), 'translation + look stays Cartesian in base frame');
    assert.ok(bothCalls.at(-1).tw[0] > 0 && bothCalls.at(-1).tw[5] < 0, 'combined Cartesian twist carries both linear x and angular -z');

    // Releasing translation returns held pad-cp cleanly to MODE_JOINT_RATE (FRAME_BASE)
    const cBack0 = calls.length;
    P.ptr('pointerup', 92);
    P.run(80);
    assert.ok(calls.slice(cBack0).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 0), 'releasing translation returns Expert look to MODE_JOINT_RATE (FRAME_BASE)');
    P.ptr('pointerup', 91);
    assert.notEqual(WJ.state, 'Active');

    // (d) Expert view frame: look-only uses MODE_JOINT_RATE J5-only at view_wmax_rps = 0.8 rad/s (FRAME_CAMERA = 2); mixed stays Cartesian
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, stop_generation: P.stopGen }));
    P.ctx.viewActive = () => true;
    const cView0 = calls.length;
    C.axes.p = 0; C.axes.r = 1;
    P.ptr('pointerdown', 93, padCp);
    P.run(80);
    assert.ok(calls.slice(cView0).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 2), 'Expert view frame look_right uses MODE_JOINT_RATE (FRAME_CAMERA)');
    near(calls.at(-1).tw, [0, 0, 0, 0, 0.8, 0], 1e-12, 'Expert view look_right = J5 +0.8 rad/s');
    const cViewMix = calls.length;
    C.axes.xy = [0, 1];
    P.ptr('pointerdown', 94, padCxy);
    P.run(80);
    const mixViewCalls = calls.slice(cViewMix);
    assert.ok(mixViewCalls.length >= 3 && mixViewCalls.every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 2), 'Expert view mixed translation + look stays Cartesian (FRAME_CAMERA)');
    assert.ok(mixViewCalls.at(-1).tw[2] > 0 && mixViewCalls.at(-1).tw[4] > 0, 'Expert view mixed twist preserves forward (+z_cam) and look-right (+y_cam)');
    P.ptr('pointerup', 94);
    P.ptr('pointerup', 93);

    // (e) Simple view compatibility: held centered translation pad + held centered look pad stays MODE_JOINT_RATE (FRAME_CAMERA)
    await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, stop_generation: P.stopGen }));
    S.ui = 'simple';
    const padSxy = { id: 'pad-sxy', closest: (sel) => (sel === '.cbtn' ? null : padSxy) };
    const padSrot = { id: 'pad-srot', closest: (sel) => (sel === '.cbtn' ? null : padSrot) };
    C.axes.sxy = [0, 0]; C.axes.sp = 0; C.axes.sr = 1;
    P.ptr('pointerdown', 95, padSrot);
    P.ptr('pointerdown', 96, padSxy);
    P.run(40);
    C.axes.sr = 0; // both pads held at centre in Simple view
    const cSimpleCenter = calls.length;
    P.run(60);
    assert.ok(calls.slice(cSimpleCenter).length >= 2 && calls.slice(cSimpleCenter).every((c) => c.mode === STEP_MODE.JOINT_RATE && c.frame === 2), 'Simple view centered translation + centered look stays MODE_JOINT_RATE (FRAME_CAMERA)');
    P.ptr('pointerup', 96);
    P.ptr('pointerup', 95);
    assert.equal(IO.MODE, 34);
  });

  await run('stall_restart_obs_gap', async () => {
    const P = makePage(), S = P.ctx.S, WJ = P.ctx.WJ, C = P.ctx.C;
    const pad = { id: 'pad-cxy', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    const tickWithoutObs = (ms) => {
      for (let t = 0; t < ms; t += PERIOD) { P.now += PERIOD; P.ctx.wjTick(); }
    };
    const echoObs = (o) => {
      const last = P.jogFrames().at(-1);
      return (last && last.m.jog.armed === o.jog_gen)
        ? { jog_echo: { lease_generation: 1, armed: o.jog_gen, driven_seq: last.m.jog.seq, positions: last.m.positions.slice() } }
        : {};
    };

    // (a) 1 s obs gap right after mousedown -> ends with no_obs, stops, then auto-restarts once post-Stop obs resumes
    C.axes.xy = [1, 0];
    P.ptr('pointerdown', 101, pad);
    P.run(60, echoObs);
    assert.equal(WJ.state, 'Active');
    assert.equal(WJ.g.armed, 11);
    const framesBeforeGap = P.jogFrames().length;
    assert.ok(framesBeforeGap >= 2);
    // Freeze observations for 1000 ms while finger stays down
    tickWithoutObs(300);
    assert.notEqual(WJ.state, 'Active', 'obs gap > 250 ms ends gesture');
    assert.equal(WJ.lastEnd.cause, 'no_obs');
    await P.flush(); // Stop ack completes
    const tAfterStop = P.now;
    tickWithoutObs(700); // remaining 700 ms of 1 s stall: still no fresh obs -> must stay Idle & send 0 frames
    await P.flush(); // settle any 500 ms stop resend promise before obs resumes (as real browser ticks do)
    assert.equal(WJ.state, 'Idle', 'stays Idle while observations remain stale');
    assert.equal(P.jogFrames(tAfterStop).length, 0, 'zero frames during obs stall');
    // Observations resume after 1 s gap with jog_gen & stop_generation matching the recovery Stop ACK
    const tResume = P.now;
    const sg1 = P.stopGen;
    P.run(120, (o) => ({ jog_gen: 12, stop_generation: sg1, jog_cause: { gen: 12, code: 'STOPPED' }, ...echoObs({ ...o, jog_gen: 12 }) }));
    assert.equal(WJ.state, 'Active', 'gesture auto-restarts while finger stays down');
    assert.equal(WJ.g.armed, 12, 'restarted gesture arms on new jog_gen');
    const f1 = P.jogFrames(tResume);
    assert.ok(f1.length >= 4 && f1.every((f) => f.m.jog.armed === 12 && f.m.jog.stop_generation === sg1), 'frames continue on new armed gen & post-Stop stop_generation');
    assert.ok(WJ.log.some((e) => e.ev === 'restart' && e.cause === 'no_obs' && e.n === 1 && e.jog_gen === 12), 'restart logged with wjNote');

    // (b) Jog MOTION_TIMEOUT while held: must NOT arm on cached pre-Stop obs after Stop ACK; arms only once post-Stop obs arrives (n=2)
    P.run(PERIOD, () => ({ jog_gen: 13, stop_generation: sg1, jog_cause: { gen: 13, code: 'MOTION_TIMEOUT' } }));
    assert.notEqual(WJ.state, 'Active', 'MOTION_TIMEOUT ends gesture');
    assert.equal(WJ.lastEnd.cause, 'jog_gen');
    await P.flush(); // Stop ACK increments P.stopGen to sg1 + 1 BEFORE any new obs arrives
    const sg2 = P.stopGen;
    assert.equal(sg2, sg1 + 1);
    const tPreObs = P.now;
    tickWithoutObs(60); // cached obs still at sg1 < sg2 -> must NOT restart or emit stale stop_generation frame
    assert.equal(WJ.state, 'Idle', 'must wait for post-Stop observation matching ack stop_generation');
    assert.equal(P.jogFrames(tPreObs).length, 0, 'zero frames emitted with pre-Stop stop_generation');
    const tMt = P.now;
    P.run(100, (o) => ({ jog_gen: 14, stop_generation: sg2, jog_cause: { gen: 14, code: 'STOPPED' }, ...echoObs({ ...o, jog_gen: 14 }) }));
    assert.equal(WJ.state, 'Active', 'MOTION_TIMEOUT auto-restarts once post-Stop obs arrives');
    assert.equal(WJ.g.armed, 14);
    const f2 = P.jogFrames(tMt);
    assert.ok(f2.length >= 3 && f2[0].m.jog.stop_generation === sg2, 'first restarted frame carries post-Stop stop_generation');
    assert.ok(WJ.log.some((e) => e.ev === 'restart' && e.cause === 'MOTION_TIMEOUT' && e.n === 2), 'MOTION_TIMEOUT restart logged');

    // (c) no_echo while held: centered stick must NOT consume restart until deflected (n=3)
    const staleEcho = P.jogFrames().at(-1);
    P.run(600, () => ({ jog_gen: 14, stop_generation: sg2, jog_echo: { lease_generation: 1, armed: 14, driven_seq: staleEcho.m.jog.seq, positions: staleEcho.m.positions.slice() } }));
    assert.notEqual(WJ.state, 'Active', 'stalled echo ends gesture with no_echo');
    assert.equal(WJ.lastEnd.cause, 'no_echo');
    await P.flush();
    const sg3 = P.stopGen;
    C.axes.xy = [0, 0]; // stick centered while obs recovers
    const tCenter = P.now;
    P.run(100, () => ({ jog_gen: 15, stop_generation: sg3, jog_cause: { gen: 15, code: 'STOPPED' } }));
    assert.equal(WJ.state, 'Idle', 'centered stick stays Idle without consuming restart');
    assert.equal(P.jogFrames(tCenter).length, 0, 'zero frames while centered');
    assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 2, 'centered stick does not increment restart log');
    C.axes.xy = [1, 0]; // deflect while still held -> restarts immediately
    const tNe = P.now;
    P.run(100, (o) => ({ jog_gen: 15, stop_generation: sg3, jog_cause: { gen: 15, code: 'STOPPED' }, ...echoObs({ ...o, jog_gen: 15 }) }));
    assert.equal(WJ.state, 'Active', 'no_echo auto-restarts once stick deflected');
    assert.equal(WJ.g.armed, 15);
    assert.ok(P.jogFrames(tNe).length >= 3);
    assert.ok(WJ.log.some((e) => e.ev === 'restart' && e.cause === 'no_echo' && e.n === 3), 'no_echo restart logged');
    P.ptr('pointerup', 101);
    assert.notEqual(WJ.state, 'Active');

    // (d) Releasing finger during Stopping cancels pending restart
    await P.flush(); P.run(40, () => ({ jog_gen: 16, stop_generation: P.stopGen, jog_cause: { gen: 16, code: 'STOPPED' } }));
    P.ptr('pointerdown', 102, pad);
    P.run(60, echoObs);
    assert.equal(WJ.state, 'Active');
    tickWithoutObs(300);
    assert.equal(WJ.lastEnd.cause, 'no_obs');
    P.ptr('pointerup', 102); // release before Stopping/obs recovery
    await P.flush();
    const tRel = P.now;
    P.run(160, () => ({ jog_gen: 17, stop_generation: P.stopGen, jog_cause: { gen: 17, code: 'STOPPED' } }));
    assert.equal(WJ.state, 'Idle', 'releasing finger during stall cancels restart');
    assert.equal(P.jogFrames(tRel).length, 0, 'zero frames after release during stall');

    // (e) No restart for taps when a tap ends with no_echo
    const Ptap = makePage(), WJtap = Ptap.ctx.WJ;
    installJointRateMock(Ptap);
    const btnP = { closest: (sel) => (sel === '.cbtn' ? btnP : null), dataset: { ax: 'p', s: '-1' } };
    Ptap.ptr('pointerdown', 103, btnP);
    assert.equal(Ptap.ctx.wjQueueLookTap('p', -1, 1 * Math.PI / 180, 'btn:p:-1:103'), true);
    Ptap.ptr('pointerup', 103);
    Ptap.run(PERIOD);
    Ptap.run(300, () => ({ jog_echo: { lease_generation: 1, armed: 11, driven_seq: 1, positions: [0, 0, 0, 0, 0, 0, 0.5] } }));
    assert.equal(WJtap.lastEnd.cause, 'no_echo');
    await Ptap.flush();
    const tTap = Ptap.now;
    Ptap.run(200, () => ({ jog_gen: 12, stop_generation: Ptap.stopGen, jog_cause: { gen: 12, code: 'STOPPED' } }));
    assert.equal(WJtap.state, 'Idle', 'tap ending with no_echo must not restart');
    assert.equal(Ptap.jogFrames(tTap).length, 0, 'no frames after tap no_echo');
    assert.equal(WJtap.log.filter((e) => e.ev === 'restart').length, 0, 'zero restart events for tap');
    assert.ok(S.ws);
  });

  await run('stall_restart_cap_4th', async () => {
    const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
    const pad = { id: 'pad-cxy', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    const tickWithoutObs = (ms) => {
      for (let t = 0; t < ms; t += PERIOD) { P.now += PERIOD; P.ctx.wjTick(); }
    };
    const echoObs = (o) => {
      const last = P.jogFrames().at(-1);
      return (last && last.m.jog.armed === o.jog_gen)
        ? { jog_echo: { lease_generation: 1, armed: o.jog_gen, driven_seq: last.m.jog.seq, positions: last.m.positions.slice() } }
        : {};
    };
    C.axes.xy = [1, 0];
    P.ptr('pointerdown', 111, pad);
    P.run(60, echoObs);
    assert.equal(WJ.state, 'Active');
    let gen = 11;
    // 3 consecutive stalls on one physical press -> all 3 restart
    for (let k = 1; k <= 3; k++) {
      tickWithoutObs(300);
      assert.equal(WJ.lastEnd.cause, 'no_obs', `stall ${k}: ended with no_obs`);
      await P.flush();
      gen++;
      const sg = P.stopGen;
      P.run(100, (o) => ({ jog_gen: gen, stop_generation: sg, jog_cause: { gen, code: 'STOPPED' }, ...echoObs({ ...o, jog_gen: gen }) }));
      assert.equal(WJ.state, 'Active', `stall ${k}: restarted`);
      assert.equal(WJ.g.armed, gen);
    }
    assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 3, 'exactly 3 auto restarts logged');
    // 4th stall on the same physical press -> NO restart
    tickWithoutObs(300);
    assert.equal(WJ.lastEnd.cause, 'no_obs', '4th stall ended with no_obs');
    await P.flush();
    gen++;
    const t4 = P.now;
    P.run(300, () => ({ jog_gen: gen, stop_generation: P.stopGen, jog_cause: { gen, code: 'STOPPED' } }));
    assert.equal(WJ.state, 'Idle', '4th stall must NOT auto-restart');
    assert.equal(WJ.gate, 'Closed', 'gate stays Closed after 4th stall while held');
    assert.equal(P.jogFrames(t4).length, 0, 'zero frames after 4th stall');
    assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 3, 'still 3 restarts');
    // Release and fresh press resets the per-press restart budget
    P.ptr('pointerup', 111);
    P.run(40, () => ({ jog_gen: gen, stop_generation: P.stopGen }));
    assert.equal(WJ.gate, 'Open');
    P.ptr('pointerdown', 112, pad);
    P.run(60, echoObs);
    assert.equal(WJ.state, 'Active', 'fresh press arms again');
    tickWithoutObs(300);
    await P.flush();
    gen++;
    const sgNew = P.stopGen;
    P.run(100, (o) => ({ jog_gen: gen, stop_generation: sgNew, jog_cause: { gen, code: 'STOPPED' }, ...echoObs({ ...o, jog_gen: gen }) }));
    assert.equal(WJ.state, 'Active', 'fresh press gets a fresh 3-restart budget');
    assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 4);
    P.ptr('pointerup', 112);
  });

  await run('stall_no_restart_on_fault', async () => {
    const pad = { id: 'pad-cxy', closest: (sel) => (sel === '.cbtn' ? null : pad) };
    const tickWithoutObs = (P, ms) => {
      for (let t = 0; t < ms; t += PERIOD) { P.now += PERIOD; P.ctx.wjTick(); }
    };

    // (a) Fault during active hold (TORQUE_OFF + canMove false) -> no restart even after fault clears
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 121, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      P.ctx.canMove = () => false;
      P.run(PERIOD, () => ({ jog_gen: 12, stop_generation: P.stopGen, jog_cause: { gen: 12, code: 'TORQUE_OFF' }, fault: { code: 'MOTOR_FAULT' } }));
      assert.notEqual(WJ.state, 'Active');
      await P.flush();
      P.ctx.canMove = () => true;
      const t0 = P.now;
      P.run(300, () => ({ jog_gen: 13, stop_generation: P.stopGen, jog_cause: { gen: 13, code: 'STOPPED' }, fault: null }));
      assert.equal(WJ.state, 'Idle', 'fault during hold must not auto-restart');
      assert.equal(P.jogFrames(t0).length, 0);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0);
      P.ptr('pointerup', 121);
    }

    // (b) Two accepted observations between ticks during Stopping (protective obs overwritten by clean obs before wjTick)
    for (const [label, obsPatch, dropCanMove] of [
      ['fault_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'TORQUE_OFF' }, fault: { code: 'FAULT' } }, true],
      ['collision_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'BLOCKED_HOLD' }, collision: { active: true } }, false],
      ['limit_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'STOPPED' }, motion_limit: { reason: 'joint_limit', joint: 0 } }, false],
      ['gripper_force_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'STOPPED' }, motion_limit: { reason: 'gripper_force', joint: 6 } }, false],
      ['empty_limit_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'STOPPED' }, motion_limit: {} }, false],
      ['power_null_during_stopping', { jog_gen: 12, jog_cause: { gen: 12, code: 'STOPPED' }, motion_limit: { reason: 'power' }, power: null }, false],
    ]) {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      P.deferStop = true;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 122, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active', `${label}: armed`);
      tickWithoutObs(P, 300);
      assert.equal(WJ.state, 'Stopping', `${label}: still Stopping while Stop ACK is delayed`);
      assert.equal(WJ.lastEnd.cause, 'no_obs', `${label}: ended on no_obs`);
      if (dropCanMove) P.ctx.canMove = () => false;
      // Accept protective obs AND THEN overwrite it with a clean obs BEFORE the next wjTick
      P.acceptObs({ ...obsPatch, stop_generation: P.stopGen });
      P.ctx.canMove = () => true;
      while (P.pendingStops.length) P.pendingStops.shift().ack();
      await P.flush();
      P.acceptObs({ jog_gen: 13, stop_generation: P.stopGen, jog_cause: { gen: 13, code: 'STOPPED' }, fault: null, collision: null, motion_limit: null });
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 13, stop_generation: P.stopGen, jog_cause: { gen: 13, code: 'STOPPED' }, fault: null, collision: null, motion_limit: null }));
      assert.equal(WJ.state, 'Idle', `${label}: must not auto-restart after overwritten Stopping protection obs`);
      assert.equal(P.jogFrames(t0).length, 0, `${label}: zero frames`);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0, `${label}: no restart logged`);
      P.ptr('pointerup', 122);
    }

    // (b2) Protection obs while Active before wjTick (overwritten by clean MOTION_TIMEOUT) + protection on MOTION_TIMEOUT obs itself + real applyObservation wiring
    for (const variant of ['between_ticks_active', 'gripper_force_active', 'on_timeout_obs', 'prod_apply_obs']) {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 126, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active', `${variant}: armed`);
      if (variant === 'between_ticks_active') {
        // Two accepted obs between ticks: same-gen joint_limit followed by clean MOTION_TIMEOUT
        P.acceptObs({ jog_gen: 11, stop_generation: 3, motion_limit: { reason: 'joint_limit', joint: 0 } });
        P.acceptObs({ jog_gen: 12, stop_generation: 3, jog_cause: { gen: 12, code: 'MOTION_TIMEOUT' }, motion_limit: null });
        P.now += PERIOD; P.ctx.wjTick();
      } else if (variant === 'gripper_force_active') {
        P.acceptObs({ jog_gen: 11, stop_generation: 3, motion_limit: { reason: 'gripper_force', joint: 6 } });
        P.acceptObs({ jog_gen: 11, stop_generation: 3, motion_limit: null });
        tickWithoutObs(P, 300);
      } else if (variant === 'prod_apply_obs') {
        // Execute the real production applyObservation() from shared/ws.js between ticks
        const applySrc = wsSrc.slice(wsSrc.indexOf('function applyObservation('), wsSrc.indexOf('\n// armd restart detection'));
        const noop = () => {};
        Object.assign(P.ctx, {
          isValidEffectiveOwner: () => false, preemptModalOpen: () => false, leaseOp: null,
          detHoldOnObs: noop, depthOnObs: noop, gcOnObs: noop, renderOwnerStatus: noop,
          renderMotionLimit: noop, tkOnObs: noop, renderPower: noop, graspOnObs: noop,
          msOnObs: noop, epOnObs: noop, teachOnObs: noop, syncEpoch: noop,
          parseState: (s) => ({ name: s || 'Armed', detail: '' }), isStopped: () => false,
          resetPoseMode: noop, lgObserve: noop, presetArmdBusy: () => false,
        });
        vm.runInContext(applySrc + '\nthis.prodApplyObs = applyObservation;', P.ctx);
        P.ctx.prodApplyObs(obsWith({ jog_gen: 11, stop_generation: 3, safety_state: 'Armed', motion_limit: { reason: 'joint_limit', joint: 0 } }, P.ctx.S.obs), true);
        P.ctx.prodApplyObs(obsWith({ jog_gen: 12, stop_generation: 3, safety_state: 'Armed', jog_cause: { gen: 12, code: 'MOTION_TIMEOUT' }, motion_limit: null }, P.ctx.S.obs), true);
        P.now += PERIOD; P.ctx.wjTick();
      } else {
        // Ending MOTION_TIMEOUT observation itself carries joint_limit
        P.run(PERIOD, () => ({ jog_gen: 12, stop_generation: 3, jog_cause: { gen: 12, code: 'MOTION_TIMEOUT' }, motion_limit: { reason: 'joint_limit', joint: 0 } }));
      }
      assert.notEqual(WJ.state, 'Active', `${variant}: ended`);
      await P.flush();
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 13, stop_generation: P.stopGen, jog_cause: { gen: 13, code: 'STOPPED' }, motion_limit: null }));
      assert.equal(WJ.state, 'Idle', `${variant}: protective obs must veto restart`);
      assert.equal(P.jogFrames(t0).length, 0, `${variant}: zero frames`);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0, `${variant}: zero restarts`);
      P.ptr('pointerup', 126);
    }

    // (c) Intervening Stop (3 -> 4 externally, our Stop ACKs 5) AND failed recovery Stop + external Stop + cleanup retry -> no restart
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 125, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      assert.equal(WJ.g.stopGen, 3);
      P.stopGen = 4; // intervening external Stop on armd before our recovery Stop runs
      tickWithoutObs(P, 300); // our Stop ACKs with stop_generation = 5 (> 3 + 1)
      assert.equal(WJ.lastEnd.cause, 'no_obs');
      await P.flush();
      assert.equal(P.stopGen, 5);
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 13, stop_generation: 5, jog_cause: { gen: 13, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', 'intervening external Stop must prevent auto-restart');
      assert.equal(P.jogFrames(t0).length, 0);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0);
      P.ptr('pointerup', 125);
    }
    {
      // Failed first recovery Stop + external Stop (3 -> 4) + cleanup resend (4 -> 5) -> must NOT absorb external Stop
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 127, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      P.failNextStop = Object.assign(new Error('not dispatched'), { code: 'COMMAND_TIMEOUT' });
      tickWithoutObs(P, 300); // first Stop rejects before dispatch
      assert.equal(WJ.lastEnd.cause, 'no_obs');
      await P.flush();
      P.stopGen = 4; // external Stop advances armd to 4
      tickWithoutObs(P, 520); // cleanup resend fires and advances armd to 5
      await P.flush();
      assert.equal(P.stopGen, 5);
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 13, stop_generation: 5, jog_cause: { gen: 13, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', 'failed recovery Stop + cleanup resend must never auto-restart');
      assert.equal(P.jogFrames(t0).length, 0);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0);
      P.ptr('pointerup', 127);
    }
    {
      // Timed-out pre-arm non-WASM Stop (both while owning and during fallback before reclaim) vetoes auto-restart
      for (const duringFallback of [false, true]) {
        const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
        if (duringFallback) WJ.owns = false;
        P.failNextStop = Object.assign(new Error('timeout'), { code: 'COMMAND_TIMEOUT' });
        await assert.rejects(() => P.ctx.callApi('/api/v1/motion/stop', {}, { quiet: true }));
        if (duringFallback) WJ.owns = true; // reclaim on same {ws, leaseGen, epoch}
        C.axes.xy = [1, 0];
        P.ptr('pointerdown', 128, pad);
        P.run(80);
        assert.equal(WJ.state, 'Active');
        assert.equal(WJ.g.stopGen, 3);
        tickWithoutObs(P, 300); // recovery Stop gets coalesced base+1 ACK = 4
        assert.equal(WJ.lastEnd.cause, 'no_obs');
        await P.flush();
        assert.equal(P.stopGen, 4);
        const t0 = P.now;
        P.run(200, () => ({ jog_gen: 12, stop_generation: 4, jog_cause: { gen: 12, code: 'STOPPED' } }));
        assert.equal(WJ.state, 'Idle', `fallback=${duringFallback}: unknown-outcome Stop must veto auto-restart in same scope`);
        assert.equal(P.jogFrames(t0).length, 0);
        assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0);
        P.ptr('pointerup', 128);
      }
    }

    // (d) Deliberate stop (Escape) during hold -> no restart
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 123, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      P.key('keydown', 'Escape');
      assert.equal(WJ.lastEnd.cause, 'stop');
      await P.flush();
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 12, stop_generation: P.stopGen, jog_cause: { gen: 12, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', 'Escape stop must not auto-restart');
      assert.equal(P.jogFrames(t0).length, 0);
      P.ptr('pointerup', 123);
    }

    // (e) LAG_HOLD or POSITION_LIMIT active (even transiently before a clear step) before no_obs -> no restart
    for (const [label, limBit, clearNext] of [
      ['lag_hold', jogWasmLib.LIMITED.LAG_HOLD, false],
      ['position_limit', jogWasmLib.LIMITED.POSITION_LIMIT, false],
      ['transient_position_limit', jogWasmLib.LIMITED.POSITION_LIMIT, true],
      ['transient_lag_hold', jogWasmLib.LIMITED.LAG_HOLD, true],
    ]) {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      const { IO } = jogWasmLib;
      const io = WJ.mod.io();
      const origStep = WJ.mod.step.bind(WJ.mod);
      let stepN = 0;
      WJ.mod.step = () => {
        stepN++;
        const r = origStep();
        const setBit = !clearNext || stepN === 1;
        io[IO.LIMITED] = setBit ? (limBit | 1) : 0;
        io[IO.SCALE] = setBit ? 0 : 1;
        return r;
      };
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 124, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      tickWithoutObs(P, 300);
      assert.equal(WJ.lastEnd.cause, 'no_obs');
      await P.flush();
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 12, stop_generation: P.stopGen, jog_cause: { gen: 12, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', `${label} before no_obs must not auto-restart`);
      assert.equal(P.jogFrames(t0).length, 0);
      P.ptr('pointerup', 124);
    }

    // (f) Manual Re-arm while recovery waits clears pending restart so the fenced key stays dead
    {
      const P = makePage(), WJ = P.ctx.WJ;
      P.key('keydown', 'KeyW');
      P.run(80);
      assert.equal(WJ.state, 'Active');
      tickWithoutObs(P, 300);
      assert.equal(WJ.lastEnd.cause, 'no_obs');
      await P.flush();
      P.ctx.wjRearm(); // manual Re-arm opens gate; held KeyW must stay dead
      const t0 = P.now;
      P.run(200, () => ({ jog_gen: 12, stop_generation: P.stopGen, jog_cause: { gen: 12, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', 'manual Re-arm must not revive fenced held press');
      assert.equal(P.jogFrames(t0).length, 0);
      assert.equal(WJ.log.filter((e) => e.ev === 'restart').length, 0);
      P.key('keyup', 'KeyW');
    }

    // (g) Late JOG_ENDED reply after accepted MOTION_TIMEOUT obs preserves timeout restart; JOG_ENDED alone does not
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 129, pad);
      P.run(80);
      assert.equal(WJ.state, 'Active');
      // Accepted MOTION_TIMEOUT obs arrives before next tick, then late JOG_ENDED reply arrives immediately
      P.acceptObs({ jog_gen: 12, stop_generation: 3, jog_cause: { gen: 12, code: 'MOTION_TIMEOUT' } });
      P.ctx.wjOnReply({ type: 'servo_reject', code: 'JOG_ENDED', jog: { armed: 11 } }, P.ctx.S.ws);
      assert.equal(WJ.lastEnd.cause, 'jog_gen', 'accepted MOTION_TIMEOUT obs takes authority over late JOG_ENDED reply');
      await P.flush();
      const t0 = P.now;
      P.run(100, () => ({ jog_gen: 13, stop_generation: P.stopGen, jog_cause: { gen: 13, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Active', 'restarts cleanly after MOTION_TIMEOUT + late JOG_ENDED reply');
      assert.ok(P.jogFrames(t0).length >= 3);
      P.ptr('pointerup', 129);
    }
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      C.axes.xy = [1, 0];
      P.ptr('pointerdown', 130, pad);
      P.run(80);
      P.ctx.wjOnReply({ type: 'servo_reject', code: 'JOG_ENDED', jog: { armed: 11 } }, P.ctx.S.ws);
      assert.equal(WJ.lastEnd.cause, 'reply', 'JOG_ENDED alone stays reply');
      await P.flush();
      const t0 = P.now;
      P.run(160, () => ({ jog_gen: 12, stop_generation: P.stopGen, jog_cause: { gen: 12, code: 'STOPPED' } }));
      assert.equal(WJ.state, 'Idle', 'JOG_ENDED alone without accepted MOTION_TIMEOUT obs does not restart');
      assert.equal(P.jogFrames(t0).length, 0);
      P.ptr('pointerup', 130);
    }
  });

  for (const r of results) console.log(r);
  const failed = results.filter((r) => r.startsWith('FAIL')).length;
  console.log(failed ? `FAILED ${failed} case(s)` : `PASS test_cockpit_wasm_jog_gate (${results.length} cases)`);
  process.exit(failed ? 1 : 0);
})();
