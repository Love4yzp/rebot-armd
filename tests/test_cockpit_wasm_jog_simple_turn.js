// Run with node; verifies P6 Simple mode left/right = turn (base J1 yaw, camera follows) in wasm_jog.js:
//   simple_turn_twist: base-frame rigid turn twist, r_xy floor at 0.05 m, horizontal camera forward,
//                      combined fwd+right arc twist, lift unchanged, SO-ARM101 J1 pivot, Expert unchanged,
//                      through-centre reversal keeps the gesture
//   simple_lr_strafe:  ?simple_lr=strafe and CFG.simple.lr='strafe' reproduce old strafe/optical mapping
//   simple_turn_tap:   KeyA/KeyD and #pad-sxy quick (< 350 ms) J1 turn taps reuse WJ.tap single-flight rules
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
const jogWasmLib = require(path.join(ROOT, 'src/api/jog_wasm.js'));
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const coreSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/core.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');
assert.ok(html.includes(wasmJogSrc.trim()), 'assembled cockpit must contain wasm_jog.js');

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
const PERIOD = 20;
const DM_R_END_CAM = [[0.0, 0.0, 1.0], [-0.9999999957076562, 9.265358966236544e-05, 0.0], [-9.265358966236544e-05, -0.9999999957076562, 0.0]];
const DM_INSPECT_TCP = [0.2499855051522936, 4.40799750898594e-7, 0.30020360862617634, -0.00010354535971971736, 1.0369926535783995, -0.000006214116390618279];
const near = (a, b, tol, msg) => assert.ok(a.length === b.length && a.every((x, i) => Math.abs(x - b[i]) <= tol), `${msg}: got [${a.map((x) => x.toFixed(4))}] want [${b.map((x) => x.toFixed(4))}]`);
const V = (o) => ({ x: 0, y: 0, z: 0, p: 0, r: 0, ...o });

function obsWith(over, prev) {
  return {
    positions: [0, 0, 0, 0, 0, 0, 0.5], commanded_positions: [0, 0, 0, 0, 0, 0, 0.5],
    tcp: { xyz_m: DM_INSPECT_TCP.slice(0, 3), rpy_rad: DM_INSPECT_TCP.slice(3, 6) },
    model_rev: MODEL_REV, boot_id: 'aaaaaaaaaaaaaaaa', jog_gen: 11, stop_generation: 3,
    ...(prev ? { positions: prev.positions, jog_gen: prev.jog_gen, stop_generation: prev.stop_generation, boot_id: prev.boot_id } : {}),
    ...over,
  };
}

function makePage(qs = 'cart=wasm') {
  const listeners = [];
  const on = (scope) => (type, fn) => listeners.push({ scope, type, fn });
  const frames = [], stops = [];
  const ws = { readyState: 1, bufferedAmount: 0, send(raw) { frames.push({ t: P.now, m: JSON.parse(raw) }); } };
  const P = { now: 1000, frames, stops, stopGen: 3 };
  const ctx = {
    console, Date, Math, Float64Array, URLSearchParams, Number, Array, Object, Map, Set, JSON, Promise, Error, String,
    performance: { now: () => P.now },
    QS: new URLSearchParams(qs),
    window: { addEventListener: on('window') },
    document: { hidden: false, addEventListener: on('document'), querySelector: () => null, querySelectorAll: () => [] },
    setInterval: () => 0, clearInterval: () => {},
    CLIENT_ID: 'test-client', LANG: 'en', i18nHooks: [], t: (k) => k, toast: () => {}, $: () => null,
    api: (p) => {
      stops.push({ t: P.now, path: p });
      if (p === '/api/v1/motion/stop') { P.stopGen++; return Promise.resolve({ stop_generation: P.stopGen }); }
      return Promise.resolve({ stop_generation: P.stopGen });
    },
    releaseAll: () => {}, invalidateControlIntents: () => {},
    gcOn: () => false, leaseModalOrPending: () => false, canMove: () => true, viewActive: () => true,
    speedScale: () => 1, gripFrac: (x) => x, gripNoWindup: (x) => x,
    clamp: (x, lo, hi) => Math.max(lo, Math.min(hi, x)),
    shape: (x) => x, promptTakeControl: () => {}, obsFresh: () => true, isLive: () => true, canSendStop: () => true,
    lockReason: () => '', isDeliberateStopTarget: () => false,
    CFG: { gripRate: 0.5, deadzone: 0.08, cart: { holdDelay: 180, steps: [1, 5, 10], tx: 'ws' } },
    C: { wq: [0, 0], axes: { sxy: [0, 0], xy: [0, 0], sz: 0, z: 0, sp: 0, sr: 0, p: 0, r: 0 }, gripJog: 0, stepIdx: 1 },
    DEG: 180 / Math.PI, GRIP: 6, motionIntentSeq: 0,
  };
  ctx.S = {
    dof: 7, mode: 'cart', ui: 'simple', poseMode: false, ws, leaseGeneration: 1, epoch: 7, sequenceId: 0,
    grip: 0.5, gripCmdAt: 0, streamActive: false, lastIntentAt: 0, servoTarget: null, presetRunning: false,
    schemaLoaded: true, bootId: 'aaaaaaaaaaaaaaaa', obs: obsWith({}),
  };
  ctx.gripRad = () => ctx.S.grip;
  vm.createContext(ctx);
  vm.runInContext(`
${armUiSrc}
${constSource('CART_CODES')}
${fnSource('sendServoFrame')}
${wasmJogSrc}
this.setArm = (d) => { ARM = d; };
this.WJ = WJ; this.wjTick = wjTick; this.wjTwist = wjTwist; this.wjCamR = wjCamR;
this.wjQueueTap = wjQueueTap; this.wjSimpleTurn = wjSimpleTurn;
`, ctx);
  const limits = Array.from({ length: 7 }, () => ({ min_position: -3.0, max_position: 3.0 }));
  ctx.setArm(ctx.armUiFromSchema({
    profile_id: 'rebot_b601dm', dof: 7, joint_names: ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'j7'], limits, gripper_joint: 6,
    gripper_policy: { closed_rad: 0.0, open_rad: 1.0 }, capabilities: { gripper: true }, ui: { declared: true, cartesian: 'client_ik_b601' },
  }));
  const io = new Float64Array(64);
  Object.assign(ctx.WJ, {
    load: 'ready', modelRev: MODEL_REV, armDof: 6, period: PERIOD,
    caps: { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 },
    body: { snapshot: { r_end_cam: DM_R_END_CAM, model: { kind: 'builtin' }, served_period_s: PERIOD / 1000 } },
    lib: jogWasmLib,
    mod: { io: () => io, step() { for (let i = 0; i < 6; i++) io[40 + i] = 0; for (let i = 0; i < 6; i++) io[48 + i] = DM_INSPECT_TCP[i]; io[55] = 0; io[56] = 1; return 0; }, commit() {} },
  });
  P.ctx = ctx;
  P.fire = (scope, type, ev) => { for (const l of listeners) if (l.scope === scope && l.type === type) l.fn(ev); };
  P.key = (type, code) => P.fire('window', type, { type, code, key: code, repeat: false, target: { tagName: 'BODY' }, ctrlKey: false, metaKey: false, altKey: false });
  P.ptr = (type, pointerId, target) => P.fire(type === 'pointerdown' ? 'document' : 'window', type, { type, pointerId, target });
  P.run = (ms, change) => {
    for (let t = 0; t < ms; t += PERIOD) {
      P.now += PERIOD;
      ctx.S.obs = obsWith(change ? change(ctx.S.obs) : {}, ctx.S.obs);
      ctx.wjTick();
    }
  };
  P.jogFrames = (from = 0) => frames.filter((f) => f.t > from && f.m.jog);
  P.flush = () => new Promise((r) => setImmediate(r));
  return P;
}

function installTurnMock(P, { zSign = 1, onStep = null } = {}) {
  const { IO, STEP_MODE } = jogWasmLib;
  const WJ = P.ctx.WJ;
  P.ctx.S.ui = 'simple';
  P.ctx.viewActive = () => zSign > 0;
  WJ.body = {
    snapshot: zSign > 0
      ? { r_end_cam: DM_R_END_CAM, model: { kind: 'builtin' }, served_period_s: PERIOD / 1000 }
      : { model: { kind: 'chain', geometry: { joints: [{ pre_p: [0.0388353, 0, 0.0624], pre_r: [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], axis: [0, 0, 1], sign: 1 }] } }, served_period_s: PERIOD / 1000 },
  };
  const io = WJ.mod.io();
  let q = [0, 0, 0, 0, 0, 0, 0.5];
  const calls = [];
  WJ.mod.step = () => {
    if (io[IO.FLAGS] & 1) { q = Array.from(io.subarray(IO.Q_RESEED, IO.Q_RESEED + 7)); io[IO.FLAGS] = 0; }
    const call = { t: P.now, mode: io[IO.MODE], frame: io[IO.FRAME], tw: Array.from(io.subarray(IO.TWIST, IO.TWIST + 6)), scale: io[IO.SPEED_SCALE], dt: io[IO.DT] };
    calls.push(call);
    if (onStep) return onStep(io, q, call);
    const dtEff = Math.min(io[IO.DT], 1.5 * PERIOD / 1000);
    const wz = io[IO.MODE] === STEP_MODE.CARTESIAN && io[IO.FRAME] === 0 ? io[IO.TWIST + 5] : 0;
    for (let i = 0; i < 7; i++) io[IO.Q_TARGET + i] = q[i];
    io[IO.Q_TARGET + 0] = q[0] + wz * io[IO.SPEED_SCALE] * dtEff * zSign;
    for (let i = 0; i < 6; i++) io[IO.TCP + i] = DM_INSPECT_TCP[i];
    io[IO.LIMITED] = 0; io[IO.SCALE] = 1;
    return 0;
  };
  WJ.mod.commit = () => { q = Array.from(io.subarray(IO.Q_TARGET, IO.Q_TARGET + 7)); };
  return { calls, getQ: () => q.slice() };
}

const results = [];
async function run(name, fn) {
  try { await fn(); results.push(`ok   ${name}`); }
  catch (e) { results.push(`FAIL ${name}: ${e.message.split('\n').slice(0, 4).join(' ')}`); }
}

(async () => {
  await run('simple_turn_twist', async () => {
    const P = makePage(), WJ = P.ctx.WJ, S = P.ctx.S;
    const L = WJ.caps.linear_mps, A = WJ.caps.angular_rps;
    const Rc = P.ctx.wjCamR(DM_INSPECT_TCP);
    const toBase = (R, v3) => [0, 1, 2].map((i) => R[i][0] * v3[0] + R[i][1] * v3[1] + R[i][2] * v3[2]);

    // (a) Right turn (v.y = -1): FRAME_BASE rigid turn CW (wz < 0), v = w x p_tcp; left = CCW (wz > 0).
    const rxy = Math.hypot(DM_INSPECT_TCP[0], DM_INSPECT_TCP[1]);
    const wzMax = Math.min(A, L / rxy);
    let r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 0, 'Simple right turn uses FRAME_BASE');
    near(r.tw, [wzMax * DM_INSPECT_TCP[1], -wzMax * DM_INSPECT_TCP[0], 0, 0, 0, -wzMax], 1e-9, 'right turn = w x p_tcp, w=[0,0,-wz]');
    r = P.ctx.wjTwist(V({ y: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 0, 'Simple left turn uses FRAME_BASE');
    near(r.tw, [-wzMax * DM_INSPECT_TCP[1], wzMax * DM_INSPECT_TCP[0], 0, 0, 0, wzMax], 1e-9, 'left turn = w x p_tcp, w=[0,0,+wz]');

    // (b) r_xy cap and 0.05 m floor.
    r = P.ctx.wjTwist(V({ y: -1 }), [0.50, 0, 0.25, 0, 0.8, 0]);
    assert.ok(Math.abs(r.tw[5] - (-L / 0.50)) < 1e-9, `large r_xy caps |wz| at L/r_xy (${r.tw[5]})`);
    assert.ok(Math.abs(Math.hypot(r.tw[0], r.tw[1]) - L) < 1e-9, 'linear speed equals linear cap at large r_xy');
    WJ.caps.angular_rps = 10.0;
    r = P.ctx.wjTwist(V({ y: -1 }), [0.01, 0, 0.25, 0, 0.8, 0]);
    assert.ok(Math.abs(r.tw[5] - (-L / 0.05)) < 1e-9, `tiny r_xy floors at 0.05 m (got ${r.tw[5]})`);
    WJ.caps.angular_rps = A;

    // (c) Forward: horizontal projection of camera +z_cam (z = 0, height unchanged), FRAME_CAMERA for 6-DOF yaw hold.
    r = P.ctx.wjTwist(V({ x: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2, 'pure forward stays in FRAME_CAMERA so 6-DOF tool yaw stays held');
    near(toBase(Rc, r.tw.slice(0, 3)), [L, 0, 0], 1e-3, 'forward at inspect moves horizontally +x');
    const yaw30 = Math.PI / 6;
    const yawedTcp = [0.25, 0, 0.30, 0, 0.9, yaw30];
    r = P.ctx.wjTwist(V({ x: 1 }), yawedTcp);
    near(toBase(P.ctx.wjCamR(yawedTcp), r.tw.slice(0, 3)), [L * Math.cos(yaw30), L * Math.sin(yaw30), 0], 1e-3, 'yawed forward follows horizontal camera look direction');
    const downTcp = [0.25, 0, 0.30, 0, Math.PI / 2, 0];
    r = P.ctx.wjTwist(V({ x: 1 }), downTcp);
    assert.ok(r.tw.every(Number.isFinite));
    near(toBase(P.ctx.wjCamR(downTcp), r.tw.slice(0, 3)), [L, 0, 0], 1e-3, 'vertical camera falls back to horizontal -y_cam');

    // (d) Combined forward + right in FRAME_BASE: sum of horizontal forward and rigid turn twists.
    const k = Math.SQRT1_2, wzComb = -k * wzMax;
    r = P.ctx.wjTwist(V({ x: k, y: -k }), DM_INSPECT_TCP);
    assert.equal(r.frame, 0, 'combined fwd + right uses FRAME_BASE');
    near(r.tw, [k * L - wzComb * DM_INSPECT_TCP[1], wzComb * DM_INSPECT_TCP[0], 0, 0, 0, wzComb], 1e-3, 'combined fwd + right = sum of twists');

    // (e) Lift unchanged (world +z).
    r = P.ctx.wjTwist(V({ z: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2);
    near(toBase(Rc, r.tw.slice(0, 3)), [0, 0, L], 1e-9, 'Simple lift remains world +z');

    // (f) SO-ARM101 (5-DOF chain, viewActive=false): pivots about J1 pre_p[0], forward along horizontal arm heading.
    P.ctx.viewActive = () => false;
    const soPivot = [0.0388353, 0, 0.0624];
    WJ.armDof = 5;
    WJ.caps = { linear_mps: 0.09, angular_rps: 0.3, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 };
    WJ.body = { snapshot: { model: { kind: 'chain', geometry: { joints: [{ pre_p: soPivot, pre_r: [[-1, 0, 0], [0, 1, 0], [0, 0, -1]], axis: [0, 0, 1], sign: 1 }] } }, served_period_s: 0.04 } };
    const soTcp = [0.25, 0.05, 0.15, -1.5, 0.8, 0.2];
    const spx = soTcp[0] - soPivot[0], spy = soTcp[1] - soPivot[1], sr = Math.hypot(spx, spy);
    const swz = -Math.min(0.3, 0.09 / sr);
    r = P.ctx.wjTwist(V({ y: -1 }), soTcp);
    assert.equal(r.frame, 0, 'SO Simple turn uses FRAME_BASE');
    near(r.tw, [-swz * spy, swz * spx, 0, 0, 0, swz], 1e-9, 'SO right turn pivots about J1 pre_p[0]');
    r = P.ctx.wjTwist(V({ x: 1 }), soTcp);
    near(r.tw, [0.09 * spx / sr, 0.09 * spy / sr, 0, 0, 0, 0], 1e-9, 'SO forward follows horizontal arm heading');

    // (g) Expert mode completely unchanged (both view and base frames).
    S.ui = 'expert';
    WJ.armDof = 6;
    WJ.caps = { linear_mps: 0.3, angular_rps: 1.0, view_wmax_rps: 0.8, look_wmax_base_rps: 1.5 };
    WJ.body = { snapshot: { r_end_cam: DM_R_END_CAM, model: { kind: 'builtin' }, served_period_s: PERIOD / 1000 } };
    P.ctx.viewActive = () => true;
    r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2); near(r.tw, [0.3, 0, 0, 0, 0, 0], 1e-12, 'Expert view right stays +x_cam strafe');
    P.ctx.viewActive = () => false;
    r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 0); near(r.tw, [0, -0.3, 0, 0, 0, 0], 1e-12, 'Expert base right stays -y strafe');

    // (h) Through-centre reversal keeps the same gesture (zero twist at centre, reverses wz).
    const P2 = makePage(), WJ2 = P2.ctx.WJ, C2 = P2.ctx.C;
    const tws = [], io2 = WJ2.mod.io(), step0 = WJ2.mod.step.bind(WJ2.mod);
    WJ2.mod.step = () => { tws.push({ t: P2.now, frame: io2[30], tw: Array.from(io2.subarray(24, 30)) }); return step0(); };
    const padSxy = { id: 'pad-sxy', closest: (sel) => (sel === '.cbtn' ? null : padSxy) };
    C2.axes.sxy = [1, 0];
    P2.ptr('pointerdown', 140, padSxy);
    P2.run(100);
    assert.equal(WJ2.state, 'Active');
    const armed0 = WJ2.g.armed;
    assert.ok(tws.at(-1).frame === 0 && tws.at(-1).tw[5] < -0.9, 'right leg turns CW');
    C2.axes.sxy = [0, 0];
    let tMid = P2.now;
    P2.run(100);
    assert.equal(WJ2.state, 'Active', 'held at centre keeps Simple turn gesture');
    assert.ok(tws.filter((x) => x.t > tMid).every((x) => x.tw.every((c) => c === 0)), 'zero twist at centre');
    C2.axes.sxy = [-1, 0];
    tMid = P2.now;
    P2.run(100);
    assert.equal(WJ2.state, 'Active');
    assert.equal(WJ2.g.armed, armed0, 'same armed generation across through-centre reversal');
    assert.ok(tws.filter((x) => x.t > tMid).every((x) => x.frame === 0 && x.tw[5] > 0.9), 'left leg turns CCW');
    P2.ptr('pointerup', 140);
    assert.notEqual(WJ2.state, 'Active');
    assert.equal(WJ2.tap, null, 'reversal press never queues a tap');
  });

  await run('simple_lr_strafe', async () => {
    assert.ok(coreSrc.includes("QS.get('simple_lr') === 'strafe' ? 'strafe' : 'turn'"), 'core.js initializes CFG.simple.lr from ?simple_lr');

    // ?simple_lr=strafe via QS reproduces old strafe + 3D optical forward
    const P = makePage('cart=wasm&simple_lr=strafe');
    let r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2); near(r.tw, [0.3, 0, 0, 0, 0, 0], 1e-12, '?simple_lr=strafe right = +x_cam strafe');
    r = P.ctx.wjTwist(V({ x: 1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2); near(r.tw, [0, 0, 0.3, 0, 0, 0], 1e-12, '?simple_lr=strafe fwd = +z_cam');

    // CFG.simple.lr overrides runtime selection
    P.ctx.CFG.simple = { lr: 'turn' };
    r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 0); assert.ok(r.tw[5] < -0.9, 'CFG.simple.lr=turn enables base turn');
    P.ctx.CFG.simple = { lr: 'strafe' };
    r = P.ctx.wjTwist(V({ y: -1 }), DM_INSPECT_TCP);
    assert.equal(r.frame, 2); near(r.tw, [0.3, 0, 0, 0, 0, 0], 1e-12, 'CFG.simple.lr=strafe restores strafe');
  });

  await run('simple_turn_tap', async () => {
    const { IO, STEP_MODE, LIMITED } = jogWasmLib;
    const tapRad = 5 * Math.PI / 180;

    // (a) KeyD short tap (< 350 ms): exact J1 step (-5 deg), waits for J1 driven echo, ends cleanly with Stop.
    {
      const P = makePage(), WJ = P.ctx.WJ;
      const { calls, getQ } = installTurnMock(P, { zSign: 1 });
      P.key('keydown', 'KeyD');
      P.key('keyup', 'KeyD');
      assert.ok(WJ.tap && WJ.tap.ax === 'y' && WJ.tap.j === 0, 'KeyD queues J1 turn tap');
      P.run(160);
      assert.equal(WJ.tap.rem, 0);
      assert.ok(WJ.tap.waitSeq > 0);
      assert.equal(WJ.state, 'Active', 'waits for final J1 driven echo');
      assert.equal(P.stops.length, 0);
      const finalF = P.jogFrames().find((x) => x.m.jog.seq === WJ.tap.waitSeq);
      P.run(PERIOD, () => ({ jog_echo: { lease_generation: 1, armed: 11, driven_seq: finalF.m.jog.seq, positions: finalF.m.positions.slice() } }));
      assert.notEqual(WJ.state, 'Active');
      assert.equal(WJ.tap, null);
      assert.equal(P.stops.length, 1);
      assert.ok(calls.length > 0 && calls.every((c) => c.mode === STEP_MODE.CARTESIAN && c.frame === 0));
      assert.ok(Math.abs(getQ()[0] - (-tapRad)) < 1e-6, `KeyD tap moved J1 by -5 deg (got ${getQ()[0]})`);
      for (const j of [1, 2, 3, 4, 5]) assert.equal(getQ()[j], 0);
    }

    // (b) KeyD held past holdDelay promotes smoothly into continuous turn.
    {
      const P = makePage(), WJ = P.ctx.WJ;
      const { getQ } = installTurnMock(P, { zSign: 1 });
      P.key('keydown', 'KeyD');
      P.run(320, () => {
        const f = P.jogFrames().at(-1);
        return f ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: f.m.jog.seq, positions: f.m.positions.slice() } } : {};
      });
      assert.equal(WJ.state, 'Active');
      assert.equal(WJ.tap, null);
      assert.ok(getQ()[0] < -tapRad - 0.05);
      P.key('keyup', 'KeyD');
      assert.notEqual(WJ.state, 'Active');
    }

    // (c) #pad-sxy quick right tap (< 350 ms): both fast (0 ms) and mid-motion (40 ms) complete exact -5 deg J1 step.
    for (const holdMs of [0, 40]) {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      const { getQ } = installTurnMock(P, { zSign: 1 });
      const padSxy = { id: 'pad-sxy', closest: (sel) => (sel === '.cbtn' ? null : padSxy) };
      C.axes.sxy = [1, 0];
      P.ptr('pointerdown', 150 + holdMs, padSxy);
      if (holdMs > 0) P.run(holdMs);
      C.axes.sxy = [0, 0];
      P.ptr('pointerup', 150 + holdMs);
      assert.ok(WJ.tap && WJ.tap.ax === 'y', `holdMs=${holdMs}: quick #pad-sxy release activates J1 tap`);
      P.run(220, () => {
        const f = P.jogFrames().at(-1);
        return f ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: f.m.jog.seq, positions: f.m.positions.slice() } } : {};
      });
      assert.notEqual(WJ.state, 'Active');
      assert.ok(Math.abs(getQ()[0] - (-tapRad)) < 1e-6, `holdMs=${holdMs}: total J1 = -5 deg (got ${getQ()[0]})`);
    }

    // (d) SO-ARM101 (zSign = -1): right turn tap moves J1 positively (+5 deg).
    {
      const P = makePage(), WJ = P.ctx.WJ;
      const { getQ } = installTurnMock(P, { zSign: -1 });
      P.key('keydown', 'KeyD');
      P.key('keyup', 'KeyD');
      P.run(220, () => {
        const f = P.jogFrames().at(-1);
        return f ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: f.m.jog.seq, positions: f.m.positions.slice() } } : {};
      });
      assert.notEqual(WJ.state, 'Active');
      assert.ok(Math.abs(getQ()[0] - tapRad) < 1e-6, `SO right tap moved J1 by +5 deg (got ${getQ()[0]})`);
    }

    // (e) Single-flight rules: ignored while stick held; cancelled on new press; stalled on LAG_HOLD ends promptly; disabled under ?simple_lr=strafe.
    {
      const P = makePage(), WJ = P.ctx.WJ, C = P.ctx.C;
      installTurnMock(P, { zSign: 1 });
      const padSxy = { id: 'pad-sxy', closest: (sel) => (sel === '.cbtn' ? null : padSxy) };
      C.axes.sxy = [0, 1];
      P.ptr('pointerdown', 161, padSxy);
      P.key('keydown', 'KeyD'); P.key('keyup', 'KeyD');
      assert.equal(WJ.tap, null, 'turn tap ignored while stick is held');
      P.ptr('pointerup', 161);
      await P.flush(); P.run(40, (o) => ({ jog_gen: o.jog_gen + 1, stop_generation: P.stopGen }));

      P.key('keydown', 'KeyA'); P.key('keyup', 'KeyA');
      P.run(40);
      assert.equal(WJ.state, 'Active');
      P.ptr('pointerdown', 162, padSxy);
      assert.equal(WJ.state, 'Stopping', 'new press cancels running turn tap');
      assert.equal(WJ.tap, null);
      P.ptr('pointerup', 162);

      const Pst = makePage(), WJst = Pst.ctx.WJ;
      installTurnMock(Pst, {
        zSign: 1,
        onStep(io, q) {
          for (let i = 0; i < 7; i++) io[IO.Q_TARGET + i] = q[i];
          for (let i = 0; i < 6; i++) io[IO.TCP + i] = DM_INSPECT_TCP[i];
          io[IO.LIMITED] = LIMITED.LAG_HOLD | 1; io[IO.SCALE] = 0;
          return 0;
        },
      });
      Pst.key('keydown', 'KeyD'); Pst.key('keyup', 'KeyD');
      Pst.run(500, () => {
        const last = Pst.jogFrames().at(-1);
        return last ? { jog_echo: { lease_generation: 1, armed: 11, driven_seq: last.m.jog.seq, positions: [0, 0, 0, 0, 0, 0, 0.5] } } : {};
      });
      assert.notEqual(WJst.state, 'Active', 'stalled turn tap stops promptly');
      assert.equal(WJst.tap, null);

      const Pstr = makePage('cart=wasm&simple_lr=strafe'), WJstr = Pstr.ctx.WJ;
      installTurnMock(Pstr, { zSign: 1 });
      Pstr.key('keydown', 'KeyD'); Pstr.key('keyup', 'KeyD');
      assert.equal(WJstr.tap, null, '?simple_lr=strafe must not queue J1 turn tap');
    }
  });

  for (const r of results) console.log(r);
  const failed = results.filter((r) => r.startsWith('FAIL')).length;
  console.log(failed ? `FAILED ${failed} case(s)` : `PASS test_cockpit_wasm_jog_simple_turn (${results.length} cases)`);
  process.exit(failed ? 1 : 0);
})();
