// Run with node; verifies r6 self-describing jog_echo handling and expert wrist pad roll in wasm_jog.js:
// - positions validation (exactly dof finite numbers; malformed echoes ignored)
// - g.echo sourced from e.positions (passed to io[16..16+dof])
// - divergence check against r.q without driven_reached gate (0.10 rad @ 300 ms, 0.03 rad @ 1500 ms)
// - repeated echo preserves divergence timers and trips no_echo after W on failed writes after first echo
// - repeated driven_seq with advancing e.positions resets staleEchoSince
// - regressive driven_seq ends with echo_ring
// - pad-cp reads both C.axes.p and C.axes.r under ?cart=wasm
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');

function makeHarness(dof = 6, armDof = 5) {
  let nowMs = 1000;
  const sentFrames = [];
  const ioBuf = new Float64Array(64);
  const lastStepEcho = [];
  let nextOut = Array(dof).fill(0);

  const ws = { readyState: 1, bufferedAmount: 0, send(raw) { sentFrames.push(JSON.parse(raw)); } };
  const ctx = {
    console: { warn() {}, log() {}, error() {} },
    Date, Math, Float64Array, URLSearchParams,
    performance: { now: () => nowMs },
    QS: new URLSearchParams('cart=wasm'),
    window: { addEventListener() {} },
    document: { addEventListener() {}, querySelector: () => null, querySelectorAll: () => [] },
    setInterval: () => 0,
    clearInterval: () => {},
    CLIENT_ID: 'test-client',
    LANG: 'en',
    i18nHooks: [],
    t: (k) => k,
    toast: () => {},
    $: () => null,
    api: () => Promise.resolve({}),
    releaseAll: () => {},
    invalidateControlIntents: () => {},
    gcOn: () => false,
    leaseModalOrPending: () => false,
    canMove: () => true,
    viewActive: () => false,
    speedScale: () => 1,
    gripRad: () => 0.25,
    gripFrac: () => 0.25,
    gripNoWindup: (x) => x,
    clamp: (x, lo, hi) => Math.max(lo, Math.min(hi, x)),
    shape: (x) => x,
    promptTakeControl: () => {},
    obsFresh: () => true,
    isLive: () => true,
    canSendStop: () => true,
    lockReason: () => '',
    isDeliberateStopTarget: () => false,
    CFG: { gripRate: 0.5, gripClosed: 0, gripOpen: 1, cart: { holdDelay: 180, tx: 'ws' } },
    C: { wq: [0, 0], axes: { xy: [0, 0], z: 0, p: 0, r: 0, sxy: [0, 0], sz: 0, sp: 0, sr: 0 } },
    GRIP: dof - 1,
    motionIntentSeq: 0,
    S: {
      dof,
      mode: 'cart',
      ws,
      leaseGeneration: 2,
      epoch: 5,
      sequenceId: 0,
      grip: 0.25,
      gripCmdAt: 0,
      streamActive: false,
      lastIntentAt: 0,
      servoTarget: null,
      presetRunning: false,
      schemaLoaded: true,
      obs: {
        positions: Array(dof).fill(0),
        commanded_positions: Array(dof).fill(0),
        tcp: { xyz_m: [0.2, 0, 0.2], rpy_rad: [0, 0, 0] },
        model_rev: '0123456789abcdef',
        jog_gen: 7,
        stop_generation: 1,
      },
    },
  };
  ctx.S.obs.positions[dof - 1] = 0.25;
  ctx.S.obs.commanded_positions[dof - 1] = 0.25;

  vm.createContext(ctx);
  vm.runInContext(`
${armUiSrc}
${wasmJogSrc}
armSendFrame = (frame) => { S.ws.send(JSON.stringify(frame)); return true; };
this.armUiFromSchema = armUiFromSchema;
this.setArm = (d) => { ARM = d; };
this.WJ = WJ;
this.wjArm = wjArm;
this.wjActiveTick = wjActiveTick;
this.wjOnObs = wjOnObs;
this.wjEnd = wjEnd;
this.wjPress = wjPress;
this.wjInput = wjInput;
`, ctx);

  const limits = Array.from({ length: dof }, () => ({ min_position: -3.0, max_position: 3.0 }));
  ctx.setArm(ctx.armUiFromSchema({
    profile_id: 'so_arm101',
    dof,
    joint_names: Array.from({ length: dof }, (_, i) => 'j' + (i + 1)),
    limits,
    gripper_joint: dof - 1,
    gripper_policy: { closed_rad: 0.0, open_rad: 1.0 },
    capabilities: { gripper: true },
    ui: { declared: true, cartesian: 'move_relative' },
  }));

  ctx.WJ.load = 'ready';
  ctx.WJ.modelRev = '0123456789abcdef';
  ctx.WJ.armDof = armDof;
  ctx.WJ.period = 40;
  ctx.WJ.caps = { linear_mps: 0.1, angular_rps: 0.5 };
  ctx.WJ.lastObsAt = nowMs;
  ctx.WJ.obsIntervalMs = 20;
  ctx.WJ.lib = { STATUS: {} };
  ctx.WJ.mod = {
    io: () => ioBuf,
    step() {
      lastStepEcho.push(Array.from(ioBuf.subarray(16, 16 + dof)));
      for (let i = 0; i < dof; i++) ioBuf[40 + i] = nextOut[i];
      ioBuf[48] = 0.2; ioBuf[49] = 0; ioBuf[50] = 0.2;
      ioBuf[51] = 0; ioBuf[52] = 0; ioBuf[53] = 0;
      ioBuf[55] = 0; ioBuf[56] = 1;
      return 0;
    },
    commit() {},
  };

  return {
    ctx,
    sentFrames,
    lastStepEcho,
    setOut: (arr) => { nextOut = arr.slice(); },
    now: () => nowMs,
    advance: (dt) => { nowMs += dt; ctx.WJ.lastObsAt = nowMs; },
    activeInput: { v: { x: 1, y: 0, z: 0, p: 0, r: 0 }, gv: 0, any: true, held: true },
    obsWithEcho: (echo) => ({ ...ctx.S.obs, jog_echo: echo }),
  };
}

// 1. Validate positions (missing, wrong length, NaN/Infinity ignored; valid accepted and populates g.echo & io[16..])
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  h.setOut([0.05, 0, 0, 0, 0, 0.25]);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());
  assert.equal(h.ctx.WJ.g.seq, 1);

  for (const bad of [
    { lease_generation: 2, armed: 7, driven_seq: 1 },
    { lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0] },
    { lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0, 0.25, 0] },
    { lease_generation: 2, armed: 7, driven_seq: 1, positions: [NaN, 0, 0, 0, 0, 0.25] },
    { lease_generation: 2, armed: 7, driven_seq: 1, positions: [Infinity, 0, 0, 0, 0, 0.25] },
  ]) {
    h.ctx.wjOnObs(h.obsWithEcho(bad), h.now());
    assert.equal(h.ctx.WJ.state, 'Active');
    assert.equal(h.ctx.WJ.g.firstEchoAt, 0, 'invalid positions must not be accepted as first echo');
    assert.deepEqual(h.ctx.WJ.g.echo, [0, 0, 0, 0, 0, 0.25], 'invalid positions must not overwrite g.echo');
  }

  const submitted = [0.04, 0.01, -0.01, 0, 0, 0.25];
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: submitted }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  assert.ok(h.ctx.WJ.g.firstEchoAt > 0, 'valid positions accepted');
  assert.deepEqual(h.ctx.WJ.g.echo, submitted, 'g.echo must equal e.positions (not r.q)');

  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());
  assert.deepEqual(h.lastStepEcho[h.lastStepEcho.length - 1], submitted, 'next WASM step must receive e.positions in io[16..]');
}

// 2. Divergence check compares e.positions vs r.q directly without driven_reached; repeated echo keeps timer running
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  h.setOut([0.20, 0, 0, 0, 0, 0.25]);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());

  // 0.12 rad error (> 0.10 rad) without driven_reached field -> ends at 300 ms even on repeated echoes
  const lagged = [0.08, 0, 0, 0, 0, 0.25];
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: lagged }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  h.advance(200);
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: lagged }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  h.advance(100);
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: lagged }), h.now());
  assert.notEqual(h.ctx.WJ.state, 'Active', 'sustained >0.10 rad error on repeated echoes must end at 300 ms');
  assert.equal(h.ctx.WJ.lastEnd.cause, 'diverge');
}

// 3. Moderate divergence (>0.03 rad, <=0.10 rad) ends at 1500 ms and resets when error drops <=0.03
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  h.setOut([0.10, 0, 0, 0, 0, 0.25]);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());

  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0, 0.25] }), h.now());
  h.advance(1000);
  // Error drops to 0.01 -> resets divSince03
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.09, 0, 0, 0, 0, 0.25] }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  assert.equal(h.ctx.WJ.g.divSince03, 0);

  // Error rises again to 0.05 -> trips after 1500 ms
  h.advance(40);
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0, 0.25] }), h.now());
  h.advance(1499);
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0, 0.25] }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  h.advance(1);
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.05, 0, 0, 0, 0, 0.25] }), h.now());
  assert.equal(h.ctx.WJ.lastEnd.cause, 'diverge');
}

// 4. Failed writes after the first echo: repeated identical echo while client sends newer seq trips no_echo after W
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  const q1 = [0.02, 0, 0, 0, 0, 0.25];
  h.setOut(q1);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: q1 }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  assert.equal(h.ctx.WJ.g.staleEchoSince, 0);

  // Subsequent bus writes fail: client sends seq 2..15 while server keeps repeating echo 1
  for (let i = 0; i < 12; i++) {
    h.setOut([0.02 + 0.005 * (i + 1), 0, 0, 0, 0, 0.25]);
    h.advance(40);
    h.ctx.wjActiveTick(h.activeInput, h.now());
    if (h.ctx.WJ.state !== 'Active') break;
    h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: q1 }), h.now());
  }
  assert.equal(h.ctx.WJ.state, 'Active', 'within 500 ms stall budget must stay Active');

  // Crossing W = 500 ms since seq 2 was sent with no echo progress ends with no_echo
  h.advance(80);
  h.ctx.wjActiveTick(h.activeInput, h.now());
  assert.notEqual(h.ctx.WJ.state, 'Active');
  assert.equal(h.ctx.WJ.lastEnd.cause, 'no_echo');
}

// 5. Advancing positions on the same driven_seq (stepper still stepping) resets staleEchoSince
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  h.setOut([0.02, 0, 0, 0, 0, 0.25]);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now());
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.01, 0, 0, 0, 0, 0.25] }), h.now());

  h.setOut([0.03, 0, 0, 0, 0, 0.25]);
  h.advance(40);
  h.ctx.wjActiveTick(h.activeInput, h.now()); // seq 2 in flight
  const tStart = h.ctx.WJ.g.staleEchoSince;
  assert.ok(tStart > 0);

  h.advance(300);
  // Same driven_seq 1, but positions advanced on bus -> progress resets staleEchoSince
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: [0.018, 0, 0, 0, 0, 0.25] }), h.now());
  assert.equal(h.ctx.WJ.g.staleEchoSince, h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
}

// 6. Regressive driven_seq ends gesture with echo_ring
{
  const h = makeHarness(6, 5);
  h.ctx.wjArm(h.ctx.S.obs);
  const q1 = [0.01, 0, 0, 0, 0, 0.25];
  const q2 = [0.02, 0, 0, 0, 0, 0.25];
  h.setOut(q1); h.advance(40); h.ctx.wjActiveTick(h.activeInput, h.now());
  h.setOut(q2); h.advance(40); h.ctx.wjActiveTick(h.activeInput, h.now());
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 2, positions: q2 }), h.now());
  assert.equal(h.ctx.WJ.state, 'Active');
  h.ctx.wjOnObs(h.obsWithEcho({ lease_generation: 2, armed: 7, driven_seq: 1, positions: q1 }), h.now());
  assert.notEqual(h.ctx.WJ.state, 'Active');
  assert.equal(h.ctx.WJ.lastEnd.cause, 'echo_ring');
}

// 7. Expert wrist pad (#pad-cp) left/right drives roll (v.r += shape(C.axes.r)) under ?cart=wasm
{
  const h = makeHarness(6, 5);
  h.ctx.wjPress('pad:pad-cp:1', { kind: 'pad', pad: 'pad-cp', pid: 1 });
  h.ctx.C.axes.p = 0.4;
  h.ctx.C.axes.r = 0.7;
  const inp = h.ctx.wjInput();
  assert.equal(inp.any, true);
  assert.ok(Math.abs(inp.v.p - (-0.4)) < 1e-9, `expected v.p = -0.4, got ${inp.v.p}`);
  assert.ok(Math.abs(inp.v.r - 0.7) < 1e-9, `expected v.r = 0.7, got ${inp.v.r}`);
}

console.log('PASS test_cockpit_wasm_jog_echo: all 7 self-describing echo & wrist-pad checks passed');
