// Run with node; verifies P2 (jog sequence isolation) on the cockpit sender side:
// WASM jog servo frames omit `sequence_id` (carrying `model_rev` and `jog {armed, stop_generation, seq}`)
// so a long jog (>1,000 frames) does not advance `S.sequenceId` or push the next ordinary servo frame
// past the legacy 1,000-step sequence gap.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');

assert.ok(html.includes(wasmJogSrc.trim()), 'assembled cockpit must contain wasm_jog.js');

function fnSource(name) {
  const plain = html.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, 'missing function ' + name);
  return html.slice(plain, html.indexOf('\n}', plain) + 2);
}

const sendServoFrameSrc = fnSource('sendServoFrame');
assert.ok(sendServoFrameSrc.includes('sequence_id: ++S.sequenceId'), 'ordinary sendServoFrame must advance S.sequenceId');

const sentFrames = [];
let nowMs = 1000;
const ws = {
  readyState: 1,
  bufferedAmount: 0,
  send(raw) { sentFrames.push(JSON.parse(raw)); },
};

const MODEL_REV = '0123456789abcdef';
const ARMED_GEN = 11;
const STOP_GEN = 3;
const LEASE_GEN = 1;
const EPOCH_ID = 7;

const ctx = {
  console: { warn() {}, log() {}, error() {} },
  Date,
  Math,
  Float64Array,
  URLSearchParams,
  performance: { now: () => nowMs },
  QS: new URLSearchParams('cart=wasm'),
  window: { addEventListener() {} },
  document: {
    addEventListener() {},
    querySelector: () => null,
    querySelectorAll: () => [],
  },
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
  gripRad: () => 0.5,
  gripFrac: () => 0.5,
  gripNoWindup: (x) => x,
  clamp: (x, lo, hi) => Math.max(lo, Math.min(hi, x)),
  promptTakeControl: () => {},
  obsFresh: () => true,
  isLive: () => true,
  canSendStop: () => true,
  lockReason: () => '',
  isDeliberateStopTarget: () => false,
  CFG: { gripRate: 0.5, gripClosed: 0, gripOpen: 1, cart: { holdDelay: 180, tx: 'ws' } },
  C: { wq: [0, 0] },
  GRIP: 6,
  motionIntentSeq: 0,
  S: {
    dof: 7,
    mode: 'cart',
    ws,
    leaseGeneration: LEASE_GEN,
    epoch: EPOCH_ID,
    sequenceId: 0,
    grip: 0.5,
    gripCmdAt: 0,
    streamActive: false,
    lastIntentAt: 0,
    servoTarget: null,
    presetRunning: false,
    schemaLoaded: true,
    obs: {
      positions: [0, 0, 0, 0, 0, 0, 0.5],
      commanded_positions: [0, 0, 0, 0, 0, 0, 0.5],
      tcp: { xyz_m: [0.25, 0, 0.25], rpy_rad: [0, 0, 0] },
      model_rev: MODEL_REV,
      jog_gen: ARMED_GEN,
      stop_generation: STOP_GEN,
    },
  },
};

vm.createContext(ctx);
vm.runInContext(`
${armUiSrc}
${sendServoFrameSrc}
${wasmJogSrc}
this.armUiFromSchema = armUiFromSchema;
this.setArm = (d) => { ARM = d; };
this.sendServoFrame = sendServoFrame;
this.WJ = WJ;
this.wjArm = wjArm;
this.wjActiveTick = wjActiveTick;
this.wjOnObs = wjOnObs;
this.wjEnd = wjEnd;
`, ctx);

// Install a valid 7-DOF B601 descriptor so armSendFrame passes real gate validation.
const limits = Array.from({ length: 7 }, () => ({ min_position: -3.0, max_position: 3.0 }));
const armDesc = ctx.armUiFromSchema({
  profile_id: 'rebot_b601dm',
  dof: 7,
  joint_names: ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'j7'],
  limits,
  gripper_joint: 6,
  gripper_policy: { closed_rad: 0.0, open_rad: 1.0 },
  capabilities: { gripper: true },
  ui: { declared: true, cartesian: 'client_ik_b601' },
});
assert.equal(armDesc.family, 'b601');
ctx.setArm(armDesc);

// Configure a deterministic fake WASM jog module producing valid in-limit targets.
const ioBuf = new Float64Array(64);
let stepCalls = 0;
let commitCalls = 0;
ctx.WJ.load = 'ready';
ctx.WJ.modelRev = MODEL_REV;
ctx.WJ.armDof = 6;
ctx.WJ.period = 20;
ctx.WJ.caps = { linear_mps: 0.1, angular_rps: 0.5 };
ctx.WJ.lastObsAt = nowMs;
ctx.WJ.lib = { STATUS: {} };
ctx.WJ.mod = {
  io: () => ioBuf,
  step() {
    stepCalls++;
    for (let i = 0; i < 6; i++) ioBuf[40 + i] = 0.0001 * (stepCalls % 100);
    ioBuf[46] = 0.5;
    ioBuf[48] = 0.25 + 0.0001 * stepCalls;
    ioBuf[49] = 0;
    ioBuf[50] = 0.25;
    ioBuf[51] = 0;
    ioBuf[52] = 0;
    ioBuf[53] = 0;
    ioBuf[55] = 0;
    ioBuf[56] = 1;
    return 0;
  },
  commit() { commitCalls++; },
};

// 1. Send an ordinary servo frame before the jog.
const ordinaryTarget = [0.05, 0, 0, 0, 0, 0, 0.5];
assert.equal(ctx.sendServoFrame(ordinaryTarget, 'joint'), true, 'pre-jog ordinary servo frame must send');

// 2. Arm and send 1,001 WASM jog frames (exceeding the legacy 1,000-step sequence gap).
const JOG_COUNT = 1001;
ctx.wjArm(ctx.S.obs);
assert.equal(ctx.WJ.state, 'Active');
const activeInput = { v: { x: 1, y: 0, z: 0, p: 0, r: 0 }, gv: 0, any: true, held: true };
for (let i = 1; i <= JOG_COUNT; i++) {
  nowMs += 20;
  ctx.WJ.lastObsAt = nowMs;
  ctx.wjActiveTick(activeInput, nowMs);
  assert.equal(ctx.WJ.state, 'Active', `jog stayed Active at frame ${i}`);
  // Echo each sent frame so firstEchoAt is recorded and the 64-entry ring stays synced.
  ctx.S.obs = {
    ...ctx.S.obs,
    jog_echo: { lease_generation: LEASE_GEN, armed: ARMED_GEN, driven_seq: i, positions: sentFrames[i].positions },
  };
  ctx.wjOnObs(ctx.S.obs, nowMs);
}
assert.equal(commitCalls, JOG_COUNT, 'all 1,001 jog frames must commit');
ctx.wjEnd('release');

// 3. Send another ordinary servo frame after the 1,001-frame jog.
assert.equal(ctx.sendServoFrame(ordinaryTarget, 'joint'), true, 'post-jog ordinary servo frame must send');

// Verify wire frames: [ordinary #1, jog #1..#1001, ordinary #2].
assert.equal(sentFrames.length, JOG_COUNT + 2, `expected ${JOG_COUNT + 2} total frames`);
const before = sentFrames[0];
const jogFrames = sentFrames.slice(1, JOG_COUNT + 1);
const after = sentFrames[JOG_COUNT + 1];

assert.equal(before.type, 'servo');
assert.equal(before.sequence_id, 1, 'first ordinary frame must have sequence_id === 1');
assert.equal('jog' in before, false, 'ordinary frame must not carry jog tag');

const jogsWithSeqId = jogFrames.filter((f) => 'sequence_id' in f).length;
assert.equal(
  jogsWithSeqId,
  0,
  `jog frames must omit sequence_id (found ${jogsWithSeqId}/${JOG_COUNT} with sequence_id; post-jog ordinary sequence_id=${after.sequence_id}, delta=${after.sequence_id - before.sequence_id})`
);

for (let idx = 0; idx < jogFrames.length; idx++) {
  const f = jogFrames[idx];
  const expectedSeq = idx + 1;
  assert.equal(f.type, 'servo');
  assert.equal('sequence_id' in f, false, `jog frame ${expectedSeq} must omit sequence_id`);
  assert.equal(f.model_rev, MODEL_REV, `jog frame ${expectedSeq} must carry model_rev`);
  assert.deepEqual(f.jog, { armed: ARMED_GEN, stop_generation: STOP_GEN, seq: expectedSeq });
  assert.equal(f.generation, LEASE_GEN);
  assert.equal(f.epoch_id, EPOCH_ID);
  assert.equal(f.positions.length, 7);
}

assert.equal(after.type, 'servo');
assert.equal('jog' in after, false, 'post-jog ordinary frame must not carry jog tag');
assert.equal(after.sequence_id, 2, `post-jog ordinary frame must have sequence_id === 2 (got ${after.sequence_id})`);
assert.equal(after.sequence_id - before.sequence_id, 1, 'ordinary frame sequence_id delta across 1,001 jogs must be 1');
assert.equal(ctx.S.sequenceId, 2, 'S.sequenceId must equal 2 after two ordinary frames and 1,001 jog frames');

console.log(`PASS test_cockpit_wasm_jog_sequence: 1 ordinary (seq=1) + ${JOG_COUNT} jogs (no sequence_id, jog.seq 1..${JOG_COUNT}) + 1 ordinary (seq=2, delta=1)`);
