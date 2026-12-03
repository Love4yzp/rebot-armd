// Run with node; verifies static offset compensation at arming in wasm_jog.js:
// - wjArm records per-joint offset = clamp(seed - measured, ±0.6 × taper_start_threshold) for arm joints
// - wjActiveTick feeds (measured + offset) into io[8..16] (q_meas)
// - gripper slot (>= armDof) receives zero offset
// - offset resets on every arming
// - zero offset when commanded == measured (DM mock without sim) or commanded_positions absent
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');

function makeHarness(dof = 6, armDof = 5, lead = 0.20) {
  let nowMs = 1000;
  const ioBuf = new Float64Array(64);
  const stepMeas = [];
  const ws = { readyState: 1, bufferedAmount: 0, send() {} };

  const ctx = {
    console: { warn() {}, log() {}, error() {} },
    Date, Math, Float64Array, URLSearchParams, Number, Array, Object, Map, Set, JSON,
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
    C: { wq: [0, 0], axes: {} },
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

  vm.createContext(ctx);
  vm.runInContext(`
${armUiSrc}
${wasmJogSrc}
armSendFrame = () => true;
this.armUiFromSchema = armUiFromSchema;
this.setArm = (d) => { ARM = d; };
this.WJ = WJ;
this.wjArm = wjArm;
this.wjActiveTick = wjActiveTick;
this.wjEnd = wjEnd;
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
  ctx.WJ.lead = lead;
  ctx.WJ.body = { snapshot: { servo_max_lead_rad: lead } };
  ctx.WJ.period = 20;
  ctx.WJ.caps = { linear_mps: 0.3, angular_rps: 1.0 };
  ctx.WJ.lastObsAt = nowMs;
  ctx.WJ.lib = { STATUS: {} };
  ctx.WJ.mod = {
    io: () => ioBuf,
    step() {
      stepMeas.push(Array.from(ioBuf.subarray(8, 8 + dof)));
      for (let i = 0; i < dof; i++) ioBuf[40 + i] = ctx.S.obs.commanded_positions[i];
      for (let i = 48; i < 54; i++) ioBuf[i] = 0;
      ioBuf[55] = 0;
      ioBuf[56] = 1;
      return 0;
    },
    commit() {},
  };

  return {
    ctx,
    stepMeas,
    tick() {
      nowMs += 20;
      ctx.WJ.lastObsAt = nowMs;
      ctx.wjActiveTick({ v: { x: 0, y: 0, z: 1, p: 0, r: 0 }, gv: 0, any: true }, nowMs);
    },
  };
}

const close = (a, b, tol = 1e-12) => assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}`);

// 1. SO J3 static offset (-0.044) recorded, extreme offsets clamped to ±0.072 (±0.6 * 0.6 * 0.20), gripper untouched.
{
  const h = makeHarness(6, 5, 0.20);
  const maxOff = 0.6 * 0.6 * 0.20; // 0.072 rad
  h.ctx.S.obs.commanded_positions = [0.0, -0.45, 0.450, 0.95, 0.0, 0.30];
  h.ctx.S.obs.positions =           [0.25, -0.65, 0.494, 0.94, 0.0, 0.10];
  h.ctx.wjArm(h.ctx.S.obs);

  close(h.ctx.WJ.g.measOffset[0], -maxOff);  // 0.0 - 0.25 = -0.25 -> clamped to -0.072
  close(h.ctx.WJ.g.measOffset[1], +maxOff);  // -0.45 - (-0.65) = +0.20 -> clamped to +0.072
  close(h.ctx.WJ.g.measOffset[2], -0.044);   // 0.450 - 0.494 = -0.044 (unclamped)
  close(h.ctx.WJ.g.measOffset[3], +0.010);   // 0.95 - 0.94 = +0.010
  close(h.ctx.WJ.g.measOffset[4], 0.0);
  close(h.ctx.WJ.g.measOffset[5], 0.0);      // gripper >= armDof stays 0

  // During motion, io[8..] receives measured + offset.
  h.ctx.S.obs.positions = [0.25, -0.65, 0.400, 0.90, 0.0, 0.10];
  h.tick();
  const qMeas = h.stepMeas[0];
  close(qMeas[0], 0.25 - maxOff);
  close(qMeas[1], -0.65 + maxOff);
  close(qMeas[2], 0.400 - 0.044);
  close(qMeas[3], 0.90 + 0.010);
  close(qMeas[4], 0.0);
  close(qMeas[5], 0.10);

  // 2. Reset on every arming: ending and re-arming with zero offset clears prior offset completely.
  h.ctx.wjEnd('release');
  h.ctx.S.obs.jog_gen = 8;
  h.ctx.S.obs.commanded_positions = [0.1, -0.4, 0.5, 0.9, 0.0, 0.2];
  h.ctx.S.obs.positions =           [0.1, -0.4, 0.5, 0.9, 0.0, 0.2];
  h.ctx.wjArm(h.ctx.S.obs);
  assert.deepEqual(h.ctx.WJ.g.measOffset, [0, 0, 0, 0, 0, 0]);
  h.tick();
  assert.deepEqual(h.stepMeas[1], [0.1, -0.4, 0.5, 0.9, 0.0, 0.2]);
}

// 3. Fallback when commanded_positions is absent: zero offset (fail-safe).
{
  const h = makeHarness(6, 5, 0.20);
  h.ctx.S.obs.commanded_positions = null;
  h.ctx.S.obs.positions = [0.0, -0.45, 0.494, 0.95, 0.0, 0.25];
  h.ctx.wjArm(h.ctx.S.obs);
  assert.deepEqual(h.ctx.WJ.g.measOffset, [0, 0, 0, 0, 0, 0]);
  h.tick();
  assert.deepEqual(h.stepMeas[0], [0.0, -0.45, 0.494, 0.95, 0.0, 0.25]);
}

console.log('PASS test_cockpit_wasm_jog_offset: clamping (±0.6 * taper_start), application to q_meas, gripper exclusion, re-arm reset, absent-commanded fallback');
