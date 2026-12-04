// Run with node; verifies 1.6.5 A2 cockpit WASM jog contract in wasm_jog.js:
// - browser arming-offset compensation (measOffset) is removed: io[8..] receives raw S.obs.positions
// - active limiter bound (lag_cap vs lag_hold vs armd_lead vs velocity) is exposed on WJ.g.limitBound and WJ.trace
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const ROOT = path.resolve(__dirname, '..');
const armUiSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/shared/arm_ui.js'), 'utf8');
const wasmJogSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/panels/motion/wasm_jog.js'), 'utf8');
const enSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/i18n/en.js'), 'utf8');
const zhSrc = fs.readFileSync(path.join(ROOT, 'src/api/cockpit/i18n/zh.js'), 'utf8');
const jogWasmLib = require(path.join(ROOT, 'src/api/jog_wasm.js'));

assert.equal(jogWasmLib.KIN_ABI, 3);
assert.equal(jogWasmLib.LIMITED.LAG_CAP, 1 << 11);
assert.equal(jogWasmLib.LIMITED.LAG_HOLD, 1 << 14);
assert.equal(jogWasmLib.LIMITED.FLOOR, 1 << 15);

function makeHarness(dof = 6, armDof = 5) {
  let nowMs = 1000;
  let nextLimited = 0;
  const ioBuf = new Float64Array(64);
  const stepMeas = [];
  const ws = { readyState: 1, bufferedAmount: 0, send() {} };

  const ctx = {
    console: { warn() {}, log() {}, error() {} },
    Date, Math, Float64Array, URLSearchParams, Number, Array, Object, Map, Set, JSON,
    performance: { now: () => nowMs },
    QS: new URLSearchParams('cart=wasm&wj_trace=1'),
    window: { addEventListener() {} },
    document: { addEventListener() {}, querySelector: () => null, querySelectorAll: () => [] },
    setInterval: () => 0,
    clearInterval: () => {},
    CLIENT_ID: 'test-client',
    LANG: 'en',
    i18nHooks: [],
    t: (k, v) => {
      const dict = ctx.I18N[ctx.LANG] || ctx.I18N.en;
      let s = (dict && dict[k]) || k;
      if (v) for (const [p, val] of Object.entries(v)) s = s.replaceAll('{' + p + '}', String(val));
      return s;
    },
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
        motion_limit: null,
        tcp: { xyz_m: [0.2, 0, 0.2], rpy_rad: [0, 0, 0] },
        model_rev: '0123456789abcdef',
        jog_gen: 7,
        stop_generation: 1,
      },
    },
  };

  vm.createContext(ctx);
  vm.runInContext(`
${zhSrc}
${enSrc}
this.I18N = I18N;
${armUiSrc}
${wasmJogSrc}
armSendFrame = () => true;
this.armUiFromSchema = armUiFromSchema;
this.setArm = (d) => { ARM = d; };
this.WJ = WJ;
this.wjArm = wjArm;
this.wjActiveTick = wjActiveTick;
this.wjStatusText = wjStatusText;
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
  ctx.WJ.period = 20;
  ctx.WJ.caps = { linear_mps: 0.3, angular_rps: 1.0 };
  ctx.WJ.lastObsAt = nowMs;
  ctx.WJ.lib = jogWasmLib;
  ctx.WJ.mod = {
    io: () => ioBuf,
    step() {
      stepMeas.push(Array.from(ioBuf.subarray(8, 8 + dof)));
      for (let i = 0; i < dof; i++) ioBuf[40 + i] = ctx.S.obs.commanded_positions[i];
      for (let i = 48; i < 54; i++) ioBuf[i] = 0;
      ioBuf[55] = nextLimited;
      ioBuf[56] = nextLimited === jogWasmLib.LIMITED.LAG_HOLD ? 0 : 0.5;
      return 0;
    },
    commit() {},
  };

  return {
    ctx,
    stepMeas,
    setLimited(v) { nextLimited = v; },
    tick() {
      nowMs += 20;
      ctx.WJ.lastObsAt = nowMs;
      ctx.wjActiveTick({ v: { x: 0, y: 0, z: 1, p: 0, r: 0 }, gv: 0, any: true, held: true }, nowMs);
    },
  };
}

// 1. Raw q_meas passthrough: even when commanded differs from measured at arming, no measOffset is applied.
{
  const h = makeHarness(6, 5);
  h.ctx.S.obs.commanded_positions = [0.0, -0.45, 0.450, 0.95, 0.0, 0.30];
  h.ctx.S.obs.positions =           [0.25, -0.65, 0.494, 0.94, 0.0, 0.10];
  h.ctx.wjArm(h.ctx.S.obs);
  assert.equal('measOffset' in h.ctx.WJ.g, false, 'measOffset must be removed');

  h.ctx.S.obs.positions = [0.25, -0.65, 0.400, 0.90, 0.0, 0.10];
  h.setLimited(jogWasmLib.LIMITED.LAG_CAP | 1);
  h.tick();
  assert.deepEqual(h.stepMeas[0], [0.25, -0.65, 0.400, 0.90, 0.0, 0.10]);
  assert.equal(h.ctx.WJ.g.limitBound, 'lag_cap');
  assert.equal(h.ctx.WJ.g.wasmBound, 'lag_cap');
  assert.equal(h.ctx.WJ.g.armdLead, false);
  assert.equal(h.ctx.WJ.trace[0].limit_bound, 'lag_cap');
  assert.equal(h.ctx.WJ.trace[0].wasm_bound, 'lag_cap');
  assert.equal(h.ctx.WJ.trace[0].obs_armd_lead, false);
  assert.equal(h.ctx.WJ.trace[0].obs_echo_seq, null);

  // 2. Hard hold (bit 14) wins wasm_bound; observation armd_lead is attributed to obs_echo_seq (from wire field driven_seq).
  h.ctx.S.obs.motion_limit = { reason: 'lead', joint: 0 };
  h.ctx.S.obs.jog_echo = { driven_seq: 1, armed: 5, positions: h.ctx.S.obs.positions };
  h.setLimited(jogWasmLib.LIMITED.LAG_HOLD | 1);
  h.tick();
  assert.equal(h.ctx.WJ.g.limitBound, 'lag_hold');
  assert.equal(h.ctx.WJ.g.wasmBound, 'lag_hold');
  assert.equal(h.ctx.WJ.g.armdLead, true);
  assert.equal(h.ctx.WJ.trace[1].seq, 2);
  assert.equal(h.ctx.WJ.trace[1].obs_echo_seq, 1, 'armd_lead must attribute to echoed obs seq, not sent seq');
  assert.equal(h.ctx.WJ.trace[1].obs_armd_lead, true);
  assert.equal(h.ctx.WJ.trace[1].limit_bound, 'lag_hold');

  // 3. Active WASM LAG_CAP is not shadowed by an earlier observation's armd_lead; when WASM is unconstrained, limitBound reports armd_lead.
  h.setLimited(jogWasmLib.LIMITED.LAG_CAP | 1);
  h.tick();
  assert.equal(h.ctx.WJ.g.wasmBound, 'lag_cap');
  assert.equal(h.ctx.WJ.g.limitBound, 'lag_cap');
  assert.equal(h.ctx.WJ.trace[2].obs_armd_lead, true);
  assert.equal(h.ctx.WJ.trace[2].obs_echo_seq, 1);

  h.setLimited(0);
  h.tick();
  assert.equal(h.ctx.WJ.g.wasmBound, '');
  assert.equal(h.ctx.WJ.g.limitBound, 'armd_lead');
  assert.equal(h.ctx.WJ.trace[3].limit_bound, 'armd_lead');
  assert.equal(h.ctx.WJ.trace[3].obs_armd_lead, true);

  // 4. Table floor (bit 15): sets limitBound='floor' and stepNote='wj.st.floor' without flagging unsafeObs.
  h.ctx.S.obs.motion_limit = null;
  h.ctx.WJ.g.unsafeObs = false;
  h.setLimited(jogWasmLib.LIMITED.FLOOR);
  h.tick();
  assert.equal(h.ctx.WJ.g.wasmBound, 'floor');
  assert.equal(h.ctx.WJ.g.limitBound, 'floor');
  assert.equal(h.ctx.WJ.stepNote, 'wj.st.floor');
  assert.equal(h.ctx.WJ.g.unsafeObs, false, 'FLOOR must not mark gesture unsafeObs');

  // 5. Joint position limit (bit 13 + joint bits): names the joint in EN/ZH, sets is-warn, and latches unsafeObs (P4 veto).
  h.ctx.WJ.g.unsafeObs = false;
  h.setLimited(jogWasmLib.LIMITED.POSITION_LIMIT | (1 << 4));
  h.tick();
  assert.equal(h.ctx.WJ.g.wasmBound, 'position_limit');
  assert.equal(h.ctx.WJ.g.limitBound, 'position_limit');
  assert.equal(h.ctx.WJ.stepNote, 'wj.st.limit');
  assert.equal(h.ctx.WJ.stepNoteVars && h.ctx.WJ.stepNoteVars.j, 'J5');
  assert.equal(h.ctx.WJ.g.unsafeObs, true, 'POSITION_LIMIT must keep P4 unsafeObs stall-restart veto');
  h.ctx.LANG = 'en';
  let stTxt = h.ctx.wjStatusText();
  assert.equal(stTxt.cls, 'is-warn');
  assert.equal(stTxt.msg, 'J5 at its limit. Move in another direction.');
  h.ctx.LANG = 'zh';
  stTxt = h.ctx.wjStatusText();
  assert.equal(stTxt.msg, 'J5 已到限位，请换个方向移动。');
  h.ctx.LANG = 'en';

  // J1 turn limit and multi-joint tie formatting.
  h.setLimited(jogWasmLib.LIMITED.POSITION_LIMIT | (1 << 0));
  h.tick();
  assert.equal(h.ctx.wjStatusText().msg, 'J1 at its limit. Move in another direction.');
  h.setLimited(jogWasmLib.LIMITED.POSITION_LIMIT | (1 << 1) | (1 << 2));
  h.tick();
  assert.equal(h.ctx.wjStatusText().msg, 'J2, J3 at its limit. Move in another direction.');

  // 6. Velocity cap vs uncapped clears stepNote / stepNoteVars.
  h.setLimited(jogWasmLib.LIMITED.VELOCITY | 2);
  h.tick();
  assert.equal(h.ctx.WJ.g.limitBound, 'velocity');
  assert.equal(h.ctx.WJ.stepNote, '');
  assert.equal(h.ctx.WJ.stepNoteVars, null);
  assert.equal(h.ctx.WJ.g.armdLead, false);
  h.setLimited(0);
  h.tick();
  assert.equal(h.ctx.WJ.g.limitBound, '');
}

console.log('PASS test_cockpit_wasm_jog_bounds: raw q_meas passthrough, lag_cap/lag_hold/floor/position_limit/armd_lead/velocity bound attribution');
