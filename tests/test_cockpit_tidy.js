// Run with node --test tests/test_cockpit_tidy.js.
'use strict';
const assert = require('node:assert/strict');
const { readFileSync } = require('node:fs');
const { join } = require('node:path');
const { test } = require('node:test');
const vm = require('node:vm');

const source = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/tidy.js'), 'utf8');
const graspSource = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/grasp.js'), 'utf8');
const coreSource = readFileSync(join(__dirname, '../src/api/cockpit/shared/core.js'), 'utf8');
const html = readFileSync(join(__dirname, '../src/api/index.html'), 'utf8');
const noop = () => {};
const DEG = 180 / Math.PI;
const near = (actual, expected) => assert.ok(Math.abs(actual - expected) < 1e-9, actual + ' ≠ ' + expected);
const inspect = [0, 0.4, -0.6, 0.5, 0.1, -0.3, -1];

// Use the shipping inputs' defaults, steps and ranges and dispatch their real listeners.
function panel(overrides = {}) {
  const elements = new Map(), saved = new Map();
  function element(tag = '') {
    const attr = (name) => tag.match(new RegExp(name + '="([^"]*)"'))?.[1] || '';
    const events = {}, classes = new Set();
    let value = attr('value');
    return {
      children: [], style: {}, hidden: /\bhidden\b/.test(tag), checked: /\bchecked\b/.test(tag),
      get firstChild() { return this.children[0]; }, get lastChild() { return this.children.at(-1); },
      append(...nodes) { this.children.push(...nodes); },
      min: attr('min'), max: attr('max'), step: attr('step'), defaultValue: value,
      get value() { return value; }, set value(v) { value = String(v); },
      get valueAsNumber() { return value === '' ? NaN : Number(value); },
      reportValidity() {
        if (attr('type') !== 'number') return true;
        const n = this.valueAsNumber;
        if (!Number.isFinite(n) || (this.min && n < Number(this.min)) || (this.max && n > Number(this.max))) return false;
        if (this.step === 'any') return true;
        const steps = (n - Number(this.min || this.defaultValue || 0)) / Number(this.step || 1);
        return Math.abs(steps - Math.round(steps)) < 1e-9;
      },
      addEventListener: (name, fn) => { events[name] = fn; },
      fire(name, event = {}) { return events[name]({ target: this, ...event }); },
      click() { if (!this.disabled) this.fire('click'); },
      classList: { contains: (c) => classes.has(c), toggle: (c, on) => on ? classes.add(c) : classes.delete(c) },
      replaceChildren(...nodes) { this.options = this.children = nodes; }, add(opt) { this.options.push(opt); },
      querySelector: () => element(), querySelectorAll: () => [], closest: () => null,
      setAttribute: noop, focus: noop,
    };
  }
  for (const [tag, id] of html.matchAll(/<\w+\b[^>]*\bid="([^"]+)"[^>]*>/g)) {
    elements.set(id, element(tag));
  }
  const ctx = vm.createContext({
    $: (id) => elements.get(id), store: (k, v) => v === undefined ? saved.get(k) : saved.set(k, String(v)),
    document: { addEventListener: noop, createElement: () => element() },
    window: { addEventListener: noop, matchMedia: () => ({ matches: false, addEventListener: noop }) }, addEventListener: noop,
    Option: class { constructor(text, value) { Object.assign(this, { text, value }); } },
    setText: (el, text) => { el.textContent = text; }, t: (key) => key, toast: noop,
    DEG, GRIP: 6, toModel6: (p) => p.slice(0, 6), toMotor6: (q) => q.slice(), clampTarget: (p) => p.slice(),
    modelLimits6: () => null, presetTarget: () => inspect.slice(),
    PS: { list: [] }, CFG: { staleMs: 2000 }, isLive: () => false,
    jointFeedbackState: () => 'ok', motionIntentSeq: 0, CLIENT_ID: 'test', ARM: { jaw: { maxCloseTorqueNm: 1 } }, S: { obs: { lease_holder: 'test' } }, videoSrcRes: () => null, clamp: (v, lo, hi) => Math.min(hi, Math.max(lo, v)),
    i18nHooks: [], holdCancels: [], bindStopButton: noop, ...overrides,
  });
  vm.runInContext(graspSource, ctx);
  Object.assign(ctx, { placeObjCard: noop, renderSVis: noop, gsetTasksRender: noop }, overrides);
  ctx.GR = Object.assign(vm.runInContext('GR', ctx), overrides.GR);
  vm.runInContext(source, ctx);
  return ctx;
}
const { tidyTarget, tidyTrackCenter } = panel();
const box = (u, v, label = 'cup') => ({ score: 0.98, x0: u - 0.05, x1: u + 0.05, y0: v - 0.05, y1: v + 0.05, label });
test('selects the nearest eligible center and excludes markers, tiny boxes and background masks', () => {
  const strip = { x0: 0, y0: 0.45, x1: 1, y1: 0.55 };
  const tiny = { x0: 0.49, y0: 0.49, x1: 0.51, y1: 0.51 };
  const rejected = [strip, tiny, { ...box(0.5, 0.5), aruco: {} }, box(0.279, 0.5), box(0.721, 0.5)];
  assert.equal(tidyTarget(rejected), null);
  for (const u of [0.28, 0.72]) assert.ok(tidyTarget([box(u, 0.5)]));
  const candidates = [...rejected, box(0.4, 0.5, 'far'), box(0.52, 0.51, 'near')];
  assert.equal(tidyTarget(candidates).label, 'near');
});

test('three consecutive centered frames accumulate only while Euclidean centroid drift stays within 0.04', () => {
  let state = { streak: 0, prevPoint: null, holdFrames: 0 };
  const frame = (point) => (state = tidyTrackCenter(tidyTarget(point ? [box(...point)] : [], true), state));
  assert.equal(frame([0.5, 0.32]).streak, 1);
  assert.equal(frame([0.46, 0.32]).streak, 2);
  assert.equal(frame([0.49, 0.35]).streak, 1); // each axis moved 0.03, but the distance exceeds 0.04
  near(state.prevPoint[0], 0.49);
  near(state.prevPoint[1], 0.35);
  assert.equal(frame([0.50, 0.35]).streak, 2);
  assert.equal(frame([0.51, 0.35]).streak, 3);
  assert.equal(frame([0.51, 0.35, 'bottle']).streak, 1);
  for (const point of [[0.5, 0.319], [0.5, 0.681], null]) {
    frame(point);
    assert.equal(state.streak, 0);
    assert.equal(state.prevPoint, null);
    assert.equal(state.holdFrames, 0);
    assert.equal(frame([0.5, 0.68]).streak, 1);
  }
  assert.equal(tidyTarget([box(0.5, 0.3), box(0.7, 0.55, 'centered')], true).label, 'centered');
});

function edit(ctx, key, value, event = 'change') {
  const el = ctx.$('tidy-' + key);
  el.value = value;
  return el.fire(event);
}

function toggle(ctx, key, checked) {
  const input = ctx.$('tidy-' + key);
  input.checked = checked;
  input.fire('change');
}

function addRule(ctx, labels, pose) {
  edit(ctx, 'rule-labels', labels, 'input');
  edit(ctx, 'rule-pose', pose);
  ctx.$('tidy-rule-add').fire('click');
}

function mockRun(onTick = noop, overrides = {}) {
  let now = 100;
  const commands = [], frames = [], toasts = [], modes = [], timers = new Map();
  const ws = { readyState: 1 };
  const s = { ws, schemaWs: ws, caps: { ibvs_simulation: true, grasp_backends: [{name: "ibvs_mask", available: true}] }, dof: 7, schemaLoaded: true, obs: { feedback_valid: true, feedback_age_ms: Array(7).fill(1), lease_holder: 'test', positions: inspect.slice(), is_torqued: true, stop_generation: 1, calibration_revision: 123,
    camera_orientation: {state: 'ready', revision: 8, generation: {instance_id: 'cam-1', frame_seq: 84}} }, obsAt: now, sequenceId: 0 };
  const ctx = panel({
    CAMO: { srv: { generation: { instance_id: 'cam-1' }, revision: 8 } },
    camoAvail: () => true, camoViewReady: () => true, camoGateWhy: () => null,
    camoFrameGen: (raw) => ({ instance_id: raw.instance_id, frame_seq: raw.frame_seq, revision: 8 }),
    camoGenBody: ({ instance_id, frame_seq }) => ({ generation: { instance_id, frame_seq } }),
    captureControlSnap: () => ({ ws: s.ws, leaseGen: 2 }), formatWorkspaceViolation: noop,
    detLatest: async (query) => ({ instance_id: 'cam-1', frame_id: query ? 24 : 23, frame_seq: query ? 89 : 85,
      age_ms: 31, ts_ms: 1797057100012, detections: [box(0.5, 0.5)] }),
    parseDetections: (raw) => raw.detections,
    S: s, ARM: { jaw: { maxCloseTorqueNm: 1 } }, CFG: { maxLead: 0.2, staleMs: 2000 }, CLIENT_ID: 'test', motionIntentSeq: 0,
    Date: { now: () => now }, performance: { now: () => now }, modelLimits6: () => ({ lo: inspect.map(() => -2), hi: inspect.map(() => 2) }),
    armUi: { allows: () => true }, armPresetAvailable: () => true, jointFeedbackState: () => 'ok',
    presetArmdBusy: () => false, leaseModalOrPending: () => false, posesLoad: () => true, releaseAll: noop, requireLeaseSyncOrPrompt: () => ({ ws: s.ws, leaseGen: 2 }),
    canMove: () => true, isLive: () => true, isStopped: () => false, colHold: () => false, gcOn: () => false,
    isControlSnapValid: (snap) => snap.ws === s.ws, isSameLease: () => true, canSendStop: () => true, stopMotion: noop,
    poseErr: (e) => e.message, cancelledError: () => new Error('stopped'), lockReason: () => 'stopped',
    VM: { mode: 'off', state: 'ok' }, DET: { avail: true, enabled: false },
    setVisionMode(mode) { modes.push(mode); ctx.VM.mode = mode; ctx.DET.enabled = true; },
    armSendFrame(frame) {
      frames.push({ ...frame, now });
      s.obs.positions = frame.positions;
      return true;
    },
    commandRPCOnce(path, body, acquire, timeout, opts) {
      assert.equal(acquire, false); assert.equal(opts.controlSnap.leaseGen, 2); ctx.motionIntentSeq++;
      commands.push({ path, body });
      const jog = path === '/api/v1/motion/jog';
      if (jog) s.obs.positions = body.target_positions.slice();
      const kind = jog ? 'joint_move' : path.split('/').pop();
      s.obs.action = { id: commands.length, kind, state: 'done', holding: kind === 'grasp' ? true : null,
        settled: ['joint_move', 'move_to_pose'].includes(kind) ? true : null };
      return { type: 'command_ack', request_id: 100 + commands.length, status: 'accepted', action_id: commands.length };
    },
    bindStopButton: (el, _, before, enabled) => el.addEventListener('click', () => { if (enabled()) { before(); ctx.stopMotion(); } }),
    setInterval(fn) { timers.set(1, fn); return 1; }, clearInterval: (id) => timers.delete(id),
    setTimeout(fn, ms) {
      now += ms;
      assert.ok(now < 125000, 'simulated run must finish');
      s.obsAt = now;
      onTick(ctx, now, frames);
      for (const watch of timers.values()) watch();
      fn();
    },
    toast: (...args) => toasts.push(args), ...overrides,
  });
  vm.runInContext(coreSource.slice(coreSource.indexOf('const FEEDBACK_FRESH_MS'), coreSource.indexOf('const obsFresh')), ctx);

  edit(ctx, 'up-limit', 10);
  edit(ctx, 'down-limit', 20);
  edit(ctx, 'sweep-sec', 1.5);
  ctx.tidyFillPoses();
  const state = vm.runInContext('TIDY', ctx);
  return { ctx, state, s, commands, frames, toasts, modes, timers };
}

function selection(ctx) {
  return ctx.GR.sel = { label: 'cup', box: [0.45, 0.45, 0.55, 0.55], point: [0.5, 0.5],
    seenAt: ctx.performance.now(), gen: { instance_id: 'cam-1', frame_seq: 82, revision: 8 } };
}
function manual() {
  const rig = mockRun();
  const { ctx } = rig;
  ctx.PS.list = [{ name: 'shelf' }, { name: 'cups' }];
  ctx.tidyFillPoses('shelf', '');
  addRule(ctx, 'cup, mug', 'cups');
  toggle(ctx, 'auto-place', true);
  ctx.GR.strategy = 'ibvs_mask';
  rig.sel = selection(ctx);
  return rig;
}

test('capability must be explicit, default controls are disarmed even with saved preferences', async () => {
  const { ctx, s, commands, frames } = mockRun();
  for (const key of ['auto-grasp', 'auto-place', 'return-observe']) ctx.store('rebot.tidy.v3.' + key, '1');
  ctx.tidyLoadSettings();
  for (const id of ['tidy-auto-grasp', 'tidy-auto-place', 'tidy-return-observe', 'grasp-auto-place']) assert.equal(ctx.$(id).checked, false);
  selection(ctx);
  ctx.GR.strategy = 'ibvs_mask';
  ctx.tidyVisibility();
  assert.equal(ctx.$('btn-tidy').hidden, false);
  assert.equal(ctx.$('grasp-place-row').hidden, false);
  for (const flag of [undefined, false, 1, 'true']) {
    s.caps.grasp_backends[0].available = flag;
    ctx.tidyVisibility();
    assert.equal(ctx.$('btn-tidy').hidden, true);
    assert.equal(ctx.$('grasp-place-row').hidden, true);
    await ctx.tidyBegin(false);
    await ctx.tidyManualGrasp(ctx.GR.sel, true);
  }
  assert.equal(commands.length + frames.length, 0);
});

test('fresh, named, matching detection binds the request and the finished grasp selects exactly one bin', async () => {
  const { ctx, sel, commands, state } = manual();
  await ctx.tidyManualGrasp(sel, true);
  assert.deepEqual(commands.map((c) => c.path), ['/api/v1/action/grasp', '/api/v1/action/move_to_pose', '/api/v1/action/gripper']);
  assert.deepEqual(JSON.parse(JSON.stringify(commands[0].body)), {
    label: 'cup', box_norm: sel.box, frame_id: 24, ts_ms: 1797057100012, tag: 'tidy', strategy: 'ibvs_mask',
    generation: { instance_id: 'cam-1', frame_seq: 89 }, close_torque_nm: 1,
  });
  assert.equal(commands[1].body.name, 'cups');
  assert.equal(commands[1].body.include_gripper, false);
  assert.equal(commands[2].body.command, 'open');
  assert.equal(state.pickedCount, 1);
  assert.equal(state.running, null);
});

test('target labels and boxes must be explicit before either route can place', async () => {
  for (const label of [null, '', '  ', 'obj', 'object', 'unknown', 'mask', '3', undefined]) {
    const { ctx, sel, commands } = manual();
    sel.label = label;
    assert.equal(ctx.tidyResolveManualDrop(sel), null);
    assert.equal(ctx.tidyTarget([{...box(0.5, 0.5), label}]), null);
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 0);
  }
  for (const bad of [[0, 0, 0, 0], [NaN, 0, 1, 1], [0, 0, 1.1, 1], [0, 0, 1], null]) {
    const { ctx, sel, commands } = manual();
    sel.box = bad;
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 0);
  }
});

test('freshness, generation, identity and uniqueness are required on reacquisition', async () => {
  for (const mutation of [{ frame_id: 23 }, { frame_id: undefined }, { frame_seq: 84 }, { frame_seq: undefined },
    { instance_id: 'cam-2' }, { ts_ms: undefined }, { age_ms: 251 }, { age_ms: -1 }, { timeout: true },
    { detections: [box(0.5, 0.5, 'mug')] }, { detections: [box(0.5, 0.5), box(0.5, 0.5)] },
    { detections: [box(0.2, 0.5)] }, { detections: [box(0.5, 0.5, 'object')] }]) {
    const { ctx, sel, commands, state } = manual();
    const latest = ctx.detLatest;
    ctx.detLatest = async (q) => ({ ...await latest(q), ...(q ? mutation : {}) });
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 0, JSON.stringify(mutation));
    assert.equal(state.running, null);
  }
});

test('only the matching successful grasp with positive holding can continue to a drop', async () => {
  for (const result of [{ holding: false }, { holding: undefined }, { state: 'failed' },
    { kind: 'gripper' }, { state: 'cancelled' }, { id: 101 }]) {
    const {ctx, sel, s, commands, state} = manual();
    const send = ctx.commandRPCOnce;
    ctx.commandRPCOnce = (...args) => {
      const ack = send(...args);
      Object.assign(s.obs.action, result);
      if (result.id) { s.obs.previous_action = { ...s.obs.action, id: 300 }; ctx.setTimeout = () => { throw new Error('unmatched'); }; }
      return ack;
    };
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 1, JSON.stringify(result));
    assert.equal(state.pickedCount, 0);
    assert.equal(state.running, null);
  }
});

test('Stop, lease loss, stale state and revoked capability fence even a late success ACK', async () => {
  for (const disrupt of [
    (ctx) => ctx.holdCancels.forEach((f) => f()),
    (ctx, s) => { s.obs.lease_holder = 'other'; },
    (ctx, s) => { s.obs.feedback_age_ms[6] = 251; },
    (ctx, s) => { s.obs.feedback_valid = false; },
    (ctx, s) => { s.obs.stop_generation++; },
    (ctx, s) => { delete s.obs.calibration_revision; },
    (ctx, s) => { s.obs.calibration_revision++; },
    (ctx, s) => { delete s.obs.camera_orientation; },
    (ctx) => { ctx.camoAvail = () => false; },
    (ctx, s) => { s.obs.fault = { message: 'fault' }; },
    (ctx, s) => { s.caps.grasp_backends = []; },
    (ctx) => { ctx.canSendStop = () => false; },
    (ctx) => { ctx.document.hidden = true; },
    (ctx) => { ctx.CAMO.srv.generation.instance_id = 'cam-2'; },
    (ctx, s) => { s.obs.camera_orientation = { state: 'restarting' }; },
    (ctx) => { ctx.motionIntentSeq++; },
  ]) {
    const { ctx, sel, s, commands, state } = manual();
    let finish;
    const send = ctx.commandRPCOnce;
    ctx.commandRPCOnce = (...args) => new Promise((resolve) => {
      const ack = send(...args); finish = () => resolve(ack);
    });
    const go = ctx.tidyManualGrasp(sel, true);
    await new Promise(setImmediate);
    assert.equal(commands.length, 1);
    disrupt(ctx, s);
    ctx.tidyObserve();
    assert.equal(state.running, null);
    finish();
    await go;
    assert.equal(commands.length, 1);
    assert.equal(state.pickedCount, 0);
  }
});

test('a sweep with distinct frames stops on detection by default and does not grasp', async () => {
  const { ctx, state, frames, commands } = mockRun((ctx, now) => {
    const s = ctx.S;
    s.detSource = 'det_ws';
    s.detLastReceivedAt = now;
    s.detections = [box(0.5, 0.5)];
    s.detections.gen = { instance_id: 'cam-1', frame_seq: now / 50, revision: 8 };
  });
  ctx.renderGrasp = noop;
  await ctx.tidyBegin(false);
  assert.equal(state.status, 'tidy.foundStopped', JSON.stringify(state.vars));
  assert.equal(frames[0].type, 'servo');
  assert.ok(frames.filter((frame) => frame.type === 'servo').length >= 3);
  assert.deepEqual(commands.map((x) => x.path), ['/api/v1/action/gripper', '/api/v1/motion/jog']);
  assert.equal(commands[1].body.speed_scale, 0.5);
  assert.deepEqual(Array.from(commands[1].body.target_positions), [0, 0.4, -0.6, 20 / DEG, 0, 0, -1]);
  assert.equal(ctx.GR.sel.gen.frame_seq, 89);
  assert.equal(state.running, null);
});

test('the feedback boundary includes time since receipt for automatic motion', () => {
  const {ctx, s} = mockRun();
  s.obsAt = ctx.Date.now() - 249;
  ctx.tidyMoveReady();
  s.obsAt--;
  assert.throws(() => ctx.tidyMoveReady(), /stale/);
  s.obsAt = ctx.Date.now();
  s.obs.feedback_age_ms.pop();
  assert.throws(() => ctx.tidyMoveReady(), /stale/);
});

test('IBVS grasp alone never issues a placement command', async () => {
  const {ctx, sel, commands, state} = manual();
  ctx.GR.strategy = 'ibvs_mask';
  await ctx.tidyManualGrasp(sel, false);
  assert.deepEqual(commands.map(c => c.path), ['/api/v1/action/grasp']);
  assert.equal(state.pickedCount, 0);
  assert.equal(state.status, 'grasp.res.ok');
});

test('automatic sweep routes the freshly matched label and stops before a second cycle', async () => {
  const {ctx, commands, state} = mockRun((ctx, now) => {
    if (state.pickedCount) { ctx.holdCancels.forEach(f => f()); return; }
    const s = ctx.S;
    s.detSource = 'det_ws';
    s.detLastReceivedAt = now;
    s.detections = [box(0.5, 0.5)];
    s.detections.gen = { instance_id: 'cam-1', frame_seq: now / 50, revision: 8 };
  });
  ctx.PS.list = [{ name: 'shelf' }, { name: 'cups' }];
  ctx.tidyFillPoses('shelf', '');
  addRule(ctx, 'cup', 'cups');
  toggle(ctx, 'auto-grasp', true);
  await ctx.tidyBegin(false);
  assert.deepEqual(commands.map(c => c.path.split('/').pop()), ['gripper', 'jog', 'grasp', 'move_to_pose', 'gripper'], JSON.stringify(state.vars));
  assert.equal(commands[2].body.frame_id, 24);
  assert.equal(commands[2].body.generation.frame_seq, 89);
  assert.equal(commands[2].body.strategy, 'ibvs_mask');
  assert.equal(commands[3].body.name, 'cups');
  assert.equal(commands[4].body.command, 'open');
  assert.equal(state.pickedCount, 1);
  assert.equal(state.running, null);
});

test('offset fields convert mm to meters only for valid edits with the capability', () => {
  const {ctx, s} = mockRun();
  ctx.GR.setup = { ibvs_forward_offset_m: 0.0012, ibvs_lateral_offset_m: 0.011, ibvs_roll_offset_m: 0, ibvs_roll_offset_dir: 'forward' };
  ctx.tidyRenderOffsets(ctx.GR.setup);
  assert.equal(ctx.$('gset-ibvs-lat').value, '11');
  ctx.$('gset-ibvs-fwd').value = -10;
  const patch = {};
  assert.equal(ctx.tidyReadOffsets(patch), true);
  assert.deepEqual(patch, {ibvs_forward_offset_m: -0.01});
  ctx.$('gset-ibvs-fwd').value = -51;
  assert.equal(ctx.tidyReadOffsets({}), false);
  s.caps.grasp_backends = [];
  ctx.tidyVisibility();
  const disabled = {};
  assert.equal(ctx.tidyReadOffsets(disabled), true);
  assert.deepEqual(disabled, {});
});

test('auto-place cannot override a non-IBVS selection or a strategy change during lookup', async () => {
  for (const strategy of ['legacy', 'adaptive']) {
    const {ctx, sel, commands} = manual();
    ctx.GR.strategy = strategy;
    ctx.tidyVisibility();
    assert.equal(ctx.$('grasp-place-row').hidden, true);
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 0);
    ctx.GR.strategy = 'ibvs_mask';
    const pending = ctx.tidyManualGrasp(sel, true);
    ctx.GR.strategy = strategy;
    await pending;
    assert.equal(commands.length, 0);
  }
});

test('neither scan nor background learning opens the gripper after an observed hold', async () => {
  for (const learning of [true, false]) {
    const {ctx, s, commands, frames, state} = mockRun();
    s.obs.action = { kind: 'grasp', state: 'done', holding: true };
    await ctx.tidyBegin(learning);
    assert.equal(commands.length + frames.length, 0);
    assert.equal(state.vars.why, 'tidy.openWarning');
  }
});

test('a missing camera capability hides the candidate and incomplete observations deny startup', async () => {
  for (const omit of [
    (ctx) => { ctx.camoAvail = () => false; },
    (ctx, o) => { delete o.stop_generation; },
    (ctx, o) => { delete o.calibration_revision; },
    (ctx, o) => { o.calibration_revision = -1; },
    (ctx, o) => { delete o.camera_orientation; },
    (ctx, o) => { delete o.camera_orientation.generation; },
    (ctx, o) => { o.camera_orientation.revision = 7; },
    (ctx, o) => { delete o.camera_orientation.revision; delete ctx.CAMO.srv.revision; },
  ]) {
    const {ctx, s, sel, commands, frames} = manual();
    omit(ctx, s.obs);
    ctx.tidyVisibility();
    if (!ctx.camoAvail()) {
      assert.equal(ctx.$('btn-tidy').hidden, true);
      assert.equal(ctx.$('grasp-place-row').hidden, true);
    }
    await ctx.tidyManualGrasp(sel, true);
    await ctx.tidyBegin(false);
    assert.equal(commands.length + frames.length, 0);
  }
});

test('unknown, disabled and stale simulation grants cannot open, write, move or stop', async () => {
  for (const change of [
    (s) => { delete s.caps.ibvs_simulation; },
    ...[false, 1, 'true', null].map((v) => (s) => { s.caps.ibvs_simulation = v; }),
    (s) => { s.ws = { readyState: 1 }; },
    (s) => { s.ws.readyState = 3; },
    (s) => { s.schemaLoaded = false; },
    (s) => { delete s.caps.grasp_backends; },
  ]) {
    const { ctx, s, sel, frames, commands } = manual();
    let extra = 0;
    ctx.stopMotion = ctx.runPreset = ctx.gsetWrite = ctx.commandRPC = () => { extra++; };
    change(s);
    ctx.releaseAll = () => { extra++; };
    await ctx.graspGo();
    ctx.tidyVisibility();
    await ctx.tidyDrawer(true);
    assert.equal(ctx.$('btn-tidy').hidden, true);
    assert.equal(ctx.$('tidy-drawer').hidden, true);
    await ctx.tidyManualGrasp(sel, true);
    await ctx.tidyBegin(false);
    await ctx.tidyBegin(true);
    await ctx.tidyPoseCommand('inspect', true);
    await ctx.tidyPoseCommand('inspect', false);
    for (const id of ['tidy-table-tcp', 'tidy-stop', 'tidy-bar-stop']) ctx.$(id).fire('click');
    assert.equal(commands.length + frames.length + extra, 0);
  }
});

test('a pending grasp can only stop on the original connection, even when the replacement also allows simulation', async () => {
  for (const swap of [true, false]) {
    const { ctx, s, sel, commands, state } = manual();
    let finish, stops = 0;
    ctx.stopMotion = () => { stops++; };
    const send = ctx.commandRPCOnce;
    ctx.commandRPCOnce = (...args) => new Promise((resolve) => {
      const ack = send(...args); finish = () => resolve(ack);
    });
    const go = ctx.tidyManualGrasp(sel, true);
    await new Promise(setImmediate);
    assert.equal(commands.length, 1);
    if (swap) s.ws = s.schemaWs = { readyState: 1 };
    ctx.$('tidy-stop').fire('click');
    ctx.tidyObserve();
    assert.equal(state.running, null);
    finish();
    await go;
    assert.equal(stops, swap ? 0 : 1);
    assert.equal(commands.length, 1);
    assert.equal(state.pickedCount, 0);
  }
});

test('pose save and test recheck the original connection after loading poses', async () => {
  for (const record of [true, false]) for (const swap of [true, false]) {
    const { ctx, s, commands } = manual();
    ctx.posesLoad = async () => {
      if (swap) s.ws = s.schemaWs = { readyState: 1 };
      return true;
    };
    await ctx.tidyPoseCommand('drop', record);
    assert.deepEqual(commands.map((c) => c.path), swap ? [] : [record ? '/api/v1/poses/save' : '/api/v1/action/move_to_pose']);
  }
});

test('IBVS settings cannot follow a delayed tilt binding or apply an old acknowledgement to a new socket', async () => {
  const { ctx, s, commands } = manual();
  const grip = readFileSync(join(__dirname, '../src/api/cockpit/panels/vision/grip_pick.js'), 'utf8');
  vm.runInContext(grip.match(/async function gpEditSave\(patch\) \{[\s\S]*?\n\}/)[0], ctx);
  ctx.camoViewKey = () => 'same';
  let resolve;
  ctx.GR.tiltBind = new Promise((done) => { resolve = done; });
  const save = ctx.gpEditSave({ ibvs_forward_offset_m: 0.01, camera_tilt_deg: 12 });
  s.ws = s.schemaWs = { readyState: 1 };
  resolve({ view: 'same', gen: { instance_id: 'cam-1', frame_seq: 82 } });
  assert.equal(await save, false);
  assert.equal(commands.length, 0);
  const send = ctx.commandRPCOnce;
  ctx.commandRPCOnce = (...args) => new Promise((done) => { send(...args); resolve = done; });
  const pending = ctx.gpEditSave({ ibvs_forward_offset_m: 0.01 });
  assert.equal(commands.length, 1);
  assert.equal(commands[0].path, '/api/v1/grasp/setup');
  s.ws = s.schemaWs = { readyState: 1 };
  resolve({ setup: { ibvs_forward_offset_m: 0.01 }, revision: 99 });
  assert.equal(await pending, false);
  assert.notEqual(ctx.GR.rev, 99);
});

function inspectRig(custom, outcome) {
  let jogAt = null;
  const rig = mockRun((ctx, now) => {
    const s = ctx.S;
    s.detSource = 'det_ws';
    s.detLastReceivedAt = now;
    s.detections = [box(0.5, 0.5)];
    s.detections.gen = { instance_id: 'cam-1', frame_seq: now / 50, revision: 8 };
    if (jogAt !== null && now === jogAt + 400 && outcome === 'complete') s.obs.action.state = 'done';
  });
  const { ctx, s } = rig;
  ctx.renderGrasp = noop;
  if (custom) {
    ctx.PS.list = [{ name: 'shelf' }];
    ctx.tidyFillPoses('', 'shelf');
    ctx.tidySetBackground([{ j4: 16, u: 0.1, v: 0.1, w: 0.1, h: 0.1 }], true);
  }
  const send = ctx.commandRPCOnce;
  ctx.commandRPCOnce = (...args) => {
    const ack = send(...args);
    if (args[0] !== '/api/v1/motion/jog') return ack;
    jogAt = ctx.performance.now();
    // The joints can reach the target even while a jog is still running or unconfirmed.
    const action = s.obs.action;
    action.state = 'running';
    if (outcome === 'missing id') delete ack.action_id;
    if (outcome === 'unrelated') s.obs.action = { ...action, id: action.id + 1, state: 'done' };
    if (outcome === 'missing result') s.obs.action = null;
    if (outcome === 'wrong kind') s.obs.action = { ...action, kind: 'gripper', state: 'done' };
    if (outcome === 'failed') s.obs.action = { ...action, state: 'failed', message: 'jog failed' };
    if (outcome === 'off target') { action.state = 'done'; s.obs.positions[0] += 0.041; }
    return ack;
  };
  return { ...rig, jogAt: () => jogAt };
}

for (const custom of [false, true]) {
  const route = custom ? 'custom pose adjustment' : 'default inspection';
  test(route + ' waits for the matching joint_move to finish and then 250 ms of stable feedback', async () => {
    const { ctx, commands, state, frames, jogAt } = inspectRig(custom, 'complete');
    await ctx.tidyBegin(false);
    assert.equal(state.status, 'tidy.foundStopped', JSON.stringify(state.vars));
    assert.deepEqual(commands.map(c => c.path.split('/').pop()), custom ? ['gripper', 'move_to_pose', 'jog'] : ['gripper', 'jog']);
    assert.equal(frames[0].type, 'servo');
    assert.ok(frames[0].now >= jogAt() + 400 + 250);
    assert.equal(frames.some(f => f.type === 'preset'), false);
  });

  test(route + ' sends no servo when jog completion or stable position is unproven', async () => {
    for (const [outcome, why] of [
      ['missing id', 'tidy.noAction'], ['missing result', 'tidy.actionTimeout'],
      ['running', 'tidy.actionTimeout'], ['unrelated', 'tidy.actionTimeout'],
      ['wrong kind', 'tidy.noAction'], ['failed', 'jog failed'], ['off target', 'tidy.inspectFailed'],
    ]) {
      const { ctx, commands, state, frames, jogAt } = inspectRig(custom, outcome);
      await ctx.tidyBegin(false);
      assert.equal(commands.at(-1).path, '/api/v1/motion/jog', outcome);
      assert.equal(state.status, 'tidy.error', outcome);
      assert.equal(state.vars.why, why, outcome);
      if (why === 'tidy.actionTimeout') assert.equal(ctx.performance.now() - jogAt(), 120000);
      if (outcome === 'off target') assert.equal(ctx.performance.now() - jogAt(), 15000);
      assert.equal(frames.length, 0, outcome);
      assert.equal(state.running, null, outcome);
    }
  });
}

function autoRig(change) {
  const rig = mockRun((ctx, now) => {
    const s = ctx.S;
    if (rig.state.pickedCount) { ctx.holdCancels.forEach(f => f()); return; }
    s.detSource = 'det_ws';
    s.detLastReceivedAt = now;
    s.detections = [box(0.5, 0.5)];
    s.detections.gen = { instance_id: 'cam-1', frame_seq: now / 50, revision: 8 };
  });
  const { ctx, s } = rig;
  ctx.PS.list = [{ name: 'cups' }];
  ctx.tidyFillPoses('cups', '');
  toggle(ctx, 'auto-grasp', true);
  edit(ctx, 'max-fails', 2);
  const send = ctx.commandRPCOnce;
  ctx.commandRPCOnce = (...args) => {
    const ack = send(...args);
    change(s.obs.action, ack);
    return ack;
  };
  return rig;
}

test('each action rejects a wrong kind, invalid ID, false or absent settlement, cancellation and unknown terminal state', async () => {
  const sequence = ['gripper', 'joint_move', 'grasp', 'move_to_pose'];
  for (const [index, kind] of sequence.entries()) {
    const changes = [
      (a) => { a.kind = 'unrelated'; }, (_, ack) => { ack.action_id = 0; },
      (a) => { a.settled = false; }, (a) => { delete a.settled; },
      (a) => { a.state = 'unknown'; a.code = 'TARGET_LOST'; },
      (a) => { a.state = 'cancelled'; a.code = 'NOT_HOLDING'; },
      (a) => { a.state = 'failed'; a.code = 'OTHER'; },
    ];
    if (kind === 'joint_move' || kind === 'move_to_pose') changes.push((a) => { a.settled = null; });
    if (kind === 'grasp') changes.push(
      (a) => { a.state = 'failed'; a.code = 'TARGET_LOST'; a.holding = true; },
      (a) => { a.state = 'failed'; a.code = 'TARGET_LOST'; delete a.holding; },
      (a) => { a.state = 'failed'; a.code = 'NOT_HOLDING'; a.holding = 'false'; },
      (a) => { a.state = 'failed'; a.code = 'NOT_HOLDING'; a.holding = false; a.settled = false; },
    );
    if (kind !== 'grasp') changes.push((a) => { a.state = 'failed'; a.code = 'TARGET_LOST'; });
    for (const mutate of changes) {
      const { ctx, commands, state } = autoRig((action, ack) => {
        if (action.kind === kind) mutate(action, ack);
      });
      await ctx.tidyBegin(false);
      const label = kind + ' ' + String(mutate);
      assert.equal(commands.length, index + 1, label);
      assert.equal(state.status, 'tidy.error', label);
      assert.equal(state.running, null, label);
      assert.equal(state.pickedCount, 0, label);
    }
  }
});

test('only failed TARGET_LOST or NOT_HOLDING grasps are retried, bounded by max-fails', async () => {
  for (const code of ['TARGET_LOST', 'NOT_HOLDING']) {
    for (const holding of [false, null]) for (const recover of [true, false]) {
      let attempts = 0;
      const { ctx, commands, state } = autoRig((a) => {
        if (a.kind !== 'grasp') return;
        if (++attempts === 1 || !recover) Object.assign(a, { state: 'failed', code, holding });
      });
      await ctx.tidyBegin(false);
      assert.equal(attempts, 2, JSON.stringify(state.vars));
      assert.equal(state.pickedCount, recover ? 1 : 0);
      const cycle = ['gripper', 'jog', 'grasp'];
      assert.deepEqual(commands.map(c => c.path.split('/').pop()), [...cycle, ...cycle, ...(recover ? ['move_to_pose', 'gripper'] : [])]);
      if (!recover) assert.equal(state.vars.why, 'tidy.failLimit');
    }
    const { ctx, sel, s, commands, state } = manual();
    const send = ctx.commandRPCOnce;
    ctx.commandRPCOnce = (...args) => {
      const ack = send(...args);
      Object.assign(s.obs.action, { state: 'failed', code, holding: false });
      return ack;
    };
    await ctx.tidyManualGrasp(sel, true);
    assert.equal(commands.length, 1);
    assert.equal(state.status, 'tidy.error');
  }
});

test('manual placement never opens the jaw before settlement and pose tests require proof too', async () => {
  for (const op of ['place', 'inspect', 'drop']) {
    const { ctx, sel, s, commands, state } = manual();
    const send = ctx.commandRPCOnce;
    ctx.commandRPCOnce = (...args) => {
      const ack = send(...args);
      if (s.obs.action.kind !== 'grasp') s.obs.action.settled = null;
      return ack;
    };
    if (op === 'place') await ctx.tidyManualGrasp(sel, true);
    else await ctx.tidyPoseCommand(op, false);
    assert.deepEqual(commands.map(c => c.path.split('/').pop()), op === 'place' ? ['grasp', 'move_to_pose'] : [op === 'inspect' ? 'jog' : 'move_to_pose']);
    assert.equal(state.vars.why, 'tidy.unsettled');
    assert.equal(state.running, null);
  }
});

test('Tab wraps in the tidy drawer and respects higher operator and lease dialogs', () => {
  const ws = readFileSync(join(__dirname, '../src/api/cockpit/shared/ws.js'), 'utf8');
  const start = ws.indexOf("window.addEventListener('keydown', (e) => {\n  const opOpen");
  assert.notEqual(start, -1);
  let keydown;
  const document = { activeElement: null };
  const panels = {};
  for (const id of ['tidy-drawer', 'op-modal', 'take-modal', 'preempt-modal']) {
    const controls = [0, 1, 2].map(i => ({ offsetParent: i === 1 ? null : {}, focus(opts) { document.activeElement = this; this.preventScroll = opts.preventScroll; } }));
    panels[id] = { hidden: id !== 'tidy-drawer', controls, querySelectorAll: () => controls };
  }
  vm.runInNewContext(ws.slice(start, ws.indexOf("window.addEventListener('keyup'", start)), {
    window: { addEventListener: (_, handler) => { keydown = handler; } },
    document, $: id => panels[id], opIsOpen: () => !panels['op-modal'].hidden,
    takeModalOpen: () => !panels['take-modal'].hidden, preemptModalOpen: () => !panels['preempt-modal'].hidden,
  });
  for (const id of ['tidy-drawer', 'take-modal', 'preempt-modal', 'op-modal']) {
    const modal = panels[id];
    modal.hidden = false;
    const [first, , last] = modal.controls;
    for (const [from, shiftKey, to] of [[null, false, first], [first, true, last], [last, false, first]]) {
      document.activeElement = from;
      let prevented = false;
      keydown({ key: 'Tab', shiftKey, preventDefault: () => { prevented = true; } });
      assert.equal(prevented, true, id);
      assert.equal(document.activeElement, to, id);
      assert.equal(to.preventScroll, id !== 'tidy-drawer', id);
    }
  }
});
