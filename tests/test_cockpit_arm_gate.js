// Run with node: every motion / action sender in the cockpit goes through the arm UI gate (shared/arm_ui.js).
// Source checks over src/api/cockpit/**/*.js:
//   1. no fetch() to /api/v1/motion/* or /api/v1/action/* (fetch bypasses api() / commandRPC and the gate);
//   2. every WebSocket send() is a non-motion frame on the allowlist, armSendFrame itself, or a 'command' send
//      whose enclosing function calls armGate() first;
//   3. api() and commandRPCOnce() call armGate() before anything is sent;
//   4. every /api/v1/motion|action route named in the cockpit is known to the gate (ARM_CMD_ROUTES or ARM_UNGATED);
//      the gate refuses unknown ones, so a new route without a rule would never reach armd;
//   5. motion and calibration panels take no decision from profile-id prefixes.
// Then the gate itself in a VM: the descriptor families of the shipped profile shapes and a refused command.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const DIR = path.resolve(__dirname, '../src/api/cockpit');
const files = [];
(function walk(d) {
  for (const e of fs.readdirSync(d, { withFileTypes: true })) {
    const p = path.join(d, e.name);
    if (e.isDirectory()) { if (e.name !== 'i18n' && e.name !== 'assembler') walk(p); } else if (e.name.endsWith('.js')) files.push(p);
  }
})(DIR);
const rel = (p) => path.relative(DIR, p);
const src = Object.fromEntries(files.map((f) => [rel(f), fs.readFileSync(f, 'utf8')]));
let n = 0;
const ok = (cond, msg) => { assert.ok(cond, msg); n++; };

// Enclosing top-level function of offset i (the nearest preceding `function name(` at line start).
function enclosing(text, i) {
  const re = /^(?:async )?function (\w+)\(/gm;
  let m, last = null;
  while ((m = re.exec(text)) && m.index < i) last = { name: m[1], at: m.index };
  return last;
}

// 1. fetch to motion / action routes
for (const [f, s] of Object.entries(src)) {
  for (const m of s.matchAll(/fetch\(([^)]*)\)/g)) ok(!/\/api\/v1\/(motion|action)\//.test(m[1]), `${f}: fetch(${m[1]}) bypasses the gate`);
}

// 2. WebSocket sends
const FRAME_OK = /type: '(auth|acquire_lease|release_lease|heartbeat|estop)'/;
for (const [f, s] of Object.entries(src)) {
  for (const m of s.matchAll(/\b(?:ws|S\.ws)\.send\(/g)) {
    const line = s.slice(s.lastIndexOf('\n', m.index) + 1, s.indexOf('\n', m.index));
    const fn = enclosing(s, m.index);
    if (FRAME_OK.test(line)) { ok(true, ''); continue; }
    if (f === 'shared/arm_ui.js' && fn && fn.name === 'armSendFrame') { ok(true, ''); continue; }
    const body = fn ? s.slice(fn.at, m.index) : '';
    ok(fn && /armGate\(/.test(body) && /type: 'command'|payload/.test(line), `${f}: ${line.trim()} (in ${fn && fn.name}) sends without armGate`);
  }
}

// 3. the two command chokepoints call the gate first
const core = src['shared/core.js'];
for (const name of ['commandRPCOnce', 'api']) {
  const at = core.search(new RegExp(`^(?:async )?function ${name}\\(`, 'm'));
  ok(at >= 0, `core.js: ${name} missing`);
  const head = core.slice(at, at + 1200);
  // api() hands actuator routes to commandRPC (gated there) and checks the gate itself before its fetch
  const g = head.indexOf('armGate('), sendAt = Math.min(...['ws.send(', 'fetch('].map((x) => (head.indexOf(x) < 0 ? Infinity : head.indexOf(x))));
  ok(g >= 0 && g < sendAt, `core.js: ${name} checks armGate before sending`);
}

// 4. every motion / action route is known to the gate
const gate = src['shared/arm_ui.js'];
const routes = new Set([...gate.slice(gate.indexOf('const ARM_CMD_ROUTES'), gate.indexOf('const ARM_UNGATED')).matchAll(/'(\/api\/v1\/[\w/]+)'/g)].map((m) => m[1]));
const ungated = new Set([...gate.slice(gate.indexOf('const ARM_UNGATED'), gate.indexOf('\n', gate.indexOf('const ARM_UNGATED'))).matchAll(/'(\/api\/v1\/[\w/]+)'/g)].map((m) => m[1]));
ok(routes.size >= 15 && ungated.has('/api/v1/motion/stop'), `gate route table parsed (${routes.size} routes)`);
for (const [f, s] of Object.entries(src)) {
  for (const m of s.matchAll(/'(\/api\/v1\/(?:motion|action)\/[\w]+)'/g)) ok(routes.has(m[1]) || ungated.has(m[1]), `${f}: route ${m[1]} has no gate rule`);
}

// 5. no profile-name decisions in motion / calibration code or the gate
for (const [f, s] of Object.entries(src)) {
  if (!/^(shared\/arm_ui|shared\/core|shared\/render|panels\/motion\/|panels\/calibration\/|panels\/vision\/grasp)/.test(f)) continue;
  ok(!/so_arm|profileId\.startsWith\(/.test(s.replace(/\/\/.*$/gm, '')), `${f}: decides from the profile id`);
}

// The gate in a VM, with descriptors shaped like the shipped profiles.
const ctx = { console: { warn() {} }, document: { querySelector: () => null, querySelectorAll: () => [] }, S: { ws: null }, CFG: {}, toasts: [] };
ctx.t = (k, v) => k + (v ? JSON.stringify(v) : '');
ctx.toast = (m) => ctx.toasts.push(m);
ctx.$ = () => null;
vm.createContext(ctx);
vm.runInContext(gate + '\nthis.armUi = armUi; this.armUiFromSchema = armUiFromSchema; this.armGate = armGate; this.setArm = (d) => { ARM = d; };', ctx);
const lim = (n) => Array.from({ length: n }, () => ({ min_position: -3, max_position: 3 }));
const schema = (dof, jaw, ui, id = 'x') => ({ profile_id: id, dof, joint_names: Array.from({ length: dof }, (_, i) => 'j' + i), limits: lim(dof),
  gripper_joint: jaw, gripper_policy: jaw == null ? null : { closed_rad: 0, open_rad: 1 }, capabilities: { gripper: jaw != null }, ui });
const fam = (sc) => ctx.armUiFromSchema(sc).family;
assert.equal(fam(schema(7, 6, { cartesian: 'client_ik_b601', calibration: ['inspect', 'wizard'] })), 'b601');
assert.equal(fam(schema(6, 5, { cartesian: 'move_relative' }, 'so_arm101')), 'so');
assert.equal(fam(schema(7, 6, { cartesian: 'move_relative' }, 'so_arm_seven')), 'so', 'a 7-joint so_arm with move_relative is the move_relative family');
assert.equal(fam(schema(7, 6, {}, 'rebot_b601dm')), null, 'no declaration: joint only, whatever the id');
assert.equal(fam(schema(6, 5, {}, 'so_arm101')), null, 'an so_arm id alone grants nothing');
assert.equal(fam(schema(6, null, { cartesian: 'client_ik_b601' })), null, 'B601 IK needs the B601 shape');
n += 6;
ctx.setArm(ctx.armUiFromSchema(schema(7, 6, {}, 'custom')));
assert.equal(ctx.armGate('/api/v1/motion/servo', { targets: [0, 0, 0, 0, 0, 0, 0.5] }, null), null);
for (const [p, b, c] of [['/api/v1/motion/servo', { targets: [0, 0, 0, 0, 0, 0, 0.5] }, { via: 'b601' }], ['/api/v1/action/move_relative', {}], ['/api/v1/action/move_to', {}, { via: 'wizard' }],
  ['/api/v1/action/teleport', {}], ['/api/v1/motion/jog', { target_positions: [9, 0, 0, 0, 0, 0, 0] }], ['/api/v1/motion/jog', { target_positions: [0, 0, 0, 0, 0, 0, 2] }]]) {
  const e = ctx.armGate(p, b, c);
  ok(e && e.code === 'ARM_UI_REFUSED' && e.cancelled === true, `custom 7-joint: ${p} ${JSON.stringify(c || {})} refused`);
}
ok(ctx.armGate('/api/v1/motion/stop', {}, null) === null && ctx.armGate('/api/v1/poses/save', {}, null) === null, 'stop and non-motion routes pass');
ok(ctx.armGate('/api/v1/calibration/mit_timeout', {}, null) === null, 'non-motion Verify and restore reaches backend verification');

async function checkGripperTools() {
  const tools = src['panels/calibration/tools.js'];
  const gate = tools.slice(tools.indexOf('function gtGate('), tools.indexOf('const gtGateText'));
  const handlers = tools.slice(tools.indexOf('async function gbRun('), tools.indexOf('\n}', tools.indexOf('async function gtRun(')) + 2);
  let renders = 0;
  const sent = [];
  const state = { obs: { is_torqued: true, gripper: { baseline: {} } }, state: 'Armed' };
  const gripper = { zero_check: true, calibration: true };
  const panel = {
    S: state, armUi: ctx.armUi, GT: { armedUntil: Infinity }, GB: { armedUntil: Infinity },
    toolsCaps: () => ({ gripper }), obsFresh: () => true,
    isStopped: () => state.state === 'Fault', leaseOther: () => null,
    gtRender: () => { renders++; }, t: (key) => key, isCancelledErr: () => true,
    commandRPC: async (path) => { sent.push(path); throw new Error('test stops at dispatch'); },
  };
  vm.runInNewContext(gate + handlers + '\nthis.runZero = gtRun; this.runBaseline = gbRun; this.gate = gtGate;', panel);
  const runBoth = async () => { await panel.runZero(false); await panel.runBaseline(); };
  ctx.setArm(ctx.armUiFromSchema(schema(7, null, {})));
  ok(panel.gate('zero') === 'jaw' && panel.gate('baseline') === 'jaw', 'gripper tools disable both controls when the descriptor has no jaw');
  await runBoth();
  ok(sent.length === 0 && renders === 2, 'both handlers block a stale click when the descriptor has no jaw');
  ctx.setArm(ctx.armUiFromSchema(schema(7, 6, {})));
  state.obs.action = { state: 'running' };
  await runBoth();
  ok(sent.length === 0 && renders === 4, 'both handlers block a stale click when an action starts');
  state.obs.action = null;
  gripper.zero_check = false;
  ok(panel.gate('zero') === 'unsupported' && panel.gate('baseline') === null, 'withdrawn zero-check support leaves baseline available');
  await panel.runZero(false);
  await panel.runZero(true);
  ok(sent.length === 0, 'withdrawn zero-check support blocks both check and store clicks');
  await panel.runBaseline();
  gripper.zero_check = true;
  delete state.obs.gripper.baseline;
  ok(panel.gate('baseline') === 'unsupported' && panel.gate('zero') === null, 'missing baseline leaves zero-check available');
  await panel.runBaseline();
  await panel.runZero(false);
  assert.deepEqual(sent, ['/api/v1/action/gripper_calibrate', '/api/v1/action/gripper_zero_check']);
  n++;
}

checkGripperTools().then(() => console.log(`PASS cockpit arm gate: ${n} checks over ${files.length} files`)).catch((err) => {
  console.error(err);
  process.exitCode = 1;
});
