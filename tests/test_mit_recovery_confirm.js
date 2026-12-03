// Run with node; executes the cockpit's real clearFault handling (MIT expiry recovery) through the real
// dispatch path: api -> commandRPC -> commandRPCOnce -> the WS command_reject / command_ack handler -> the
// incident ledger (lgTerminal / lgRoute / lgAdd / lgPresent) -> showTorqueOffInline. Only the socket, the
// toast sink and the DOM element of the inline line are fakes.
// There is NO second-tap override when TORQUE_OFF_WOULD_DROP is returned: the cockpit shows
// the same inline TORQUE_OFF_WOULD_DROP message as stopped torque-off.
const vm = require('node:vm');
const assert = require('node:assert/strict');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();
function source(name) {
  const plain = html.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, name);
  return html.slice(plain, html.indexOf('\n}', plain) + 2);
}
function section(start, end) {
  const first = html.indexOf(start);
  assert.notEqual(first, -1, 'missing ' + start);
  const last = html.indexOf(end, first + start.length);
  assert.notEqual(last, -1, 'missing ' + end);
  return html.slice(first, last);
}
function lineMatching(prefix) {
  const idx = html.indexOf(prefix);
  assert.notEqual(idx, -1, 'missing line starting with ' + prefix);
  return html.slice(idx, html.indexOf('\n', idx));
}
// The socket's command terminal branch of ws.onmessage, as a function of (ws, o).
const wsCommandBranch = section("    if (o.type === 'command_ack' || o.type === 'command_reject') {", "    if (o.type === 'lease_granted'");
assert.equal(html.indexOf('MIT_RECOVERY_CONFIRM_REQUIRED'), -1, 'cockpit must not arm a second-tap override for MIT_RECOVERY_CONFIRM_REQUIRED');
// No setInterval: the ledger's 100 ms freshness tick is not started in the harness.
const context = vm.createContext({ console, setTimeout, clearTimeout });
vm.runInContext(`
const t = (k, vars) => vars ? k + ':' + JSON.stringify(vars) : k;
let calls = [], toasts = [], inlineMsgs = [];
const toast = (msg, kind, code) => { toasts.push({ msg, kind, code }); return { isConnected: true, remove() {}, classList: { add() {} } }; };
const tom = { hidden: true, textContent: '' };
const $ = (id) => (id === 'torque-off-msg' ? tom : null);
let reply = 'would_drop';
// armd's WS rejection(): status, code, error, message, epoch_id, with the ApiError details flattened in.
const fakeWs = {
  readyState: 1,
  send(s) {
    const j = JSON.parse(s);
    calls.push({ path: j.path, body: j.body });
    const o = reply === 'would_drop'
      ? { type: 'command_reject', request_id: j.request_id, status: 409, code: 'TORQUE_OFF_WOULD_DROP', error: 'TORQUE_OFF_WOULD_DROP',
          message: 'Torque stays on', safety_state: null, epoch_id: j.epoch_id,
          reason: 'outside_rest_pose', joint: 'joint_2', position: 0.35, rest: 0.0, tolerance: 0.08 }
      : { type: 'command_ack', request_id: j.request_id, epoch_id: j.epoch_id, is_torqued: false };
    setTimeout(() => wsCommandFrame(fakeWs, o), 0);
  },
};
let S = { ws: fakeWs, leaseGeneration: 3, epoch: 7, controlEpoch: 1, state: 'Fault', obs: { fault: { code: 'BUS_LOSS', message: 'MIT_LOST: x' } } };
${lineMatching('const CLIENT_ID = ')}
${lineMatching('const actuatorPaths = ')}
${lineMatching('const pendingCommands = ')}
${lineMatching('let nextRequestId = ')}
${source('rejectPendingCommands')}
${source('syncEpoch')}
${lineMatching('const isCancelledErr = ')}
${lineMatching('const cancelledError = ')}
${section('const armEnables = ', '// The only sender of raw WS motion frames')}
${source('reportedMotorErrors')}
${source('mitFaultKey')}
${source('setText')}
${section('const LEDGER = {', '\nfunction parseState(')}
function wsCommandFrame(ws, o) {
${wsCommandBranch}}
${source('formatTorqueOffWouldDrop')}
${source('showTorqueOffInline')}
// Record each presentation of the inline line (lgPresent and clearFault call it by name).
const realShowTorqueOffInline = showTorqueOffInline;
showTorqueOffInline = (msg) => { inlineMsgs.push(msg); realShowTorqueOffInline(msg); };
${source('clearFault')}
const liveInline = () => LEDGER.entries.filter((e) => !e.retired && e.owner === 'fault' && e.kind === 'inline');
`, context);
(async () => {
  const run = (code) => vm.runInContext(code, context);
  // 1. Raised MIT_LOST -> server refuses with TORQUE_OFF_WOULD_DROP -> shown inline, no second-tap override.
  await run('clearFault()');
  assert.equal(run('calls[0].path'), '/api/v1/safety/clear_fault');
  assert.deepEqual(JSON.parse(run('JSON.stringify(calls[0].body)')), { mit_recovery: 'torque_off_all' });
  assert.equal(run('toasts.length'), 0, 'TORQUE_OFF_WOULD_DROP must show inline rather than toast');
  assert.equal(run('inlineMsgs.length'), 1, 'the refusal is presented once, on the inline line');
  assert.match(run('inlineMsgs[0]'), /en\.torque_off\.would_drop.*joint_2/);
  assert.match(run('inlineMsgs[0]'), /"dev":"0\.350","limit":"0\.080"/, 'inline refusal names deviation and limit');
  assert.equal(run('tom.hidden'), false, 'the inline line is visible');
  assert.equal(run('tom.textContent'), run('inlineMsgs[0]'));
  assert.equal(run('liveInline().length'), 1, 'one live fault/inline incident owns the refusal');
  assert.equal(run('liveInline()[0].code'), 'TORQUE_OFF_WOULD_DROP');

  // 2. Repeated tap still hits server without any client-side override flag and keeps showing inline refusal.
  await run('clearFault()');
  assert.equal(run('calls.length'), 2);
  assert.deepEqual(JSON.parse(run('JSON.stringify(calls[1].body)')), { mit_recovery: 'torque_off_all' });
  assert.equal(run('inlineMsgs.length'), 2);
  assert.equal(run('toasts.length'), 0);
  assert.equal(run('liveInline().length'), 1, 'the newer refusal replaces the older one');
  assert.equal(run('tom.hidden'), false);

  // 3. Once at rest (or all arm motors already disabled/expired), clear succeeds and clears inline text.
  run("reply = 'ok'");
  await run('clearFault()');
  assert.equal(run('inlineMsgs[inlineMsgs.length - 1]'), '');
  assert.equal(run('tom.hidden'), true);
  assert.equal(run('toasts[0].msg'), 'mit.recovery.done');
  assert.equal(run('liveInline().length'), 0, 'a successful clear retires the clear-flow refusal');

  // 4. Non-MIT fault sends no mit_recovery (clearFault passes body undefined; commandRPCOnce sends it as {}).
  run("calls = []; toasts = []; S.obs = { fault: { code: 'ESTOP', message: 'E-stop' } };");
  await run('clearFault()');
  assert.deepEqual(JSON.parse(run('JSON.stringify(calls[0].body)')), {});
  assert.equal(run('toasts[0].msg'), 'toast.reset_ok');
  console.log('PASS: cockpit clearFault has no MIT override and renders TORQUE_OFF_WOULD_DROP inline');
})().catch((e) => { console.error(e); process.exit(1); });
