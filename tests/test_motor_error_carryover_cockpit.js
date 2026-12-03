// Run with node; verifies the cockpit's carried-over motor error hints, operator-only gating,
// and clearFault toast handling against the real assembled cockpit source. The arm UI descriptor comes from the
// real armUiFromSchema; clearFault runs through the real api -> commandRPC -> WS command_ack handler -> ledger path
// (only the socket and the toast sink are fakes).
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();

function source(name) {
  const plain = html.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, 'missing function ' + name);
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

function i18nSource() {
  const start = html.indexOf('const I18N = {};');
  assert.notEqual(start, -1, 'missing I18N');
  const end = html.indexOf('\nlet LANG', start);
  assert.notEqual(end, -1, 'missing LANG after the dictionaries');
  return html.slice(start, end + 1);
}

// The socket's command terminal branch of ws.onmessage, as a function of (ws, o).
const wsCommandBranch = section("    if (o.type === 'command_ack' || o.type === 'command_reject') {", "    if (o.type === 'lease_granted'");

// No setInterval: the ledger's 100 ms freshness tick is not started in the harness.
const context = vm.createContext({ console, setTimeout, clearTimeout });
vm.runInContext(`
${i18nSource()}
let LANG = 'en', I18N_VARIANT = '', I18N_VIEW = false;
${source('t')}
let S = {
  state: 'Idle',
  fault: null,
  faultCode: null,
  obs: {
    safety_state: 'Idle',
    fault: null,
    is_torqued: false,
    enable_state: 'Unknown',
    motor_errors: [{ code: 0xD, name: 'CAN Communication Loss' }, null, null, null, null, null, null],
  },
  auth: { enforced: true, role: 'program' },
  epoch: 1,
  controlEpoch: 1,
  leaseGeneration: 2,
};
const isLive = () => true;
const obsFresh = () => true;
const leaseOther = () => null;
const isStopped = () => S.state === 'EStop' || S.state === 'Fault';
const isOperational = () => S.state === 'Armed' || S.state === 'Moving';
const colHold = () => false;
const faultText = () => null;
const leaseHolderDetail = () => '';
const showTorqueOffInline = () => {};
let toasts = [], calls = [];
const toast = (msg, kind, code) => { toasts.push({ msg, kind, code }); return { isConnected: true, remove() {}, classList: { add() {} } }; };
const fakeWs = {
  readyState: 1,
  send(s) {
    const j = JSON.parse(s);
    calls.push({ path: j.path, body: j.body });
    setTimeout(() => wsCommandFrame(fakeWs, { type: 'command_ack', request_id: j.request_id, epoch_id: j.epoch_id, is_torqued: false }), 0);
  },
};
S.ws = fakeWs;
${lineMatching('const CLIENT_ID = ')}
${lineMatching('const actuatorPaths = ')}
${lineMatching('const pendingCommands = ')}
${lineMatching('let nextRequestId = ')}
${source('rejectPendingCommands')}
${source('syncEpoch')}
${lineMatching('const isCancelledErr = ')}
${lineMatching('const cancelledError = ')}
${section('const NO_JAW = ', 'const armUiKey = ')}
${section('const armEnables = ', '// The only sender of raw WS motion frames')}
${section('const LEDGER = {', '\nfunction parseState(')}
function wsCommandFrame(ws, o) {
${wsCommandBranch}}
// A B601-DM-shaped schema (7 joints, jaw at J7) through the real descriptor builder.
ARM = armUiFromSchema({ dof: 7, joint_names: ['j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'gripper'],
  limits: Array.from({ length: 7 }, () => ({ min_position: -3, max_position: 3 })), gripper_joint: 6,
  gripper_policy: { closed_rad: 0, open_rad: 1 }, capabilities: { gripper: true }, ui: { cartesian: 'client_ik_b601' } });
${source('reportedMotorErrors')}
${source('hasCarriedOverMotorErrors')}
${source('motorErrorSummary')}
${source('mitFaultKey')}
${source('lockReason')}
${source('clearNeedsOperator')}
${source('opReasonKey')}
${source('formatTorqueOffWouldDrop')}
${source('clearFault')}
`, context);

(async () => {
  const run = (code) => vm.runInContext(code, context);

  // 1. Carried-over 0xD while Idle/disarmed is detected, summarized, and keyed for commandRPC.
  assert.equal(run('hasCarriedOverMotorErrors()'), true);
  assert.equal(run('motorErrorSummary()'), 'J1 0xD (CAN Communication Loss)');
  assert.equal(run('mitFaultKey()'), 'motor:1:13');
  assert.equal(run('clearNeedsOperator()'), true, 'carried-over motor error must be operator-only');
  assert.equal(run("opReasonKey('/api/v1/safety/clear_fault')"), 'op.why.motor_err');

  // 2. English fault panel + lock hint contain cause, operator-only action, and fix / power-cycle text.
  const enFm = run("t('fm.motor_err', { d: motorErrorSummary() })");
  const enFmOp = run("t('fm.motor_err_op', { d: motorErrorSummary() })");
  const enLock = run('lockReason()');
  assert.match(enFm, /J1 0xD \(CAN Communication Loss\)/);
  assert.match(enFm, /operator-only/i);
  assert.match(enFm, /power-cycle the motor/i);
  assert.match(enFmOp, /Operator access required/i);
  assert.match(enFmOp, /power-cycle the motor/i);
  assert.match(enLock, /J1 0xD \(CAN Communication Loss\)/);
  assert.match(enLock, /operator-only/i);
  assert.match(enLock, /power-cycle the motor/i);

  // 3. Chinese fault panel + lock hint contain cause, operator-only action, and fix / power-cycle text.
  run("LANG = 'zh'");
  const zhFm = run("t('fm.motor_err', { d: motorErrorSummary() })");
  const zhFmOp = run("t('fm.motor_err_op', { d: motorErrorSummary() })");
  const zhLock = run('lockReason()');
  assert.match(zhFm, /J1 0xD \(CAN Communication Loss\)/);
  assert.match(zhFm, /操作员/);
  assert.match(zhFm, /断电重启/);
  assert.match(zhFmOp, /操作员权限/);
  assert.match(zhFmOp, /断电重启/);
  assert.match(zhLock, /操作员/);
  assert.match(zhLock, /断电重启/);

  // 4. clearFault calls /api/v1/safety/clear_fault without mit_recovery (body undefined, sent as {}) and toasts
  //    motor_err_cleared.
  assert.equal(run('ARM.valid'), true, 'the descriptor from the schema is valid');
  run("LANG = 'en'");
  await run('clearFault({ directLease: true })');
  assert.equal(run('calls[0].path'), '/api/v1/safety/clear_fault');
  assert.deepEqual(JSON.parse(run('JSON.stringify(calls[0].body)')), {});
  assert.equal(run('toasts.length'), 1);
  assert.match(run('toasts[0].msg'), /stays disabled|stay disabled/i);

  // 5. Once motor_errors are all null, carried-over flag and operator requirement clear.
  run('S.obs.motor_errors = [null, null, null, null, null, null, null]');
  assert.equal(run('hasCarriedOverMotorErrors()'), false);
  assert.equal(run('clearNeedsOperator()'), false);

  console.log('PASS: cockpit carried-over motor error hints, operator-only gate, and clearFault verified');
})().catch((e) => {
  console.error(e);
  process.exit(1);
});
