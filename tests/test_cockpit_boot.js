// Run with node; verifies the cockpit's armd restart detection (W2-BOOT): noteBootId on the first valid
// observation of each socket (first id = baseline, equal = reconnect, missing / malformed = unknown,
// different = restart, also for a read-only viewer) and the release notice text in en and zh, with and
// without another lease holder.
'use strict';
const vm = require('node:vm');
const assert = require('node:assert/strict');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();

function fnSource(name) {
  const plain = html.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, 'missing function ' + name);
  return html.slice(plain, html.indexOf('\n}', plain) + 2);
}

function lineMatching(prefix) {
  const idx = html.indexOf(prefix);
  assert.notEqual(idx, -1, 'missing line starting with ' + prefix);
  return html.slice(idx, html.indexOf('\n', idx));
}

function section(start, end) {
  const first = html.indexOf(start);
  assert.notEqual(first, -1, 'missing ' + start);
  const last = html.indexOf(end, first + start.length);
  assert.notEqual(last, -1, 'missing ' + end);
  return html.slice(first, last);
}

function i18nSource() {
  const start = html.indexOf('const I18N = {};');
  assert.notEqual(start, -1, 'missing I18N');
  const end = html.indexOf('\nlet LANG', start);
  assert.notEqual(end, -1, 'missing LANG after the dictionaries');
  return html.slice(start, end + 1);
}

// No setInterval: the ledger's 100 ms freshness tick is not started in the harness.
const context = vm.createContext({ console, clearTimeout });
vm.runInContext(`
${i18nSource()}
let LANG = 'en', I18N_VARIANT = '', I18N_VIEW = false;
${fnSource('t')}
let S = { bootId: null, leaseReleased: null, obs: { is_torqued: false, action: null } };
const connArmText = (o) => (o && o.is_torqued === false ? t('conn.arm.off') : '');
const leaseHolderDetail = (h) => h;
// Toast container: children carry _toastMsg like the cockpit's toast().
const toastBox = { children: [] };
const $ = (id) => (id === 'toasts' ? toastBox : null);
const addToast = (msg) => { const el = { _toastMsg: String(msg), _toastTimer: 0, remove() { toastBox.children = toastBox.children.filter((x) => x !== el); } }; toastBox.children.push(el); return el; };
const toastMsgs = () => toastBox.children.map((x) => x._toastMsg);
${fnSource('dismissToast')}
// The real incident ledger (noteBootId binds the first boot id to this socket and fences older ones).
${section('const LEDGER = {', 'function rpcError(')}
${lineMatching('const BOOT_ID_RE = ')}
${fnSource('noteBootId')}
${fnSource('leaseReleasedText')}
`, context);
const run = (code) => vm.runInContext(code, context);

const A = '0123456789abcdef', B = 'fedcba9876543210';

// 1. First contact is the baseline: no notice. Incidents recorded on an earlier socket have no continuity with
//    this armd run and are retired; this socket's incidents stay (cd8b9bb3 M6).
run("S.ws = { readyState: 1 }; lgAdd({ owner: 'fault', kind: 'inline', req: lgDispatch('clear'), d: {}, err: null, evidence: { text: 'old socket' } })");
run("S.ws = { readyState: 1 }; lgAdd({ owner: 'motor_settings', kind: 'restore', req: lgDispatch('restore'), d: {}, err: null, evidence: { receiptReady: false } })");
assert.equal(run(`noteBootId('${A}')`), 'first');
assert.equal(run('S.bootId'), A);
assert.equal(run('S.leaseReleased'), null);
assert.equal(run('LEDGER.sockFence'), run('S.ws.lgId'), 'the first boot id binds to the socket that saw it');
assert.deepEqual(run("JSON.stringify(LEDGER.entries.map((e) => [e.ws_id === LEDGER.sockFence, e.retired]))"), JSON.stringify([[false, 'boot_unbound'], [true, null]]),
  'first boot id retires only incidents of earlier sockets');

// 2. Equal id on a later socket: a reconnect to the same armd run, no notice; the disconnect toast stays.
run("addToast(t('toast.lease_expired'))");
assert.equal(run(`noteBootId('${A}')`), 'same');
assert.equal(run('S.leaseReleased'), null);
assert.deepEqual(run('JSON.stringify(toastMsgs())'), JSON.stringify([run("t('toast.lease_expired')")]), 'disconnect toast kept on a reconnect');

// 3. Missing or malformed id (older armd, garbage): unknown, baseline kept, no notice.
for (const bad of ['undefined', 'null', '42', "''", "'0123456789ABCDEF'", "'0123456789abcde'", "'0123456789abcdef0'", "'g123456789abcdef'"]) {
  assert.equal(run(`noteBootId(${bad})`), 'unknown', bad);
  assert.equal(run('S.bootId'), A, bad);
  assert.equal(run('S.leaseReleased'), null, bad);
}

// 3b. ... and on an unknown id.
assert.equal(run('toastMsgs().length'), 1, 'disconnect toast kept on an unknown id');

// 4. A different id: armd restarted. The notice is set even when this page held no lease (read-only viewer).
//    The disconnect toast (its watchdog prediction was about the old armd) is removed; other toasts stay.
run("addToast('other toast')");
assert.equal(run(`noteBootId('${B}')`), 'restart');
assert.deepEqual(run('JSON.stringify(toastMsgs())'), JSON.stringify(['other toast']), 'disconnect toast removed after a restart');
assert.equal(run('S.bootId'), B);
assert.deepEqual(run('JSON.stringify(S.leaseReleased)'), JSON.stringify({ reason: 'restart' }));
// ... and the new id is the baseline for the next socket.
run('S.leaseReleased = null');
assert.equal(run(`noteBootId('${B}')`), 'same');
assert.equal(run('S.leaseReleased'), null);

// 4b. In English too: the toast text is the current language's, as toast() created it.
run("LANG = 'en'; S.bootId = '" + A + "'; toastBox.children = []; addToast(t('toast.lease_expired'))");
assert.equal(run(`noteBootId('${B}')`), 'restart');
assert.equal(run('toastMsgs().length'), 0, 'en disconnect toast removed after a restart');
run("LANG = 'zh'");

// 5. Notice text: cause, arm state from telemetry, what to do (en and zh), no holder / other holder.
run("S.leaseReleased = { reason: 'restart' }");
const en = run('LANG = "en"; leaseReleasedText(null)');
assert.equal(en, 'armd restarted. Any previous control was released. Arm torque is off. Check the arm, then click "Take control".');
const enOther = run('leaseReleasedText("rebot-mcp")');
assert.equal(enOther, 'armd restarted. Any previous control was released; control is now held by rebot-mcp. Arm torque is off. Wait for release to use "Take control", or use the force takeover button below.');
const zh = run('LANG = "zh"; leaseReleasedText(null)');
assert.equal(zh, 'armd 已重启，之前的控制权已释放。机械臂力矩已关闭。确认现场后点击「重新获取控制权」。');
const zhOther = run('leaseReleasedText("rebot-mcp")');
assert.equal(zhOther, 'armd 已重启，之前的控制权已释放，当前由 rebot-mcp 控制。机械臂力矩已关闭。可等对方释放后再点击「重新获取控制权」，或点击下方「接管控制权」。');

// 6. The other release reasons keep their texts.
run("S.leaseReleased = { reason: 'reconnect' }");
assert.equal(run('leaseReleasedText(null)'), run("t('lease.released.reconnect', { arm: t('conn.arm.off') })"));
assert.equal(run('leaseReleasedText("x")'), run("t('lease.released.other', { who: 'x', arm: t('conn.arm.off') })"));
run("S.leaseReleased = { reason: 'expired' }");
assert.equal(run('leaseReleasedText(null)'), run("t('lease.released.expired', { arm: t('conn.arm.off') })"));

// 7. Both dictionaries carry both restart keys.
for (const lang of ['en', 'zh']) {
  for (const k of ['lease.released.restart', 'lease.released.restart_other']) {
    assert.equal(typeof run(`I18N.${lang}['${k}']`), 'string', `${lang} ${k}`);
  }
}

// 8. The check runs on the socket's valid observations before they are applied, until one carries a boot id:
//    "a frame without boot_id no longer ends restart detection" (cd8b9bb3 M6), so an 'unknown' result leaves
//    ws.bootChecked false and the next frame is checked again.
const accept = fnSource('acceptObservation');
assert.match(accept, /if \(!ws\.bootChecked\) ws\.bootChecked = noteBootId\(o\.boot_id\) !== 'unknown';[^\n]*\n\s+S\.wsObsSeen = true;/);

console.log('test_cockpit_boot: all checks passed');
