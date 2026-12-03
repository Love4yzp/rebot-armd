// Cockpit motor settings recovery (MOTOR_TIMEOUT_UNSET, p0-spec-r3 milestone 3b), Playwright against a mock armd.
//
// The page comes from the node assembler (cockpit sources of this checkout) and talks to `armd --follower mock`
// through a routed WebSocket proxy that can patch observations (positions, is_torqued, motor_settings) and answer
// selected commands with live-contract replies (Enable refusals, the mit_timeout commissioning terminal).
// Checks:
// - Enable refusal -> L1 banner (en/zh, 1024 and 390 px), L3 "Enable did not run", old raw toast gone;
// - PIN enforced: "Unlock and restore" -> unlock -> confirmation -> per-axis results -> ready -> held Enable arms;
// - partial terminal: per-axis verified / unconfirmed / not attempted and Retry text;
// - disabled reasons shown without hover: off rest, torque on, no PIN ("PIN not required"), no control, stale;
// - at-arm drawer: manual variant with live placement hints, power-cycle variant restored after a same-tab reload,
//   a new tab after the power cycle shows no banner and no drawer;
// - J7 typed failure copy (ctrl_mode_readback_mismatch) and the generic copy without it;
// - motor no-reply refusal shows the affected joints and the Enable retry action in English and Chinese;
// - observation.motor_settings in armd's serialized shape (src/supervisor/motor_settings.rs: no idle scan, states
//   unknown / mismatch / ready_to_enable, mismatch survives an epoch change) and absent (older armd: copy-details).
// - rotating idle feedback: stable Verify and restore, fresh corroboration pending, stop and stale telemetry block.
// Screenshots go to SHOT_DIR (default: a temp dir). Run: cargo build --bin armd && node tests/test_cockpit_motor_settings_playwright.js
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }
const { assemble } = require('../src/api/cockpit/assembler/assemble.cjs');

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const B601_CONFIG = path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json');
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-cockpit-msr-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PAGE = assemble(path.join(ROOT, 'src', 'api'));
const EN = { l1: 'Motor settings prevent enabling', ready: 'Motor settings restored. Ready to enable.', notRun: 'Enable did not run.' };
const ZH = { l1: '电机设置异常，机械臂无法使能' };
const COPY = {
  en: { next: 'Tap “Verify and restore”.', nextLock: 'Tap “🔒 Unlock and restore”.', verify: 'Restore will verify torque is off and the arm is at rest.', confirm: 'If both checks pass, Restore writes the motor settings configured for this arm.', rest: 'Rest check pending', torque: 'Torque-off check pending', lease: 'In control', offRest: 'Unavailable: J2 is pushing against something (support torque above the rest limit). Tap “Start recovery”.', offTorque: 'Torque is off.', start: 'Start recovery', partial: 'J3, J4, J5, J6 unconfirmed.', ready: 'Motor settings restored. Ready to enable.' },
  zh: { next: '点「验证并恢复」。', nextLock: '点「🔒 解锁并恢复」。', verify: '恢复前将验证力矩已关闭，且机械臂处于静止收纳状态。', confirm: '两项检查通过后，将写入此机械臂配置中的电机设置。', rest: '待验证收纳状态', torque: '待验证力矩已关闭', lease: '已获取控制权', offRest: '不可用：J2 正顶住某处（支撑力矩超过收纳位上限）。点「开始处理」。', offTorque: '机械臂未上力。', start: '开始处理', partial: 'J3, J4, J5, J6 未确认。', ready: '电机设置已恢复，可以使能' },
};

const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let passed = 0;
const pass = (name) => { passed++; console.log(`PASS ${name}`); };

async function freePort() {
  for (let i = 0; i < 16; i++) {
    const port = await new Promise((resolve, reject) => {
      const srv = net.createServer();
      srv.once('error', reject);
      srv.listen(0, '127.0.0.1', () => { const p = srv.address().port; srv.close(() => resolve(p)); });
    });
    if (!FORBIDDEN_PORTS.has(port)) return port;
  }
  throw new Error('no free port');
}

async function startArmd(port, extra = []) {
  assert(fs.existsSync(ARMD_BIN), `armd binary not found at ${ARMD_BIN} (cargo build --bin armd)`);
  const state = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-msr-state-'));
  const args = ['--follower', 'mock', '--config', B601_CONFIG, '--port', String(port), '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off', ...extra];
  const logs = [];
  const child = spawn(ARMD_BIN, args, { cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'], env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(state, 'poses.json'), ARMD_SEQUENCES: path.join(state, 'sequences.json') } });
  child.stdout.on('data', (c) => logs.push(String(c)));
  child.stderr.on('data', (c) => logs.push(String(c)));
  const stop = () => new Promise((resolve) => {
    const done = () => { fs.rmSync(state, { recursive: true, force: true }); resolve(); };
    if (child.exitCode !== null || child.signalCode !== null) { done(); return; }
    const kt = setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000);
    child.once('exit', () => { clearTimeout(kt); done(); });
    child.kill('SIGTERM');
  });
  const end = Date.now() + 15000;
  for (;;) {
    if (child.exitCode !== null) { await stop(); throw new Error(`armd exited early:\n${logs.join('')}`); }
    try { const o = await (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).json(); if (Array.isArray(o.positions) && o.positions.length) break; } catch (_) {}
    if (Date.now() > end) { await stop(); throw new Error('armd not ready'); }
    await sleep(100);
  }
  return { stop };
}

// link.patch(o): edit each observation; link.hook(cmd): a reply object answers the command instead of armd
// (`delayMs` in it delays the reply). link.epochOffset models fault latches/clears that advance the safety epoch the way
// armd does: inbound epoch_id fields are shifted up, outbound ones down, so the mock armd keeps accepting commands.
async function openCockpit(browser, port, { width = 1024, lang = 'en', ctx = null } = {}) {
  const context = ctx || await browser.newContext({ viewport: { width, height: width < 600 ? 844 : 800 }, locale: lang === 'zh' ? 'zh-CN' : 'en-US', hasTouch: width < 600 });
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', (e) => errors.push(e.message || String(e)));
  if (process.env.MSR_DEBUG) page.on('console', (m) => console.log('console', m.type(), m.text()));
  await page.route('**/*', (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (u.pathname === '/' || u.pathname === '/index.html') return route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: PAGE });
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: JSON.stringify({ enabled: false, mode: 'off', available: {} }) });
    return route.continue();
  });
  const link = { patch: null, hook: null, silent: false, epoch: null, sent: [], epochOffset: 0 };
  await page.routeWebSocket(/.*/, (ws) => {
    const u = new URL(ws.url());
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port || u.pathname !== '/api/v1/ws') { ws.close(); return; }
    const server = ws.connectToServer();
    ws.onMessage((raw) => {
      let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
      if (j && j.type === 'command') link.sent.push(j);
      const r = j && j.type === 'command' && link.hook ? link.hook(j) : null;
      if (r) {
        const { delayMs = 0, ...reply } = r;
        const send = () => ws.send(JSON.stringify({ request_id: j.request_id, epoch_id: link.epoch, ...reply }));
        if (delayMs) setTimeout(send, delayMs); else send();
        return;
      }
      if (link.epochOffset && j && Number.isSafeInteger(j.epoch_id)) { server.send(JSON.stringify({ ...j, epoch_id: j.epoch_id - link.epochOffset })); return; }
      server.send(raw);
    });
    server.onMessage((raw) => {
      if (link.silent) return;
      let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
      const shifted = !!(link.epochOffset && j && Number.isSafeInteger(j.epoch_id));
      if (shifted) j.epoch_id += link.epochOffset;
      if (j && !j.type && Array.isArray(j.positions)) { link.epoch = j.epoch_id; link.ts = Math.floor(j.timestamp * 1000); if (link.patch) { link.patch(j); ws.send(JSON.stringify(j)); return; } }
      if (shifted) { ws.send(JSON.stringify(j)); return; }
      ws.send(raw);
    });
  });
  if (!ctx) await page.addInitScript((l) => { try { localStorage.setItem('lang', l); } catch (_) {} }, lang);
  await page.goto(`http://127.0.0.1:${port}/`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.dof > 0 && S.epoch != null && Array.isArray(S.rest), null, { timeout: 15000 }).catch(async (e) => { console.error('page errors', errors, await page.evaluate(() => ({ f: typeof obsFresh === 'function' && obsFresh(), dof: S.dof, ep: S.epoch, rest: S.rest, conn: S.connLost, ws: S.ws && S.ws.url, rs: S.ws && S.ws.readyState, seen: S.wsObsSeen, obs: !!S.obs, live: isLive() })).catch((x) => String(x))); throw e; });
  const rest = await page.evaluate(() => S.rest.slice());
  link.rest = rest;
  // armd's TIMEOUT evidence model (fill_motor_settings): rows come only from Enable refusals (observed 0) and Restore
  // readbacks (observed 2000), stamped with armd uptime; a match row ages out after 6 s.
  link.rows = [null, null, null, null, null, null]; link.rowsEpoch = null; link.fail = null;
  const syncRowsEpoch = (epoch) => {
    if (link.rowsEpoch === epoch) return;
    link.rows = link.rows.map((r) => r?.observed === 0 ? r : null);
    link.rowsEpoch = epoch;
  };
  link.detect = (joints, observed) => {
    const at = link.ts + 1;
    syncRowsEpoch(link.epoch);
    for (const j of joints) {
      if (observed !== 0 || link.rows[j - 1]?.observed !== 0) link.rows[j - 1] = { observed, at };
    }
    return at;
  };
  link.msFor = (o, dq) => {
    const now = Math.floor(o.timestamp * 1000);
    syncRowsEpoch(o.epoch_id);
    const rows = [];
    let mismatchAt = null, firstSeen = null, oldest = null, latest = null, matches = 0;
    link.rows.forEach((r, i) => {
      if (!r) return;
      const row = { joint: i + 1, register: 'TIMEOUT', expected: 2000, status: 'unknown' };
      if (r.observed !== 2000 || now - r.at <= 6000) {
        row.observed = r.observed;
        if (r.observed === 2000) { matches++; row.status = 'match'; } else { row.status = 'mismatch'; mismatchAt = Math.max(mismatchAt ?? 0, r.at); firstSeen = Math.min(firstSeen ?? Infinity, r.at); }
        oldest = Math.min(oldest ?? Infinity, r.at); latest = Math.max(latest ?? 0, r.at);
      }
      rows.push(row);
    });
    const state = mismatchAt != null ? 'mismatch' : matches === 6 ? 'ready_to_enable' : 'unknown';
    const watermark = { driver_generation: 1 };
    if (oldest != null) Object.assign(watermark, { oldest_sample_uptime_ms: oldest, last_sample_uptime_ms: latest });
    if (mismatchAt != null) Object.assign(watermark, { last_mismatch_uptime_ms: mismatchAt, first_seen_uptime_ms: firstSeen });
    if (latest != null) watermark.clock_synchronised = false;
    let inRange = 0;
    for (let i = 0; i < 6; i++) if (Math.abs(dq[i] || 0) <= 0.08) inRange |= 1 << i;
    // armd's canonical rest predicate names the first failing check: a position outside its envelope, or link.fail
    // (for example {check: 'support_torque', joint: 2}) with every position at rest.
    const posOff = Object.entries(dq).find(([i, d]) => Math.abs(d) > (Number(i) === 0 ? 0.15 : 0.08));
    const failing = posOff ? { check: 'position', joint: Number(posOff[0]) + 1 } : link.fail;
    const offRest = !!failing;
    const stopped = o.fault != null || (o.safety_state && typeof o.safety_state === 'object') || /Stop|Fault/.test(String(o.safety_state));
    const torque = o.is_torqued ? 'on' : 'off';
    // armd's settling gate: the first failing check is a joint's velocity (still moving at rest).
    const gate = stopped ? 'stopped' : o.safety_state === 'Moving' ? 'busy' : failing && failing.check === 'velocity' ? 'settling' : offRest ? 'off_rest' : torque === 'on' ? 'torque_on' : 'ready';
    const ms = { state, restore_gate: gate, torque_evidence: torque, rest_evidence: offRest ? 'off_rest' : 'in_envelope', last_sample_at_ms: null,
      restore_target: { joints: [1, 2, 3, 4, 5, 6], timeout_counts: 2000 }, rest_placement: { in_range_mask: inRange, feedback_valid_mask: 63, combined_in_envelope: !posOff } };
    if (failing) ms.rest_placement.failing_check = failing;
    if (rows.length && state !== 'ready_to_enable') ms.rows = rows;
    ms.watermark = watermark;
    return ms;
  };
  // pre(o) edits safety_state / fault before armd projects the gate.
  link.atRest = (dq = {}, torqued = null, evidence = true, pre = null) => (o) => {
    for (let i = 0; i < 6; i++) o.positions[i] = rest[i] + (dq[i] || 0);
    if (torqued != null) o.is_torqued = torqued;
    if (pre) pre(o);
    if (evidence) o.motor_settings = link.msFor(o, dq); else delete o.motor_settings;
  };
  link.patch = link.atRest({}, null, false);
  return { context, page, link, errors };
}

const refusal = (joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']) => ({
  type: 'command_reject', status: 409, code: 'MOTOR_TIMEOUT_UNSET', error: 'MOTOR_TIMEOUT_UNSET', safety_state: 'Idle',
  message: 'joint 2 TIMEOUT readback mismatch: expected 2000 counts, observed 0 counts (joint_2=0, joint_6=0)',
  recovery_action: 'restore_motor_settings', repair: 'Enable restores it automatically when the motors are disabled; if it still fails, restore motor settings from the cockpit banner or restart the service.',
  joints, expected: Object.fromEntries(joints.map((j) => [j, 2000])), observed: Object.fromEntries(joints.map((j) => [j, 0])),
});
const ident = (j, timeout) => ({ joint: j, motor_id: j, reply_id: 0x10 + j, esc_id: j, mst_id: 0x10 + j, sw_ver: 1, ctrl_mode: 1, pmax: 12.5, vmax: 30, tmax: 10, timeout_raw: timeout });
const commissionRow = (j) => ({ before: ident(j, 0), written_raw: 2000, ack_raw: 2000, readback: ident(j, 2000), unit_us: 50, unit_verified: false });
const isEnable = (c) => c.path === '/api/v1/torque' && c.body && c.body.enable === true;
const isRestore = (c) => c.path === '/api/v1/calibration/mit_timeout';
const restoreWatermark = (link, cmd, retired = link.ts + 1) => ({ retired_uptime_ms: retired, epoch_id: cmd.epoch_id, driver_generation: 1 });
// Terminals as tests/safety/msr_refusal_recovery.rs prints them; armd records the readbacks before it retires the transaction.
const restoreOk = (link, cmd) => { const at = link.detect([1, 2, 3, 4, 5, 6], 2000); return { type: 'command_ack', dry_run: false, timeout_counts: 2000, restore_watermark: restoreWatermark(link, cmd, at), commissioning: [1, 2, 3, 4, 5, 6].map(commissionRow) }; };
const restorePartial = (link, cmd, message = 'partial') => { const at = link.detect([1, 2], 2000); return { type: 'command_reject', status: 502, code: 'MIT_TIMEOUT_FAILED', error: 'MIT_TIMEOUT_FAILED', message, restore_watermark: restoreWatermark(link, cmd, at), applied: [1, 2], commissioning: [1, 2].map(commissionRow), uncertain: [3], not_attempted: [4, 5, 6] }; };
const refuseEnable = (link) => (c) => (isEnable(c) ? (link.detect([1, 2, 3, 4, 5, 6], 0), refusal()) : null);

async function holdEnable(page) {
  await sleep(400); // the enable handler ignores presses for 300 ms after a send
  await page.locator('#btn-enable').scrollIntoViewIfNeeded();
  const b = await page.locator('#btn-enable').boundingBox();
  await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2);
  await page.mouse.down(); await sleep(750); await page.mouse.up();
}
const txt = (page, sel) => page.evaluate((s) => { const e = document.querySelector(s); return e && !e.hidden && e.getClientRects().length ? e.textContent.trim() : null; }, sel);
const waitTxt = (page, sel, want, timeout = 5000) => page.waitForFunction(([s, w]) => {
  const e = document.querySelector(s); return !!e && !e.hidden && e.getClientRects().length > 0 && e.textContent.includes(w);
}, [sel, want], { timeout }).catch(async () => { throw new Error(`${sel}: want "${want}", got "${await txt(page, sel)}"`); });
const toasts = (page) => page.evaluate(() => [...document.querySelectorAll('#toasts .toast')].map((x) => x.textContent));
async function shot(page, name) { const f = path.join(SHOT_DIR, name + '.png'); await page.screenshot({ path: f, fullPage: false }); log('screenshot', f); }
const showBanner = (page) => page.evaluate(() => document.getElementById('ms-banner').scrollIntoView({ block: 'center' }));

// The banner and its "Enable did not run." line cover no status line or control.
async function assertNoCover(page) {
  const hits = await page.evaluate(() => {
    const box = (id) => { const e = document.getElementById(id); return e && !e.hidden && e.getClientRects().length ? e.getBoundingClientRect() : null; };
    const over = (a, b) => a && b && a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom;
    const toastsR = [...document.querySelectorAll('#toasts .toast')].map((x) => x.getBoundingClientRect());
    const out = [];
    for (const id of ['lease-status', 'fault-msg', 'btn-stop', 'btn-estop', 'btn-enable']) {
      const r = box(id);
      if (over(r, box('ms-banner'))) out.push('banner/' + id);
      toastsR.forEach((tr, i) => { if (over(r, tr)) out.push(`toast "${document.querySelectorAll('#toasts .toast')[i].textContent}"/${id}`); });
    }
    return out;
  });
  assert.deepEqual(hits, [], `overlaps: ${hits}`);
}
async function refuseAndShowBanner(page, link, lang) {
  link.patch = link.atRest();
  link.hook = refuseEnable(link);
  await holdEnable(page);
  await waitTxt(page, '#ms-title', lang === 'zh' ? ZH.l1 : EN.l1);
  await waitTxt(page, '#ms-flash', lang === 'zh' ? '本次未使能。' : EN.notRun);
  const ts = await toasts(page);
  assert(!ts.some((x) => x.includes('MOTOR_TIMEOUT_UNSET') || x.includes('TIMEOUT readback') || x.includes(EN.notRun) || x.includes('本次未使能')), `no floating refusal toast: ${JSON.stringify(ts)}`);
  await assertNoCover(page);
}

// Screenshot series per language and width: locked, ready-to-restore, off-rest, partial, restored.
async function shotSeries(browser, port, lang, width) {
  const c = COPY[lang], tag = `${lang}-${width}`;
  const { page, link, errors, context } = await openCockpit(browser, port, { width, lang });
  try {
    await refuseAndShowBanner(page, link, lang);
    await waitTxt(page, '#ms-next', c.nextLock);
    await waitTxt(page, '#ms-req-rest', c.rest); await waitTxt(page, '#ms-req-torque', c.torque); await waitTxt(page, '#ms-req-lease', c.lease);
    assert.equal(await page.evaluate(() => document.getElementById('ms-drawer-open').hidden), true, 'at rest, torque off: one primary action');
    await showBanner(page); await shot(page, `${tag}-1-locked`);
    await page.click('#ms-restore'); await page.fill('#op-pin', '123456'); await page.click('#op-unlock');
    await page.waitForFunction(() => document.querySelectorAll('#toasts .toast').length > 0, null, { timeout: 3000 });
    await sleep(100); await assertNoCover(page);
    await waitTxt(page, '#ms-confirm', c.confirm);
    await page.click('#ms-confirm-cancel');
    await waitTxt(page, '#ms-next', c.next);
    await showBanner(page); await assertNoCover(page); await shot(page, `${tag}-2-ready-to-restore`);
    link.fail = { check: 'support_torque', joint: 2 }; link.patch = link.atRest({}, false); // positions at rest, J2 pushing
    await waitTxt(page, '#ms-why', c.offRest); await waitTxt(page, '#ms-gate-act', c.start);
    assert.equal(await txt(page, '#ms-safety'), c.offTorque, 'no "will not move" while armd reports off_rest');
    assert.equal(await page.evaluate(() => [document.getElementById('ms-next').hidden, document.getElementById('ms-drawer-open').hidden].join()), 'true,true');
    await showBanner(page); await assertNoCover(page); await shot(page, `${tag}-3-off-rest`);
    link.fail = null; link.patch = link.atRest();
    await waitTxt(page, '#ms-next', c.next);
    link.hook = (cmd) => (isRestore(cmd) ? restorePartial(link, cmd) : null);
    await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
    await waitTxt(page, '#ms-result-sub', c.partial, 12000);
    await showBanner(page); await assertNoCover(page); await shot(page, `${tag}-4-partial`);
    link.hook = (cmd) => (isRestore(cmd) ? restoreOk(link, cmd) : null);
    await page.click('#ms-retry'); await page.click('#ms-confirm-ok');
    await waitTxt(page, '#ms-title', c.ready);
    if (lang === 'en') await waitTxt(page, '#ms-j7', 'Gripper (J7) will be verified on Enable.'); // armd publishes no J7 row
    await showBanner(page); await assertNoCover(page); await shot(page, `${tag}-5-restored`);
    // J7 after Ready: the typed refusal replaces the receipt in the same terminal; exactly one owner, no toast.
    link.hook = (cmd) => (isEnable(cmd) ? { type: 'command_reject', status: 409, code: 'ENABLE_FAILED', error: 'ENABLE_FAILED', epoch_id: cmd.epoch_id, message: 'joint 7 CTRL_MODE readback 2, expected 4', details: { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } } } : null);
    await holdEnable(page);
    await waitTxt(page, '#ms-title', lang === 'zh' ? ZH.l1 : EN.l1);
    const j7 = await page.evaluate(() => ({ live: LEDGER.entries.filter((e) => !e.retired).map((e) => e.kind), result: $('ms-result').hidden, owner: $('ms-next').dataset.incident === String(msJ7Entry().id) }));
    assert.deepEqual(j7, { live: ['j7'], result: true, owner: true }, `${tag}: J7 after Ready`);
    assert(!(await toasts(page)).some((x) => x.includes('CTRL_MODE')), `${tag}: no J7 toast`);
    await showBanner(page); await assertNoCover(page); await shot(page, `${tag}-6-j7-after-ready`);
    link.hook = null;
    if (width === 390) {
      link.hook = (cmd) => (isEnable(cmd) ? {
        type: 'command_reject', status: 409, code: 'MOTOR_NO_REPLY', safety_state: 'Idle',
        message: 'unheld(no_mode)', joints: ['J2', 'J6'], recovery_action: 'check_motor_power_and_retry_enable',
      } : null);
      await holdEnable(page);
      const cause = lang === 'zh' ? 'J2、J6 的电机未响应。' : 'No reply from the motors on J2, J6.';
      const action = lang === 'zh' ? '检查电机电源，然后再次长按「使能」。' : 'Check motor power, then hold “Enable” again.';
      const noReply = page.locator('#ms-no-reply');
      await noReply.waitFor();
      const copy = await noReply.textContent();
      assert.ok(copy.includes(cause), copy);
      assert.equal(copy.split(action).length, 2, copy);
      assert.ok(!copy.includes('unheld(no_mode)'), copy);
      assert.equal(await noReply.locator('button').count(), 0);
      assert.ok(!(await toasts(page)).some((text) => text.includes(cause) || text.includes('MOTOR_NO_REPLY')));
      assert.deepEqual(await page.evaluate(() => lgLatest((e) => e.kind === 'no_reply').evidence.joints), ['J2', 'J6']);
      link.hook = (cmd) => (cmd.path === '/api/v1/motion/stop' ? { type: 'command_ack' } : null);
      await page.evaluate(() => commandRPC('/api/v1/motion/stop', {}));
      assert.equal(await noReply.isVisible(), true, 'unrelated ack leaves the refusal visible');
      link.hook = (cmd) => (cmd.path === '/api/v1/arm' && cmd.body.enable ? { type: 'command_ack' } : null);
      await page.evaluate(() => commandRPC('/api/v1/arm', { enable: true }));
      await noReply.waitFor({ state: 'hidden' });
      assert.equal(await page.evaluate(() => lgLatest((e) => e.kind === 'no_reply')), null, 'newer Enable ack through the arm alias retires the refusal');

      link.hook = (cmd) => (isEnable(cmd) ? {
        type: 'command_reject', status: 409, code: 'MOTOR_NO_REPLY', joints: ['J2', 'J6'],
      } : null);
      await holdEnable(page);
      await noReply.waitFor();
      const oldEpoch = link.epoch;
      link.epochOffset += 1;
      await noReply.waitFor({ state: 'hidden' });
      assert.equal(await page.evaluate(() => lgLatest((e) => e.kind === 'no_reply')), null, 'epoch change retires the refusal');
      link.hook = (cmd) => (isEnable(cmd) ? {
        type: 'command_reject', epoch_id: oldEpoch, status: 409, code: 'MOTOR_NO_REPLY', joints: ['J2', 'J6'],
      } : null);
      await holdEnable(page);
      assert.equal(await noReply.isVisible(), false, 'older-epoch refusal does not reopen the banner');
      pass(`motor no-reply refusal lists joints and offers Enable retry in ${lang}`);
    }
    assert.deepEqual(errors, []);
    pass(`screenshot series ${tag}: locked, ready-to-restore, off-rest, partial, restored; chips show state; no cover`);
  } finally { await context.close(); await sleep(3000); }
}

async function idleRestore(browser, port) {
  const { page, link, context, errors } = await openCockpit(browser, port);
  try {
    const mismatchAt = link.detect([3, 4, 5, 6], 0);
    const idle = (mask, gate = 'ready', state = 'Idle') => (obs) => {
      link.atRest({}, false, true, (o) => { o.safety_state = state; o.fault = null; })(obs);
      const settings = obs.motor_settings;
      settings.restore_gate = gate;
      settings.torque_evidence = gate === 'torque_on' ? 'on' : mask === 63 ? 'off' : 'unknown';
      settings.rest_evidence = gate === 'off_rest' || gate === 'settling' ? 'off_rest' : mask === 63 ? 'in_envelope' : 'unknown';
      settings.rest_placement = {
        feedback_valid_mask: mask,
        in_range_mask: gate === 'off_rest' ? mask & ~2 : mask,
        combined_in_envelope: mask === 63,
        failing_check: gate === 'settling' ? { check: 'velocity', joint: 2 } : gate === 'off_rest' ? { check: 'position', joint: 2 } : undefined,
      };
    };
    link.patch = idle(30);
    await waitTxt(page, '#ms-title', EN.l1);
    await page.evaluate(() => (S.leaseGeneration == null ? acquireLeaseDirect() : null));
    const restore = page.locator('#ms-restore');
    await page.waitForFunction(() => !$('ms-restore').disabled);
    await restore.click();
    for (const mask of [30, 7, 56, 63, 35]) {
      link.patch = idle(mask);
      await page.waitForFunction((m) => S.obs?.motor_settings?.rest_placement?.feedback_valid_mask === m, mask);
      assert.equal(await txt(page, '#ms-safety'), COPY.en.verify);
      assert.equal(await txt(page, '#ms-req-rest'), COPY.en.rest);
      assert.equal(await txt(page, '#ms-req-torque'), COPY.en.torque);
      assert.equal(await page.locator('#ms-req-rest.ok, #ms-req-torque.ok').count(), 0);
      assert.ok(await page.locator('#ms-confirm').isVisible());
    }
    assert.equal(link.sent.filter(isRestore).length, 0);
    link.silent = true;
    await page.waitForFunction(() => !obsFresh() && $('ms-restore').disabled && $('ms-confirm').hidden);
    await page.evaluate(() => $('ms-confirm-ok').click());
    assert.equal(link.sent.filter(isRestore).length, 0);
    link.silent = false;
    for (const gate of ['torque_on', 'off_rest', 'settling', 'busy', 'stopped']) {
      if (gate === 'stopped') link.epochOffset += 1;
      link.patch = idle(30, gate, gate === 'stopped' ? 'EStop' : 'Idle');
      await page.waitForFunction((g) => obsFresh() && msGate() === g && $('ms-restore').disabled, gate);
      await page.evaluate(() => { $('ms-restore').click(); $('ms-confirm-ok').click(); });
      assert.equal(link.sent.filter(isRestore).length, 0, gate);
    }
    const epoch = link.epoch;
    link.epochOffset += 1;
    link.patch = idle(35);
    await page.reload();
    await page.waitForFunction((ep) => typeof obsFresh === 'function' && obsFresh() && S.epoch > ep && msField()?.state === 'mismatch', epoch);
    await waitTxt(page, '#ms-title', EN.l1);
    const recovered = await page.evaluate(() => ({
      rows: msField().rows.map((r) => [r.joint, r.observed]),
      stamps: [msField().watermark.first_seen_uptime_ms, msField().watermark.last_mismatch_uptime_ms],
    }));
    assert.deepEqual(recovered, { rows: [3, 4, 5, 6].map((j) => [j, 0]), stamps: [mismatchAt, mismatchAt] });
    assert.equal(await page.evaluate(() => msRefusal()), null, 'reconnected cockpit opens from the observation');
    await page.evaluate(() => (S.leaseGeneration == null ? acquireLeaseDirect() : null));
    const message = 'TIMEOUT commissioning requires fresh confirmed rest-pose evidence';
    link.hook = (cmd) => (isRestore(cmd) ? { type: 'command_reject', status: 409, code: 'ARM_NOT_AT_RESTING_POSE', message, restore_watermark: restoreWatermark(link, cmd) } : null);
    await restore.click();
    await page.click('#ms-confirm-ok');
    await waitTxt(page, '#ms-result-h', message);
    assert.equal(link.sent.filter(isRestore).length, 1);
    assert.deepEqual(link.sent.find(isRestore).body, { joints: [1, 2, 3, 4, 5, 6], timeout_counts: 2000, dry_run: false });
    assert.deepEqual(errors, []);
    pass('idle masks 30/7/56/35: stable pending checks, one confirmed Restore, refusal visible; stale, E-stop, busy, torque-on, off-rest and settling blocked; mismatch reopens after reset and reload');
  } finally { await context.close(); }
}

async function main() {
  // The page is fulfilled from the assembler; Chromium would treat it as a public origin and block its loopback WebSocket.
  const browser = await chromium.launch({ args: ['--disable-features=LocalNetworkAccessChecks,BlockInsecurePrivateNetworkRequests'] });
  const portPin = await freePort(), portOpen = await freePort();
  const armdPin = await startArmd(portPin, ['--operator-pin', '123456']);
  const armdOpen = await startArmd(portOpen);
  const pages = [];
  try {
    // 1. en 1024, PIN enforced, field absent: refusal -> locked -> unlock -> confirm -> results -> ready -> Enable.
    {
      const { page, link, errors, context } = await openCockpit(browser, portPin, { width: 1024, lang: 'en' }); pages.push(context);
      await refuseAndShowBanner(page, link, 'en');
      const pendingJ7 = link.atRest();
      link.patch = pendingJ7;
      await waitTxt(page, '#ms-safety', COPY.en.verify);
      await waitTxt(page, '#ms-restore', '🔒 Unlock and restore');
      await waitTxt(page, '#ms-why', 'Operator PIN required.');
      await waitTxt(page, '#ms-pin-help', 'Need the PIN? Go to reCamera console → rebot-teleop settings → Operator Access to find the setting or set a new PIN.');
      assert.equal(await page.evaluate(() => document.getElementById('ms-req-pin').classList.contains('ok')), false);
      await showBanner(page); await shot(page, 'en-1024-locked');
      pass('refusal opens L1 (en 1024), locked action with PIN help, L3 toast only');
      await page.click('#ms-restore');
      await page.waitForSelector('#op-modal:not([hidden])');
      await waitTxt(page, '#op-why', 'Restoring motor settings needs the operator PIN');
      await page.fill('#op-pin', '123456');
      await page.click('#op-unlock');
      await waitTxt(page, '#ms-confirm', COPY.en.confirm);
      assert.equal(await page.evaluate(() => document.activeElement && document.activeElement.id), 'ms-confirm-ok');
      assert.equal(link.sent.filter(isRestore).length, 0, 'no write before confirmation');
      await shot(page, 'en-1024-confirm');
      link.hook = (c) => (isRestore(c) ? restoreOk(link, c) : null);
      await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-title', EN.ready);
      const req = link.sent.filter(isRestore);
      assert.equal(req.length, 1);
      assert.deepEqual(req[0].body, { joints: [1, 2, 3, 4, 5, 6], timeout_counts: 2000, dry_run: false });
      const axes = await page.evaluate(() => [...document.querySelectorAll('#ms-axes li')].map((x) => x.textContent));
      assert.deepEqual(axes, [1, 2, 3, 4, 5, 6].map((j) => `J${j} verified`));
      await waitTxt(page, '#ms-j7', 'Gripper (J7) will be verified on Enable.');
      await waitTxt(page, '#ms-result-sub', 'Hold “Enable” to continue.');
      await waitTxt(page, '#ms-banner', EN.ready);
      await shot(page, 'en-1024-ready');
      pass('unlock -> confirmation -> one mit_timeout write from backend targets -> per-axis verified -> ready');
      // armd latches a fault with safety_state {Fault: ...} and advances the epoch on every latch and clear.
      const receiptEpoch = await page.evaluate(() => S.epoch);
      link.epochOffset = 1;
      link.patch = link.atRest({}, null, true, (o) => { o.safety_state = { Fault: { Other: 'test fault' } }; o.fault = { code: 'TEST_FAULT', message: 'test fault' }; });
      await page.waitForFunction((e) => S.epoch > e && S.state === 'Fault', receiptEpoch, { timeout: 3000 });
      await waitTxt(page, '#ms-result-sub', 'Clear fault');
      await waitTxt(page, '#ms-title', 'Motor settings restored.');
      assert.equal(await page.evaluate(() => [$('ms-title').textContent === 'Motor settings restored. Ready to enable.', $('ms-banner').classList.contains('is-ok')].join()), 'false,false', 'no green ready title during a fault');
      assert.equal((await txt(page, '#ms-result-sub')).includes('Hold “Enable”'), false);
      await waitTxt(page, '#ms-gate-act', 'Clear fault');
      pass('retained ready receipt shows Clear fault before Hold Enable while a fault is active');
      link.epochOffset = 2; // Clear fault advances the epoch again
      link.patch = pendingJ7;
      await waitTxt(page, '#ms-result-sub', 'Hold “Enable” to continue.');
      await waitTxt(page, '#ms-j7', 'Gripper (J7) will be verified on Enable.');
      // a newer typed J7 refusal retires the J1-J6 receipt: the banner shows the refusal, not "Ready to enable"
      link.hook = (c) => (isEnable(c) ? { type: 'command_reject', status: 409, code: 'ENABLE_FAILED', error: 'ENABLE_FAILED', message: 'joint 7 CTRL_MODE readback 2, expected 4', details: { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } } } : null);
      await holdEnable(page);
      await waitTxt(page, '#ms-next', 'Clear the fault, then hold “Enable” to verify the Gripper (J7) settings.');
      await waitTxt(page, '#ms-title', EN.l1);
      assert.equal(await page.evaluate(() => [$('ms-result').hidden, $('ms-banner').classList.contains('is-ok')].join()), 'true,false', 'the old receipt is retired');
      assert(!(await toasts(page)).some((x) => x.includes('Gripper') || x.includes('CTRL_MODE')), 'no J7 toast while the banner owns it');
      pass('a J7 refusal after a Restore receipt retires the receipt and shows the J7 guidance');
      link.hook = null;
      await holdEnable(page);
      await page.waitForFunction(() => S.state === 'Armed' && S.obs?.is_torqued === true, null, { timeout: 6000 });
      await page.waitForFunction(() => document.getElementById('ms-banner').hidden, null, { timeout: 3000 });
      pass('held Enable arms after Restore; banner gone');
      assert.deepEqual(errors, []);
      await context.close(); pages.pop(); await sleep(3000); // frees the lease for the screenshot series
    }
    // 2. zh 390, no PIN, field absent: refusal, partial terminal, disabled reasons, drawer variants, reload, new tab.
    {
      const { page, link, errors, context } = await openCockpit(browser, portOpen, { width: 390, lang: 'zh' }); pages.push(context);
      await refuseAndShowBanner(page, link, 'zh');
      await waitTxt(page, '#ms-req-pin', '无需 PIN');
      await waitTxt(page, '#ms-restore', '验证并恢复');
      assert.equal(await page.evaluate(() => document.getElementById('ms-restore').disabled), false);
      await showBanner(page); await shot(page, 'zh-390-banner');
      pass('refusal opens L1 (zh 390), PIN not required');
      link.hook = (c) => (isRestore(c) ? restorePartial(link, c, 'write not confirmed; applied [1, 2], uncertain [3] (write sent, not confirmed), not attempted [4, 5, 6]') : null);
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-sub', 'J3, J4, J5, J6 未确认。确认机械臂电源已接通后重试。', 12000);
      const axes = await page.evaluate(() => [...document.querySelectorAll('#ms-axes li')].map((x) => x.textContent));
      assert.deepEqual(axes, ['J1 已验证', 'J2 已验证', 'J3 未确认', 'J4 未尝试', 'J5 未尝试', 'J6 未尝试']);
      await waitTxt(page, '#ms-retry', '重试');
      await page.click('#ms-retry'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-sub', '保持机械臂在收纳位。复制技术详情发给支持。', 12000);
      await waitTxt(page, '#ms-copy-inline', '复制技术详情');
      await shot(page, 'zh-390-partial');
      pass('partial terminal: per-axis verified/unconfirmed/not attempted, Retry, repeated-failure support copy');
      link.hook = null;
      // disabled reasons, no hover needed
      link.patch = link.atRest({ 1: 0.4 }, false);
      await waitTxt(page, '#ms-why', '不可用：J2 不在收纳位。点「开始处理」。');
      await waitTxt(page, '#ms-gate-act', '开始处理');
      await waitTxt(page, '#ms-safety', '机械臂未上力。');
      assert.equal(await page.evaluate(() => document.getElementById('ms-restore').disabled), true);
      link.patch = link.atRest({}, true);
      await waitTxt(page, '#ms-why', '不可用：点「关闭力矩」，然后继续。');
      await waitTxt(page, '#ms-gate-act', '关闭力矩');
      await waitTxt(page, '#ms-safety', '电机正把机械臂保持在当前位置。');
      // a joint still moving at folded rest: wait and retry, no drawer and no "Start recovery"
      const primaryDisabled = () => page.evaluate(() => ($('ms-restore').hidden ? $('ms-retry').disabled : $('ms-restore').disabled));
      link.fail = { check: 'velocity', joint: 2 }; link.patch = link.atRest({}, false);
      await waitTxt(page, '#ms-why', 'J2 还在动。等它停下；如果一直在动，检查是否有东西在推机械臂。');
      assert.equal(await page.evaluate(() => [$('ms-gate-act').hidden, $('ms-drawer-open').hidden].join()), 'true,true');
      assert.equal(await primaryDisabled(), true, 'settling disables the primary action');
      await showBanner(page); await shot(page, 'zh-390-settling');
      link.fail = null;
      await page.waitForFunction(() => !($('ms-restore').hidden ? $('ms-retry').disabled : $('ms-restore').disabled), null, { timeout: 3000 });
      assert.equal(await txt(page, '#ms-why'), '');
      pass('settling (velocity at rest): wait text, no drawer, no Start recovery, primary disabled until it settles (zh)');
      link.patch = link.atRest();
      link.silent = true;
      await waitTxt(page, '#ms-why', '不可用：等待新的电机反馈。');
      await waitTxt(page, '#ms-safety', '正在等待新的电机反馈，力矩状态尚未确认。');
      link.silent = false;
      await page.waitForFunction(() => obsFresh(), null, { timeout: 20000 });
      pass('disabled reasons: off rest, torque on, stale (zh)');
      const seedSavedManual = () => page.evaluate(() => {
        MSD.saved = { arm: msdArm(), variant: 'manual', checks: { ack: true } }; MSD.open = true; msdSave(); $('msd').hidden = false; renderMsDrawer();
      });
      const clearSavedDrawer = () => page.evaluate(() => { MSD.saved = null; MSD.open = false; msdSave(); $('msd').hidden = true; });
      link.patch = link.atRest({ 1: 0.4 }, true); await seedSavedManual();
      await waitTxt(page, '#msd-preface', '已失去力矩关闭证据。');
      assert.equal((await txt(page, '#msd-steps')).includes('用手将机械臂'), false); await clearSavedDrawer();
      link.patch = link.atRest({ 1: 0.4 }, false);
      await page.waitForFunction(() => msEvidence().torque === 'off', null, { timeout: 3000 }); // the torque-on frames above have passed
      await seedSavedManual(); link.silent = true;
      // armd's positive evidence lasts 250 ms: the stall is reported while the socket and the controls are still live.
      await page.waitForFunction(() => $('msd-preface').textContent.includes('电机反馈已中断，无法再确认力矩已关闭。') && obsFresh(), null, { timeout: 1500 }).catch(async (e) => { console.error('stall dbg', await page.evaluate(() => JSON.stringify({ pre: $('msd-preface').textContent, hid: $('msd-preface').hidden, fresh: obsFresh(), ev: msEvFresh(), age: Date.now() - MSR.evRx, saved: MSD.saved, open: MSD.open, torque: msEvidence().torque }))); throw e; });
      assert.equal((await txt(page, '#msd-steps')).includes('用手将机械臂'), false);
      link.silent = false; await clearSavedDrawer();
      // armd publishes the feedback age at send time (sample_age_ms): 90 ms at receipt + 200 ms stall > 250 ms.
      link.patch = (o) => { link.atRest({ 1: 0.4 }, false)(o); o.motor_settings.sample_age_ms = 90; };
      await page.waitForFunction(() => msEvidence().torque === 'off' && S.obs.motor_settings.sample_age_ms === 90, null, { timeout: 3000 });
      await seedSavedManual();
      assert.equal(await page.evaluate(() => MSD.saved.variant), 'manual');
      link.silent = true;
      const aged = await page.evaluate(async () => {
        const wait = (ms) => new Promise((r) => setTimeout(r, ms));
        for (let last = S.obsAt; ; last = S.obsAt) { await wait(20); if (S.obsAt === last) break; } // frames in flight drained
        while (Date.now() - S.obsAt < 200) await wait(5);
        renderMsDrawer();
        return { since: Date.now() - S.obsAt, variant: MSD.saved.variant, lost: MSD.saved.evidenceLost, fresh: obsFresh() };
      });
      log('aged evidence', JSON.stringify(aged));
      assert.ok(aged.since < 250 && aged.fresh, `checked before the receipt-only limit: ${JSON.stringify(aged)}`);
      assert.deepEqual([aged.variant, aged.lost], ['power', 'stalled']);
      await waitTxt(page, '#msd-preface', '电机反馈已中断，无法再确认力矩已关闭。');
      link.silent = false; await clearSavedDrawer();
      pass('evidence age counts armd\'s published feedback age: 90 ms + 200 ms stall switches the drawer to power-off guidance');
      link.patch = link.atRest({ 1: 0.4 }, false);
      await page.waitForFunction(() => msEvidence().torque === 'off', null, { timeout: 3000 }); // fresh evidence again
      await seedSavedManual();
      link.patch = link.atRest({ 1: 0.4 }, false, false); await page.reload();
      await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh(), null, { timeout: 15000 });
      await waitTxt(page, '#msd-preface', '已失去力矩关闭证据。');
      assert.equal((await txt(page, '#msd-steps')).includes('用手将机械臂'), false); await clearSavedDrawer();
      pass('manual drawer switches to power-off guidance after torque-on, a telemetry stall on an open socket (says why), and reload without hardware evidence');
      // The reload dropped the inline result (a receipt, not incident state); armd's detector still reports the
      // J3..J6 mismatch left by the partial Restore, which reopens L1 from observation.
      const stillMismatch = (dq, torqued) => link.atRest(dq, torqued); // J3..J6 rows still read 0
      // drawer, manual variant (torque positively off)
      link.patch = stillMismatch({ 1: 0.4 }, false);
      await waitTxt(page, '#ms-gate-act', '开始处理');
      await page.click('#ms-gate-act');
      await page.waitForSelector('#msd:not([hidden])');
      assert.equal(await page.evaluate(() => document.getElementById('msd-preface').hidden), true);
      await page.click('#msd-steps li:nth-child(1) input');
      await waitTxt(page, '#msd-steps', '用手将机械臂放回折叠的收纳位。');
      await waitTxt(page, '#msd-joints', '将 J2 向收纳位移动');
      await waitTxt(page, '#msd-joints', 'J1 已在收纳范围内');
      await shot(page, 'zh-390-drawer-manual');
      link.fail = { check: 'support_torque', joint: 2 }; link.patch = stillMismatch({ 0: 0.12 }, false); // inside the J1 envelope (0.15 rad), outside 0.08
      await page.click('#msd-steps li:nth-child(2) input');
      await waitTxt(page, '#msd-combined', 'J2 正顶住某处（支撑力矩超过收纳位上限）。');
      await waitTxt(page, '#msd-final', '正在');
      assert.equal(await page.evaluate(() => $('msd-finish').hidden), true, 'support torque on J2 keeps the final check open');
      await shot(page, 'zh-390-drawer-support-torque');
      link.fail = null;
      await waitTxt(page, '#msd-final', '机械臂已在收纳位，力矩已关闭。');
      await page.click('#msd-finish');
      await waitTxt(page, '#ms-restore', '验证并恢复'); // the reload discarded the partial result: Restore is the primary action
      assert.equal(await page.evaluate(() => document.getElementById('ms-result').hidden), true);
      pass('drawer manual variant: live placement hints, J1 uses its 0.15 rad envelope, automatic final check');
      // power-cycle variant (torque on away from rest), saved across a same-tab reload
      link.patch = stillMismatch({ 1: 0.4 }, true);
      await waitTxt(page, '#ms-gate-act', '开始处理');
      await page.click('#ms-gate-act');
      await waitTxt(page, '#msd-preface', '先扶住机械臂。断电后电机不再出力，抬起的机械臂可能下落。');
      for (const n of [1, 2, 3]) await page.click(`#msd-steps li:nth-child(${n}) input`);
      await waitTxt(page, '#msd-steps', '此页面可能断开，机械臂重新通电后会重新连接。若未自动恢复，请刷新此页面。');
      await shot(page, 'zh-390-drawer-power');
      await page.reload();
      await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && Array.isArray(S.rest), null, { timeout: 15000 });
      await page.waitForSelector('#msd:not([hidden])');
      const checks = await page.evaluate(() => [...document.querySelectorAll('#msd-steps input')].map((x) => x.checked));
      assert.deepEqual(checks, [true, true, true, false, false]);
      pass('power-cycle drawer: preface, reconnect note, progress restored after a same-tab reload');
      const tab2 = await context.newPage();
      await tab2.route('**/*', (route) => { const u = new URL(route.request().url()); return u.pathname === '/' ? route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: PAGE }) : route.continue(); });
      await tab2.goto(`http://127.0.0.1:${portOpen}/`);
      await tab2.waitForFunction(() => typeof obsFresh === 'function' && obsFresh(), null, { timeout: 15000 });
      await sleep(500);
      assert.equal(await tab2.evaluate(() => [document.getElementById('ms-banner').hidden, document.getElementById('msd').hidden].join()), 'true,true');
      await waitTxt(tab2, '#enable-txt', '使能');
      pass('new tab after the power cycle: no banner, no drawer, normal Enable');
      await tab2.close();
      assert.deepEqual(errors, []);
      await context.close(); pages.pop();
    }
    // 3. en 390 + zh 1024 banner screenshots; J7 typed copy; field present vs absent; no-control reason.
    {
      const { page, link, errors, context } = await openCockpit(browser, portOpen, { width: 390, lang: 'en' }); pages.push(context);
      await refuseAndShowBanner(page, link, 'en');
      await showBanner(page); await shot(page, 'en-390-banner');
      await page.evaluate(() => {
        // Move both protected elements to <body> so their fixed boxes are viewport-relative in any page layout
        // (at 390 px a hidden or transformed ancestor would otherwise collapse or offset them).
        window.__keepClearHome = ['fault-msg', 'lease-status'].map((id) => { const e = $(id); const home = [e, e.parentNode, e.nextSibling, e.hidden, e.textContent]; document.body.appendChild(e); return home; });
        const f = $('fault-msg'); f.hidden = false; f.textContent = 'Persistent fault status line that must remain visible';
        f.style.cssText = 'display:block;position:fixed;left:0;right:0;top:0;height:280px';
        const lease = $('lease-status'); lease.hidden = false; lease.style.cssText = 'display:block;position:fixed;left:0;right:0;bottom:0;height:280px';
        for (let i = 0; i < 3; i++) toast('Wrapped keep-clear toast '.repeat(3) + i, 'warn');
        placeToasts();
      });
      const constrainedToast = await page.evaluate(() => {
        const box = $('toasts').getBoundingClientRect(), over = (a, b) => a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom;
        return { marker: $('toasts').dataset.keepClear, constrained: !!$('toasts').style.maxHeight, hits: ['fault-msg', 'lease-status', 'btn-stop', 'btn-estop', 'btn-enable'].filter((id) => { const e = $(id); return e && !e.hidden && e.getClientRects().length && over(box, e.getBoundingClientRect()); }) };
      });
      assert.deepEqual(constrainedToast, { marker: 'ok', constrained: true, hits: [] });
      await page.evaluate(() => {
        $('toasts').textContent = '';
        for (const [e, parent, next, hidden, text] of window.__keepClearHome) { e.style.cssText = ''; e.hidden = hidden; e.textContent = text; parent.insertBefore(e, next); }
      });
      pass('short viewport with three wrapped toasts avoids the fault line and protected controls after fallback');
      const malformedBase = link.atRest();
      link.patch = (o) => { malformedBase(o); o.motor_settings.state = 'mismatch'; o.motor_settings.restore_target = { joints: [1, 2, 3, 4, 5, 5], timeout_counts: 2000 }; };
      await waitTxt(page, '#ms-why', 'cannot be restored here');
      const writesBeforeMalformed = link.sent.filter(isRestore).length;
      await page.evaluate(() => msRun()); await sleep(100);
      assert.equal(link.sent.filter(isRestore).length, writesBeforeMalformed);
      pass('malformed complete descriptor fails closed and sends no Restore command');
      link.patch = link.atRest();
      const noteRefusal = () => { link.detect([1, 2, 3, 4, 5, 6], 0); return page.evaluate((r) => msNoteRefusal(r), refusal()); };
      await page.evaluate(() => msResetScope()); await sleep(200); await noteRefusal();
      link.hook = (c) => (isRestore(c) ? { type: 'command_ack', dry_run: false, timeout_counts: 2000, commissioning: [1, 2, 3, 4, 5, 6].map(commissionRow) } : null);
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-h', 'could not be tied to this arm session');
      assert.equal((await txt(page, '#ms-title')) === EN.ready, false);
      pass('Restore terminal without a restore_watermark never creates a ready receipt');
      link.detect([1, 2, 3, 4, 5, 6], 2000);
      link.patch = link.atRest({}, true, true, (o) => { o.safety_state = 'Armed'; });
      await sleep(300);
      assert.equal(await page.evaluate(() => document.getElementById('ms-banner').hidden), false);
      assert.equal((await txt(page, '#ms-title')) === EN.ready, false);
      link.patch = link.atRest({}, false);
      pass('unverified terminal remains visible after ready_to_enable readbacks and an operational transition');
      await page.evaluate(() => msResetScope()); await sleep(200); await noteRefusal();
      link.hook = (c) => (isRestore(c) ? { ...restoreOk(link, c), restore_watermark: restoreWatermark(link, c, link.ts - 500) } : null);
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-h', 'could not be tied to this arm session');
      await sleep(300); assert.equal((await txt(page, '#ms-title')) === EN.ready, false);
      pass('retirement older than the request remains persistent despite later ready_to_enable readbacks');
      await page.evaluate(() => msResetScope()); await sleep(200); await noteRefusal();
      let retired = null;
      link.hook = (c) => { if (!isRestore(c)) return null; const ok = restoreOk(link, c); retired = ok.restore_watermark.retired_uptime_ms; return { ...ok, type: 'command_reject', status: 502, code: 'MIT_TIMEOUT_FAILED', error: 'MIT_TIMEOUT_FAILED', message: 'rejected after rows' }; };
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-h', 'Motor settings are unconfirmed');
      await page.waitForFunction((r) => S.obs.motor_settings.watermark.oldest_sample_uptime_ms === r, retired, { timeout: 3000 });
      await sleep(300); assert.equal((await txt(page, '#ms-title')) === EN.ready, false, 'readbacks from the failed transaction do not retire it');
      await sleep(200); link.detect([1, 2, 3, 4, 5, 6], 2000);
      await waitTxt(page, '#ms-title', EN.ready);
      pass('reject with all rows waits for strictly newer same-scope readbacks before ready');
      // queued telemetry: an older mismatch frame and the previous Restore's readbacks must not retire a newer refusal
      const healthy = await page.evaluate(() => S.obs.motor_settings.watermark.oldest_sample_uptime_ms);
      await page.evaluate(() => lgRetireAll(() => true, 'test'));
      await page.evaluate((r) => msNoteRefusal(r), refusal());
      const queued = link.atRest();
      link.patch = (o) => { queued(o); Object.assign(o.motor_settings, { state: 'mismatch', rows: [{ joint: 1, register: 'TIMEOUT', expected: 2000, observed: 0, status: 'mismatch' }] }); Object.assign(o.motor_settings.watermark, { last_mismatch_uptime_ms: healthy - 10, first_seen_uptime_ms: healthy - 10 }); };
      await sleep(300); link.patch = queued; await sleep(300);
      assert.equal(await page.evaluate(() => [!msRefusal(), $('ms-title').textContent].join()), 'false,' + EN.l1);
      pass('queued older mismatch and readback telemetry do not clear a newer refusal');
      await page.evaluate(() => msResetScope()); link.patch = link.atRest(); await sleep(200); await noteRefusal();
      link.hook = (c) => (isRestore(c) ? { delayMs: 600, ...restoreOk(link, c) } : null);
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await sleep(150); await page.evaluate((r) => msNoteRefusal(r), refusal()); // a newer Enable refusal while Restore is pending
      await sleep(1000); // the ack arrived; its receipt is obsolete next to the newer refusal
      assert.equal(await page.evaluate(() => [!msRefusal(), msOp(), $('ms-banner').hidden, $('ms-title').textContent, $('ms-title').dataset.incident === String(msRefusal().id)].join()), 'false,,false,' + EN.l1 + ',true');
      pass('a refusal noted while Restore is pending is not marked resolved by its receipt');
      await page.evaluate(() => msResetScope());
      const mismatch = link.atRest();
      link.patch = mismatch;
      await sleep(200); await noteRefusal();
      const requestEpoch = await page.evaluate(() => S.epoch), restoresBefore = link.sent.filter(isRestore).length;
      // armd: the partial Restore latches a fault (epoch + 1, evidence reset) and the observation can arrive before the reject.
      link.hook = (c) => {
        if (!isRestore(c)) return null;
        const reply = restorePartial(link, c);
        link.epochOffset += 1;
        link.patch = link.atRest({}, null, true, (o) => { o.safety_state = { Fault: { Other: 'MIT_TIMEOUT_FAILED' } }; o.fault = { code: 'MIT_TIMEOUT_FAILED', message: 'partial restore' }; });
        return { delayMs: 400, ...reply };
      };
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-result-sub', COPY.en.partial, 3000);
      assert(await page.evaluate((e) => S.epoch > e && S.state === 'Fault', requestEpoch), 'the fault latch advanced the epoch');
      const partialAxes = () => page.evaluate(() => [...document.querySelectorAll('#ms-axes li')].filter((x) => !x.hidden).map((x) => x.textContent));
      assert.deepEqual(await partialAxes(), ['J1 verified', 'J2 verified', 'J3 unconfirmed', 'J4 not attempted', 'J5 not attempted', 'J6 not attempted']);
      await waitTxt(page, '#ms-gate-act', 'Clear fault');
      await waitTxt(page, '#ms-why', 'Unavailable: Tap “Clear fault”, then continue.');
      assert.equal(await page.evaluate(() => document.getElementById('ms-retry').disabled), true, 'Retry waits for Clear fault');
      link.hook = null; link.epochOffset += 1; link.patch = link.atRest(); // Clear fault: epoch + 1, Idle
      await page.waitForFunction(() => S.state === 'Idle' && !document.getElementById('ms-retry').disabled, null, { timeout: 3000 });
      await waitTxt(page, '#ms-result-sub', COPY.en.partial);
      assert.deepEqual(await partialAxes(), ['J1 verified', 'J2 verified', 'J3 unconfirmed', 'J4 not attempted', 'J5 not attempted', 'J6 not attempted']);
      link.hook = (c) => (isRestore(c) ? restoreOk(link, c) : null);
      await page.click('#ms-retry'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-title', EN.ready);
      assert.equal(link.sent.filter(isRestore).length, restoresBefore + 2);
      link.hook = null; link.patch = link.atRest();
      pass('partial Restore result survives the epoch advance of its own fault latch and the Clear fault, until Retry');
      await page.evaluate(() => msResetScope());
      const typed = await page.evaluate(() => {
        // Each reply alone through the ledger reducer (older entries retired first).
        const one = (r) => { lgRetireAll(() => true, 'test'); msNoteRefusal(r); return msJ7Fault(); };
        const unstamped = one({ code: 'ENABLE_FAILED', message: 'unstamped', ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } });
        const older = one({ code: 'ENABLE_FAILED', message: 'older', epoch_id: S.epoch - 1, ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } });
        const legacy = one({ code: 'CLEAR_FAULT_REJECTED', message: 'legacy', epoch_id: S.epoch, ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } });
        const nonJ7 = one({ code: 'ENABLE_FAILED', message: 'J3', details: { ctrl_mode_readback_mismatch: { joint: 3, expected: 4, observed: 2 } } });
        const equal = one({ code: 'ENABLE_FAILED', message: 'equal', ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 4 } });
        const nul = one({ code: 'ENABLE_FAILED', message: 'null', ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: null } });
        const str = one({ code: 'ENABLE_FAILED', message: 'string', ctrl_mode_readback_mismatch: { joint: '7', expected: '4', observed: '2' } });
        lgRetireAll(() => true, 'test');
        return { unstamped, older, legacy: legacy && legacy.joint, nonJ7, equal, nul, str };
      });
      assert.deepEqual(typed, { unstamped: null, older: null, legacy: 7, nonJ7: null, equal: null, nul: null, str: null });
      pass('flattened legacy J7 evidence is typed; unstamped, older-epoch, non-J7, equal, null and string readbacks stay generic');
      await page.evaluate(() => {
        MSD.saved = { arm: msdArm(), variant: 'manual', checks: { ack: true } }; MSD.open = true; $('msd').hidden = false;
        S.obs.is_torqued = true; if (S.obs.motor_settings) S.obs.motor_settings.torque_evidence = 'on'; renderMsDrawer();
      });
      assert.equal(await page.evaluate(() => MSD.saved.variant), 'power');
      await waitTxt(page, '#msd-preface', 'Torque-off evidence was lost.');
      assert.equal((await txt(page, '#msd-steps')).includes('Move the arm by hand'), false);
      pass('manual placement disappears immediately when torque-off evidence is lost');
      await page.evaluate(() => { MSD.saved = null; MSD.open = false; $('msd').hidden = true; S.obs.is_torqued = false; msResetScope(); });
      const oldEpoch = await page.evaluate(() => S.epoch);
      link.hook = (c) => (isEnable(c) ? { type: 'command_reject', epoch_id: oldEpoch - 1, status: 409, code: 'MOTOR_TIMEOUT_UNSET', message: 'stale refusal', joints: ['J3'], expected: { J3: 2000 } } : null);
      await holdEnable(page); await sleep(200);
      assert.equal(await page.evaluate(() => msRefusal()), null, 'lower-epoch refusal must not create an incident');
      pass('lower-epoch refusal is rejected before the motor-settings parser');
      const currentBoot = await page.evaluate(() => S.bootId);
      const rebootId = currentBoot === '1111111111111111' ? '2222222222222222' : '1111111111111111';
      const rebootBase = link.patch || link.atRest(); link.patch = (o) => { rebootBase(o); o.boot_id = rebootId; };
      await page.evaluate((r) => { msNoteRefusal(r); if (!msRefusal()) throw new Error('refusal not recorded'); S.ws.close(); }, refusal());
      await page.waitForFunction((id) => S.bootId === id && msOp() === null && msRefusal() === null, rebootId, { timeout: 15000 });
      pass('actual same-tab WS reconnect with a new armd boot clears retained receipts and refusals');
      const generation = await page.evaluate((r) => {
        const old = S.obs.motor_settings, gen = (g) => { S.obs.motor_settings = { state: 'unknown', restore_gate: 'ready', watermark: { driver_generation: g } }; };
        msResetScope(); gen(1); msObserve(); msNoteRefusal(r);
        delete S.obs.motor_settings; msObserve(); msObserve(); // frames without motor_settings carry no generation
        const keptOnGap = !!msRefusal() && msIncident() && LEDGER.gen === 1;
        gen(2); msObserve();
        const cleared = msRefusal() === null; S.obs.motor_settings = old; msResetScope(); return { keptOnGap, cleared };
      }, refusal());
      assert.deepEqual(generation, { keptOnGap: true, cleared: true });
      pass('a frame without motor_settings keeps the refusal; a driver-generation change retires it');
      await page.evaluate((r) => msNoteRefusal(r), refusal());
      link.patch = link.atRest();
      link.hook = (c) => (isRestore(c) ? { type: 'command_reject', status: 409, code: 'ARM_NOT_AT_RESTING_POSE', error: 'ARM_NOT_AT_RESTING_POSE', message: 'canonical rest evidence incomplete', restore_watermark: restoreWatermark(link, c) } : null);
      await waitTxt(page, '#ms-restore', 'Verify and restore');
      // the simulated armd restart above released control; take it again (as "Take control" would)
      await page.evaluate(() => (S.leaseGeneration == null ? acquireLeaseDirect() : null));
      await page.waitForFunction(() => !document.getElementById('ms-restore').disabled, null, { timeout: 5000 })
        .catch(async (e) => { console.error('restore gate', await page.evaluate(() => [msAccess(), msGate(), S.leaseGeneration])); throw e; });
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-gate-act', 'Start recovery');
      await page.click('#ms-gate-act'); await page.waitForSelector('#msd:not([hidden])');
      pass('canonical rest refusal exposes the Start recovery action it instructs');
      await page.evaluate(() => msdClose(true)); // the drawer's Finish button after its final rest check
      await waitTxt(page, '#ms-retry', 'Retry');
      await waitTxt(page, '#ms-result-sub', 'The arm is at rest now. Tap “Retry”.');
      assert.equal(await page.evaluate(() => [$('ms-gate-act').hidden, $('ms-retry').disabled].join()), 'true,false');
      pass('finishing the rest drawer clears the stale off-rest gate and offers Retry');
      // pre-admission rest refusal: no restore_watermark
      await page.evaluate(() => msResetScope()); await noteRefusal();
      link.hook = (c) => (isRestore(c) ? { type: 'command_reject', status: 409, code: 'ARM_NOT_AT_RESTING_POSE', error: 'ARM_NOT_AT_RESTING_POSE', message: 'arm is not at the resting pose' } : null);
      await page.waitForFunction(() => !document.getElementById('ms-restore').disabled, null, { timeout: 5000 });
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-gate-act', 'Start recovery');
      assert.equal((await txt(page, '#ms-result-h')).includes('could not be tied'), false, 'a no-write rest refusal is not an unverified write');
      pass('rest refusal without a watermark is a no-write refusal with the Start recovery action');
      // the pending rest refusal (op.nextGate off_rest) yields to live settling samples: wait, no action, no drawer
      link.fail = { check: 'velocity', joint: 1 }; link.patch = link.atRest();
      await waitTxt(page, '#ms-why', 'J1 is moving. Wait until it stops; if it keeps moving, check that nothing is pushing the arm.');
      assert.equal(await page.evaluate(() => msOp() && msOp().nextGate), 'off_rest', 'the rest refusal is still pending');
      assert.equal(await page.evaluate(() => [$('ms-gate-act').hidden, $('ms-drawer-open').hidden].join()), 'true,true');
      assert.equal(await txt(page, '#ms-result-h'), 'J1 is moving. Wait until it stops; if it keeps moving, check that nothing is pushing the arm.');
      await page.evaluate(() => msdOpen());
      assert.equal(await page.evaluate(() => $('msd').hidden), true, 'no manual placement drawer while settling');
      await showBanner(page); await shot(page, 'en-390-settling-after-rest-refusal');
      link.fail = null; // settled at rest: armd's fresh in-envelope evidence retires the rest refusal
      await waitTxt(page, '#ms-retry', 'Retry');
      assert.equal(await page.evaluate(() => [$('ms-gate-act').hidden, msOp().nextGate].join()), 'true,');
      pass('pending rest refusal + live settling: wait text, no Start recovery, no drawer; settling at rest offers Retry');
      await page.evaluate(() => { MSD.saved = null; MSD.open = false; $('msd').hidden = true; msResetScope(); });
      link.hook = (c) => (isEnable(c) ? { type: 'command_reject', status: 409, code: 'ENABLE_FAILED', error: 'ENABLE_FAILED', message: 'joint 7 CTRL_MODE readback 2, expected 4', details: { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } } } : null);
      await holdEnable(page);
      // the typed J7 refusal opens the banner with the Gripper (J7) guidance; the banner owns it, so no toast
      await waitTxt(page, '#ms-next', 'Clear the fault, then hold “Enable” to verify the Gripper (J7) settings.').catch(async (e) => { console.error('toasts', await toasts(page), link.sent.slice(-3).map((c) => c.path + JSON.stringify(c.body))); throw e; });
      assert(!(await toasts(page)).some((x) => x.includes('Gripper') || x.includes('CTRL_MODE')), 'no J7 toast while the banner owns it');
      link.hook = (c) => (isEnable(c) ? { type: 'command_reject', status: 409, code: 'ENABLE_FAILED', error: 'ENABLE_FAILED', message: 'motor 3 did not confirm enable' } : null);
      await holdEnable(page);
      await page.waitForFunction(() => [...document.querySelectorAll('#toasts .toast')].some((x) => x.textContent.includes('motor 3 did not confirm enable') && !x.textContent.includes('Gripper')), null, { timeout: 5000 });
      pass('J7 typed failure copy with ctrl_mode_readback_mismatch, generic copy without');
      // a J7 mismatch delivered after the epoch advanced (E-stop / cleared fault meanwhile) is not current evidence
      await page.evaluate(() => msResetScope());
      const staleEpoch = link.epoch;
      link.hook = (c) => (isEnable(c) ? { delayMs: 2500, epoch_id: staleEpoch, type: 'command_reject', status: 409, code: 'ENABLE_FAILED', error: 'ENABLE_FAILED', message: 'joint 7 CTRL_MODE readback 2, expected 4', details: { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } } } : null);
      const toastsBefore = (await toasts(page)).length;
      await holdEnable(page);
      link.epochOffset += 1;
      await page.waitForFunction((e) => S.epoch > e, staleEpoch, { timeout: 3000 });
      await page.waitForFunction(() => S.obs && S.state === 'Idle', null, { timeout: 3000 });
      await sleep(2600); // the delayed reply has arrived
      assert.ok(link.sent.filter(isEnable).length > 0);
      assert.deepEqual(await page.evaluate(() => [msJ7Entry(), msJ7Fault()]), [null, null], 'delayed older-epoch J7 refusal must not create an incident');
      assert.equal((await toasts(page)).slice(toastsBefore).some((x) => x.includes('Gripper (J7)')), false);
      pass('delayed J7 ctrl_mode mismatch stamped with the older epoch is dropped after an epoch advance');
      link.hook = null;
      await context.close(); pages.pop();
    }
    {
      const holder = await openCockpit(browser, portOpen, { width: 1024, lang: 'zh' }); pages.push(holder.context);
      await refuseAndShowBanner(holder.page, holder.link, 'zh');
      await showBanner(holder.page); await shot(holder.page, 'zh-1024-banner');
      const obsr = await openCockpit(browser, portOpen, { width: 1024, lang: 'en' }); pages.push(obsr.context);
      assert.equal(await obsr.page.evaluate(() => document.getElementById('ms-banner').hidden), true, 'field absent, no refusal: no banner');
      // older armd: no observation.motor_settings; the WS refusal still opens L1, which explains and offers copy-details
      await obsr.page.waitForFunction(() => S.bootId && S.obs && S.obs.epoch_id === S.epoch, null, { timeout: 5000 }); // a boot change resets MSR
      await obsr.page.evaluate((r) => msNoteRefusal(r), refusal());
      await waitTxt(obsr.page, '#ms-title', EN.l1);
      await waitTxt(obsr.page, '#ms-why', 'This armd does not report motor settings');
      await waitTxt(obsr.page, '#ms-restore', 'Copy technical details');
      assert.equal(await obsr.page.evaluate(() => [$('ms-restore').disabled, $('ms-reqs').hidden, $('ms-gate-act').hidden].join()), 'false,true,true');
      await obsr.page.click('#ms-restore');
      await obsr.page.waitForFunction(() => $('ms-details-pre').textContent.includes('motor_settings: absent'), null, { timeout: 3000 });
      assert.equal(obsr.link.sent.filter(isRestore).length, 0);
      await showBanner(obsr.page); await shot(obsr.page, 'en-1024-field-absent');
      pass('field absent (older armd): banner explains, primary action copies details, no Restore command');
      await obsr.page.evaluate(() => { msResetScope(); $('ms-details').open = false; });
      obsr.link.detect([2], 0);
      obsr.link.patch = obsr.link.atRest();
      await waitTxt(obsr.page, '#ms-title', EN.l1);
      await waitTxt(obsr.page, '#ms-why', 'Unavailable: Control is required. Tap “Take control”.');
      await waitTxt(obsr.page, '#ms-gate-act', 'Take control');
      pass('field present: mismatch opens L1 without a refusal; observer sees the no-control reason');
      obsr.link.patch = obsr.link.atRest({ 1: 0.4 });
      await waitTxt(obsr.page, '#ms-why', 'Unavailable: J2 is away from rest. Tap “Start recovery”.');
      obsr.link.patch = obsr.link.atRest(); obsr.link.detect([1, 2, 3, 4, 5, 6], 2000); // another client's Restore readbacks
      await obsr.page.waitForFunction(() => document.getElementById('ms-banner').hidden, null, { timeout: 3000 });
      holder.link.patch = obsr.link.patch;
      await holder.page.waitForFunction(() => document.getElementById('ms-banner').hidden, null, { timeout: 3000 });
      pass('field present: server gate wins over the browser estimate; newer ready_to_enable readbacks retire the refusal');
      assert.deepEqual([...holder.errors, ...obsr.errors], []);
    }
    {
      // M3: the action button's label and its click come from one computation. Reported state: successful Restore,
      // another client takes control and moves the arm off rest, arm disarmed. #3: REST refusals from an older epoch.
      for (const c of [pages.pop(), pages.pop()]) await c.close();
      await sleep(3000);
      const { page, link, errors, context } = await openCockpit(browser, portOpen, { width: 1024, lang: 'en' }); pages.push(context);
      const restEpoch = await page.evaluate(() => S.epoch);
      let restReply = null;
      await page.route('**/api/v1/msr_probe', (r) => r.fulfill({ status: 409, contentType: 'application/json', body: JSON.stringify(restReply) }));
      const probe = (reply) => { restReply = reply; return page.evaluate(async () => { msResetScope(); try { await api('/api/v1/msr_probe', {}, { quiet: true }); } catch (_) {} return !!msRefusal(); }); };
      assert.equal(await probe({ ...refusal(), epoch_id: restEpoch - 1 }), false, 'older-epoch REST refusal dropped');
      assert.equal(await probe(refusal()), false, 'REST refusal without epoch_id dropped');
      assert.equal(await probe({ ...refusal(), epoch_id: restEpoch }), true, 'current-epoch REST refusal recorded');
      await page.evaluate(() => msResetScope());
      pass('REST refusals older than the current epoch (or without one) are dropped');
      await refuseAndShowBanner(page, link, 'en');
      link.patch = link.atRest({}, null, true, (o) => { o.safety_state = 'Moving'; });
      await waitTxt(page, '#ms-why', 'Unavailable: Wait for the current operation to finish.');
      assert.equal(await page.evaluate(() => [$('ms-gate-act').hidden, MSR.gateAction === null, $('ms-restore').disabled].join()), 'true,true,true', 'busy: no action button, no click action');
      pass('busy gate: no secondary action and a disabled Restore, with the reason shown');
      link.patch = link.atRest();
      await waitTxt(page, '#ms-next', COPY.en.next);
      link.hook = (cmd) => (isRestore(cmd) ? restoreOk(link, cmd) : null);
      await page.click('#ms-restore'); await page.click('#ms-confirm-ok');
      await waitTxt(page, '#ms-title', EN.ready);
      link.hook = null;
      // Another client force-takes the lease (armd's WS lease protocol) while the arm sits off rest, disarmed.
      const other = new WebSocket(`ws://127.0.0.1:${portOpen}/api/v1/ws`);
      const granted = new Promise((res, rej) => {
        other.addEventListener('message', (ev) => { const m = JSON.parse(String(ev.data)); if (m.type === 'lease_granted') res(m); else if (m.type === 'lease_rejected') rej(new Error(JSON.stringify(m))); });
        other.addEventListener('error', () => rej(new Error('other client WS failed')));
      });
      await new Promise((res) => other.addEventListener('open', res, { once: true }));
      other.send(JSON.stringify({ type: 'acquire_lease', seq: 1, client_id: 'rebot-other-client', force: true }));
      const gen = (await granted).generation;
      const hb = setInterval(() => other.send(JSON.stringify({ type: 'heartbeat', client_id: 'rebot-other-client', generation: gen, epoch_id: link.epoch })), 150);
      link.patch = link.atRest({ 1: 0.4 }, false);
      await waitTxt(page, '#ms-title', 'Motor settings restored.');
      await waitTxt(page, '#ms-gate-act', 'Take control');
      await waitTxt(page, '#ms-result-sub', 'Unavailable: Control is required.');
      assert.equal(await page.evaluate(() => MSR.gateAction && MSR.gateAction.key), 'lease');
      await showBanner(page); await assertNoCover(page); await shot(page, 'en-1024-lease-blocked');
      await page.click('#ms-gate-act');
      await page.waitForSelector('#preempt-modal:not([hidden])', { timeout: 3000 });
      assert.equal(await page.evaluate(() => $('msd').hidden), true, '"Take control" never opens the recovery drawer');
      await page.click('#preempt-cancel');
      clearInterval(hb); other.close();
      pass('restored, another client holds control off rest, disarmed: "Take control" opens the takeover dialog, not the drawer');
      link.patch = link.atRest();
      assert.deepEqual(errors, []);
      await context.close(); pages.pop(); await sleep(3000);
    }
    await idleRestore(browser, portOpen);
    for (const [lang, width] of [['en', 390], ['en', 1024], ['zh', 390], ['zh', 1024]]) await shotSeries(browser, portPin, lang, width);
  } finally {
    for (const c of pages) await c.close().catch(() => {});
    await browser.close();
    await armdPin.stop(); await armdOpen.stop();
  }
  console.log(`ALL PASS (${passed}) screenshots: ${SHOT_DIR}`);
}

main().catch((e) => { console.error('FAIL', e && e.stack ? e.stack : e); process.exit(1); });
