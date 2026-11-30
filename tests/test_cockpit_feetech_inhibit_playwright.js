// Cockpit Feetech position latch banner (T2 milestone B; Playwright against a mock armd with the SO-ARM101 profile).
//
// A routed WebSocket proxy adds the RT owner's additive observation fields (position_inhibits, isolated_axes,
// rt_admission_metrics) to armd's observation frames and answers the recovery Enable (leased WS torque command
// {enable: true}) with production-shaped command_reject frames. Fixture values follow tests/test_feetech_t2_b_owner_recovery.rs
// (observation_wire_shape_bounded_records_and_zero_offset_wrapper_forwarding, recovery_enable_* tests) and
// build_position_inhibit_api_error in src/supervisor/position_inhibit.rs (ApiError.details flattened into the reply, src/api/ws.rs).
// Paths, each in zh at 390 px and en at 1024 px:
// 1. one latched axis (overheat status, torque on away from rest): banner names J2 and the cause, says the other joints hold,
//    lists the recovery prerequisites, recovery Enable is disabled with a reason, on-site recovery is offered, residual-risk text;
// 2. isolated silent servo: banner names J4, excluded from holding, cable/power check; readmission notice when it answers;
// 3. recovery Enable refused: at rest with torque off the hold sends exactly one {enable:true}; a blocking_live_status refusal
//    shows the exact reason in the banner (no toast); sticky status -> on-site drawer, power-cycle steps, support copy;
//    DRIVER_BUSY refusal text; inhibit cleared -> "restored" notice;
// 4. goal-write overrun counter only in the technical details.
// Screenshots go to SHOT_DIR (default: a temp dir).
// Run: RUSTC_WRAPPER= cargo build --bin armd && node tests/test_cockpit_feetech_inhibit_playwright.js
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const SO101 = path.join(ROOT, 'profiles', 'so_arm101.json');
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-cockpit-feetech-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const REST = JSON.parse(fs.readFileSync(SO101, 'utf8')).resting_pose.positions;
const AWAY = [0.2, -0.9, 0.9, 0.3, 0.0, 0.1];

const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function waitFor(fn, { timeoutMs = 10000, label = 'condition' } = {}) {
  const end = Date.now() + timeoutMs;
  for (;;) { const v = await fn(); if (v) return v; if (Date.now() > end) throw new Error(`timeout waiting for ${label}`); await sleep(50); }
}
async function freePort() {
  for (let i = 0; i < 16; i++) {
    const port = await new Promise((resolve, reject) => {
      const srv = net.createServer(); srv.once('error', reject);
      srv.listen(0, '127.0.0.1', () => { const p = srv.address().port; srv.close(() => resolve(p)); });
    });
    if (!FORBIDDEN_PORTS.has(port)) return port;
  }
  throw new Error('no free port');
}

async function startArmd(port) {
  assert(fs.existsSync(ARMD_BIN), `armd binary not found at ${ARMD_BIN} (cargo build --bin armd)`);
  const state = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-feetech-state-'));
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', SO101, '--port', String(port), '--no-operator-auth', '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
    cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(state, 'poses.json'), ARMD_SEQUENCES: path.join(state, 'sequences.json') },
  });
  const logs = []; child.stdout.on('data', (c) => logs.push(String(c))); child.stderr.on('data', (c) => logs.push(String(c)));
  const stop = () => new Promise((resolve) => {
    const done = () => { fs.rmSync(state, { recursive: true, force: true }); resolve(); };
    if (child.exitCode !== null || child.signalCode !== null) { done(); return; }
    const kt = setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000);
    child.once('exit', () => { clearTimeout(kt); done(); });
    child.kill('SIGTERM');
  });
  try {
    await waitFor(async () => { try { return (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok; } catch (_) { return false; } }, { timeoutMs: 15000, label: 'armd up' });
  } catch (e) { await stop(); throw new Error(e.message + '\n' + logs.join('')); }
  return { stop };
}

// --- fixtures (production wire shapes) ---
const entry = (o = {}) => ({ joint: 1, joint_name: 'shoulder_lift', motor_id: 2, reason: 'adverse_status', latched_status_bits: 0x04, live_status_bits: 0x00,
  last_attributable_torque: 'Disabled', sample_age_ms: 12, sample_source: 'authority_read', triggering_release: 42, ...o });
const inhibits = (entries, o = {}) => ({ code: 'FEETECH_POSITION_INHIBITED', entries, recovery_ready: false, blocking_live_status_mask: 0, ...o });
const ISOLATED = [{ joint: 3, joint_name: 'wrist_flex', motor_id: 4, consecutive_clean_misses: 2, last_sample_age_ms: 140, bus_loss_latched: false }];
const METRICS = { overrun_count: 3, admission_limit: 5, max_observed_us: 27700 };
const reject = (req, details, code = 'FEETECH_POSITION_INHIBITED', message) => ({
  type: 'command_reject', request_id: req.request_id, status: 409, code, error: code, message, safety_state: 'Idle', epoch_id: req.epoch_id, ...details });
const BLOCKING_REFUSAL = (req) => reject(req, {
  refusal_kind: 'blocking_live_status', on_site_recovery: true, recovery_action: 'leased_ws_enable', joints: ['shoulder_lift'],
  inhibits: [entry({ live_status_bits: 0x04 })], blocking_live_joints: [{ joint: 1, joint_name: 'shoulder_lift', motor_id: 2, live_status_bits: 0x04 }],
  prerequisites: { disarmed_confirmed: true, at_verified_rest: true, live_status_clear: false },
}, 'FEETECH_POSITION_INHIBITED', 'shoulder_lift still reports a blocking motor fault. Start on-site recovery.');
const BUSY_REFUSAL = (req) => reject(req, {}, 'DRIVER_BUSY', 'driver busy');

async function openCockpit(browser, port, { width, lang }) {
  const ctx = await browser.newContext({ viewport: { width, height: width < 600 ? 844 : 900 }, locale: lang === 'zh' ? 'zh-CN' : 'en-US', hasTouch: width < 600 });
  await ctx.addInitScript((l) => { try { localStorage.setItem('lang', l); } catch (_) {} }, lang);
  const page = await ctx.newPage();
  const pageErrors = [];
  page.on('pageerror', (e) => pageErrors.push(e.message || String(e)));
  await page.route('**/*', (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    return route.continue();
  });
  // link.obs(o) edits each armd observation frame; link.onEnable(req) returns a reply frame (or null to forward).
  const link = { obs: null, onEnable: null, enables: [] };
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    ws.onMessage((raw) => {
      let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
      if (j && j.type === 'command' && j.path === '/api/v1/torque' && j.body && j.body.enable === true) {
        link.enables.push(j);
        const reply = link.onEnable && link.onEnable(j);
        if (reply) { ws.send(JSON.stringify(reply)); return; }
      }
      server.send(raw);
    });
    server.onMessage((raw) => {
      if (link.obs) {
        let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
        if (j && !j.type && Array.isArray(j.positions)) { link.obs(j); ws.send(JSON.stringify(j)); return; }
      }
      ws.send(raw);
    });
  });
  await page.goto(`http://127.0.0.1:${port}/`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.dof > 0 && Array.isArray(S.restTol), null, { timeout: 15000 });
  return { ctx, page, link, pageErrors };
}

const banner = (page) => page.evaluate(() => {
  const b = document.getElementById('pi-banner');
  const vis = (id) => { const el = document.getElementById(id); return !!el && !el.hidden && el.getClientRects().length > 0; };
  return { hidden: b.hidden, ok: b.classList.contains('is-ok'), text: b.innerText, title: document.getElementById('pi-title').textContent,
    enableDisabled: document.getElementById('pi-enable').disabled, why: document.getElementById('pi-why').textContent,
    gate: vis('pi-gate-act') ? document.getElementById('pi-gate-act').textContent : '', onsite: vis('pi-onsite') ? document.getElementById('pi-onsite').textContent : '',
    refusal: vis('pi-refusal') ? document.getElementById('pi-refusal').innerText : '', fault: document.getElementById('fault-msg').classList.contains('show') ? document.getElementById('fault-msg').textContent : '',
    toasts: [...document.querySelectorAll('#toasts > *')].map((x) => x.textContent) };
});
async function shot(page, name) {
  await page.evaluate(() => { const b = document.getElementById('pi-banner'); if (!b.hidden) b.scrollIntoView({ block: 'start' }); });
  await sleep(150);
  const file = path.join(SHOT_DIR, name + '.png');
  await page.screenshot({ path: file });
  log('shot', file);
}
// No toast may cover Stop, E-stop, Enable, the recovery Enable or the status strip.
async function assertToastsClear(page, label) {
  const hits = await page.evaluate(() => {
    const r = (el) => el && el.getClientRects().length ? el.getBoundingClientRect() : null;
    const over = (a, b) => a && b && a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom;
    const keys = ['btn-stop', 'btn-estop', 'btn-enable', 'pi-enable', 'fault-msg'].map((id) => [id, r(document.getElementById(id))]);
    const out = [];
    for (const t of document.querySelectorAll('#toasts > *')) for (const [id, k] of keys) if (over(r(t), k)) out.push(id);
    return out;
  });
  assert.deepEqual(hits, [], `${label}: toast covers ${hits.join(', ')}`);
}

const T = {
  zh: { l1: 'J2 已暂停接收位置指令', heat: 'J2：电机报告过热。', hold: '其余关节正把机械臂保持在当前位置', off: '机械臂未上力，不会运动。', onsite: '开始现场恢复', unavailable: '不可用：机械臂不在收纳位',
    iso: 'J4 无响应，已不参与保持', isoCheck: '检查 J4（电机 ID 4）的线缆和供电', back: 'J4 已恢复应答，重新参与保持', ready: '在收纳位关闭力矩后，长按「使能」恢复。',
    blocking: 'J2 仍报告电机故障。请开始现场恢复。', rawRow: 'J2（电机 ID 2）报告状态 0x04：过热。', notRun: '使能没有执行。', busy: '电机总线忙，未做任何更改。', stuck: '断电重启后 J2 仍报告电机故障。', preface: '先扶住机械臂。断电后电机不再出力，抬起的机械臂会下落。',
    restored: 'J2 已恢复接收位置指令', risk: '17.5 毫秒', short: 'J2 已暂停接收位置指令，见上方横幅。' },
  en: { l1: 'Position commands paused for J2', heat: 'J2: the motor reported overheating.', hold: 'The other joints hold the arm where it is', off: 'The arm is not powered and will not move.', onsite: 'Start on-site recovery', unavailable: 'Unavailable: the arm is not at its rest pose',
    iso: 'J4 does not respond and is excluded from holding', isoCheck: 'Check the cable and power of J4 (motor ID 4)', back: 'J4 answers again and is back in holding', ready: 'At rest with torque off, hold “Enable” to recover.',
    blocking: 'J2 still reports a motor fault. Start on-site recovery.', rawRow: 'J2 (motor ID 2) reports status 0x04: overheating.', notRun: 'Enable did not run.', busy: 'The motor bus was busy and nothing changed.', stuck: 'J2 still reports a motor fault after the power cycle.', preface: 'Support the arm first. The motors stop producing torque when power is cut, and a raised arm can fall.',
    restored: 'Position commands restored for J2', risk: '17.5 ms', short: 'Position commands paused for J2. See the banner above.' },
};

async function holdRecoveryEnable(page) {
  const b = await page.locator('#pi-enable').boundingBox();
  await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2);
  await page.mouse.down(); await sleep(800); await page.mouse.up();
}

async function runCase(browser, port, width, lang) {
  const L = T[lang], tag = `${lang}-${width}`;
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width, lang });
  try {
    // Path 1: one latched axis, torque on away from rest.
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); o.rt_admission_metrics = METRICS; };
    let s = await waitFor(async () => { const v = await banner(page); return !v.hidden && v.title === L.l1 && v.why.includes(L.unavailable) ? v : null; }, { label: `${tag} path1 banner` });
    assert(s.text.includes(L.heat), `${tag}: cause line: ${s.text}`);
    assert(s.text.includes(L.hold), `${tag}: safety line: ${s.text}`);
    assert.equal(s.enableDisabled, true, `${tag}: recovery Enable must be disabled away from rest`);
    assert.equal(s.onsite, L.onsite);
    assert.equal(s.fault, L.short, `${tag}: enable-area short message`);
    assert(!s.text.includes('overrun') && !s.text.includes('27700'), `${tag}: overrun counter must stay in technical details`);
    await page.click('#pi-about summary');
    assert((await page.locator('#pi-about').innerText()).includes(L.risk), `${tag}: residual-risk text`);
    await page.click('#pi-about summary');
    await shot(page, `${tag}-1-latched`);
    // Path 4: technical details carry the overrun counter and raw bits.
    await page.click('#pi-details summary');
    const det = await waitFor(async () => (await page.locator('#pi-details-pre').innerText()) || null, { label: `${tag} details text` });
    assert(det.includes('goal-write overruns: 3 / limit 5, max 27700 µs') && det.includes('latched 0x04') && det.includes('id 2'), `${tag}: details: ${det}`);
    await shot(page, `${tag}-4-details`);
    await page.click('#pi-details summary');

    // Path 2: isolated silent servo (no inhibit), then readmission.
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.isolated_axes = ISOLATED; };
    s = await waitFor(async () => { const v = await banner(page); return !v.hidden && v.title === L.iso ? v : null; }, { label: `${tag} path2 banner` });
    assert(s.text.includes(L.isoCheck), `${tag}: isolated check line: ${s.text}`);
    await shot(page, `${tag}-2-isolated`);
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; };
    s = await waitFor(async () => { const v = await banner(page); return !v.hidden && v.ok && v.title === L.back ? v : null; }, { label: `${tag} readmission` });
    await shot(page, `${tag}-2-readmitted`);

    // Path 3: at rest, torque off, live status clear -> recovery Enable offered; armd refuses with blocking_live_status.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { recovery_ready: true }); };
    s = await waitFor(async () => { const v = await banner(page); return !v.hidden && !v.ok && !v.enableDisabled ? v : null; }, { label: `${tag} recovery ready` });
    assert(s.why.includes(L.ready), `${tag}: ready line: ${s.why}`);
    assert(s.text.includes(L.off), `${tag}: torque-off safety line`);
    await shot(page, `${tag}-3-ready`);
    link.onEnable = BLOCKING_REFUSAL;
    const before = link.enables.length;
    await holdRecoveryEnable(page);
    await waitFor(() => link.enables.length === before + 1, { label: `${tag} one enable` });
    assert.deepEqual(link.enables[before].body, { enable: true }, 'recovery Enable sends no axis mask');
    s = await waitFor(async () => { const v = await banner(page); return v.refusal.includes(L.rawRow) ? v : null; }, { label: `${tag} refusal shown` });
    assert(s.refusal.includes(L.notRun));
    assert(!s.toasts.some((x) => x.includes(L.blocking) || x.includes('FEETECH')), `${tag}: refusal must not be toast-only: ${s.toasts}`);
    await assertToastsClear(page, tag);
    await shot(page, `${tag}-3-refused`);
    // The sticky bit is now in the observation: banner names the blocking joint; on-site drawer with power-cycle steps.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry({ live_status_bits: 0x04 })], { blocking_live_status_mask: 2 }); };
    s = await waitFor(async () => { const v = await banner(page); return v.title === L.blocking && v.enableDisabled ? v : null; }, { label: `${tag} blocking title` });
    await page.click('#pi-onsite');
    assert.equal(await page.locator('#pid .pid-preface').innerText(), L.preface);
    for (let i = 0; i < 5; i++) await page.locator(`#pid-steps input[data-i="${i}"]`).check();
    await waitFor(async () => (await page.locator('#pid-final').innerText()).includes(L.stuck), { label: `${tag} stuck text` });
    assert(await page.locator('#pid-support').isVisible(), `${tag}: support details after the safe steps`);
    await shot(page, `${tag}-3-onsite-stuck`);
    await page.click('#pid-done');
    // Status clears after the power cycle; armd answers DRIVER_BUSY to the next attempt.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { recovery_ready: true }); };
    await waitFor(async () => !(await banner(page)).enableDisabled, { label: `${tag} ready again` });
    link.onEnable = BUSY_REFUSAL;
    await holdRecoveryEnable(page);
    await waitFor(async () => (await banner(page)).refusal.includes(L.busy), { label: `${tag} driver busy text` });
    // Recovery confirmed: armd stops publishing position_inhibits.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = true; };
    s = await waitFor(async () => { const v = await banner(page); return v.ok && v.title === L.restored ? v : null; }, { label: `${tag} restored` });
    assert(!(await page.locator('#pi-flash').isVisible()), `${tag}: no refusal pill on the restored notice`);
    await shot(page, `${tag}-3-restored`);
    assert.deepEqual(pageErrors, [], `${tag}: page errors`);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

(async () => {
  const port = await freePort();
  const armd = await startArmd(port);
  const browser = await chromium.launch();
  let failed = false;
  try {
    for (const [width, lang] of [[390, 'zh'], [1024, 'en'], [390, 'en'], [1024, 'zh']]) {
      try { await runCase(browser, port, width, lang); } catch (e) { failed = true; log(`FAIL ${lang}-${width}: ${e.stack || e}`); }
    }
  } finally { await browser.close(); await armd.stop(); }
  log(`screenshots: ${SHOT_DIR}`);
  if (failed) { log('FAIL test_cockpit_feetech_inhibit_playwright'); process.exit(1); }
  log('PASS test_cockpit_feetech_inhibit_playwright');
})();
