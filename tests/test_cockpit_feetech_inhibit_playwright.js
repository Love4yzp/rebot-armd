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

// SOFT=1 (old-code runs, ARMD_BIN=<armd built from the old cockpit>): failed assertions and waits log FAIL-ASSERT and the
// case continues, so every check of a run is reported.
const SOFT = !!process.env.SOFT;
let softFails = 0;
const strict = require('node:assert/strict');
const softLog = (m) => { softFails++; console.log(`[${new Date().toISOString().slice(11, 23)}] FAIL-ASSERT ${m}`); };
const assert = !SOFT ? strict : Object.assign((c, m) => { if (!c) softLog(m || 'assert'); }, {
  equal: (a, b, m) => { if (a !== b) softLog(`${m || 'equal'}: ${JSON.stringify(a)} !== ${JSON.stringify(b)}`); },
  deepEqual: (a, b, m) => { try { strict.deepEqual(a, b); } catch (_) { softLog(`${m || 'deepEqual'}: ${JSON.stringify(a)}`); } },
  fail: (m) => softLog(m),
});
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

async function startArmd(port, auth = ['--no-operator-auth']) {
  assert(fs.existsSync(ARMD_BIN), `armd binary not found at ${ARMD_BIN} (cargo build --bin armd)`);
  const state = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-feetech-state-'));
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', SO101, '--port', String(port), ...auth, '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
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
// build_position_inhibit_api_error with no blocking rows (src/supervisor/position_inhibit.rs:414 message branch).
const EMPTY_BLOCKING_REFUSAL = (req) => reject(req, {
  refusal_kind: 'blocking_live_status', on_site_recovery: true, recovery_action: 'leased_ws_enable', joints: ['shoulder_lift'], inhibits: [entry()],
  blocking_live_joints: [], prerequisites: { disarmed_confirmed: true, at_verified_rest: true, live_status_clear: false },
}, 'FEETECH_POSITION_INHIBITED', 'The arm still reports a blocking motor fault. Start on-site recovery.');
const REST_REFUSAL = (req) => reject(req, {}, 'ARM_NOT_AT_RESTING_POSE', 'ArmNotAtRestingPose');
// SafeHoldObservation (src/model/safe_hold.rs) with every joint but J2 held.
const SAFE_HOLD = { reason: 'none', writer_sequence: 7, sample_age_ms: 10, sample_valid: true, feedback_sequences: [1, 1, 1, 1, 1, 1], held_axis_mask: 0b111101,
  unheld_axis_mask: 0b000010, torque_evidence: [], thermal_tripped: false, thermal_disable_confirmed: false, bus_loss: false, stop_requested: 0, stop_applied: 0,
  estop_requested: 0, estop_applied: 0, inhibited_axis_mask: 0b10, holding_unconfirmed: true }; // endpoint.rs: set whenever an axis is inhibited or isolated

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
  // link.silent drops armd's observation frames (telemetry loss); link.onDisable answers {enable: false}.
  // fn returning 'drop' swallows the command (no reply: command timeout); link.delayGrant holds lease_granted back (ms).
  const link = { obs: null, onEnable: null, onDisable: null, enables: [], torque: [], silent: false, delayGrant: 0 };
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    ws.onMessage((raw) => {
      let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
      if (j && j.type === 'command' && j.path === '/api/v1/torque' && j.body) {
        link.torque.push(j);
        if (j.body.enable === true) link.enables.push(j);
        const fn = j.body.enable === true ? link.onEnable : link.onDisable;
        const reply = fn && fn(j);
        if (reply === 'drop') return;
        if (reply) { ws.send(JSON.stringify(reply)); return; }
      }
      server.send(raw);
    });
    server.onMessage((raw) => {
      if (link.delayGrant && String(raw).includes('"lease_granted"')) { const d = link.delayGrant; setTimeout(() => ws.send(raw), d); return; }
      if (link.silent) { let j = null; try { j = JSON.parse(String(raw)); } catch (_) {} if (j && !j.type && Array.isArray(j.positions)) return; }
      if (link.obs) {
        let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
        if (j && !j.type && Array.isArray(j.positions)) { link.obs(j); ws.send(JSON.stringify(j)); return; }
      }
      ws.send(raw);
    });
  });
  await page.goto(`http://127.0.0.1:${port}/`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.dof > 0 && Array.isArray(S.restTol), null, { timeout: 15000 })
    .catch((e) => { throw new Error(`${e.message}; page errors: ${pageErrors.join(' | ')}`); });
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
  zh: { l1: 'J2 已暂停接收位置指令', heat: 'J2：电机报告过热。', held: 'J1, J3, J4, J5, J6 正把机械臂保持在当前位置。未保持：J2。', heldIso: 'J1, J3, J5, J6 正把机械臂保持在当前位置。未保持：J2, J4。',
    unconfirmed: '无法确认机械臂是否被保持：扶住机械臂并切断机械臂电源。', restOff: '机械臂报告在收纳位且力矩已关闭。', onsite: '开始现场恢复', offRest: '不可用：机械臂不在收纳位',
    notReady: '不可用：机械臂未确认在收纳位且力矩已关闭。', stale: '不可用：没有最新的电机读数（超过 250 毫秒）。', dStale: '没有最新的电机读数。扶住机械臂，或切断机械臂电源并等待读数。',
    dReady: '验证通过。', iso: 'J4 无响应', isoFix: 'J4 无响应。请检查线缆与供电，然后清除故障。', back: 'J4 已恢复应答，重新参与保持', ready: '在收纳位关闭力矩后，长按「使能」恢复。',
    blocking: 'J2 仍报告电机故障。请开始现场恢复。', armBlocking: '机械臂 仍报告电机故障。请开始现场恢复。', rawRow: 'J2（电机 ID 2）报告状态 0x04：过热。', notRun: '使能没有执行。', busy: '电机总线忙，未做任何更改。',
    stuck: '断电重启后 J2 仍报告电机故障。', preface: '先扶住机械臂。断电后电机不再出力，抬起的机械臂会下落。', restored: 'J2 已恢复接收位置指令',
    risk: '发目标前先检查力矩状态，窗口通常在 ~18 毫秒以内（调度预算 17.5 毫秒），开启视觉时实测最差 ~28 毫秒，始终短于单个 40 毫秒控制周期。若在此期间无告警掉力，该位置指令可能使关节重新上力，且若舵机未保留迹象可能反复发生且无法检测。收到可归因的掉力或阻断电机状态后会锁存该关节，直到在界面显式执行「使能」恢复。夹爪单独报告过载时不会暂停输出。同格式旧回复可能顶替丢失的当次回复。',
    short: 'J2 已暂停接收位置指令，见上方横幅。', settling: 'J3 还在动。等它停下；如果一直在动，检查是否有东西在推机械臂。', evidence: '正在等待新的电机读数。', offRestJ: '不可用：机械臂报告 J2 不在收纳位。', unkH: '结果未知。', unkOff: '机械臂没有回复：不知道力矩是否已关闭。', retry: '机械臂再次报告就绪。长按「使能」重试。', torqueOff: '关闭力矩', torqueRest: '力矩保持开启：机械臂未确认在收纳位。', unlock: '🔒 解锁' },
  en: { l1: 'Position commands paused for J2', heat: 'J2: the motor reported overheating.', held: 'J1, J3, J4, J5, J6 hold the arm where it is. Not held: J2.', heldIso: 'J1, J3, J5, J6 hold the arm where it is. Not held: J2, J4.',
    unconfirmed: 'Cannot confirm the arm is held: support the arm and switch off its power.', restOff: 'The arm reports its rest pose with torque off.', onsite: 'Start on-site recovery', offRest: 'Unavailable: the arm is not at its rest pose',
    notReady: 'Unavailable: the arm has not confirmed its rest pose with torque off.', stale: 'Unavailable: no current motor readings (older than 250 ms).', dStale: 'No current motor readings. Keep the arm supported, or switch off its power and wait for readings.',
    dReady: 'Checks passed.', iso: 'J4 not responding', isoFix: 'No response from J4. Check cable and power, then clear the fault.', back: 'J4 answers again and is back in holding', ready: 'At rest with torque off, hold “Enable” to recover.',
    blocking: 'J2 still reports a motor fault. Start on-site recovery.', armBlocking: 'The arm still reports a motor fault. Start on-site recovery.', rawRow: 'J2 (motor ID 2) reports status 0x04: overheating.', notRun: 'Enable did not run.', busy: 'The motor bus was busy and nothing changed.',
    stuck: 'J2 still reports a motor fault after the power cycle.', preface: 'Support the arm first. The motors stop producing torque when power is cut, and a raised arm can fall.', restored: 'Position commands restored for J2',
    risk: 'Check-before-goal window is normally up to ~18 ms (17.5 ms scheduled allocation), measured worst ~28 ms with vision on, always shorter than one 40 ms control period. A silent drop during that window may be re-energized by that goal and can repeat undetectably. An attributable torque-off or blocking motor status latches the joint until explicit Enable from the UI. The gripper’s overload flag alone does not pause output. A matching late reply can replace a lost current reply.',
    short: 'Position commands paused for J2. See the banner above.', settling: 'J3 is moving. Wait until it stops; if it keeps moving, check that nothing is pushing the arm.', evidence: 'Waiting for fresh motor readings.', offRestJ: 'Unavailable: the arm reports J2 away from its rest pose.', unkH: 'Result unknown.', unkOff: 'No reply from the arm: it is not known whether torque is off.', retry: 'The arm reports ready again. Hold “Enable” to try again.', torqueOff: 'Turn torque off', torqueRest: 'Torque stays on: the arm did not confirm its rest pose.', unlock: '🔒 Unlock' },
};

async function hold(page, sel, mid = null) {
  const b = await page.locator(sel).boundingBox();
  await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2);
  await page.mouse.down(); if (mid) await mid(); await sleep(800); await page.mouse.up();
}
function check(c, m) { if (!c) assert.fail(m); }
const until = (page, pred, label) => waitFor(async () => { const v = await banner(page); return pred(v) ? v : null; }, { label })
  .catch(async (e) => { if (!SOFT) throw e; softLog(e.message); return banner(page); });
const softUntil = until;
const noPiToast = (s, L, tag) => assert(!s.toasts.some((x) => /FEETECH|ARM_NOT_AT/.test(x) || x.includes(L.blocking) || x.includes(L.torqueRest)), `${tag}: refusal must not be toast-only: ${s.toasts}`);
const READY = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { recovery_ready: true }); };

async function runCase(browser, port, width, lang) {
  const L = T[lang], tag = `${lang}-${width}`;
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width, lang });
  const drawerFinal = () => page.locator('#pid-final').innerText();
  try {
    // Path 1: one latched axis, torque on away from rest, SAFE-HOLD reports the other joints held.
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); o.rt_admission_metrics = METRICS; o.safe_hold = SAFE_HOLD; };
    let s = await until(page, (v) => !v.hidden && v.title === L.l1 && v.why.includes(L.offRest), `${tag} path1`);
    assert(s.text.includes(L.heat), `${tag}: cause line`);
    check(s.text.includes(L.unconfirmed) && !s.text.includes(L.held), `${tag}: production SAFE-HOLD (holding_unconfirmed) is not a holding claim: ${s.text}`);
    assert.equal(s.enableDisabled, true); assert.equal(s.onsite, L.onsite); assert.equal(s.fault, L.short);
    assert(!s.text.includes('27700'), `${tag}: overrun counter only in technical details`);
    await page.click('#pi-about summary');
    assert.equal((await page.locator('#pi-about .pi-about-txt').innerText()).trim(), L.risk, `${tag}: residual text exactly as docs`);
    await page.click('#pi-about summary');
    await shot(page, `${tag}-1-latched`);
    await page.click('#pi-details summary');
    const det = await waitFor(async () => (await page.locator('#pi-details-pre').innerText()) || null, { label: `${tag} details` });
    assert(det.includes('goal-write overruns: 3 / limit 5, max 27700 µs') && det.includes('latched 0x04'), `${tag}: details`);
    await page.click('#pi-details summary');
    // B3: no SAFE-HOLD report -> no holding claim; isolated J4 is never counted as held.
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); };
    await until(page, (v) => v.text.includes(L.unconfirmed), `${tag} no safe_hold -> unconfirmed`);
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); o.isolated_axes = ISOLATED; o.safe_hold = { ...SAFE_HOLD, isolated_axis_mask: 0b1000 }; };
    s = await softUntil(page, (v) => v.text.includes(L.isoFix) && v.text.includes(L.unconfirmed) && !v.text.includes(L.heldIso), `${tag} isolated never counted as held`);
    assert(s.text.includes(L.isoFix), `${tag}: isolated line next to the latch`);
    await shot(page, `${tag}-1-latched-isolated`);

    // Path 2: isolated silent servo only, then readmission.
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; o.isolated_axes = ISOLATED; };
    s = await until(page, (v) => !v.hidden && v.title === L.iso, `${tag} path2`);
    assert(s.text.includes(L.isoFix) && s.text.includes(L.unconfirmed), `${tag}: isolated text: ${s.text}`);
    await shot(page, `${tag}-2-isolated`);
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = true; };
    await until(page, (v) => !v.hidden && v.ok && v.title === L.back, `${tag} readmission`);
    await shot(page, `${tag}-2-readmitted`);

    // B1: at rest (angles) with torque off but the owner does not report recovery_ready -> no Enable, no positive result.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { not_ready_reason: 'off_rest', off_rest_joint: 1 }); };
    s = await until(page, (v) => !v.hidden && !v.ok && v.why.includes(L.offRestJ), `${tag} off rest names J2`).catch(async (e) => { const v = await banner(page); throw new Error(e.message + ' :: ' + JSON.stringify({ title: v.title, why: v.why, gate: v.gate })); });
    assert.equal(s.enableDisabled, true, `${tag}: browser rest estimate must not enable recovery`);
    assert(s.text.includes(L.unconfirmed), `${tag}: disarmed without owner evidence is not "will not move"`);
    await page.click('#pi-onsite');
    for (let i = 0; i < 5; i++) await page.locator(`#pid-steps input[data-i="${i}"]`).check();
    check(await page.locator('#pid-final').isVisible(), `${tag}: drawer verification result is visible`);
    assert(!(await drawerFinal()).includes(L.dReady), `${tag}: drawer must not claim ready without recovery_ready`);
    // M2: settling joint published by the owner -> wait text, no on-site guidance.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { not_ready_reason: 'settling', settling_joint: 2 }); };
    s = await softUntil(page, (v) => v.why === L.settling, `${tag} settling wait`).catch(async (e) => { throw new Error(e.message + ' :: ' + JSON.stringify(await banner(page))); });
    check((s.onsite) === (''), `${tag}: no on-site recovery while settling`);
    check((await drawerFinal()) === (L.settling), `${tag}: drawer waits while settling`);
    await shot(page, `${tag}-3-settling`);
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()], { not_ready_reason: 'evidence_pending' }); };
    s = await until(page, (v) => v.why === L.evidence, `${tag} evidence pending wait`);
    assert.equal(s.onsite, '', `${tag}: no on-site recovery while evidence is pending`);
    assert(!s.text.includes(L.settling), `${tag}: evidence_pending makes no motion claim`);
    assert.equal(await drawerFinal(), L.evidence, `${tag}: drawer waits for readings`);
    await shot(page, `${tag}-3-evidence-pending`);
    // B2: 200 ms sample age plus 150 ms without frames is older than 250 ms; missing sample ages are unknown.
    link.obs = (o) => { READY(o); o.feedback_age_ms = o.positions.map(() => 200); };
    await until(page, (v) => !v.enableDisabled, `${tag} 200 ms samples fresh`);
    link.silent = true; await sleep(150);
    s = await banner(page); link.silent = false;
    check(s.why.includes(L.stale), `${tag}: frame age + sample age must be summed: ${s.why}`);
    link.obs = (o) => { READY(o); delete o.feedback_age_ms; };
    await sleep(400);
    s = await banner(page);
    check(s.why.includes(L.stale) && s.enableDisabled, `${tag}: missing sample ages are unknown: ${s.why}`);
    // B2: motor samples older than 250 ms in a recent frame, then telemetry loss: stale guidance, drawer re-rendered.
    link.obs = (o) => { READY(o); o.feedback_age_ms = o.positions.map(() => 400); };
    s = await until(page, (v) => v.why.includes(L.stale) && v.text.includes(L.unconfirmed), `${tag} stale samples`);
    assert.equal(s.enableDisabled, true);
    await waitFor(async () => (await drawerFinal()) === L.dStale, { label: `${tag} drawer stale` });
    link.obs = READY;
    await waitFor(async () => (await drawerFinal()).includes(L.dReady), { label: `${tag} drawer ready on owner evidence` });
    assert(await page.locator('#pid-final').isVisible());
    link.silent = true;
    await sleep(2600);
    s = await banner(page);
    assert(!s.hidden && s.text.includes(L.unconfirmed), `${tag}: banner stays with unconfirmed line on telemetry loss: ${s.hidden} ${s.text}`);
    assert.equal(await drawerFinal(), L.dStale, `${tag}: open drawer re-rendered on telemetry loss`);
    await shot(page, `${tag}-3-telemetry-lost`);
    link.silent = false;
    for (let i = 0; i < 5; i++) await page.locator(`#pid-steps input[data-i="${i}"]`).uncheck();
    await page.click('#pid-done');

    // Path 3: owner-ready -> recovery Enable; M7: the latch disappears during the hold -> nothing is sent.
    s = await until(page, (v) => !v.hidden && !v.enableDisabled && v.why.includes(L.ready), `${tag} ready`);
    assert(s.text.includes(L.restOff), `${tag}: owner-confirmed rest line`);
    await shot(page, `${tag}-3-ready`);
    let before = link.enables.length;
    await hold(page, '#pi-enable', async () => { link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; }; await sleep(300); });
    await sleep(300);
    assert.equal(link.enables.length, before, `${tag}: hold timer must not enable after the latch is gone`);
    link.obs = READY;
    await until(page, (v) => !v.hidden && !v.ok && !v.enableDisabled, `${tag} ready after M7`);
    link.onEnable = BLOCKING_REFUSAL; before = link.enables.length;
    await hold(page, '#pi-enable');
    await waitFor(() => link.enables.length === before + 1, { label: `${tag} one enable` });
    assert.deepEqual(link.enables[before].body, { enable: true }, 'recovery Enable sends no axis mask');
    s = await until(page, (v) => v.refusal.includes(L.rawRow), `${tag} refusal`);
    assert(s.refusal.includes(L.notRun)); noPiToast(s, L, tag); await assertToastsClear(page, tag);
    await shot(page, `${tag}-3-refused`);
    // M4: mask stays 0; owner reports not-ready (power off) then ready again -> retry offered.
    // Power loss: only invalid, stale feedback (mask stays 0 throughout).
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.feedback_valid = false; o.feedback_age_ms = o.positions.map(() => 900); o.position_inhibits = inhibits([entry()], { not_ready_reason: 'feedback_stale' }); };
    await page.waitForFunction(() => S.obs && S.obs.feedback_valid === false, null, { timeout: 5000 });
    await sleep(200);
    assert((await banner(page)).enableDisabled, `${tag}: not ready during power cycle`);
    link.obs = READY;
    s = await softUntil(page, (v) => !v.enableDisabled && v.why.includes(L.retry), `${tag} retry after later recovery_ready`).catch(async (e) => { throw new Error(e.message + " :: " + JSON.stringify(await banner(page)) + JSON.stringify(await page.evaluate(() => PIX.refusal && { stale: PIX.refusal.stale, saw: PIX.refusal.sawNotReady, kind: PIX.refusal.kind }))); });
    // Sticky bit in the observation -> on-site drawer with power-cycle steps and support details.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry({ live_status_bits: 0x04 })], { blocking_live_status_mask: 2 }); };
    await until(page, (v) => v.title === L.blocking && v.enableDisabled, `${tag} blocking title`);
    await page.click('#pi-onsite');
    assert.equal(await page.locator('#pid .pid-preface').innerText(), L.preface);
    for (let i = 0; i < 5; i++) await page.locator(`#pid-steps input[data-i="${i}"]`).check();
    await waitFor(async () => (await drawerFinal()).includes(L.stuck), { label: `${tag} stuck` });
    assert(await page.locator('#pid-support').isVisible());
    await shot(page, `${tag}-3-onsite-stuck`);
    await page.click('#pid-done');
    // M6: a blocking refusal without joint rows still blocks, also with every checklist box ticked.
    link.obs = READY;
    await until(page, (v) => !v.hidden && !v.ok && !v.enableDisabled, `${tag} ready again`);
    link.onEnable = EMPTY_BLOCKING_REFUSAL;
    await hold(page, '#pi-enable');
    s = await until(page, (v) => v.title === L.armBlocking && v.refusal.includes(L.notRun), `${tag} empty blocking refusal`);
    await sleep(300);
    s = await banner(page);
    assert.equal(s.enableDisabled, true, `${tag}: empty blocking list is not clear (checklist ticked)`);
    await shot(page, `${tag}-3-refused-no-rows`);
    // Restored when armd stops publishing the latch.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; };
    await until(page, (v) => v.ok && v.title === L.restored, `${tag} restored`);
    assert(!(await page.locator('#pi-flash').isVisible()));
    await shot(page, `${tag}-3-restored`);
    // DRIVER_BUSY refusal.
    link.obs = READY;
    await until(page, (v) => !v.hidden && !v.ok && !v.enableDisabled, `${tag} ready for busy`);
    link.onEnable = BUSY_REFUSAL;
    await hold(page, '#pi-enable');
    await until(page, (v) => v.refusal.includes(L.busy), `${tag} driver busy`);

    // M4: label "Turn torque off"; the state changes before the click -> the click does nothing.
    link.onEnable = null;
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); };
    await until(page, (v) => v.gate === L.torqueOff, `${tag} torque-off label`);
    const t0 = link.torque.length;
    link.obs = (o) => { o.positions = AWAY.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()]); };
    await page.evaluate((away) => { S.obs = { ...S.obs, positions: away, is_torqued: false }; document.getElementById('pi-gate-act').click(); }, AWAY);
    await sleep(200);
    assert.equal(await page.locator('#pid').isHidden(), true, `${tag}: click must not run a different action than its label`);
    assert.equal(link.torque.length, t0, `${tag}: no torque command from a stale label`);
    // Turn torque off refused (ARM_NOT_AT_RESTING_POSE) -> banner, not a toast.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]); };
    await until(page, (v) => v.gate === L.torqueOff, `${tag} torque-off label again`);
    link.onDisable = () => 'drop';
    await page.click('#pi-gate-act');
    s = await softUntil(page, (v) => v.refusal.includes(L.unkH) && v.refusal.includes(L.unkOff), `${tag} torque-off timeout outcome unknown`);
    check(!s.refusal.includes(L.torqueRest) && !s.refusal.includes(L.notRun), `${tag}: timeout is not a refusal: ${s.refusal}`);
    await shot(page, `${tag}-5-torque-off-timeout`);
    await until(page, (v) => v.gate === L.torqueOff, `${tag} torque-off label after timeout`);
    link.onDisable = REST_REFUSAL;
    await page.click('#pi-gate-act');
    s = await until(page, (v) => v.refusal.includes(L.torqueRest) && v.onsite === L.onsite && !v.gate && v.why.includes(L.notReady), `${tag} torque-off refusal in banner`);
    noPiToast(s, L, tag);
    await shot(page, `${tag}-5-torque-off-refused`);
    link.onDisable = null;
    // M5: a refusal before any latch observation still opens the banner (main Enable switch).
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; };
    await until(page, (v) => v.hidden || v.ok, `${tag} clean`);
    await page.evaluate(() => { PIX.refusal = null; PIX.notice = null; });
    link.onEnable = BLOCKING_REFUSAL;
    await hold(page, '#btn-enable');
    s = await until(page, (v) => !v.hidden && v.title === L.blocking && v.refusal.includes(L.rawRow), `${tag} refusal without latch observation`);
    noPiToast(s, L, tag);
    await shot(page, `${tag}-5-refused-before-obs`);
    link.onEnable = null;
    // r2-M3: identity from the reply's inhibits: the same latch keeps the refusal, another latch in the same epoch drops it.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()]); };
    await sleep(400);
    assert((await banner(page)).refusal.includes(L.rawRow), `${tag}: refusal kept for the latch it refused`);
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry({ triggering_release: 99 })]); };
    await until(page, (v) => !v.hidden && !v.refusal, `${tag} refusal dropped for another latch in the same epoch`);
    // M3: a refusal from another epoch / latch never governs a new latch.
    link.obs = (o) => { READY(o); o.position_inhibits.entries[0].triggering_release = 43; o.epoch_id += 1; };
    s = await softUntil(page, (v) => !v.hidden && !v.refusal && !v.enableDisabled, `${tag} refusal dropped for new epoch/latch`);
    assert.deepEqual(pageErrors, [], `${tag}: page errors`);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// M7: the latch clears while the lease is being acquired after the hold -> no Enable is sent.
async function runLeaseRaceCase(browser, port) {
  const tag = 'zh-390-lease-race';
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 390, lang: 'zh' });
  try {
    link.obs = READY;
    await until(page, (v) => !v.hidden && !v.enableDisabled, `${tag} ready`);
    assert.equal(await page.evaluate(() => S.leaseGeneration), null, `${tag}: starts without control`);
    link.delayGrant = 700; link.onEnable = BLOCKING_REFUSAL;
    await hold(page, '#pi-enable');
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; };
    await sleep(1500);
    check((link.enables.length) === (0), `${tag}: Enable sent after the latch cleared during lease acquisition`);
    assert.deepEqual(pageErrors, []);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// m9: PIN-locked recovery: cancel, unlock, then exactly one torque command after a new deliberate hold.
async function runPinCase(browser, port) {
  const L = T.zh, tag = 'zh-390-pin';
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 390, lang: 'zh' });
  try {
    link.obs = READY;
    await until(page, (v) => !v.hidden && v.gate === L.unlock && v.enableDisabled, `${tag} pin gate`);
    await shot(page, `${tag}-locked`);
    await page.click('#pi-gate-act');
    await page.waitForSelector('#op-modal:not([hidden])');
    await page.click('#op-cancel');
    await page.waitForSelector('#op-modal', { state: 'hidden' });
    assert.equal(link.torque.length, 0, `${tag}: cancel sends nothing`);
    await page.click('#pi-gate-act');
    await page.waitForSelector('#op-modal:not([hidden])');
    await page.fill('#op-pin', '123456');
    await page.click('#op-unlock');
    await page.waitForSelector('#op-modal', { state: 'hidden' });
    await until(page, (v) => !v.enableDisabled, `${tag} unlocked`);
    await sleep(500);
    assert.equal(link.torque.length, 0, `${tag}: unlock alone sends no torque command`);
    link.onEnable = BLOCKING_REFUSAL;
    await hold(page, '#pi-enable');
    await until(page, (v) => v.refusal.includes(L.rawRow), `${tag} refusal after hold`);
    await sleep(500);
    assert.equal(link.torque.length, 1, `${tag}: exactly one torque command`);
    assert.deepEqual(pageErrors, []);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// Both L1 banners at once (Feetech position latch + motor-settings mismatch): each is visible, they do not overlap each
// other, and neither covers Stop, E-stop, Enable or the status line (#fault-msg).
async function runBothBannersCase(browser, port, width, lang) {
  const T_SHORT = { zh: T.zh.short, en: T.en.short }, MS_L1 = { zh: '电机设置异常，机械臂无法使能', en: 'Motor settings prevent enabling' };
  const tag = `${lang}-${width}-both`;
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width, lang });
  try {
    link.obs = (o) => {
      o.positions = AWAY.slice(); o.is_torqued = true; o.position_inhibits = inhibits([entry()]);
      const at = Math.floor(o.timestamp * 1000);
      o.motor_settings = { state: 'mismatch', restore_gate: 'ready',
        rows: [{ joint: 2, register: 'TIMEOUT', expected: 2000, observed: 0, status: 'mismatch' }],
        watermark: { driver_generation: 1, oldest_sample_uptime_ms: at, last_sample_uptime_ms: at, last_mismatch_uptime_ms: at, first_seen_uptime_ms: at } };
    };
    // Required on screen: both banners and the three controls. The status line and lease line only exist in some layouts;
    // when they are displayed they are checked too.
    const need = ['pi-banner', 'ms-banner', 'btn-stop', 'btn-estop', 'btn-enable'], opt = ['fault-msg', 'lease-status'];
    const rects = await waitFor(() => page.evaluate(([need, opt]) => {
      const box = (id) => { const e = document.getElementById(id); if (!e || e.hidden || !e.getClientRects().length) return null; const b = e.getBoundingClientRect(); return { x: b.left + scrollX, y: b.top + scrollY, w: b.width, h: b.height }; };
      const r = {};
      for (const id of need) { r[id] = box(id); if (!r[id]) return null; }
      for (const id of opt) { const b = box(id); if (b) r[id] = b; }
      return r;
    }, [need, opt]), { label: `${tag} both banners visible` });
    const hit = (a, b) => a.x < b.x + b.w - 0.5 && b.x < a.x + a.w - 0.5 && a.y < b.y + b.h - 0.5 && b.y < a.y + a.h - 0.5;
    for (const ban of ['pi-banner', 'ms-banner']) {
      assert(rects[ban].h > 0 && rects[ban].w > 0, `${tag}: #${ban} has a size`);
      for (const other of Object.keys(rects)) if (other !== ban) assert(!hit(rects[ban], rects[other]), `${tag}: #${ban} overlaps #${other}: ${JSON.stringify([rects[ban], rects[other]])}`);
    }
    // The status line carries both short texts (shown or not in this layout).
    const fm = await page.evaluate(() => { const e = document.getElementById('fault-msg'); return { show: e.classList.contains('show'), text: e.textContent }; });
    assert(fm.show && fm.text.includes(T_SHORT[lang]) && fm.text.includes(MS_L1[lang]), `${tag}: status line has both short texts: ${JSON.stringify(fm)}`);
    await shot(page, `${tag}`);
    assert.deepEqual(pageErrors, []);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// Refusal routing from the real Enable controls (main Enable and the latch banner's Enable): MOTOR_TIMEOUT_UNSET and a
// typed J7 ENABLE_FAILED belong to the motor-settings banner only (no latch refusal, no toast).
const TIMEOUT_REPLY = (req) => reject(req, {
  recovery_action: 'restore_motor_settings', joints: ['shoulder_pan', 'shoulder_lift'],
  expected: { shoulder_pan: 2000, shoulder_lift: 2000 }, observed: { shoulder_pan: 0, shoulder_lift: 0 },
}, 'MOTOR_TIMEOUT_UNSET', 'joint 2 TIMEOUT readback mismatch: expected 2000 counts, observed 0 counts');
const J7_REPLY = (req) => reject(req, { details: { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } } },
  'ENABLE_FAILED', 'joint 7 CTRL_MODE readback 2, expected 4');
const GENERIC_REPLY = (req) => reject(req, {}, 'ENABLE_FAILED', 'motor 3 did not confirm enable');
const ROUTE = {
  timeout: { reply: TIMEOUT_REPLY, owner: { main: 'ms', latch: 'ms' } },
  j7: { reply: J7_REPLY, owner: { main: 'ms', latch: 'ms' } },
  inhibited: { reply: BLOCKING_REFUSAL, owner: { main: 'pi', latch: 'pi' } },
  busy: { reply: BUSY_REFUSAL, owner: { main: 'toast', latch: 'pi' } }, // the latch banner owns busy only for its own Enable
  generic: { reply: GENERIC_REPLY, owner: { main: 'toast', latch: 'toast' } },
};
// Invariant: each refusal of each Enable control has exactly one visible owner (motor-settings banner, latch refusal or toast).
async function runRoutingCase(browser, port, control, replyName) {
  const tag = `en-1024-route-${control}-${replyName}`, want = ROUTE[replyName].owner[control];
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 1024, lang: 'en' });
  try {
    const latch = control === 'latch';
    link.obs = READY; // a latch is on screen for both controls, so ownership conflicts are exercised
    const btn = latch ? '#pi-enable' : '#btn-enable';
    await waitFor(() => page.evaluate((b) => { const e = document.querySelector(b); return !!e && !e.disabled && e.getClientRects().length > 0 && !document.getElementById('pi-banner').hidden; }, btn), { label: `${tag} control ready` });
    link.onEnable = ROUTE[replyName].reply;
    await sleep(400);
    await page.locator(btn).scrollIntoViewIfNeeded();
    await hold(page, btn);
    const owners = () => page.evaluate(() => {
      const vis = (id) => { const e = document.getElementById(id); return !!e && !e.hidden && e.getClientRects().length > 0; };
      const o = [];
      if (vis('ms-banner')) o.push('ms');
      if (vis('pi-refusal')) o.push('pi');
      if ([...document.querySelectorAll('#toasts .toast')].some((x) => /enable|Enable|使能/.test(x.textContent))) o.push('toast');
      return o;
    });
    const got = await waitFor(async () => { const o = await owners(); return o.length ? o : null; }, { label: `${tag} an owner` });
    await sleep(600);
    const final = await owners();
    assert.equal(link.enables.length, 1, `${tag}: one enable command`);
    assert.deepEqual(final, [want], `${tag}: exactly one owner (${want}); first ${JSON.stringify(got)}, then ${JSON.stringify(final)}`);
    if (replyName === 'j7') assert((await page.locator('#ms-next').innerText()).includes('Gripper (J7)'), `${tag}: J7 guidance`);
    assert.deepEqual(pageErrors, []);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

(async () => {
  const port = await freePort(), pinPort = await freePort();
  const armd = await startArmd(port), armdPin = await startArmd(pinPort, ['--operator-pin', '123456']);
  const browser = await chromium.launch();
  let failed = false;
  try {
    for (const [width, lang] of [[390, 'zh'], [1024, 'en'], [390, 'en'], [1024, 'zh']]) {
      try { await runCase(browser, port, width, lang); } catch (e) { failed = true; log(`FAIL ${lang}-${width}: ${e.stack || e}`); }
    }
    for (const [width, lang] of [[390, 'zh'], [1024, 'en']]) {
      try { await runBothBannersCase(browser, port, width, lang); } catch (e) { failed = true; log(`FAIL ${lang}-${width}-both: ${e.stack || e}`); }
    }
    for (const control of ['main', 'latch']) for (const reply of Object.keys(ROUTE)) {
      try { await runRoutingCase(browser, port, control, reply); } catch (e) { failed = true; log(`FAIL en-1024-route-${control}-${reply}: ${e.stack || e}`); }
    }
    try { await runLeaseRaceCase(browser, port); } catch (e) { failed = true; log(`FAIL zh-390-lease-race: ${e.stack || e}`); }
    try { await runPinCase(browser, pinPort); } catch (e) { failed = true; log(`FAIL zh-390-pin: ${e.stack || e}`); }
  } finally { await browser.close(); await armd.stop(); await armdPin.stop(); }
  log(`screenshots: ${SHOT_DIR}`);
  if (softFails) log(`FAIL-ASSERT count: ${softFails}`);
  if (failed || softFails) { log('FAIL test_cockpit_feetech_inhibit_playwright'); process.exit(1); }
  log('PASS test_cockpit_feetech_inhibit_playwright');
})();
