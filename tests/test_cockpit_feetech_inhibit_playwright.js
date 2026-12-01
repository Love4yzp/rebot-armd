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
// COCKPIT_API_DIR=<checkout>/src/api serves that checkout's assembled cockpit (SOFT runs against an older cockpit).
const OLD_PAGE = process.env.COCKPIT_API_DIR ? require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(process.env.COCKPIT_API_DIR) : null;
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
    if (OLD_PAGE && (u.pathname === '/' || u.pathname === '/index.html')) return route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: OLD_PAGE });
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
      // link.onCommand(req) answers any other command (clear_fault in the review cases), or null to forward.
      const other = j && j.type === 'command' && j.path !== '/api/v1/torque' && link.onCommand && link.onCommand(j);
      if (other) { ws.send(JSON.stringify(other)); return; }
      if (j && j.type === 'command' && j.path === '/api/v1/torque' && j.body) {
        link.torque.push(j);
        if (j.body.enable === true) link.enables.push(j);
        const fn = j.body.enable === true ? link.onEnable : link.onDisable;
        const reply = fn && fn(j);
        if (reply === 'drop') return;
        // An array sends several frames in one tick (duplicate terminals, an epoch_sync before the first paint).
        if (Array.isArray(reply)) { for (const f of reply) ws.send(JSON.stringify(f)); return; }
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
    refusal: vis('pi-refusal') ? document.getElementById('pi-refusal').innerText : '', fault: document.getElementById('fault-msg').classList.contains('show') ? document.getElementById('fault-msg-txt').textContent : '',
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
    s = await softUntil(page, (v) => !v.enableDisabled && v.why.includes(L.retry), `${tag} retry after later recovery_ready`).catch(async (e) => { throw new Error(e.message + " :: " + JSON.stringify(await banner(page)) + JSON.stringify(await page.evaluate(() => typeof piRef === 'function' && piRef()))); });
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
    await page.evaluate(() => { if (typeof lgRunChange === 'function') lgRunChange(); else PIX.refusal = null; PIX.notice = null; });
    link.onEnable = BLOCKING_REFUSAL;
    await hold(page, '#btn-enable');
    s = await until(page, (v) => !v.hidden && v.title === L.blocking && v.refusal.includes(L.rawRow), `${tag} refusal without latch observation`);
    noPiToast(s, L, tag);
    await shot(page, `${tag}-5-refused-before-obs`);
    link.onEnable = null;
    // r2-M3: identity from the reply's inhibits: the same latch keeps the refusal. Another latch (A) observed in the same
    // epoch: the refusal's reason (latch B) stays visible, and B cannot block A's recovery Enable.
    link.obs = (o) => { o.positions = REST.slice(); o.is_torqued = false; o.position_inhibits = inhibits([entry()]); };
    await sleep(400);
    assert((await banner(page)).refusal.includes(L.rawRow), `${tag}: refusal kept for the latch it refused`);
    link.obs = (o) => { READY(o); o.position_inhibits.entries[0].triggering_release = 99; };
    s = await until(page, (v) => !v.hidden && v.refusal.includes(L.rawRow) && !v.enableDisabled && v.title !== L.blocking, `${tag} B's reason stays, B does not block A`);
    assert(s.refusal.includes(L.rawRow), `${tag}: refusal for latch B remains visible next to latch A`);
    assert.equal(s.enableDisabled, false, `${tag}: refusal for latch B cannot block latch A`);
    await shot(page, `${tag}-5-b-vs-a`);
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


// Invariant table (cockpit-refusal-ledger-design "Acceptance"): every routing row x both Enable controls x event ordering.
// After the terminal, exactly one visible presentation of the refusal (motor-settings banner, latch refusal, toast, the
// fault line or the PIN dialog), or zero after its specified retirement. With the ledger, each active incident id has
// exactly one visible [data-incident] presentation and repeated renders leave the ledger unchanged. Owner detection
// from the DOM also works on a cockpit without the ledger (SOFT=1 ARMD_BIN=<older armd>).
const FAULT_REFUSAL = (req) => reject(req, {}, 'FAULT_ACTIVE', 'fault active');
const B_REFUSAL = (req) => ({ ...BLOCKING_REFUSAL(req), inhibits: [entry({ live_status_bits: 0x04, triggering_release: 99 })] });
const INV_ROWS = {
  timeout: { reply: TIMEOUT_REPLY, owner: { main: 'ms', latch: 'ms' } },
  j7: { reply: J7_REPLY, owner: { main: 'ms', latch: 'ms' } },
  inhibited: { reply: BLOCKING_REFUSAL, owner: { main: 'pi', latch: 'pi' } },
  busy: { reply: BUSY_REFUSAL, owner: { main: 'toast', latch: 'pi' } },
  fault: { reply: FAULT_REFUSAL, owner: { main: 'toast', latch: 'pi' } }, // no stop on screen: the main control's toast
  generic: { reply: GENERIC_REPLY, owner: { main: 'toast', latch: 'toast' } },
  unknown: { reply: null, owner: { main: 'toast', latch: 'pi' } }, // no reply: command timeout = unknown outcome
};
// Orderings and the expected count after the ordering's last event: epoch advance before the first paint retires
// epoch-scoped (banner) refusals, a driver-generation change retires every entry, a frame without motor_settings none.
const INV_ORDERS = {
  after: { main: true, latch: true }, before: { main: true }, b_vs_a: { main: true, latch: true, pi: true }, a_to_b: { main: true, latch: true, pi: true },
  epoch: { main: true, latch: true }, generation: { main: true, latch: true }, field_gap: { main: true, latch: true },
};
const invExpect = (order, row, owner) => (order === 'generation' ? 0 : order === 'epoch' && owner !== 'toast' && row !== 'unknown' ? 0 : 1);
const MS_GEN = (g) => (o) => { o.motor_settings = { state: 'unknown', restore_gate: 'ready', torque_evidence: 'off', rest_evidence: 'in_envelope', watermark: { driver_generation: g } }; };
const invOwners = (page) => page.evaluate(() => {
  const vis = (e) => !!e && !e.hidden && e.getClientRects().length > 0;
  const o = [];
  if (vis(document.getElementById('ms-banner')) && !document.getElementById('ms-banner').classList.contains('is-ok')) o.push('ms');
  if (vis(document.getElementById('pi-refusal'))) o.push('pi');
  for (const x of document.querySelectorAll('#toasts .toast')) if (/enable|Enable|使能/.test(x.textContent)) o.push('toast');
  const fm = document.getElementById('fault-msg');
  if (fm && fm.dataset.incident && fm.classList.contains('show')) o.push('fault');
  if (vis(document.getElementById('op-modal'))) o.push('pin');
  if (typeof LEDGER === 'undefined') return { o, ids: null };
  const ids = LEDGER.entries.filter((e) => !e.retired).map((e) => ({ id: e.id, owner: e.owner, n: [...document.querySelectorAll('[data-incident]')].filter((x) => x.dataset.incident.split(' ').includes(String(e.id)) && vis(x) && (x.id !== 'fault-msg' || x.classList.contains('show'))).length }));
  const before = JSON.stringify(LEDGER);
  for (let i = 0; i < 3; i++) { renderMotorSettings(); renderPositionInhibit(); renderMsDrawer(); }
  return { o, ids, pure: JSON.stringify(LEDGER) === before };
});
async function runInvariantCase(browser, port, control, row, order) {
  const tag = `en-1024-inv-${control}-${row}-${order}`, R = INV_ROWS[row], owner = R.owner[control], want = invExpect(order, row, owner);
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 1024, lang: 'en' });
  try {
    const gen = order === 'generation' || order === 'field_gap';
    const base = order === 'before' ? (o) => { o.positions = REST.slice(); o.is_torqued = false; } : READY;
    link.obs = (o) => { base(o); if (gen) MS_GEN(1)(o); };
    const btn = control === 'latch' ? '#pi-enable' : '#btn-enable';
    await waitFor(() => page.evaluate(([b, latch]) => { const e = document.querySelector(b); return !!e && !e.disabled && e.getClientRects().length > 0 && (!latch || !document.getElementById('pi-banner').hidden); }, [btn, order !== 'before']), { label: `${tag} control ready` });
    await sleep(gen ? 600 : 300);
    const make = order === 'b_vs_a' && R.reply === BLOCKING_REFUSAL ? B_REFUSAL : R.reply;
    link.onEnable = (req) => {
      const r = make ? make(req) : null, frames = r ? [r] : [];
      if (order === 'after' && r) frames.push(r); // a duplicate terminal cannot reopen or add an incident
      if (order === 'epoch') { frames.push({ type: 'epoch_sync', epoch_id: req.epoch_id + 1 }); link.obs = (o) => { base(o); o.epoch_id += 1; }; }
      return frames.length ? frames : 'drop';
    };
    await page.locator(btn).scrollIntoViewIfNeeded();
    await hold(page, btn);
    await waitFor(() => link.enables.length === 1, { label: `${tag} one enable` });
    if (order !== 'epoch' || want) {
      await waitFor(async () => (await invOwners(page)).o.length > 0, { label: `${tag} an owner`, timeoutMs: 5000 })
        .catch((e) => { if (!SOFT) throw e; softLog(`${tag}: ${e.message}`); });
    }
    if (order === 'before') link.obs = READY;
    if (order === 'a_to_b') link.obs = (o) => { READY(o); o.position_inhibits.entries[0].triggering_release = 99; };
    if (order === 'generation') link.obs = (o) => { base(o); MS_GEN(2)(o); };
    if (order === 'field_gap') link.obs = base; // frames without motor_settings carry no driver generation
    await sleep(700);
    const got = await invOwners(page);
    assert.equal(link.enables.length, 1, `${tag}: one enable command`);
    assert.deepEqual(got.o, want ? [owner] : [], `${tag}: ${want} visible presentation(s), owner ${owner}`);
    if (got.ids) {
      assert.equal(got.ids.length, want, `${tag}: ${want} active incident(s): ${JSON.stringify(got.ids)}`);
      for (const x of got.ids) assert.equal(x.n, 1, `${tag}: incident ${x.id} (${x.owner}) has exactly one visible presentation`);
      assert(got.pure, `${tag}: repeated renders changed the ledger`);
    } else softLog(`${tag}: no incident ledger in this cockpit (id checks skipped)`);
    if (order === 'b_vs_a' && owner === 'pi' && control === 'latch') assert.equal(await page.evaluate(() => document.getElementById('pi-enable').disabled), false, `${tag}: a refusal for latch B cannot block latch A`);
    assert.deepEqual(pageErrors, [], `${tag}: page errors`);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// Reducer-level rows (ledger only): prior Ready receipt, stale presentation callbacks, PIN dialog presentation, fault-line
// routing with a visible stop, epoch before first paint, and render purity.
async function runReducerCase(browser, port) {
  const tag = 'en-1024-reducer';
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 1024, lang: 'en' });
  try {
    link.obs = READY;
    await until(page, (v) => !v.hidden, `${tag} latch`);
    if (!(await page.evaluate(() => typeof LEDGER !== 'undefined'))) { assert.fail(`${tag}: no incident ledger in this cockpit`); return; }
    const settle = async () => { await sleep(250); return invOwners(page); };
    const ok1 = (got, what) => { for (const x of got.ids) assert.equal(x.n, 1, `${tag} ${what}: incident ${x.id} (${x.owner}) presentations`); assert(got.pure, `${tag} ${what}: render purity`); };
    const rep = (code, extra = {}) => ({ type: 'command_reject', status: 409, code, error: code, message: `${code} reply`, epoch_id: S_EPOCH, ...extra });
    let S_EPOCH = await page.evaluate(() => S.epoch);
    const inject = (src, reply) => page.evaluate(([s, r]) => lgInject(s, r).incident, [src, reply]);
    // Prior Ready: a ready receipt, then each motor-settings row replaces it; latch and toast rows keep it (two owners).
    for (const [row, src, reply, replaces] of [['timeout', 'main', rep('MOTOR_TIMEOUT_UNSET'), true], ['j7', 'latch', rep('ENABLE_FAILED', { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } }), true],
      ['inhibited', 'main', rep('FEETECH_POSITION_INHIBITED', { inhibits: [entry()] }), false], ['generic', 'latch', rep('ENABLE_FAILED'), false]]) {
      await page.evaluate(() => { lgRunChange(); document.getElementById('toasts').textContent = ''; });
      const ready = await page.evaluate(() => lgAdd({ owner: 'motor_settings', kind: 'restore', req: lgDispatch('restore'), d: {}, err: null,
        evidence: { phase: 'done', receiptReady: true, joints: [1, 2, 3, 4, 5, 6], res: { 1: 'verified', 2: 'verified', 3: 'verified', 4: 'verified', 5: 'verified', 6: 'verified' }, refused: '', nextGate: '' } }).id);
      const id = await inject(src, reply);
      const got = await settle();
      const active = got.ids.map((x) => x.id).sort((a, b) => a - b);
      assert.deepEqual(active, replaces ? [id] : [ready, id], `${tag} prior-ready ${row}: active incidents`);
      ok1(got, `prior-ready ${row}`);
    }
    // Stale presentation callbacks: the same toast text twice -> the newer incident takes the toast over; the older
    // incident's late end callback cannot retire it; removing the toast retires the newer one.
    await page.evaluate(() => { lgRunChange(); document.getElementById('toasts').textContent = ''; });
    const a = await inject('main', rep('ENABLE_FAILED')); await settle();
    const b = await inject('main', rep('ENABLE_FAILED')); let got = await settle();
    assert.deepEqual(got.ids.map((x) => x.id), [b], `${tag} stale callback: the newer toast incident replaced the older one`);
    await page.evaluate((id) => lgPresentationEnd(id), a); got = await settle();
    assert.deepEqual(got.ids.map((x) => x.id), [b], `${tag} stale callback: a late end of ${a} keeps ${b}`); ok1(got, 'stale callback');
    await page.evaluate(() => { for (const x of document.querySelectorAll('#toasts .toast')) x.remove(); }); got = await settle();
    assert.deepEqual(got.ids, [], `${tag}: toast removal retires its incident`);
    // OPERATOR_REQUIRED: the open PIN dialog is the sole presentation; closing it retires the incident.
    const pin = await page.evaluate((r) => { const e = lgInject('main', r); opRequire('/api/v1/torque', { enable: true }); return e.incident; }, rep('OPERATOR_REQUIRED')); got = await settle();
    assert.deepEqual(got.o, ['pin'], `${tag} pin: dialog only`); assert.deepEqual(got.ids.map((x) => x.id), [pin]); ok1(got, 'pin');
    await page.click('#op-cancel'); got = await settle();
    assert.deepEqual(got.ids, [], `${tag} pin: closing the dialog retires it`);
    // Epoch before the first paint: banner-owned incidents retire in the same task; duplicate terminals add nothing.
    S_EPOCH = await page.evaluate(() => S.epoch);
    const n = await page.evaluate(([r1, r2]) => {
      lgRunChange(); LEDGER.epoch = S.epoch;
      const n0 = LEDGER.entries.length, req = lgDispatch('latch'); lgTerminal(req, r1, rpcError(r1)); lgTerminal(req, r1, rpcError(r1)); lgInject('main', r2);
      lgEpoch(S.epoch + 1); const live = LEDGER.entries.filter((e) => !e.retired).length, added = LEDGER.entries.length - n0; lgRunChange(); LEDGER.epoch = S.epoch; return [added, live];
    }, [rep('FEETECH_POSITION_INHIBITED', { inhibits: [entry()] }), rep('MOTOR_TIMEOUT_UNSET')]);
    assert.deepEqual(n, [2, 0], `${tag}: duplicate terminal adds no entry; epoch before first paint retires both`);
    // A matching visible stop: the main Enable's FAULT_ACTIVE belongs to the fault line, which retires it when it clears.
    link.obs = (o) => { READY(o); o.safety_state = { Fault: { Other: 'TEST' } }; o.fault = { code: 'TEST', message: 'test fault' }; };
    await page.waitForFunction(() => S.state === 'Fault' && document.getElementById('fault-msg').classList.contains('show'), null, { timeout: 5000 });
    S_EPOCH = await page.evaluate(() => S.epoch);
    const fid = await page.evaluate((r) => { lgRunChange(); LEDGER.epoch = S.epoch; return lgInject('main', r).incident; }, rep('FAULT_ACTIVE'));
    got = await settle();
    const vis = await page.evaluate(() => getComputedStyle(document.getElementById('fault-msg')).display !== 'none' && document.getElementById('fault-msg').getClientRects().length > 0);
    assert.deepEqual(got.o, [vis ? 'fault' : 'toast'], `${tag} fault: one owner`); assert.deepEqual(got.ids.map((x) => x.id), [fid]); ok1(got, 'fault');
    link.obs = READY; await page.waitForFunction(() => S.state !== 'Fault', null, { timeout: 5000 }); got = await settle();
    if (vis) assert.deepEqual(got.ids, [], `${tag} fault: retired when the stop clears`);
    assert.deepEqual(pageErrors, []);
    log(`PASS ${tag}`);
  } finally { await ctx.close(); }
}

// Review round 1 (ledger-review1-astra.md): one isolated page per finding; each fails on 052ef8f2.
const rj = (code, epoch, extra = {}) => ({ type: 'command_reject', status: 409, code, error: code, message: `${code} reply`, epoch_id: epoch, ...extra });
const READY_RECEIPT = () => lgAdd({ owner: 'motor_settings', kind: 'restore', req: lgDispatch('restore'), d: {}, err: null,
  evidence: { phase: 'done', receiptReady: true, joints: [1, 2, 3, 4, 5, 6], res: { 1: 'verified', 2: 'verified', 3: 'verified', 4: 'verified', 5: 'verified', 6: 'verified' }, refused: '', nextGate: '' } }).id;
const liveIds = (page) => page.evaluate(() => LEDGER.entries.filter((e) => !e.retired).map((e) => ({ id: e.id, owner: e.owner, kind: e.kind })));
const onePresentation = async (page, tag) => { await sleep(300); const got = await invOwners(page); for (const x of got.ids) assert.equal(x.n, 1, `${tag}: incident ${x.id} (${x.owner}) has one visible presentation`); assert(got.pure, `${tag}: render purity`); };
const BLOCK_B = (epoch, rel) => rj('FEETECH_POSITION_INHIBITED', epoch, { refusal_kind: 'blocking_live_status', inhibits: [entry({ live_status_bits: 0x04, triggering_release: rel })],
  blocking_live_joints: [{ joint: 1, joint_name: 'shoulder_lift', motor_id: 2, live_status_bits: 0x04 }] });
const FAULT_OBS = (state) => (o) => { READY(o); o.safety_state = state; if (typeof state === 'object') o.fault = { code: 'TEST', message: 'test fault' }; };
const REVIEW = {
  // M1: a Ready receipt resolves TIMEOUT refusals only; a typed J7 refusal stays until an Enable verifies J7.
  M1: async (page, link) => {
    link.obs = READY; await sleep(500);
    const r = await page.evaluate(([rep, seed]) => { lgRunChange(); const j = lgInject('main', rep).incident; const ready = (0, eval)(seed)(); return { j, ready }; },
      [rj('ENABLE_FAILED', await page.evaluate(() => S.epoch), { ctrl_mode_readback_mismatch: { joint: 7, expected: 4, observed: 2 } }), `(${READY_RECEIPT})`]);
    assert.deepEqual((await liveIds(page)).map((x) => x.id), [r.j, r.ready], 'M1: the J7 refusal stays next to the Ready receipt');
    await onePresentation(page, 'M1');
    return 'checked';
  },
  // M2: latch A's mask is not latch B's baseline; a torque-off denial of latch A does not gate latch B.
  M2: async (page, link) => {
    link.obs = (o) => { READY(o); o.position_inhibits = inhibits([entry({ live_status_bits: 0x04 })], { blocking_live_status_mask: 2 }); };
    await sleep(500);
    await page.evaluate((rep) => { lgRunChange(); lgInject('main', rep); }, BLOCK_B(await page.evaluate(() => S.epoch), 99));
    link.obs = (o) => { READY(o); o.position_inhibits.entries[0].triggering_release = 99; };
    await sleep(700);
    assert.equal(await page.evaluate(() => piBlocked().blocked), true, 'M2: refusal of latch B still blocks B (its first observation is the baseline)');
    link.obs = (o) => { READY(o); o.position_inhibits.recovery_ready = false; };
    await sleep(500);
    await page.evaluate((rep) => { lgRunChange(); lgInject('latch_off', rep); }, rj('ARM_NOT_AT_RESTING_POSE', await page.evaluate(() => S.epoch)));
    link.obs = (o) => { READY(o); o.is_torqued = true; o.position_inhibits.recovery_ready = false; o.position_inhibits.entries[0].triggering_release = 99; };
    await sleep(700);
    assert.equal(await page.evaluate(() => piAction().gate), 'torque_on', 'M2: a torque-off denial of latch A does not gate latch B');
    return 'checked';
  },
  // M3: a telemetry gap without any frame counts as "not ready" for the matching blocking refusal.
  M3: async (page, link) => {
    link.obs = READY; await sleep(500);
    await page.evaluate((rep) => { lgRunChange(); lgInject('main', rep); }, BLOCK_B(await page.evaluate(() => S.epoch), 42));
    await sleep(300);
    assert.equal(await page.evaluate(() => piBlocked().blocked), true, 'M3: the refusal blocks before the gap');
    link.silent = true; await sleep(900); link.silent = false; await sleep(900);
    assert.equal(await page.evaluate(() => piBlocked().blocked), false, 'M3: after a silent gap and recovery_ready again, the refusal no longer blocks');
    return 'checked';
  },
  // M4: when the retried clear-fault attempt is also a heartbeat refusal, it has one owner.
  M4: async (page, link) => {
    link.obs = READY; await sleep(500);
    let n = 0;
    link.onCommand = (j) => (j.path === '/api/v1/safety/clear_fault' ? (n++, { ...rj('CLEAR_FAULT_REJECTED', j.epoch_id, { message: 'lease heartbeat stale' }), request_id: j.request_id }) : null);
    await page.evaluate(() => { lgRunChange(); return clearFault({ directLease: true }); });
    await sleep(400);
    assert.equal(n, 2, 'M4: one retry');
    assert.deepEqual((await liveIds(page)).map((x) => x.owner), ['toast'], 'M4: the final heartbeat refusal has one owner');
    await onePresentation(page, 'M4');
    return 'checked';
  },
  // M5: a driver-generation change starts the new run at the same frame's epoch, so the next advance retires refusals.
  M5: async (page, link) => {
    link.obs = (o) => { READY(o); MS_GEN(1)(o); }; await sleep(500);
    const retired = await page.evaluate((rep) => {
      S.obs.motor_settings.watermark.driver_generation = 2; msObserve();
      const id = lgInject('main', rep).incident; lgEpoch(S.epoch + 1);
      const r = LEDGER.entries.find((x) => x.id === id).retired; lgRunChange(); return r;
    }, rj('MOTOR_TIMEOUT_UNSET', await page.evaluate(() => S.epoch)));
    assert.equal(retired, 'epoch', 'M5: epoch advance after a generation change retires the refusal');
    return 'checked';
  },
  // M6: a first boot id on a new socket has no continuity with entries of the earlier socket; a frame without boot_id
  // does not stop restart detection on that socket.
  M6: async (page, link) => {
    const rep = rj('MOTOR_TIMEOUT_UNSET', null);
    const fresh = () => waitFor(() => page.evaluate(() => obsFresh() && S.obs && S.obs.boot_id === undefined), { label: 'M6 frames without boot_id', timeoutMs: 15000 });
    // Same socket: frames without boot_id, then with it -> bound on that socket, the refusal of that socket kept.
    link.obs = (o) => { READY(o); delete o.boot_id; };
    await page.evaluate(() => { lgRunChange(); S.bootId = null; S.ws.close(); });
    await sleep(300); await fresh();
    await page.evaluate((r) => lgInject('main', r), rep);
    link.obs = READY; await sleep(600);
    assert(await page.evaluate(() => S.bootId != null && !!msRefusal()), 'M6: boot id bound on the same socket after frames without it; refusal kept');
    // New socket: a refusal recorded on the old socket, the first boot id arrives on the next socket -> retired.
    link.obs = (o) => { READY(o); delete o.boot_id; };
    await page.evaluate(() => { lgRunChange(); S.bootId = null; S.ws.close(); });
    await sleep(300); await fresh();
    await page.evaluate((r) => { lgInject('main', r); S.ws.close(); }, rep); // recorded on the socket that now closes
    link.obs = READY;
    await waitFor(() => page.evaluate(() => S.bootId != null), { label: 'M6 boot id on the new socket', timeoutMs: 15000 });
    assert.equal(await page.evaluate(() => msRefusal()), null, 'M6: the first boot id on a new socket retires old-socket entries');
    return 'checked';
  },
  // M7: the fault-line incident ends with its own presentation: FAULT_ACTIVE -> EStop, and telemetry loss.
  M7: async (page, link) => {
    link.obs = FAULT_OBS({ Fault: { Other: 'TEST' } });
    await page.waitForFunction(() => S.state === 'Fault' && document.getElementById('fault-msg').classList.contains('show'), null, { timeout: 5000 });
    // The status line sits in the telemetry panel: pick the UI mode that displays it.
    await page.evaluate(() => { setUi('expert'); exDiagOpen(true, 'tele'); });
    await page.waitForFunction(() => document.getElementById('fault-msg').getClientRects().length > 0, null, { timeout: 3000 }).catch(() => {});
    const owner = (code) => page.evaluate((r) => { lgRunChange(); const id = lgInject('main', r).incident; return LEDGER.entries.find((x) => x.id === id).owner; }, rj(code, S_EP));
    let S_EP = await page.evaluate(() => S.epoch);
    if ((await owner('FAULT_ACTIVE')) !== 'fault') { assert.fail('M7: status line not visible; ' + await page.evaluate(() => { const o = []; for (let e = document.getElementById('fault-msg'); e && e !== document.body; e = e.parentElement) { const cs = getComputedStyle(e); if (cs.display === 'none' || e.hidden) o.push(`${e.tagName}#${e.id}.${e.className}:${cs.display}`); } return o.join(' < ') + ' ui=' + S.ui + ' w=' + innerWidth; })); return; }
    link.obs = FAULT_OBS('EStop');
    await page.waitForFunction(() => S.state === 'EStop', null, { timeout: 5000 }); await sleep(300);
    assert.deepEqual(await liveIds(page), [], 'M7: FAULT_ACTIVE presentation ends when the stop becomes an E-stop');
    S_EP = await page.evaluate(() => S.epoch);
    assert.equal(await owner('ESTOP_ACTIVE'), 'fault');
    link.silent = true; await sleep(2500);
    assert.deepEqual(await liveIds(page), [], 'M7: telemetry loss ends the fault-line presentation');
    link.silent = false;
    return 'checked';
  },
  // M8: every REST outcome goes through the reducer: abort after dispatch = unknown outcome, HTTP refusal = toast owner.
  M8: async (page, link) => {
    link.obs = READY; await sleep(500);
    await page.route('**/api/v1/ledger_probe_abort', (r) => r.abort());
    await page.route('**/api/v1/ledger_probe_409', (r) => r.fulfill({ status: 409, contentType: 'application/json', body: JSON.stringify({ code: 'PROBE_REFUSED', message: 'probe refused' }) }));
    await page.evaluate(async () => { lgRunChange(); for (const p of ['/api/v1/ledger_probe_abort', '/api/v1/ledger_probe_409']) { try { await api(p, {}); } catch (_) {} } });
    assert.deepEqual((await liveIds(page)).map((x) => `${x.owner}/${x.kind}`), ['toast/unknown', 'toast/refusal'], 'M8: REST outcomes are ledger incidents');
    await onePresentation(page, 'M8');
    return 'checked';
  },
  // m1: clear-fault TORQUE_OFF_WOULD_DROP keeps its localized inline text.
  m1: async (page, link) => {
    link.obs = READY; await sleep(500);
    const d = { joint: 2, position: 0.5, rest: 0.1 };
    link.onCommand = (j) => (j.path === '/api/v1/safety/clear_fault' ? { ...rj('TORQUE_OFF_WOULD_DROP', j.epoch_id, d), request_id: j.request_id } : null);
    const r = await page.evaluate(async (dd) => { await clearFault({ directLease: true }); return { got: $('torque-off-msg').textContent, want: formatTorqueOffWouldDrop({ reply: dd }) }; }, d);
    assert(r.got.includes(r.want), `m1: inline text ${JSON.stringify(r)}`);
    return 'checked';
  },
  // Receipt race: the refusal terminal and a fault-epoch frame in ONE browser task; the receipt is live right before and
  // retired when the task ends (no render can run in between).
  race: async (page, link) => {
    link.obs = READY; await sleep(500);
    link.onEnable = () => 'drop';
    const r = await page.evaluate(async (seed) => {
      lgRunChange(); const ready = (0, eval)(seed)();
      api('/api/v1/torque', { enable: true }, { quiet: true, directLease: true, ledger: 'main' }).catch(() => {});
      await new Promise((res) => { const t0 = Date.now(); const w = () => (pendingCommands.size || Date.now() - t0 > 3000 ? res() : setTimeout(w, 20)); w(); });
      const [rid, pend] = [...pendingCommands][0] || [];
      if (!pend) return { error: 'no pending Enable' };
      const before = LEDGER.entries.some((e) => e.id === ready && !e.retired);
      const ep = S.epoch;
      S.ws.onmessage({ data: JSON.stringify({ type: 'command_reject', request_id: rid, status: 409, code: 'MOTOR_TIMEOUT_UNSET', error: 'MOTOR_TIMEOUT_UNSET', message: 'race', epoch_id: ep, joints: ['shoulder_pan'] }) });
      S.ws.onmessage({ data: JSON.stringify({ type: 'epoch_sync', epoch_id: ep + 1, safety_state: { Fault: { Other: 'RACE' } } }) });
      return { before, after: LEDGER.entries.some((e) => e.id === ready && !e.retired), refusal: LEDGER.entries.some((e) => e.kind === 'timeout') };
    }, `(${READY_RECEIPT})`);
    assert.deepEqual(r, { before: true, after: false, refusal: true }, 'race: receipt live before, retired in the same task as the refusal');
    return 'checked';
  },
  // N1 (M3 key): a telemetry gap under latch A does not mark latch B's refusal not-ready.
  N1: async (page, link) => {
    link.obs = READY; await sleep(500);
    await page.evaluate((rep) => { lgRunChange(); lgInject('main', rep); }, BLOCK_B(await page.evaluate(() => S.epoch), 99));
    link.silent = true; await sleep(900); link.silent = false;
    link.obs = (o) => { READY(o); o.position_inhibits.entries[0].triggering_release = 99; }; await sleep(900);
    assert.equal(await page.evaluate(() => piBlocked().blocked), true, 'N1: a gap under latch A does not release latch B');
    return 'checked';
  },
  // M4: the final attempt after a PIN unlock also has an owner when it is a heartbeat refusal.
  M4pin: async (page, link) => {
    link.obs = READY; await sleep(500);
    let n = 0;
    link.onCommand = (j) => (j.path !== '/api/v1/safety/clear_fault' ? null : { ...rj(n++ ? 'CLEAR_FAULT_REJECTED' : 'OPERATOR_REQUIRED', j.epoch_id, n > 1 ? { message: 'lease heartbeat stale' } : {}), request_id: j.request_id });
    const done = page.evaluate(() => { lgRunChange(); return clearFault({ directLease: true }); });
    await page.waitForSelector('#op-modal:not([hidden])', { timeout: 5000 });
    await page.evaluate(() => closeOperatorModal(true)); await done; await sleep(300);
    assert.equal(n, 2, 'M4pin: one retry after the unlock');
    assert.deepEqual((await liveIds(page)).map((x) => x.owner), ['toast'], 'M4pin: the final heartbeat refusal has one owner');
    await onePresentation(page, 'M4pin');
    return 'checked';
  },
  // N5b: OPERATOR_REQUIRED again on the final attempt after an unlock: the dialog is closed, so a toast owns it.
  N5b: async (page, link) => {
    link.obs = READY; await sleep(500);
    let n = 0;
    link.onCommand = (j) => (j.path !== '/api/v1/safety/clear_fault' ? null : (n++, { ...rj('OPERATOR_REQUIRED', j.epoch_id), request_id: j.request_id }));
    const done = page.evaluate(() => { lgRunChange(); return clearFault({ directLease: true }); });
    await page.waitForSelector('#op-modal:not([hidden])', { timeout: 5000 });
    await page.evaluate(() => closeOperatorModal(true)); await done; await sleep(300);
    assert.equal(n, 2, 'N5b: one retry after the unlock');
    assert.equal(await page.evaluate(() => opIsOpen()), false, 'N5b: nobody reopens the dialog');
    const live = await liveIds(page);
    assert.deepEqual(live.map((x) => x.owner), ['toast'], 'N5b: the final OPERATOR_REQUIRED is owned by a toast');
    await onePresentation(page, 'N5b');
    return 'checked';
  },
  // M6/N3: the first boot binding retires only other sockets' entries; this socket's entries and requests continue.
  M6b: async (page, link) => {
    const rep = rj('MOTOR_TIMEOUT_UNSET', null), gen = rj('ENABLE_FAILED', null);
    const noBoot = () => waitFor(() => page.evaluate(() => obsFresh() && S.obs && S.obs.boot_id === undefined), { label: 'M6b frames without boot_id', timeoutMs: 15000 });
    link.obs = (o) => { READY(o); delete o.boot_id; };
    await page.evaluate(() => { lgRunChange(); S.bootId = null; S.ws.close(); }); await sleep(300); await noBoot();
    await page.evaluate((r) => { window.__old = lgInject('main', r).incident; S.ws.close(); }, rep); await sleep(300); await noBoot();
    await page.evaluate((r) => { window.__cur = lgInject('latch', r).incident; window.__req = lgDispatch('main'); }, rj('FEETECH_POSITION_INHIBITED', null, { inhibits: [entry()] }));
    link.obs = READY;
    await waitFor(() => page.evaluate(() => S.bootId != null), { label: 'M6b boot id', timeoutMs: 15000 });
    const r = await page.evaluate((g) => { const x = lgTerminal(window.__req, g, rpcError(g)); const live = (id) => LEDGER.entries.some((e) => e.id === id && !e.retired);
      return { old: live(window.__old), cur: live(window.__cur), req: !!(x && x.incident && live(x.incident)) }; }, gen);
    assert.deepEqual(r, { old: false, cur: true, req: true }, 'M6b: old socket retired; current-socket entry and request kept');
    return 'checked';
  },
  // M7: a fault-line incident whose line stops being visible is handed to a toast, never left with a hidden owner.
  M7hidden: async (page, link) => {
    link.obs = FAULT_OBS({ Fault: { Other: 'TEST' } });
    await page.waitForFunction(() => S.state === 'Fault', null, { timeout: 5000 });
    await page.evaluate(() => { setUi('expert'); exDiagOpen(true, 'tele'); });
    await page.waitForFunction(() => document.getElementById('fault-msg').getClientRects().length > 0, null, { timeout: 3000 });
    const id = await page.evaluate((r) => { lgRunChange(); return lgInject('main', r).incident; }, rj('FAULT_ACTIVE', await page.evaluate(() => S.epoch)));
    assert.deepEqual((await liveIds(page)).map((x) => x.owner), ['fault'], 'M7hidden: the visible status line owns it');
    // Expert keeps the line under the safety buttons (drawer open or closed); Simple mode leaves it in the expert-only comm card.
    await page.evaluate(() => { exDiagOpen(false); setUi('simple'); }); await sleep(400);
    check(await page.evaluate(() => document.getElementById('fault-msg').getClientRects().length === 0), 'M7hidden: the status line is hidden in Simple mode');
    assert.deepEqual((await liveIds(page)).map((x) => `${x.id}/${x.owner}`), [`${id}/toast`], 'M7hidden: a toast owns it once the line is hidden');
    await onePresentation(page, 'M7hidden');
    return 'checked';
  },
  // M8/N4: a REST transport failure is fenced when the socket was replaced; on the same socket it rethrows with its id.
  M8b: async (page, link) => {
    link.obs = READY; await sleep(500);
    await page.route('**/api/v1/ledger_probe_slow', async (r) => { await sleep(600); r.abort(); });
    const r = await page.evaluate(async () => {
      lgRunChange();
      const p = api('/api/v1/ledger_probe_slow', {}).catch((e) => e); S.ws.close();
      const replaced = await p, n1 = LEDGER.entries.filter((e) => !e.retired).length;
      await new Promise((res) => { const w = () => (obsFresh() ? res() : setTimeout(w, 50)); w(); });
      const same = await api('/api/v1/ledger_probe_slow', {}).catch((e) => e);
      return { replacedIncident: replaced.incident ?? null, n1, sameIncident: same.incident != null && LEDGER.entries.some((e) => e.id === same.incident && !e.retired) };
    });
    assert.deepEqual(r, { replacedIncident: null, n1: 0, sameIncident: true }, 'M8b: replaced socket fenced; same socket rethrows with its incident id');
    return 'checked';
  },
  // N5: the toast owner presents in the same task as the terminal.
  N5: async (page, link) => {
    link.obs = READY; await sleep(500);
    const shown = await page.evaluate((r) => { lgRunChange(); const id = lgInject('main', r).incident; return !!document.querySelector(`#toasts [data-incident="${id}"]`); }, rj('ENABLE_FAILED', null));
    assert.equal(shown, true, 'N5: toast presented synchronously');
    return 'checked';
  },
};
async function runReviewCase(browser, port, id) {
  const tag = `en-1024-review-${id}`;
  const { ctx, page, link, pageErrors } = await openCockpit(browser, port, { width: 1024, lang: 'en' });
  // A case that returns early or skips its assertions fails: every case ends with return 'checked'.
  try { assert.equal(await REVIEW[id](page, link), 'checked', `${tag}: did not run to its end`); assert.deepEqual(pageErrors, [], `${tag}: page errors`); log(`PASS ${tag}`); } finally { await ctx.close(); }
}

(async () => {
  const port = await freePort(), pinPort = await freePort();
  const armd = await startArmd(port), armdPin = await startArmd(pinPort, ['--operator-pin', '123456']);
  const browser = await chromium.launch();
  let failed = false;
  try {
    for (const id of Object.keys(REVIEW)) {
      try { await runReviewCase(browser, port, id); } catch (e) { failed = true; log(`FAIL en-1024-review-${id}: ${e.stack || e}`); }
    }
    if (process.env.ONLY === 'review') throw Object.assign(new Error('ONLY=review'), { only: true });
    for (const [width, lang] of [[390, 'zh'], [1024, 'en'], [390, 'en'], [1024, 'zh']]) {
      try { await runCase(browser, port, width, lang); } catch (e) { failed = true; log(`FAIL ${lang}-${width}: ${e.stack || e}`); }
    }
    for (const [width, lang] of [[390, 'zh'], [1024, 'en']]) {
      try { await runBothBannersCase(browser, port, width, lang); } catch (e) { failed = true; log(`FAIL ${lang}-${width}-both: ${e.stack || e}`); }
    }
    for (const control of ['main', 'latch']) for (const reply of Object.keys(ROUTE)) {
      try { await runRoutingCase(browser, port, control, reply); } catch (e) { failed = true; log(`FAIL en-1024-route-${control}-${reply}: ${e.stack || e}`); }
    }
    for (const control of ['main', 'latch']) for (const row of Object.keys(INV_ROWS)) for (const [order, w] of Object.entries(INV_ORDERS)) {
      if (!w[control] || (w.pi && INV_ROWS[row].owner[control] !== 'pi')) continue;
      try { await runInvariantCase(browser, port, control, row, order); } catch (e) { failed = true; log(`FAIL en-1024-inv-${control}-${row}-${order}: ${e.stack || e}`); }
    }
    try { await runReducerCase(browser, port); } catch (e) { failed = true; log(`FAIL en-1024-reducer: ${e.stack || e}`); }
    try { await runLeaseRaceCase(browser, port); } catch (e) { failed = true; log(`FAIL zh-390-lease-race: ${e.stack || e}`); }
    try { await runPinCase(browser, pinPort); } catch (e) { failed = true; log(`FAIL zh-390-pin: ${e.stack || e}`); }
  } catch (e) { if (!e.only) throw e; } finally { await browser.close(); await armd.stop(); await armdPin.stop(); }
  log(`screenshots: ${SHOT_DIR}`);
  if (softFails) log(`FAIL-ASSERT count: ${softFails}`);
  if (failed || softFails) { log('FAIL test_cockpit_feetech_inhibit_playwright'); process.exit(1); }
  log('PASS test_cockpit_feetech_inhibit_playwright');
})();
