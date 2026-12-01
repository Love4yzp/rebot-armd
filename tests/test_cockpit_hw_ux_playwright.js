// Cockpit fixes from the 2026-12-01 real-arm session (B601-DM) and the hardware-assumption audit, Playwright against
// `armd --follower mock` through a routed WebSocket proxy that patches observations:
// 1. gripper stream: a stick-slip J7 trace (velocity 0.04..0.52 rad/s, samples < 0.05 after 1.2 s, position tracking)
//    is not a stall; a jaw that makes no progress is; reaching |err| < 0.015 ends it;
// 2. preset: a 0.02 rad/s sample after 1.1 s while armd reports Moving + a running action keeps presetRunning, a held
//    jog sends nothing; armd's terminal ends it;
// 3. hand-eye capture: frozen joints (feedback_valid false, ages 2 s, zero velocity, fresh receipt) disable capture
//    with the reason shown and save no sample;
// 4. wizard settle: invalid feedback shows stale (not motion) and ends FEEDBACK_STALE; still positions settle;
// 5. ENABLE_FAILED raw armd text: user sentence (cause + action) in the banner, raw text under technical details
//    (en/zh, 1024 and 390 px);
// 6. gripper panel with another lease holder / torque off: Check zero, Check and store, Calibrate empty gripper disabled with reason;
// 7. zh: boot-check state translated;
// 8. 3D legend saved-pose marker; zh 390 px video hint; supply-load label legible on the 3D view.
// Screenshots go to SHOT_DIR (default: a temp dir). Run: cargo build --bin armd && node tests/test_cockpit_hw_ux_playwright.js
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
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-cockpit-hwux-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PAGE = assemble(path.join(ROOT, 'src', 'api'));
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
  const state = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-hwux-state-'));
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
  // readbacks (observed 2000), stamped with armd uptime; a match row ages out after 6 s; a new epoch drops all rows.
  link.rows = [null, null, null, null, null, null]; link.rowsEpoch = null; link.fail = null;
  link.detect = (joints, observed) => {
    const at = link.ts + 1;
    if (link.rowsEpoch !== link.epoch) { link.rows = link.rows.map(() => null); link.rowsEpoch = link.epoch; }
    for (const j of joints) link.rows[j - 1] = { observed, at };
    return at;
  };
  link.msFor = (o, dq) => {
    const now = Math.floor(o.timestamp * 1000);
    if (link.rowsEpoch !== o.epoch_id) { link.rows = link.rows.map(() => null); link.rowsEpoch = o.epoch_id; }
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


const RAW_ENABLE = 'Enable failed [J1:unheld(no_mode),J2:unheld(no_fresh_fb),J3:unheld(no_fresh_fb),J4:unheld(no_fresh_fb),J5:unheld(no_fresh_fb),J6:unheld(no_fresh_fb)]: Hardware fault: mapping range check unverified before budgeted enable';
const txt = (page, sel) => page.evaluate((s) => { const e = document.querySelector(s); return e && !e.hidden && e.getClientRects().length ? e.textContent.trim() : null; }, sel);
const waitFor = (page, fn, arg, timeout = 5000, what = 'condition') => page.waitForFunction(fn, arg, { timeout }).catch(async (e) => { throw new Error(`${what}: ${e.message.split('\n')[0]}`); });
async function shot(page, name) { const f = path.join(SHOT_DIR, name + '.png'); await page.screenshot({ path: f, fullPage: false }); log('screenshot', f); }
async function holdEnable(page) {
  await sleep(400);
  await page.locator('#btn-enable').scrollIntoViewIfNeeded();
  const b = await page.locator('#btn-enable').boundingBox();
  await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2);
  await page.mouse.down(); await sleep(750); await page.mouse.up();
}

// 1. gripper stream end: drive gripStreamStalled() with a sampled J7 trace, one sample per 100 ms
async function testGripStickSlip(page) {
  const r = await page.evaluate(async () => {
    const wait = (ms) => new Promise((res) => setTimeout(res, ms));
    const run = async (trace) => {
      const start = S.obs.positions[GRIP];
      S.grip = gripFrac(trace.target(start)); S.gripCmdAt = Date.now();
      GRIP_HIST.length = 0;
      const out = [];
      for (let k = 0; k < trace.n; k++) {
        const pos = S.obs.positions.slice(); pos[GRIP] = trace.pos(start, k);
        S.obsAt = Date.now();
        out.push({ k, t: Date.now() - S.gripCmdAt, v: trace.vel(k), err: Math.abs(gripRad() - pos[GRIP]), stalled: gripStreamStalled(pos) });
        await wait(100);
      }
      S.gripCmdAt = 0; GRIP_HIST.length = 0; S.grip = gripFrac(S.obs.positions[GRIP]);
      return out;
    };
    const span = Math.abs(CFG.gripOpen - CFG.gripClosed), dir = Math.sign(CFG.gripOpen - CFG.gripClosed);
    // stick-slip: the jaw tracks a slow command, 0.012 rad per 100 ms, velocity samples jitter 0.04..0.52 rad/s
    const jitter = [0.04, 0.52, 0.03, 0.31, 0.04, 0.45, 0.02, 0.12, 0.04, 0.5];
    const slip = await run({ n: 30, target: (s) => s + dir * 0.4, pos: (s, k) => s + dir * Math.min(0.4, 0.012 * k), vel: (k) => jitter[k % jitter.length] });
    const blocked = await run({ n: 30, target: (s) => s + dir * 0.3, pos: (s, k) => s + dir * Math.min(0.05, 0.012 * k), vel: () => 0 });
    const reached = await run({ n: 25, target: (s) => s + dir * 0.1, pos: (s, k) => s + dir * Math.min(0.095, 0.02 * k), vel: () => 0 });
    return { span, slip, blocked, reached };
  });
  const oldRule = r.slip.filter((x) => x.t > 1200 && Math.abs(x.v) < 0.05);
  assert(oldRule.length > 0, 'the trace has samples the old rule called a stall');
  assert(r.slip.every((x) => !x.stalled), `stick-slip trace never stalls: ${JSON.stringify(r.slip.filter((x) => x.stalled))}`);
  assert(r.slip.slice(-1)[0].err > 0.015, 'stream still active (|err| above 0.015) at the end of the stick-slip trace');
  const firstStall = r.blocked.find((x) => x.stalled);
  assert(firstStall && firstStall.t > 1200 && firstStall.t < 2700, `blocked jaw stalls after 1.2 s + window: ${JSON.stringify(firstStall)}`);
  assert(r.reached.every((x) => !x.stalled) && r.reached.slice(-1)[0].err < 0.015, 'reached target ends as done, not stalled');
  pass(`gripper stick-slip: ${oldRule.length} samples |v7|<0.05 after 1.2 s, no stall while the position tracks; blocked jaw stalls at ${firstStall.t} ms; reached ends below 0.015 rad`);
}

// 2. preset kept while armd reports Moving + a running action; a held jog sends nothing; armd's terminal ends it
async function testPresetSlowSample(page, link) {
  await holdEnable(page);
  await waitFor(page, () => S.leaseGeneration != null && S.obs && S.obs.is_torqued, null, 6000, 'enabled with control');
  let actionState = 'running', moving = true;
  link.patch = (o) => {
    o.velocities = o.velocities.map(() => 0.02);
    if (moving) o.safety_state = 'Moving';
    o.action = { id: 991, kind: 'preset', state: actionState };
  };
  await page.evaluate(() => { S.presetRunning = true; S.preset = { name: 'home', until: Date.now() + 15000, startedAt: Date.now() - 1100 }; });
  const sent0 = link.sent.length;
  await page.keyboard.down('KeyW');
  await sleep(1500);
  await page.keyboard.up('KeyW');
  const st = await page.evaluate(() => ({ running: S.presetRunning, state: S.state }));
  const jog = link.sent.slice(sent0).filter((c) => /servo|jog|cart/.test(String(c.path || c.cmd || c.op || JSON.stringify(c))));
  assert.equal(st.running, true, `presetRunning kept while armd reports ${st.state} + running action`);
  assert.deepEqual(jog, [], `held jog sends nothing during the preset: ${JSON.stringify(jog).slice(0, 300)}`);
  actionState = 'done'; moving = false;
  await waitFor(page, () => !S.presetRunning, null, 3000, 'preset ends on armd terminal');
  link.patch = null;
  pass('preset: 0.02 rad/s samples after 1.1 s with Moving + running action keep presetRunning; held KeyW sent 0 motion commands; terminal ends it');
}

// 3. hand-eye capture with frozen joints
async function testHandEyeFrozen(page, link, lang) {
  link.patch = (o) => { o.feedback_valid = false; o.feedback_age_ms = o.positions.map(() => 2000); o.velocities = o.velocities.map(() => 0); };
  await sleep(300);
  const r = await page.evaluate(async () => {
    const n0 = CAL.samples.length;
    calRender();
    const cap = $('calib-cap'), why = $('calib-cap-why');
    const before = { disabled: cap.disabled, why: why.hidden ? null : why.textContent };
    await calCapture();
    return { ...before, added: CAL.samples.length - n0 };
  });
  assert.equal(r.disabled, true, 'capture disabled on frozen joints');
  assert(r.why && r.why.includes(lang === 'zh' ? '关节读数不是最新的' : 'Joint readings are not current'), `reason shown: ${r.why}`);
  assert.equal(r.added, 0, 'no sample saved');
  link.patch = (o) => { o.feedback_valid = true; o.feedback_age_ms = o.positions.map(() => 2000); };
  await sleep(300);
  const old = await page.evaluate(() => { calRender(); return { disabled: $('calib-cap').disabled, why: $('calib-cap-why').textContent }; });
  assert(old.disabled && old.why.includes(lang === 'zh' ? '已过期' : 'stale'), `old ages: ${JSON.stringify(old)}`);
  link.patch = (o) => { o.feedback_valid = true; o.feedback_age_ms = o.positions.map(() => 20); };
  await sleep(300);
  const ok = await page.evaluate(() => { calRender(); return { disabled: $('calib-cap').disabled, hidden: $('calib-cap-why').hidden }; });
  assert(!ok.disabled && ok.hidden, `fresh feedback enables capture: ${JSON.stringify(ok)}`);
  link.patch = null;
  pass(`hand-eye (${lang}): feedback_valid false / ages 2 s disable capture with "${r.why.slice(0, 40)}…", 0 samples saved; fresh enables`);
}

// 4. wizard settle with invalid feedback
async function testWizardSettle(page, link) {
  link.patch = (o) => { o.feedback_valid = false; o.velocities = o.velocities.map(() => 0); };
  await sleep(300);
  const r = await page.evaluate(async () => {
    await cwLoad(); // the wizard library (assets/calib_wizard.js), loaded when the wizard opens
    CWZ.lease = S.leaseGeneration; CWZ.epoch = S.epoch; CWZ.stopReq = false;
    let status = '';
    const iv = setInterval(() => { if (CWZ.status) status = CWZ.status; }, 50);
    const t0 = Date.now();
    try { await cwSettle(); return { ok: true, status }; } catch (e) { return { ok: false, code: e.code, msg: e.message, status, ms: Date.now() - t0 }; } finally { clearInterval(iv); }
  });
  assert.equal(r.ok, false, 'invalid feedback never settles');
  assert.equal(r.code, 'FEEDBACK_STALE', `code: ${JSON.stringify(r)}`);
  assert(r.status.includes('not current'), `stale shown: ${r.status}`);
  link.patch = (o) => { o.feedback_valid = true; o.feedback_age_ms = o.positions.map(() => 20); o.velocities = o.velocities.map((_, i) => (i % 2 ? 0.03 : -0.03)); };
  await sleep(300);
  const s = await page.evaluate(async () => { const t0 = Date.now(); try { await cwSettle(); return { ok: true, ms: Date.now() - t0 }; } catch (e) { return { ok: false, code: e.code }; } });
  assert(s.ok && s.ms < 2000, `still positions settle despite 0.03 rad/s velocity samples: ${JSON.stringify(s)}`);
  link.patch = null;
  pass(`wizard settle: feedback_valid false -> stale status, FEEDBACK_STALE after ${r.ms} ms; still positions with 0.03 rad/s samples settle in ${s.ms} ms`);
}

// 5. ENABLE_FAILED raw armd message: simple mode (#s-ready-txt + #s-fm-details) and expert mode (#fault-msg + #fm-details)
async function testEnableFailed(page, link, lang, width) {
  link.patch = (o) => { o.safety_state = { Fault: { Other: RAW_ENABLE } }; o.fault = { code: 'ENABLE_FAILED', recoverable: false }; o.is_torqued = false; };
  const want = lang === 'zh' ? '电机使能失败：J1, J2, J3, J4, J5, J6' : 'Motors failed to enable: J1, J2, J3, J4, J5, J6';
  const simple = await page.evaluate(() => document.body.classList.contains('ui-simple'));
  const [txtSel, detId] = simple ? ['#s-ready-txt', 's-fm-details'] : ['#fault-msg-txt', 'fm-details'];
  await waitFor(page, ([sel, w]) => { const e = document.querySelector(sel); return e && e.getClientRects().length && e.textContent.includes(w); }, [txtSel, want], 5000, 'fault sentence ' + txtSel);
  const r = await page.evaluate(([sel, id]) => ({ txt: document.querySelector(sel).textContent, det: !$(id).hidden && $(id).getClientRects().length > 0, open: $(id).open, pre: $(id + '-pre').textContent }), [txtSel, detId]);
  assert(!/unheld|no_fresh_fb|mapping range/.test(r.txt), `no raw text in the sentence: ${r.txt}`);
  assert(r.txt.includes(lang === 'zh' ? '检查电源和急停开关' : 'Check the power supply and the E-stop switch'), `one action: ${r.txt}`);
  assert(r.det && !r.open && r.pre.includes('ENABLE_FAILED: ' + RAW_ENABLE), `raw text under collapsed technical details: ${JSON.stringify(r)}`);
  // the sentence and its details toggle are on top (not under the video stage), and Stop / E-stop / Enable stay uncovered
  await page.locator(`#${detId} summary`).scrollIntoViewIfNeeded();
  const hit2 = await page.evaluate(([sel, id]) => {
    const top = (el, x, y) => { const e = document.elementFromPoint(x, y); return !!(e && (e === el || el.contains(e))); };
    const c = (el) => { const r = el.getBoundingClientRect(); return [r.x + r.width / 2, r.y + r.height / 2]; };
    const t = document.querySelector(sel).getClientRects()[0]; // first line box of the sentence
    const s = $(id).querySelector('summary'); const sr = s.getBoundingClientRect();
    return { txt: !!t && top(document.querySelector(sel), t.x + Math.min(8, t.width / 2), t.y + t.height / 2), summary: top(s, sr.x + 4, sr.y + sr.height / 2),
      btns: Object.fromEntries(['btn-stop', 'btn-estop', 'btn-enable'].map((b) => [b, top($(b), ...c($(b)))])) };
  }, [txtSel, detId]);
  assert(hit2.txt && hit2.summary, `fault sentence and details toggle on top: ${JSON.stringify(hit2)}`);
  assert(Object.values(hit2.btns).every(Boolean), `Stop / E-stop / Enable not covered: ${JSON.stringify(hit2.btns)}`);
  const clears0 = link.sent.filter((c) => /clear_fault/.test(JSON.stringify(c))).length;
  await page.locator(`#${detId} summary`).scrollIntoViewIfNeeded();
  await page.click(`#${detId} summary`);
  await sleep(300);
  const after = await page.evaluate((id) => $(id).open, detId);
  const clears1 = link.sent.filter((c) => /clear_fault/.test(JSON.stringify(c))).length;
  assert(after && clears1 === clears0, 'details open, no clear_fault sent');
  await shot(page, `5-enable-failed-${simple ? 'simple' : 'expert'}-${lang}-${width}`);
  await page.click(`#${detId} summary`);
  link.patch = null;
  pass(`ENABLE_FAILED (${simple ? 'simple' : 'expert'} ${lang} ${width}): "${r.txt.slice(0, 90)}…", raw under technical details, tap opens details without clearing`);
}

// 6 + 7. gripper panel gating and state labels
async function testGripperPanel(page, link, lang) {
  link.patch = (o) => { o.is_torqued = false; o.lease_holder = 'rebot-mcp-other'; o.gripper_zero = { state: 'ok', j7: 0 }; o.gripper = Object.assign({}, o.gripper, { baseline: { state: 'learned', close_moves: 2, open_moves: 2 } }); };
  await page.evaluate(() => {
    S.caps = S.caps || {};
    S.caps.calibration_tools = Object.assign({}, S.caps.calibration_tools, {
      gripper: { supported: true, zero_check: true, calibration: true },
    });
    gtOpen(true);
  });
  // the page releases control (earlier steps may hold it); another client holds it, torque off
  await page.evaluate(() => sendReleaseLease());
  await waitFor(page, () => S.leaseGeneration == null && leaseOther() === 'rebot-mcp-other' && !!document.getElementById('gb-run'), null, 3000, 'gripper panel, other holder');
  await waitFor(page, (w) => $('gtool-body').textContent.includes(w), lang === 'zh' ? '其他客户端正在控制机械臂' : 'Another client controls the arm', 3000, 'lease reason');
  const r = await page.evaluate(() => ({ lease: S.leaseGeneration, check: $('gt-check').disabled, store: $('gt-store').disabled, run: $('gb-run').disabled, body: $('gtool-body').textContent }));
  assert(r.check && r.store && r.run, `all three disabled while another client holds control: ${JSON.stringify(r)}`);
  const why = lang === 'zh' ? '其他客户端正在控制机械臂' : 'Another client controls the arm';
  assert(r.body.includes(why), `reason shown: ${r.body.slice(0, 300)}`);
  // nobody holds control (a click would take it) but torque is off: still disabled, with the torque reason
  const patch0 = link.patch;
  link.patch = (o) => { patch0(o); o.lease_holder = null; };
  const tq = lang === 'zh' ? '零位检查需要先使能机械臂' : 'The zero check needs the arm enabled';
  await waitFor(page, (w) => $('gtool-body').textContent.includes(w) && $('gt-check').disabled && $('gt-store').disabled && $('gb-run').disabled, tq, 3000, 'torque reason');
  const boot = lang === 'zh' ? '开机检查' : 'Boot check';
  const st = await page.evaluate((b) => { const row = [...document.querySelectorAll('#gtool-body .row')].find((x) => x.textContent.includes(b)); return row ? row.lastChild.textContent : null; }, boot);
  assert.equal(st, lang === 'zh' ? '正常' : 'OK', `boot check state translated: ${st}`);
  await shot(page, `6-gripper-panel-${lang}`);
  await page.evaluate(() => gtOpen(false));
  link.patch = null;
  pass(`gripper panel (${lang}): Check zero / store / calibrate disabled while another client holds control ("${why}") and with torque off ("${tq}"), boot check "${st}"`);
}

async function testLegendAndHint(page, lang, width) {
  const leg = await page.evaluate(() => { const e = document.querySelector('.v3-legend .k-pose'); return e ? { t: e.textContent, bg: getComputedStyle(e.querySelector('i')).backgroundColor, r: getComputedStyle(e.querySelector('i')).borderRadius } : null; });
  assert(leg && leg.bg === 'rgb(245, 158, 11)' && leg.r === '50%', `legend pose marker: ${JSON.stringify(leg)}`);
  const ws = await page.evaluate(() => getComputedStyle($('vhint-sub')).wordBreak);
  assert.notEqual(ws, 'break-all', 'video hint does not break every character');
  await shot(page, `8-video-hint-${lang}-${width}`);
  if (width === 1024) {
    // 3D view in the HUD: the supply-load row sits on the light scene, so its label is dark (not white with a glow)
    await page.click('#view-switch button:nth-child(2)');
    await waitFor(page, () => document.body.classList.contains('v3-open'), null, 3000, '3D view open');
    const c = await page.evaluate(() => getComputedStyle(document.querySelector('#pwr .pwr-lbl')).color);
    assert.equal(c, 'rgb(55, 65, 81)', `supply-load label dark on the 3D view: ${c}`);
    await shot(page, `8-supply-load-3d-${lang}-${width}`);
    await page.click('#view-switch button:nth-child(1)');
    await waitFor(page, () => !document.body.classList.contains('v3-open'), null, 3000, '3D view closed');
  }
  pass(`legend has the saved-pose marker "${leg.t}"; video hint word-break ${ws} (${lang} ${width})`);
}

// Expert mode: the IK status lines of the hidden Cartesian panel follow a language switch; the lease pill, the
// phone topbar badge, joint subtitles and jog labels fit their boxes (full text in a title); the video hint's
// retry button stays inside the card; Stop / E-stop / Enable stay uncovered.
async function testExpertFitAndIkLang(page, link, lang, width) {
  link.patch = null;
  if (!(await page.evaluate(() => document.body.classList.contains('ui-expert')))) { await page.click('[data-ui="expert"]'); await sleep(300); }
  await waitFor(page, () => !$('lease-status').hidden && /is-readonly|is-own/.test($('lease-status').className), null, 5000, 'lease pill shown');
  const ik = () => page.evaluate(() => ['ik-badge', 'ik-msg', 'ik-us'].map((id) => $(id).textContent));
  const other = lang === 'zh' ? 'en' : 'zh';
  const fitCheck = async (l) => {
  const r = await page.evaluate(() => {
    const vis = (e) => e && e.getClientRects().length > 0 && getComputedStyle(e).visibility !== 'hidden';
    const fits = (e) => e.scrollWidth <= e.clientWidth + 1 && e.scrollHeight <= e.clientHeight + 1;
    const els = [$('lease-status-txt'), $('ex-ph-status'), ...document.querySelectorAll('#jog-list .jtitle .l2, #jog-list .jbtn span')].filter(vis);
    const clipped = els.filter((e) => !fits(e)).map((e) => ({ t: e.textContent, sw: e.scrollWidth, cw: e.clientWidth, sh: e.scrollHeight, ch: e.clientHeight }));
    const pill = $('lease-status').getBoundingClientRect(), txt = $('lease-status-txt').getBoundingClientRect();
    const l2 = [...document.querySelectorAll('#jog-list .jtitle .l2')].map((e) => ({ t: e.textContent, title: e.title }));
    const ph = $('ex-ph-status');
    const top = (el, x, y) => { const e = document.elementFromPoint(x, y); return !!(e && (e === el || el.contains(e))); };
    const c = (el) => { const q = el.getBoundingClientRect(); return [q.x + q.width / 2, q.y + q.height / 2]; };
    const btns = Object.fromEntries(['btn-stop', 'btn-estop', 'btn-enable'].map((b) => [b, top($(b), ...c($(b)))]));
    const rb = $('vhint-retry'); let retry = null;
    if (vis(rb) && !$('vhint').classList.contains('hide')) {
      const br = rb.getBoundingClientRect(); retry = { inside: true, b: Math.round(br.bottom) };
      for (let a = rb.parentElement; a && a !== document.body; a = a.parentElement) {
        const cs = getComputedStyle(a); if (cs.overflowY === 'visible' && cs.overflowX === 'visible') continue;
        const ar = a.getBoundingClientRect(); if (br.bottom > ar.bottom + 0.5 || br.top < ar.top - 0.5) { retry = { inside: false, b: Math.round(br.bottom), clip: a.id || a.className, cb: Math.round(ar.bottom) }; break; }
      }
    }
    return { clipped, pillIn: txt.right <= pill.right + 0.5, l2, ph: vis(ph) ? { t: ph.textContent, title: ph.title } : null, lsTitle: $('lease-status-txt').title, lsTxt: $('lease-status-txt').textContent, btns, retry };
  });
  assert.deepEqual(r.clipped, [], `expert texts fit (${l} ${width}): ${JSON.stringify(r.clipped)}`);
  assert(r.pillIn, 'lease text inside its pill');
  assert.equal(r.lsTitle, r.lsTxt, 'lease pill carries its full text as title');
  assert(r.l2.length && r.l2.every((x) => x.title && !x.t.includes(x.title)) && r.l2.some((x) => /joint_\d/.test(x.title)), `joint subtitles without raw id, id in title: ${JSON.stringify(r.l2)}`);
  if (r.ph) assert.equal(r.ph.title, r.ph.t, 'phone status badge carries its full text as title');
  assert(Object.values(r.btns).every(Boolean), `Stop / E-stop / Enable not covered (${l} ${width}): ${JSON.stringify(r.btns)}`);
  if (r.retry) assert(r.retry.inside, `video retry button inside its card (${l} ${width}): ${JSON.stringify(r.retry)}`);
  return r;
  };
  const before = await ik();
  await page.evaluate((l) => setLang(l), other); await sleep(400);
  const after = await ik();
  const rOther = await fitCheck(other);
  await shot(page, `9-expert-fit-${other}-${width}-switched`);
  const want = await page.evaluate(() => ({ ready: t('ik.ready'), per: t('ik.per_solve'), msgs: ['cart.enable_first', 'ready.readonly', 'ready.released', 'wait_telemetry'].map((k) => t(k)), follow: t('cart.following').split('{')[0] }));
  await page.evaluate((l) => setLang(l), lang); await sleep(400);
  const back = await ik();
  assert.equal(after[0], want.ready, `IK badge in ${other} after the switch: ${JSON.stringify({ before, after })}`);
  assert(want.msgs.includes(after[1]) || after[1].startsWith(want.follow), `IK message in ${other} after the switch: ${JSON.stringify({ before, after })}`);
  assert(after[2] === '' || after[2].endsWith(want.per), `IK solve time in ${other}: ${after[2]}`);
  assert.notDeepEqual(after.slice(0, 2), before.slice(0, 2), `IK lines changed with the language: ${JSON.stringify({ before, after })}`);
  assert(back[0] === before[0] && back[1] !== after[1], `IK lines back in ${lang}: ${JSON.stringify({ before, after, back })}`);
  const r = await fitCheck(lang);
  await shot(page, `9-expert-fit-${lang}-${width}`);
  pass(`expert fit + IK lines follow language (${lang} ${width}): "${before[1]}" -> "${after[1]}"; retry ${r.retry ? 'inside card' : 'not shown'}; lease ${JSON.stringify([r.lsTxt, rOther.lsTxt])}; topbar badge ${JSON.stringify([r.ph && r.ph.t, rOther.ph && rOther.ph.t])}`);
}

async function main() {
  const browser = await chromium.launch({ args: ['--disable-features=LocalNetworkAccessChecks,BlockInsecurePrivateNetworkRequests'] });
  const port = await freePort();
  const armd = await startArmd(port);
  const ctxs = [];
  try {
    {
      const { page, link, errors, context } = await openCockpit(browser, port, { width: 1024, lang: 'en' }); ctxs.push(context);
      link.patch = null;
      await testGripStickSlip(page);
      await testHandEyeFrozen(page, link, 'en');
      await testGripperPanel(page, link, 'en');
      await testLegendAndHint(page, 'en', 1024);
      await testPresetSlowSample(page, link);
      await testWizardSettle(page, link);
      await testEnableFailed(page, link, 'en', 1024);
      await page.click('[data-ui="expert"]'); await sleep(300);
      await testEnableFailed(page, link, 'en', 1024);
      await testExpertFitAndIkLang(page, link, 'en', 1024);
      assert.deepEqual(errors, [], 'no page errors');
      await context.close();
    }
    for (const [lang, width] of [['zh', 1024], ['en', 390], ['zh', 390]]) {
      const { page, link, errors, context } = await openCockpit(browser, port, { width, lang }); ctxs.push(context);
      link.patch = null;
      if (width === 1024) { await testHandEyeFrozen(page, link, lang); await testGripperPanel(page, link, lang); }
      await testLegendAndHint(page, lang, width);
      await testEnableFailed(page, link, lang, width);
      if (width === 1024) { await page.click('[data-ui="expert"]'); await sleep(300); await testEnableFailed(page, link, lang, width); }
      await testExpertFitAndIkLang(page, link, lang, width);
      assert.deepEqual(errors, [], 'no page errors');
      await context.close();
    }
    console.log(`ALL PASS (${passed}) screenshots: ${SHOT_DIR}`);
  } finally {
    await browser.close().catch(() => {});
    await armd.stop();
  }
}
main().catch((e) => { console.error('FAIL', e && e.stack ? e.stack : e); process.exit(1); });
