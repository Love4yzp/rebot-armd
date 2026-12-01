// Cockpit arm UI descriptor (1.6.3 milestone 1: descriptor, joints and gripper) against real `armd --follower mock`.
//
// Profiles: SO-ARM101 (profiles/so_arm101.json, jaw J6 opens toward +1.5 rad), a six-axis profile without a gripper
// (profiles/rebot_b601_rs.json copied with home J6 = 0.4 rad, so the mock starts there) and B601-DM
// (kits/recamera-b601dm/profile/rebot-b601dm.json, jaw J7 opens toward -5.7 rad) as the positive control.
// Every check reads the DOM and the page's outbound WebSocket frames / HTTP requests.
// Screenshots (zh, 390 px) go to SHOT_DIR (default: a temp dir).
// Run: RUSTC_WRAPPER= cargo build --bin armd && node tests/test_cockpit_arm_profile_playwright.js
// SOFT=1 (old-code runs with ARMD_BIN=<old armd> COCKPIT_API_DIR=<old checkout>/src/api): failed checks log FAIL-ASSERT and continue.
'use strict';

const SOFT = !!process.env.SOFT;
let fails = 0;
const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-cockpit-armui-'));
const OLD_PAGE = process.env.COCKPIT_API_DIR ? require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(process.env.COCKPIT_API_DIR) : null;
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
const check = (ok, msg) => {
  if (ok) { log(`ok   ${msg}`); return; }
  fails++; log(`FAIL-ASSERT ${msg}`);
  if (!SOFT) throw new Error(msg);
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function waitFor(fn, ms, label) {
  const end = Date.now() + ms;
  for (;;) { const v = await fn(); if (v) return v; if (Date.now() > end) throw new Error(`timeout waiting for ${label}`); await sleep(50); }
}
async function freePort() {
  for (;;) {
    const port = await new Promise((res, rej) => { const s = net.createServer(); s.once('error', rej); s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => res(p)); }); });
    if (!FORBIDDEN_PORTS.has(port)) return port;
  }
}

const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-armui-'));
const SIX = path.join(tmp, 'six_no_jaw.json');
{
  const p = JSON.parse(fs.readFileSync(path.join(ROOT, 'profiles', 'rebot_b601_rs.json'), 'utf8'));
  p.profile_id = 'test_six_no_jaw'; p.urdf = path.join(ROOT, 'profiles', p.urdf); p.home_positions = [0, 0.3, 0.3, 0, 0, 0.4];
  fs.writeFileSync(SIX, JSON.stringify(p));
}
const PROFILES = { so: path.join(ROOT, 'profiles', 'so_arm101.json'), six: SIX, dm: path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json') };

async function startArmd(config) {
  const port = await freePort();
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', config, '--port', String(port), '--no-operator-auth', '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
    cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(tmp, `poses-${port}.json`), ARMD_SEQUENCES: path.join(tmp, `seq-${port}.json`) },
  });
  const out = []; child.stdout.on('data', (c) => out.push(String(c))); child.stderr.on('data', (c) => out.push(String(c)));
  const stop = () => new Promise((res) => { if (child.exitCode !== null) return res(); child.once('exit', res); child.kill('SIGTERM'); setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000); });
  try { await waitFor(async () => { try { return (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok; } catch (_) { return false; } }, 15000, 'armd up'); } catch (e) { await stop(); throw new Error(e.message + out.join('')); }
  return { port, stop };
}

async function openCockpit(browser, port, query = '?ui=expert') {
  const ctx = await browser.newContext({ viewport: { width: 390, height: 844 }, locale: 'zh-CN' });
  await ctx.addInitScript(() => { try { localStorage.setItem('lang', 'zh'); } catch (_) {} });
  const page = await ctx.newPage();
  const errors = [], sent = [], http = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('request', (r) => { const u = new URL(r.url()); if (r.method() === 'POST') http.push(u.pathname); });
  await page.route('**/*', (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (OLD_PAGE && (u.pathname === '/' || u.pathname === '/index.html')) return route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: OLD_PAGE });
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    return route.continue();
  });
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    ws.onMessage((raw) => { try { sent.push(JSON.parse(String(raw))); } catch (_) {} server.send(raw); });
    server.onMessage((raw) => ws.send(raw));
  });
  await page.goto(`http://127.0.0.1:${port}/${query}`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded && document.querySelectorAll('#jog-list .jrow').length === S.dof, null, { timeout: 15000 })
    .catch(async (e) => {
      const st = await page.evaluate(() => ({ fresh: typeof obsFresh === 'function' && obsFresh(), loaded: S.schemaLoaded, dof: S.dof, rows: document.querySelectorAll('#jog-list .jrow').length })).catch(() => null);
      throw new Error(`${e.message}; state ${JSON.stringify(st)}; page errors: ${errors.join(' | ')}`);
    });
  const servo = (from) => sent.slice(from).filter((m) => m.type === 'servo').map((m) => m.positions || m.target_positions);
  return { ctx, page, sent, http, errors, servo };
}

async function enable(page) {
  // Hold-to-enable; a hold that lands before the button is ready is repeated (at most three holds).
  for (let i = 0; i < 3; i++) {
    await page.waitForFunction(() => { const e = document.getElementById('btn-enable'); return e && !e.disabled && obsFresh() && S.state === 'Idle'; }, null, { timeout: 8000 });
    const b = await (await page.waitForSelector('#btn-enable', { state: 'visible', timeout: 5000 })).boundingBox();
    await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2); await page.mouse.down(); await sleep(900); await page.mouse.up();
    if (await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null, null, { timeout: 3000 }).then(() => true, () => false)) break;
    log(`enable hold ${i + 1} did not arm; retrying`);
  }
  await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null && S.obs?.is_torqued === true, null, { timeout: 8000 }).catch(async (e) => {
    const st = await page.evaluate(() => ({ state: S.state, gen: S.leaseGeneration, torqued: S.obs?.is_torqued, fault: S.faultCode, toasts: [...document.querySelectorAll('#toasts > *')].map((x) => x.textContent) }));
    throw new Error(`${e.message}; ${JSON.stringify(st)}`);
  });
}
async function holdKey(page, code, ms) { await page.keyboard.down(code); await sleep(ms); await page.keyboard.up(code); await sleep(250); }
const rowInfo = (page) => page.evaluate(() => [...document.querySelectorAll('#jog-list .jrow')].map((r) => ({
  joint: r.dataset.joint ?? null, l2: r.querySelector('.l2')?.textContent ?? '', l2title: r.querySelector('.l2')?.title ?? '', grip: r.classList.contains('grip'), unit: r.querySelector('.jval small')?.textContent ?? '' })));
const visible = (page, sel) => page.evaluate((s) => [...document.querySelectorAll(s)].some((e) => e.getClientRects().length > 0 && getComputedStyle(e).visibility !== 'hidden'), sel);
const measured = (page) => page.evaluate(() => S.obs.positions.slice());
async function shot(page, name) {
  // The jog panel (joint-only note when shown, every joint row): unclip its scroll containers for the capture.
  await page.evaluate(() => { for (let e = document.getElementById('jog-list'); e && e !== document.body; e = e.parentElement) { e.dataset.shotCss = e.style.cssText; Object.assign(e.style, { maxHeight: 'none', height: 'auto', overflow: 'visible' }); } });
  await sleep(200);
  const f = path.join(SHOT_DIR, name + '.png'); await page.locator('#jog-list').locator('xpath=..').screenshot({ path: f }); log('shot', f);
  await page.evaluate(() => { for (const e of document.querySelectorAll('[data-shot-css]')) { e.style.cssText = e.dataset.shotCss; delete e.dataset.shotCss; } window.scrollTo(0, 0); });
  await sleep(200);
}

async function caseSo(browser) {
  const armd = await startArmd(PROFILES.so);
  const c = await openCockpit(browser, armd.port);
  try {
    const names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'];
    const rows = await rowInfo(c.page);
    check(JSON.stringify(rows.map((r) => r.joint)) === JSON.stringify(names), `SO: rows carry the schema joint names (${JSON.stringify(rows.map((r) => r.joint))})`);
    // the visible subtitle names the motion; the schema joint name is in its title (diagnostics)
    check(rows.every((r, i) => r.l2title === names[i] && r.l2 && !r.l2.includes(names[i])), `SO: each row carries its schema name in the subtitle title, not the text (${rows.map((r) => r.l2 + ' [' + r.l2title + ']').join(' | ')})`);
    check(rows[5].grip && rows[5].unit === '%', 'SO: J6 row is the jaw (%)');
    await shot(c.page, 'zh-390-so-rows');
    await enable(c.page);
    const jaw0 = (await measured(c.page))[5], m = c.sent.length;
    await holdKey(c.page, 'KeyZ', 700); // Z = open
    const frames = c.servo(m);
    check(frames.length > 0 && frames.every((f) => f.length === 6), `SO: Z sends 6-value servo frames (${frames.length})`);
    check(frames.length > 0 && Math.max(...frames.map((f) => f[5])) > jaw0 + 0.05, `SO: opening drives the jaw positive (start ${jaw0.toFixed(3)}, max ${frames.length ? Math.max(...frames.map((f) => f[5])).toFixed(3) : '-'})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

async function caseSix(browser) {
  const armd = await startArmd(PROFILES.six);
  const c = await openCockpit(browser, armd.port);
  try {
    const rows = await rowInfo(c.page);
    check(rows.length === 6 && !rows.some((r) => r.grip), 'six/no jaw: six rows, none is a jaw');
    check(rows[5]?.unit === '°', `six/no jaw: J6 shows degrees (${rows[5]?.unit})`);
    check(rows.every((r, i) => r.l2.includes(`joint_${i + 1}`)), `six/no jaw: rows show schema names (${rows.map((r) => r.l2).join(' | ')})`);
    // Hidden in every control mode (joystick column, Cartesian slider and pad), not only in the current one.
    for (const sel of ['#grip-col', '.grip-slider', '#pad-sgrip', '#s-grip-readout']) check(await c.page.evaluate((q) => { const e = document.querySelector(q); return !e || !!e.closest('[hidden]'); }, sel), `six/no jaw: no jaw widget ${sel}`);
    const note = await c.page.evaluate(() => { const n = document.getElementById('armui-note'); return n && !n.hidden ? n.textContent : ''; });
    check(note === '仅支持关节控制。此配置没有可用的空间位姿控制。', `six/no jaw: joint-only note (${JSON.stringify(note)})`);
    await shot(c.page, 'zh-390-six-no-jaw-rows');
    const ui = await c.page.evaluate(() => ({
      heading: document.getElementById('ph-title').querySelector('b')?.textContent,
      kb: [...document.querySelectorAll('.kbd-help .kb-jrow')].filter((e) => !e.querySelector('kbd')).map((e) => e.textContent),
      cartHelp: [...document.querySelectorAll('.kbd-help .kb-cart')].every((e) => e.hidden),
      inspect: [...document.querySelectorAll('[data-preset="inspect"], [data-ex-preset="inspect"]')].map((e) => e.hidden),
    }));
    check(ui.heading === 'J1–J6', `six/no jaw: joint heading from the descriptor (${ui.heading})`);
    check(ui.kb.length === 6 && ui.kb.every((x, i) => x.includes(`joint_${i + 1}`) && x.includes('负向 / 正向')), `six/no jaw: keyboard help lists the schema joints (${ui.kb.join(' | ')})`);
    check(ui.cartHelp, 'six/no jaw: Cartesian keyboard help hidden');
    check(ui.inspect.length > 0 && ui.inspect.every(Boolean), `six/no jaw: Inspect hidden without a declared preset (${JSON.stringify(ui.inspect)})`);
    await enable(c.page);
    const j60 = (await measured(c.page))[5];
    check(j60 > 0.3, `six/no jaw: J6 starts above zero (${j60})`);
    let m = c.sent.length, h = c.http.length;
    await holdKey(c.page, 'KeyZ', 500); await holdKey(c.page, 'KeyX', 500);
    check(c.servo(m).length === 0 && c.http.slice(h).filter((p) => p.startsWith('/api/v1/motion') || p.startsWith('/api/v1/action')).length === 0,
      `six/no jaw: Z/X send nothing (servo ${c.servo(m).length}, http ${JSON.stringify(c.http.slice(h))})`);
    m = c.sent.length;
    const p0 = await measured(c.page);
    await holdKey(c.page, 'KeyD', 700); // J1 + (Positive)
    let frames = c.servo(m);
    check(frames.length > 0 && frames.every((f) => Math.abs(f[5] - j60) < 0.01), `six/no jaw: jogging J1 keeps J6 at ${j60.toFixed(3)} (J6 sent ${[...new Set(frames.map((f) => f[5].toFixed(3)))].join(',') || 'none'})`);
    const j1max = frames.length ? Math.max(...frames.map((f) => f[0])) : NaN, j1min = frames.length ? Math.min(...frames.map((f) => f[0])) : NaN;
    check(frames.length > 0 && j1max > p0[0] + 0.01 && j1min > p0[0] - 0.005, `six/no jaw: Positive J1 (D) drives J1 positive in motor coordinates (start ${p0[0].toFixed(3)}, sent ${j1min.toFixed(3)}..${j1max.toFixed(3)})`);
    // J3 and J4 carry a B601 inversion in CFG.jogSign; on generic rows Positive is +rad as well.
    for (const [code, j] of [['ArrowUp', 2], ['KeyE', 3]]) {
      await sleep(300);
      const q0 = (await measured(c.page))[j]; m = c.sent.length;
      await holdKey(c.page, code, 500);
      const fr = c.servo(m), hi = fr.length ? Math.max(...fr.map((f) => f[j])) : NaN, lo = fr.length ? Math.min(...fr.map((f) => f[j])) : NaN;
      check(fr.length > 0 && hi > q0 + 0.01 && lo > q0 - 0.005, `six/no jaw: Positive J${j + 1} (${code}) sends +rad (start ${q0.toFixed(3)}, sent ${lo.toFixed(3)}..${hi.toFixed(3)})`);
    }
    await sleep(500);
    m = c.sent.length;
    const j6b = (await measured(c.page))[5];
    await holdKey(c.page, 'KeyF', 700); // J6 + (the R/F wrist keys)
    frames = c.servo(m);
    check(frames.length > 0 && Math.max(...frames.map((f) => f[5])) > j6b + 0.02, `six/no jaw: F jogs J6 positively from ${j6b.toFixed(3)} (${frames.length} frames)`);
    await sleep(300);

    // Inspect without a declared preset: nothing leaves the page even when the sender is called directly.
    m = c.sent.length; let h0 = c.http.length;
    await c.page.evaluate(async () => { for (const b of document.querySelectorAll('[data-preset="inspect"], [data-ex-preset="inspect"]')) b.click(); await runPreset('inspect'); });
    await sleep(400);
    check(c.sent.slice(m).filter((f) => f.type === 'preset').length === 0 && c.http.slice(h0).filter((p) => p === '/api/v1/motion/jog').length === 0,
      `six/no jaw: Inspect sends no preset frame and no /motion/jog (${JSON.stringify(c.sent.slice(m).map((f) => f.type))}, ${JSON.stringify(c.http.slice(h0))})`);

    // The Cartesian REST writer is refused on a joint-only arm (no family), also for a valid target; a joint
    // servo through api() (positive control) sends one request. api() carries actuator paths over the socket RPC or HTTP: count both.
    const servoReq = (h, w) => c.http.slice(h).filter((p) => p === '/api/v1/motion/servo').length + c.sent.slice(w).filter((f) => JSON.stringify(f).includes('/api/v1/motion/servo')).length;
    h0 = c.http.length; m = c.sent.length;
    const rest = await c.page.evaluate(() => { const tx = CFG.cart.tx; CFG.cart.tx = 'rest'; try { cartSend([999]); } finally { CFG.cart.tx = tx; } return tx; });
    await sleep(300);
    check(servoReq(h0, m) === 0, `six/no jaw: REST cartSend([999]) sends no /motion/servo (${JSON.stringify(c.http.slice(h0))}; tx was ${rest})`);
    h0 = c.http.length; m = c.sent.length;
    await c.page.evaluate(() => { const tx = CFG.cart.tx; CFG.cart.tx = 'rest'; try { cartSend(S.obs.positions.slice(0, S.dof)); } finally { CFG.cart.tx = tx; } });
    await sleep(500);
    check(servoReq(h0, m) === 0, `six/no jaw: REST cartSend(valid) is refused without a Cartesian family (http ${JSON.stringify(c.http.slice(h0))})`);
    h0 = c.http.length; m = c.sent.length;
    await c.page.evaluate(() => api('/api/v1/motion/servo', { targets: S.obs.positions.slice(0, S.dof), epoch_id: S.epoch }, { quiet: true }).catch(() => {}));
    await sleep(500);
    check(servoReq(h0, m) === 1, `six/no jaw: joint servo through api() sends one /motion/servo (positive control, http ${JSON.stringify(c.http.slice(h0))}, ws ${JSON.stringify(c.sent.slice(m).map((f) => f.type + (f.path ? ':' + f.path : '')))})`);
    await sleep(300);

    // Expert -> Simple -> Expert -> Simple on a joint-only arm: joint mode throughout; the translation pad sends no Cartesian command.
    const modes = [];
    for (const u of ['simple', 'expert', 'simple']) {
      await c.page.click(`#ui-seg [data-ui="${u}"]`); await sleep(200);
      modes.push(await c.page.evaluate(() => `${S.ui}:${S.ctl}:${S.mode}`));
    }
    check(modes.every((x) => !x.includes('cart')), `six/no jaw: mode switches stay in joint control (${modes.join(' ')})`);
    m = c.sent.length; h0 = c.http.length;
    const pad = await c.page.$('#pad-sxy'), box = pad && await pad.boundingBox();
    if (box && box.width > 0) {
      await c.page.mouse.move(box.x + box.width / 2, box.y + box.height / 2); await c.page.mouse.down();
      await c.page.mouse.move(box.x + box.width / 2, box.y + 2, { steps: 5 }); await sleep(700); await c.page.mouse.up();
    } else {
      await c.page.evaluate(() => { C.axes.sxy = [0, 1]; }); await sleep(700); await c.page.evaluate(() => { C.axes.sxy = [0, 0]; });
    }
    await sleep(300);
    const after = await c.page.evaluate(() => S.mode);
    const cartHttp = c.http.slice(h0).filter((p) => p.startsWith('/api/v1/motion') || p.startsWith('/api/v1/action'));
    check(after !== 'cart' && c.servo(m).length === 0 && cartHttp.length === 0,
      `six/no jaw: translation pad (${box ? 'pointer' : 'axes'}) sends no Cartesian command (mode ${after}, servo ${c.servo(m).length}, http ${JSON.stringify(cartHttp)})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

async function caseDm(browser) {
  const armd = await startArmd(PROFILES.dm);
  const c = await openCockpit(browser, armd.port);
  try {
    const rows = await rowInfo(c.page);
    check(rows.length === 7 && rows[6].grip && rows.filter((r) => r.grip).length === 1, 'DM: seven rows, J7 is the jaw');
    check(await visible(c.page, '#mode-seg [data-mode="cart"]'), 'DM: Cartesian mode offered');
    const dmUi = await c.page.evaluate(() => ({ heading: document.getElementById('ph-title').querySelector('b')?.textContent,
      inspect: [...document.querySelectorAll('[data-preset="inspect"], [data-ex-preset="inspect"]')].every((e) => !e.hidden),
      kb: [...document.querySelectorAll('.kbd-help .kb-jrow')].filter((e) => !e.querySelector('kbd')).map((e) => e.textContent) }));
    check(dmUi.heading === 'J1–J7', `DM: joint heading J1–J7 (${dmUi.heading})`);
    check(dmUi.inspect, 'DM: Inspect offered (B601 family)');
    check(dmUi.kb.length === 7 && dmUi.kb[6].startsWith('J7'), `DM: keyboard help has seven joint lines (${dmUi.kb.join(' | ')})`);
    await enable(c.page);
    const jaw0 = (await measured(c.page))[6];
    let m = c.sent.length;
    await holdKey(c.page, 'KeyZ', 700);
    let frames = c.servo(m);
    check(frames.length > 0 && frames.every((f) => f.length === 7) && Math.min(...frames.map((f) => f[6])) < jaw0 - 0.05, `DM: Z opens the jaw toward negative (${frames.length} frames)`);
    m = c.sent.length;
    await holdKey(c.page, 'KeyR', 600);
    frames = c.servo(m);
    check(frames.length > 0 && frames.some((f) => Math.abs(f[5]) > 0.01), 'DM: R jogs J6 wrist roll');
    // Server actions follow schema.capabilities: armd without grasp (measure kept) hides and refuses Go; without any
    // of them, every action route is refused and the pose / episode / teach entry points are hidden.
    const withCaps = async (over, drop) => {
      await c.page.unroute('**/api/v1/observation/schema').catch(() => {});
      await c.page.route('**/api/v1/observation/schema', async (rt) => {
        const res = await rt.fetch(); const j = await res.json();
        j.capabilities = { ...j.capabilities, ...over }; for (const k of drop) delete j.capabilities[k];
        await rt.fulfill({ response: res, json: j });
      });
      await c.page.evaluate(() => loadSchema()); await sleep(400);
    };
    const graspUi = () => c.page.evaluate(() => {
      DET.avail = true; DET.enabled = true; GR.sel = { label: 'cup', score: 0.9, box: [0.4, 0.4, 0.6, 0.6] }; renderGrasp();
      const shown = (id) => { const e = document.getElementById(id); return !!e && !e.hidden && !e.closest('[hidden]'); };
      return { bar: shown('grasp-bar'), go: shown('grasp-go'), meas: shown('meas-go'), pset: shown('btn-pset'), ep: !document.getElementById('ep').hidden,
        allows: ['grasp', 'measure', 'move_to_pose', 'run_sequence', 'replay'].filter((k) => armUi.allows(k)) };
    });
    const actionsSent = async () => {
      const m0 = c.sent.length, h1 = c.http.length;
      await c.page.evaluate(async () => {
        const box = [0.4, 0.4, 0.6, 0.6];
        await graspGo().catch(() => {});
        for (const [p, b] of [['/api/v1/action/grasp', { dry_run: true, label: 'cup', box_norm: box, ts_ms: Date.now() }], ['/api/v1/action/measure_multiview', { label: 'cup', target: { box_norm: box } }],
          ['/api/v1/action/move_to_pose', { name: 'no_such_pose' }], ['/api/v1/action/run_sequence', { id: 'no_such_seq' }], ['/api/v1/action/replay', { episode: 'no_such_ep' }]]) await commandRPC(p, b).catch(() => {});
      });
      await sleep(400);
      return [...c.sent.slice(m0).filter((f) => f.type === 'command' && /^\/api\/v1\/action\//.test(f.path)).map((f) => f.path), ...c.http.slice(h1).filter((p) => p.startsWith('/api/v1/action/'))];
    };
    const full = await c.page.evaluate(() => fetch('/api/v1/observation/schema').then((x) => x.json()).then((j) => j.capabilities));
    check(full.grasp === true && full.measure_multiview === true, `DM: mock armd publishes grasp and measure_multiview (${full.grasp}, ${full.measure_multiview})`);
    let gu = await graspUi();
    check(gu.go && gu.meas && gu.allows.includes('grasp') && gu.allows.includes('measure'), `DM: with grasp, Go and Measure shown (${JSON.stringify(gu)})`);
    await withCaps({ grasp: false }, []);
    gu = await graspUi();
    check(gu.bar && !gu.go && gu.meas && !gu.allows.includes('grasp'), `DM: grasp=false hides Go, keeps Measure (${JSON.stringify(gu)})`);
    let acts = await actionsSent();
    check(!acts.includes('/api/v1/action/grasp') && acts.includes('/api/v1/action/measure_multiview'), `DM: grasp=false: Go and the grasp route send nothing, measure still sends (${JSON.stringify(acts)})`);
    await withCaps({ grasp: false, measure_multiview: false, poses: false, replay: false, teach: { version: 1, episodes: true, sequences: false } }, []);
    gu = await graspUi();
    check(!gu.bar && !gu.go && !gu.meas && !gu.pset && !gu.ep && gu.allows.length === 0, `DM: no action capabilities: grasp bar, poses, episodes and teach hidden (${JSON.stringify(gu)})`);
    acts = await actionsSent();
    check(acts.length === 0, `DM: no action capabilities: grasp, measure, move_to_pose, run_sequence, replay send nothing (${JSON.stringify(acts)})`);
    await withCaps({}, ['grasp', 'measure_multiview', 'poses', 'replay', 'teach']);
    acts = await actionsSent();
    check(acts.length === 0 && (await graspUi()).allows.length === 0, `DM: capabilities absent (older armd): every action refused (${JSON.stringify(acts)})`);
    await c.page.unroute('**/api/v1/observation/schema');
    await c.page.evaluate(() => { GR.sel = null; DET.avail = null; DET.enabled = false; return loadSchema(); }); await sleep(400);
    acts = await actionsSent();
    check(acts.filter((p) => p !== '/api/v1/action/grasp').length === 4 && acts.filter((p) => p === '/api/v1/action/grasp').length >= 1, `DM: real capabilities again: every action route sends (positive control, ${JSON.stringify(acts)})`);
    await c.page.evaluate(() => api('/api/v1/motion/stop', {}, { quiet: true }).catch(() => {})); await sleep(600);
    await c.page.waitForFunction(() => S.state === 'Armed' && !(S.obs && S.obs.action && S.obs.action.state === 'running'), null, { timeout: 8000 }).catch(() => {});

    // Negative control: the schema turns invalid while a key is held -> streaming stops, motion locked, Stop available.
    await c.page.route('**/api/v1/observation/schema', (r) => r.fulfill({ status: 200, contentType: 'application/json', body: JSON.stringify({ dof: 7, joint_names: [], limits: [] }) }));
    await c.page.keyboard.down('KeyD'); await sleep(400);
    check(c.servo(m).length > 0, 'DM: streaming while D is held');
    await c.page.evaluate(() => loadSchema()); await sleep(300);
    m = c.sent.length; await sleep(600);
    const st = await c.page.evaluate(() => ({ locked: document.body.classList.contains('locked'), stop: !document.getElementById('btn-stop').disabled }));
    await c.page.keyboard.up('KeyD');
    check(c.servo(m).length === 0, `DM: invalid schema stops the held stream (${c.servo(m).length} frames after)`);
    check(st.locked && st.stop, `DM: invalid schema locks motion, Stop stays enabled (${JSON.stringify(st)})`);
    // Motion-starting enables are refused on the invalid descriptor with the reason; disabling still reaches armd.
    await sleep(2100); // the refusal toast is rate-limited to one per 2 s
    m = c.sent.length; let h = c.http.length;
    const whys = await c.page.evaluate(() => Promise.all([api('/api/v1/torque', { enable: true }, { quiet: true }), api('/api/v1/mode/gravity_comp', { enable: true }, { quiet: true })]
      .map((p) => p.then(() => 'sent', (e) => e.why || e.code || e.message))));
    await sleep(400);
    const enables = [...c.sent.slice(m).filter((f) => f.type === 'command').map((f) => f.path), ...c.http.slice(h)];
    const toasts = await c.page.evaluate(() => [...document.querySelectorAll('#toasts > *')].map((x) => x.textContent));
    check(JSON.stringify(whys) === '["invalid","invalid"]' && enables.length === 0, `DM: invalid descriptor refuses torque and gravity-comp enable (${JSON.stringify(whys)}, sent ${JSON.stringify(enables)})`);
    check(toasts.some((x) => x.includes('未发送：机械臂配置无效')), `DM: the refusal names the reason (${JSON.stringify(toasts)})`);
    m = c.sent.length; h = c.http.length;
    await c.page.evaluate(() => api('/api/v1/torque', { enable: false }, { quiet: true }).catch(() => {})); await sleep(400);
    const dis = c.sent.slice(m).filter((f) => f.type === 'command' && f.path === '/api/v1/torque').length + c.http.slice(h).filter((p) => p === '/api/v1/torque').length;
    check(dis === 1, `DM: torque disable still reaches armd on the invalid descriptor (${dis})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

/* ---------- REST transport: the page opened with ?tx=rest. cartSend's REST writer goes through api(); /motion/servo is
   an actuator route, so api() carries it as one WS command RPC (no fetch, no servo stream frame). An allowed target
   sends exactly one /motion/servo request; a refused one (out of range, or no Cartesian family) sends nothing. */
async function caseRest(browser) {
  for (const [name, file, family] of [['B601-DM', PROFILES.dm, true], ['six/no jaw', PROFILES.six, false]]) {
    const armd = await startArmd(file);
    const c = await openCockpit(browser, armd.port, '?ui=expert&tx=rest');
    const tag = `REST ${name}:`;
    try {
      check(await c.page.evaluate(() => CFG.cart.tx) === 'rest', `${tag} ?tx=rest selects the REST writer`);
      await enable(c.page);
      const send = async (label, fn, want) => {
        await c.page.evaluate(() => { releaseAll(); C.restInflight = false; }); await sleep(400);
        const m = c.sent.length, h = c.http.length;
        await c.page.evaluate(fn); await sleep(600);
        const rpc = c.sent.slice(m).filter((f) => f.type === 'command' && f.path === '/api/v1/motion/servo').length;
        const stream = c.sent.slice(m).filter((f) => f.type === 'servo').length;
        const http = c.http.slice(h).filter((p) => /^\/api\/v1\/(motion|action)\//.test(p) && p !== '/api/v1/motion/stop');
        check(rpc === want && stream === 0 && http.length === 0, `${tag} ${label}: ${want} /motion/servo request(s) (command RPC ${rpc}, servo frames ${stream}, HTTP ${JSON.stringify(http)})`);
      };
      await send('allowed target', () => cartSend(S.obs.positions.slice(0, S.dof)), family ? 1 : 0);
      await send('out-of-range target', () => cartSend(S.obs.positions.slice(0, S.dof).map(() => 999)), 0);
      await send('short target', () => cartSend([0.1]), 0);
      check(c.errors.length === 0, `${tag} no page errors (${c.errors.join(' | ')})`);
    } finally { await c.ctx.close(); await armd.stop(); }
  }
}

/* ---------- descriptor matrix: every control element and transport against armUi ----------
   For each profile: the exact set of allowed kinds, the controls shown, and per probe (keys, Simple/Expert
   switch + translation pad, Inspect, wizard move_to / Capture, REST and WS Cartesian writers, gripper,
   move_relative, B601 servo, an unknown action route) the frames that leave the page: some when allowed,
   zero otherwise. Jog direction per declared ui.jog_sign (+1 when undeclared). */
const DM_PROFILE = PROFILES.dm;
function variant(src, id, edit) {
  const p = JSON.parse(fs.readFileSync(src, 'utf8'));
  p.profile_id = id; if (p.urdf) p.urdf = path.join(path.dirname(src), p.urdf);
  edit(p);
  const f = path.join(tmp, id + '.json'); fs.writeFileSync(f, JSON.stringify(p)); return f;
}
const KINDS = ['cart_mode', 'view_frame', 'move_relative', 'servo:b601', 'servo:so', 'servo:joint', 'preset:inspect', 'preset:home', 'preset:park', 'calib.wizard', 'calib.hand_eye', 'move_to:wizard', 'move_to', 'gripper'];
const BASE = ['servo:joint', 'preset:home', 'preset:park'];
const MATRIX = [
  { name: 'B601-DM', file: () => DM_PROFILE, sign: [-1, 1, -1, -1, 1, 1], jaw: 6,
    allow: [...BASE, 'cart_mode', 'view_frame', 'servo:b601', 'preset:inspect', 'calib.wizard', 'calib.hand_eye', 'move_to:wizard', 'gripper'] },
  { name: 'SO-ARM101', file: () => PROFILES.so, sign: [-1, 1, -1, -1, 1], jaw: 5, allow: [...BASE, 'cart_mode', 'move_relative', 'servo:so', 'preset:inspect', 'gripper'] },
  { name: 'SO-ARM100', file: () => path.join(ROOT, 'profiles', 'so_arm100.json'), sign: [-1, 1, -1, -1, 1], jaw: 5, allow: [...BASE, 'cart_mode', 'move_relative', 'servo:so', 'preset:inspect', 'gripper'] },
  { name: 'B601-RS', file: () => variant(path.join(ROOT, 'profiles', 'rebot_b601_rs.json'), 'rebot_b601_rs_t', () => {}), sign: [1, 1, 1, 1, 1, 1], jaw: null, allow: BASE },
  { name: 'custom 6-joint no-decl', file: () => variant(path.join(ROOT, 'profiles', 'rebot_b601_rs.json'), 'custom_six', (p) => { delete p.ui; }), sign: [1, 1, 1, 1, 1, 1], jaw: null, allow: BASE },
  { name: 'custom 7-joint jaw no-decl', file: () => variant(DM_PROFILE, 'custom_seven_jaw', (p) => { delete p.ui; }), sign: [1, 1, 1, 1, 1, 1], jaw: 6, allow: [...BASE, 'gripper'] },
  { name: 'so_arm 7-joint move_relative', file: () => variant(DM_PROFILE, 'so_arm_seven', (p) => { p.ui = { cartesian: 'move_relative' }; delete p.damiao_ranges; delete p.damiao_gripper; delete p.torque_guard; }), sign: [1, 1, 1, 1, 1, 1], jaw: 6,
    allow: [...BASE, 'cart_mode', 'move_relative', 'servo:so', 'gripper'] },
];
const KEY_J = [['KeyD', 0], ['ArrowUp', 2]];

async function caseMatrix(browser, spec) {
  const armd = await startArmd(spec.file());
  const c = await openCockpit(browser, armd.port);
  const tag = `matrix ${spec.name}:`;
  const motion = (from, hfrom) => [
    ...c.sent.slice(from).filter((f) => f.type === 'servo' || f.type === 'preset' || (f.type === 'command' && /^\/api\/v1\/(motion|action)\//.test(f.path) && f.path !== '/api/v1/motion/stop'))
      .map((f) => (f.type === 'command' ? f.path : f.type)),
    ...c.http.slice(hfrom).filter((p) => /^\/api\/v1\/(motion|action)\//.test(p) && p !== '/api/v1/motion/stop')];
  const probe = async (label, fn, expect, ms = 500) => {
    await c.page.evaluate(() => { releaseAll(); if (canSendStop()) api('/api/v1/motion/stop', {}, { quiet: true }).catch(() => {}); }); await sleep(400);
    const m = c.sent.length, h = c.http.length;
    await fn(); await sleep(ms);
    const out = motion(m, h);
    check(expect ? out.length > 0 : out.length === 0, `${tag} ${label} ${expect ? 'sends' : 'sends nothing'} (${JSON.stringify([...new Set(out)])} x${out.length})`);
    return out;
  };
  try {
    // 1. the authority: exact allowed kinds
    const allowed = await c.page.evaluate((kinds) => kinds.filter((k) => {
      const [kind, x] = k.split(':');
      if (kind === 'servo') return armUi.allows('servo', { via: x, targets: S.obs.positions.slice(0, S.dof) });
      if (kind === 'preset') return armUi.allows('preset', { name: x });
      if (kind === 'move_to') return armUi.allows('move_to', { via: x });
      return armUi.allows(kind);
    }), KINDS);
    check(JSON.stringify(allowed.sort()) === JSON.stringify([...spec.allow].sort()), `${tag} allowed kinds ${JSON.stringify(allowed)} (want ${JSON.stringify([...spec.allow].sort())})`);

    // 2. controls shown from the same answers
    const ui = await c.page.evaluate(() => {
      const shown = (sel) => [...document.querySelectorAll(sel)].some((e) => !e.closest('[hidden]'));
      return { cartBtn: shown('#mode-seg [data-mode="cart"]'), pads: [...document.querySelectorAll('.armui-cart')].map((e) => !e.hidden),
        inspect: shown('[data-preset="inspect"]') || shown('[data-ex-preset="inspect"]'), frame: !document.getElementById('frame-seg-e').hidden,
        wizard: cwDofOk(), jaw: shown('#grip-col'), kbCart: [...document.querySelectorAll('.kbd-help .kb-cart')].some((e) => !e.hidden) };
    });
    const a = (k) => spec.allow.includes(k);
    check(ui.cartBtn === a('cart_mode') && ui.pads.length === 4 && ui.pads.every((x) => x === a('cart_mode')) && ui.kbCart === a('cart_mode'),
      `${tag} Cartesian button, Simple translation pads and keyboard help follow cart_mode (${JSON.stringify(ui)})`);
    check(ui.inspect === a('preset:inspect') && ui.frame === a('view_frame') && ui.wizard === a('calib.wizard') && ui.jaw === (spec.jaw != null),
      `${tag} Inspect / view frame / wizard / jaw controls (${JSON.stringify(ui)})`);
    if (await c.page.evaluate(() => typeof calRender === 'function')) {
      const cap = await c.page.evaluate(() => { calRender(); return document.getElementById('calib-cap').disabled; });
      check(cap === !a('calib.hand_eye'), `${tag} hand-eye Capture ${cap ? 'disabled' : 'enabled'}`);
    }

    await enable(c.page);
    // 3. keys: joint jog direction per declared sign
    for (const [code, j] of KEY_J) {
      await sleep(300);
      const q0 = (await measured(c.page))[j], m = c.sent.length;
      await holdKey(c.page, code, 500);
      const fr = c.servo(m), d = fr.length ? fr[fr.length - 1][j] - q0 : NaN;
      check(fr.length > 0 && Math.sign(d) === spec.sign[j] && Math.abs(d) > 0.005, `${tag} Positive J${j + 1} (${code}) moves ${spec.sign[j] > 0 ? '+' : '-'}rad (start ${q0.toFixed(3)}, last ${fr.length ? fr[fr.length - 1][j].toFixed(3) : '-'})`);
    }
    await probe('jaw key Z', () => holdKey(c.page, 'KeyZ', 400), spec.jaw != null);

    // 4. Simple / Expert switch and the Simple translation pad
    await c.page.click('#ui-seg [data-ui="simple"]'); await sleep(250);
    const mode = await c.page.evaluate(() => S.mode);
    check((mode === 'cart') === a('cart_mode'), `${tag} Simple mode enters ${mode}`);
    const pad = await probe('Simple translation pad', async () => {
      await c.page.evaluate(() => { C.axes.sxy = [0, 1]; }); await sleep(700); await c.page.evaluate(() => { C.axes.sxy = [0, 0]; });
    }, a('cart_mode'));
    // the declared family's implementation only: B601 client IK streams servo frames, move_relative sends move_relative
    const want = a('servo:b601') ? 'servo' : a('move_relative') ? '/api/v1/action/move_relative' : null;
    check(pad.every((x) => x === want), `${tag} translation pad uses ${want || 'nothing'} (${JSON.stringify([...new Set(pad)])})`);
    await c.page.click('#ui-seg [data-ui="expert"]'); await sleep(250);
    check(await c.page.evaluate(() => S.ui === 'expert' && (S.mode !== 'cart' || armUi.allows('cart_mode'))), `${tag} back in Expert`);

    // 5. Inspect (button path and direct call), wizard move_to, hand-eye, transports, gripper, move_relative, B601 servo
    const insp = await probe('Inspect', () => c.page.evaluate(() => runPreset('inspect')), a('preset:inspect'), 700);
    check(insp.every((x) => x === 'preset'), `${tag} Inspect sends preset frames only (${JSON.stringify(insp)})`);
    await probe('wizard move_to', () => c.page.evaluate(() => commandRPC('/api/v1/action/move_to', { position: [0.25, 0, 0.25], orientation: { quat: [0, 1, 0, 0] }, speed: { linear: 0.03, angular: 0.3 }, tag: 'test' }, true, 2000, { arm: { via: 'wizard' } }).catch(() => {})), a('move_to:wizard'));
    await probe('move_to without the wizard', () => c.page.evaluate(() => commandRPC('/api/v1/action/move_to', { position: [0.25, 0, 0.25] }).catch(() => {})), false);
    await probe('calibration hover', () => c.page.evaluate(() => commandRPC('/api/v1/action/calib_hover', {}).catch(() => {})), a('calib.wizard'));
    for (const tx of ['rest', 'ws']) {
      await probe(`Cartesian writer (${tx})`, () => c.page.evaluate((x) => { const o = CFG.cart.tx; CFG.cart.tx = x; try { cartSend(S.obs.positions.slice(0, S.dof)); } finally { CFG.cart.tx = o; } }, tx), a('cart_mode'));
    }
    await probe('B601 servo frame', () => c.page.evaluate(() => sendServoFrame(S.obs.positions.slice(0, S.dof), 'b601')), a('servo:b601'));
    await probe('joint servo through api()', () => c.page.evaluate(() => api('/api/v1/motion/servo', { targets: S.obs.positions.slice(0, S.dof), epoch_id: S.epoch }, { quiet: true }).catch(() => {})), true);
    await probe('out-of-range servo target', () => c.page.evaluate(() => sendServoFrame(S.obs.positions.slice(0, S.dof).map(() => 999))), false);
    await probe('gripper action', () => c.page.evaluate(() => commandRPC('/api/v1/action/gripper', { command: 'open' }).catch(() => {})), a('gripper'));
    await probe('move_relative', () => c.page.evaluate(() => commandRPC('/api/v1/action/move_relative', { frame: 'base', d: [0, 0, 0.001] }).catch(() => {})), a('move_relative'));
    await probe('unknown action route', () => c.page.evaluate(() => commandRPC('/api/v1/action/teleport', {}).catch(() => {})), false);
    // server actions: allowed and sent exactly when armd publishes the capability
    const caps = await c.page.evaluate(() => fetch('/api/v1/observation/schema').then((x) => x.json()).then((j) => j.capabilities || {}));
    const box = [0.4, 0.4, 0.6, 0.6];
    for (const [kind, route, body, cap] of [['grasp', '/api/v1/action/grasp', { dry_run: true, label: 'cup', box_norm: box }, caps.grasp === true],
      ['measure', '/api/v1/action/measure_multiview', { label: 'cup', target: { box_norm: box } }, caps.measure_multiview === true],
      ['move_to_pose', '/api/v1/action/move_to_pose', { name: 'no_such_pose' }, caps.poses === true],
      ['run_sequence', '/api/v1/action/run_sequence', { id: 'no_such_seq' }, !!(caps.teach && caps.teach.sequences === true)],
      ['replay', '/api/v1/action/replay', { episode: 'no_such_ep' }, caps.replay === true]]) {
      check(await c.page.evaluate((k) => armUi.allows(k), kind) === cap, `${tag} armUi ${kind} follows the capability (${cap})`);
      await probe(`${kind} action (capability ${cap})`, () => c.page.evaluate(([p, b]) => commandRPC(p, { ...b, ts_ms: Date.now() }).catch(() => {}), [route, body]), cap);
    }
    await probe('home', () => c.page.evaluate(() => commandRPC('/api/v1/motion/home', {}).catch(() => {})), true, 300);
    check(c.errors.length === 0, `${tag} no page errors (${c.errors.join(' | ')})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

(async () => {
  if (!fs.existsSync(ARMD_BIN)) throw new Error(`armd binary not found at ${ARMD_BIN}`);
  const browser = await chromium.launch();
  try {
    const only = process.env.MATRIX_ONLY;
    const cases = [['so', caseSo], ['six', caseSix], ['dm', caseDm], ['rest', caseRest], ...MATRIX.map((m) => [m.name, (b) => caseMatrix(b, m)])];
    for (const [name, fn] of cases.filter(([n]) => !only || n.includes(only))) {
      try { await fn(browser); } catch (e) { fails++; log(`FAIL ${name}: ${e.stack || e}`); }
    }
  } finally { await browser.close(); fs.rmSync(tmp, { recursive: true, force: true }); }
  log(fails ? `FAILED ${fails} check(s)` : 'PASS all arm profile checks');
  process.exit(fails ? 1 : 0);
})();
