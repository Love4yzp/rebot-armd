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

async function openCockpit(browser, port) {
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
  await page.goto(`http://127.0.0.1:${port}/?ui=expert`);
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
  joint: r.dataset.joint ?? null, l2: r.querySelector('.l2')?.textContent ?? '', grip: r.classList.contains('grip'), unit: r.querySelector('.jval small')?.textContent ?? '' })));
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
    check(rows.every((r, i) => r.l2.includes(names[i])), `SO: each row shows its schema name (${rows.map((r) => r.l2).join(' | ')})`);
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

    // REST servo writer validates first: [999] sends nothing, a valid 6-value target sends one request.
    // api() carries actuator paths over the socket RPC or HTTP: count both.
    const servoReq = (h, w) => c.http.slice(h).filter((p) => p === '/api/v1/motion/servo').length + c.sent.slice(w).filter((f) => JSON.stringify(f).includes('/api/v1/motion/servo')).length;
    h0 = c.http.length; m = c.sent.length;
    const rest = await c.page.evaluate(() => { const tx = CFG.cart.tx; CFG.cart.tx = 'rest'; try { cartSend([999]); } finally { CFG.cart.tx = tx; } return tx; });
    await sleep(300);
    check(servoReq(h0, m) === 0, `six/no jaw: REST cartSend([999]) sends no /motion/servo (${JSON.stringify(c.http.slice(h0))}; tx was ${rest})`);
    h0 = c.http.length; m = c.sent.length;
    await c.page.evaluate(() => { const tx = CFG.cart.tx; CFG.cart.tx = 'rest'; try { cartSend(S.obs.positions.slice(0, S.dof)); } finally { CFG.cart.tx = tx; } });
    await sleep(500);
    check(servoReq(h0, m) === 1, `six/no jaw: REST cartSend(valid) sends one /motion/servo (positive control, http ${JSON.stringify(c.http.slice(h0))}, ws ${JSON.stringify(c.sent.slice(m).map((f) => f.type + (f.path ? ':' + f.path : '')))})`);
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
  } finally { await c.ctx.close(); await armd.stop(); }
}

(async () => {
  if (!fs.existsSync(ARMD_BIN)) throw new Error(`armd binary not found at ${ARMD_BIN}`);
  const browser = await chromium.launch();
  try {
    for (const [name, fn] of [['so', caseSo], ['six', caseSix], ['dm', caseDm]]) {
      try { await fn(browser); } catch (e) { fails++; log(`FAIL ${name}: ${e.stack || e}`); }
    }
  } finally { await browser.close(); fs.rmSync(tmp, { recursive: true, force: true }); }
  log(fails ? `FAILED ${fails} check(s)` : 'PASS all arm profile checks');
  process.exit(fails ? 1 : 0);
})();
