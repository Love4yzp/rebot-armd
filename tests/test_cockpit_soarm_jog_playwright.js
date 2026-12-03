// SO-ARM101 simple-mode jog continuity (move_relative Cartesian family) against real `armd --follower mock`.
//
// At 30 % speed (CFG.cart.vmax 0.30 m/s, wmax 1.5 rad/s):
// - translate stick held 3 s: TCP speed >= 0.8 x the planned speed of the chunks (chunk length / planned path time)
//   and >= 15 mm/s (the 4.5 mm settle-per-chunk cockpit measured 5.7 mm/s); after the first 300 ms no 150 ms window
//   with a constant command; the chunks carry `jog: true`; pointerup sends /motion/stop.
//   The 0.09 m/s stick speed is not reached from the SO-ARM101 home pose: armd plans each chunk under the profile's
//   planned_max_velocity 0.5 rad/s, which gives 31.5 mm chunks of 1.4-1.8 s there (logged as `plan_mps`).
// - attitude stick (pitch) held 1.5 s: |dJ4 commanded| >= 0.8 x 0.45 rad/s x 1.5 s = 0.54 rad.
// - B601-DM guard: the translate stick still streams client-IK servo frames and sends no move_relative.
// Run: RUSTC_WRAPPER= cargo build --bin armd && node tests/test_cockpit_soarm_jog_playwright.js
// Ports: PORT_BASE (default 28892) and PORT_BASE + 1. SOFT=1 logs failed checks and continues
// (old cockpit: COCKPIT_API_DIR=<old checkout>/src/api).
'use strict';

const SOFT = !!process.env.SOFT;
let fails = 0;
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const { spawn } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const OLD_PAGE = process.env.COCKPIT_API_DIR ? require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(process.env.COCKPIT_API_DIR) : null;
const PORT_BASE = Number(process.env.PORT_BASE) || 28892;
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
if (FORBIDDEN_PORTS.has(PORT_BASE) || FORBIDDEN_PORTS.has(PORT_BASE + 1)) throw new Error(`forbidden port ${PORT_BASE}`);
const PROFILES = { so: path.join(ROOT, 'profiles', 'so_arm101.json'), dm: path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json') };
const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
const check = (ok, msg) => {
  if (ok) { log(`ok   ${msg}`); return; }
  fails++; log(`FAIL-ASSERT ${msg}`);
  if (!SOFT) throw new Error(msg);
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-sojog-'));

async function startArmd(config, port) {
  // A server already on the port (a stale run) would answer instead of this armd.
  const busy = await fetch(`http://127.0.0.1:${port}/api/v1/observation`).then(() => true, () => false);
  if (busy) throw new Error(`port ${port} already in use`);
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', config, '--port', String(port), '--no-operator-auth', '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
    cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(tmp, `poses-${port}.json`), ARMD_SEQUENCES: path.join(tmp, `seq-${port}.json`) },
  });
  const out = []; child.stdout.on('data', (c) => out.push(String(c))); child.stderr.on('data', (c) => out.push(String(c)));
  const stop = () => new Promise((res) => { if (child.exitCode !== null) return res(); child.once('exit', res); child.kill('SIGTERM'); setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000); });
  for (let i = 0; ; i++) {
    try { if ((await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok) break; } catch (_) {}
    if (i > 60) { await stop(); throw new Error(`armd not up on ${port}: ${out.join('')}`); }
    await sleep(250);
  }
  return { port, stop };
}

async function openCockpit(browser, port) {
  const ctx = await browser.newContext({ viewport: { width: 390, height: 844 }, locale: 'zh-CN' });
  const page = await ctx.newPage();
  const errors = [], sent = [], recv = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('request', (r) => { if (r.method() === 'POST') sent.push({ type: 'http', path: new URL(r.url()).pathname, t: Date.now() }); });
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
    ws.onMessage((raw) => { try { const m = JSON.parse(String(raw)); m.t = Date.now(); sent.push(m); } catch (_) {} server.send(raw); });
    server.onMessage((raw) => {
      try { const m = JSON.parse(String(raw)); if (m.type === 'command_ack' || m.type === 'command_reject') recv.push({ ...m, t: Date.now() }); } catch (_) {}
      ws.send(raw);
    });
  });
  await page.goto(`http://127.0.0.1:${port}/?ui=expert`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 })
    .catch(async (e) => {
      const st = await page.evaluate(() => ({ fresh: typeof obsFresh === 'function' && obsFresh(), loaded: typeof S === 'object' && S.schemaLoaded })).catch((x) => String(x));
      throw new Error(`${e.message}; state ${JSON.stringify(st)}; page errors: ${errors.join(' | ')}`);
    });
  for (let i = 0; i < 3; i++) {
    await page.waitForFunction(() => { const e = document.getElementById('btn-enable'); return e && !e.disabled && obsFresh() && S.state === 'Idle'; }, null, { timeout: 8000 });
    const b = await (await page.waitForSelector('#btn-enable', { state: 'visible' })).boundingBox();
    await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2); await page.mouse.down(); await sleep(900); await page.mouse.up();
    if (await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null, null, { timeout: 3000 }).then(() => true, () => false)) break;
  }
  await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null && S.obs?.is_torqued === true, null, { timeout: 8000 });
  await page.evaluate(() => setSpeed(0)); // 30 %
  await page.click('#ui-seg [data-ui="simple"]'); await sleep(500);
  await page.evaluate(() => { window.__smp = []; window.__iv = setInterval(() => { const o = S.obs; if (o) window.__smp.push([performance.now(), o.tcp?.xyz_m?.slice(), o.commanded_positions?.slice()]); }, 20); });
  return { ctx, page, sent, recv, errors };
}

// Holds `set` for `ms`, returns the page samples [t, tcp, commanded] taken meanwhile and the frames sent.
async function hold(c, set, clear, ms) {
  await c.page.waitForFunction(() => !(S.obs?.action?.state === 'running'), null, { timeout: 8000 }).catch(() => {});
  await sleep(300);
  const m = c.sent.length, r = c.recv.length;
  await c.page.evaluate(() => { window.__smp.length = 0; });
  await c.page.evaluate(set); await sleep(ms); await c.page.evaluate(clear);
  const smp = await c.page.evaluate(() => window.__smp.slice());
  await sleep(800);
  return { smp, frames: c.sent.slice(m), acks: c.recv.slice(r) };
}
const isMoveRel = (f) => (f.type === 'command' && f.path === '/api/v1/action/move_relative') || (f.type === 'http' && f.path === '/api/v1/action/move_relative');

async function caseSo(browser) {
  const armd = await startArmd(PROFILES.so, PORT_BASE);
  let c = null;
  try {
    c = await openCockpit(browser, armd.port);
    // Translate: x+ for 3 s.
    const { smp, frames, acks } = await hold(c, () => { C.axes.sxy = [0, 1]; }, () => { C.axes.sxy = [0, 0]; }, 3000);
    const mr = frames.filter(isMoveRel);
    log('start', JSON.stringify({ cmd: smp[0][2].map((x) => +x.toFixed(3)), tcp: smp[0][1].map((x) => +x.toFixed(3)) }));
    for (const a of acks.filter((x) => x.type === 'command_reject')) log('reject', a.code, a.message);
    const p0 = smp[0][1], p1 = smp[smp.length - 1][1], dur = (smp[smp.length - 1][0] - smp[0][0]) / 1000;
    const v = Math.hypot(p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]) / dur;
    const body = mr.find((f) => f.body || f.params || f.args);
    log('translate', JSON.stringify({ chunks: mr.length, tcp_mps: +v.toFixed(4), body: body && JSON.stringify(body.body || body.params || body.args) }));
    // Planned speed of the chunks: ack expected_duration_s = path time + 0.5 s.
    const len = (f) => Math.hypot(...(f.body?.d || [0, 0, 0]));
    const okAcks = acks.filter((a) => a.type === 'command_ack' && a.expected_duration_s > 0.5);
    const planT = okAcks.reduce((t, a) => t + a.expected_duration_s - 0.5, 0);
    const planMps = okAcks.length ? mr.slice(0, okAcks.length).reduce((d, f) => d + len(f), 0) / planT : 0;
    log('translate plan', JSON.stringify({ plan_mps: +planMps.toFixed(4), chunk_s: okAcks.map((a) => +(a.expected_duration_s - 0.5).toFixed(3)) }));
    check(okAcks.length > 0 && v >= 0.8 * planMps, `SO translate 30 %: TCP speed ${(v * 1000).toFixed(1)} mm/s >= 0.8 x planned ${(planMps * 1000).toFixed(1)} mm/s (${mr.length} chunks)`);
    check(v >= 0.015, `SO translate 30 %: TCP speed ${(v * 1000).toFixed(1)} mm/s >= 15 mm/s over ${dur.toFixed(2)} s`);
    // Longest constant-command run after the first 300 ms of the hold.
    let longest = 0, runStart = null;
    for (let i = 1; i < smp.length; i++) {
      if (smp[i][0] - smp[0][0] < 300) continue;
      const still = Math.max(...smp[i][2].slice(0, 5).map((x, j) => Math.abs(x - smp[i - 1][2][j]))) < 1e-5;
      if (still) { runStart ??= smp[i - 1][0]; longest = Math.max(longest, smp[i][0] - runStart); } else runStart = null;
    }
    check(longest < 150, `SO translate: no 150 ms constant-command window after 300 ms (longest ${longest.toFixed(0)} ms)`);
    const jogCap = await c.page.evaluate(() => S.caps?.move_relative_jog === true);
    check(!jogCap || (mr.length > 0 && mr.every((f) => (f.body || f.params || f.args || {}).jog === true)), `SO translate: chunks carry jog: true (capability ${jogCap})`);

    // Attitude: pitch for 1.5 s.
    const att = await hold(c, () => { C.axes.sp = 1; }, () => { C.axes.sp = 0; }, 1500);
    const dj4 = Math.abs(att.smp[att.smp.length - 1][2][3] - att.smp[0][2][3]);
    const servo = att.frames.filter((f) => f.type === 'servo').length;
    check(dj4 >= 0.54, `SO attitude 30 %: |dJ4 cmd| ${dj4.toFixed(3)} rad >= 0.54 rad over 1.5 s (${servo} servo frames)`);

    // Pointer release on the translate pad sends /motion/stop.
    await c.page.waitForFunction(() => !(S.obs?.action?.state === 'running'), null, { timeout: 8000 }).catch(() => {});
    const pad = await c.page.$('#pad-sxy'), box = pad && await pad.boundingBox();
    check(!!(box && box.width > 0), 'SO: translate pad visible in simple mode');
    if (box && box.width > 0) {
      await c.page.mouse.move(box.x + box.width / 2, box.y + box.height / 2); await c.page.mouse.down();
      await c.page.mouse.move(box.x + box.width / 2, box.y + 2, { steps: 5 }); await sleep(700);
      const m = c.sent.length;
      await c.page.mouse.up(); await sleep(400);
      const stops = c.sent.slice(m).filter((f) => f.path === '/api/v1/motion/stop');
      check(stops.length >= 1, `SO: pointerup sends /motion/stop (${stops.length})`);
      await sleep(500);
      const act = await c.page.evaluate(() => S.obs?.action?.state);
      check(act !== 'running', `SO: no action running after release (${act})`);
    }
    check(c.errors.length === 0, `SO: no page errors (${c.errors.join(' | ')})`);
  } finally { if (c) await c.ctx.close(); await armd.stop(); }
}

async function caseDm(browser) {
  const armd = await startArmd(PROFILES.dm, PORT_BASE + 1);
  let c = null;
  try {
    c = await openCockpit(browser, armd.port);
    const { frames } = await hold(c, () => { C.axes.sxy = [0, 1]; }, () => { C.axes.sxy = [0, 0]; }, 700);
    const servo = frames.filter((f) => f.type === 'servo').length, mr = frames.filter(isMoveRel).length;
    check(servo > 10 && mr === 0, `B601-DM translate: client-IK servo stream unchanged (${servo} servo frames, ${mr} move_relative)`);
    check(c.errors.length === 0, `DM: no page errors (${c.errors.join(' | ')})`);
  } finally { if (c) await c.ctx.close(); await armd.stop(); }
}

(async () => {
  if (!fs.existsSync(ARMD_BIN)) throw new Error(`armd binary not found at ${ARMD_BIN}`);
  const browser = await chromium.launch();
  try {
    for (const [name, fn] of [['so', caseSo], ['dm', caseDm]]) {
      try { await fn(browser); } catch (e) { fails++; log(`FAIL ${name}: ${e.stack || e}`); }
    }
  } finally { await browser.close(); fs.rmSync(tmp, { recursive: true, force: true }); }
  log(fails ? `FAILED ${fails} check(s)` : 'PASS all SO jog checks');
  process.exit(fails ? 1 : 0);
})();
