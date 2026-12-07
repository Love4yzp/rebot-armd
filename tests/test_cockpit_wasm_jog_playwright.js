// Cockpit opt-in WASM Cartesian jog (`?cart=wasm`, wasm-jog-spec r10 §3) against real `armd --follower mock`,
// SO-ARM101 and B601-DM: A4 (speed, cadence, pitch hold, release), A5 (fences), A7 (fallback), T12 (input gate),
// T16 (no change without the flag), T17 (blur with the Stop dropped), T18 (Idle fence on a mode switch, button
// lostpointercapture), U1 (model load after the operator unlock without a page reload).
//
// Server fields of phase B1 (observation `stop_generation`, `jog_gen`, `jog_cause`, `jog_echo`; replies tagged
// `jog {armed, seq}`) and the live SO-ARM101 / B601-DM kinematics models come directly from real `armd`.
// The WebSocket proxy is a passive recorder with explicit fault-injection switches (`dropStop` for T12/T17,
// `modelRev` for A5 model-change fence).
//
// Needs: armd built with ARMD_JOG_WASM (scripts/build_jog_wasm.sh).
// Run: node tests/test_cockpit_wasm_jog_playwright.js   (SHOT_DIR=<dir> keeps screenshots, CASES=a4,a5,... selects)
'use strict';

const fs = require('node:fs');
const http = require('node:http');
const crypto = require('node:crypto');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn, execFileSync } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-wasmjog-shots-'));
const CASES = new Set((process.env.CASES || 'a4,a5,a7,a8,floor,limits,t12,t16,t17,t18,u1,shots').split(','));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PROFILES = { so: path.join(ROOT, 'profiles', 'so_arm101.json'), dm: path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json') };
const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
let fails = 0;
const results = { metrics: {}, consoleErrors: [] };
const check = (ok, msg) => {
  log(`${ok ? 'ok  ' : 'FAIL'} ${msg}`);
  if (!ok) fails++;
};
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function waitFor(fn, ms, label) {
  const end = Date.now() + ms;
  for (;;) { const v = await fn(); if (v) return v; if (Date.now() > end) throw new Error(`timeout waiting for ${label}`); await sleep(25); }
}
async function freePort() {
  for (;;) {
    const port = await new Promise((res, rej) => { const s = net.createServer(); s.once('error', rej); s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => res(p)); }); });
    if (port >= 19000 && !FORBIDDEN_PORTS.has(port)) return port;
  }
}
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-wasmjog-'));

async function startArmd(config, { operatorPin = null, extraEnv = {} } = {}) {
  const port = await freePort();
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', config, '--port', String(port), ...(operatorPin ? ['--operator-pin', operatorPin] : ['--no-operator-auth']), '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
    cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(tmp, `poses-${port}.json`), ARMD_SEQUENCES: path.join(tmp, `seq-${port}.json`), ARMD_CALIBRATION: path.join(tmp, `calib-${port}.json`), ARMD_GRASP_SETUP: path.join(tmp, `grasp-${port}.json`), ...extraEnv },
  });
  const pid = child.pid; // killed by this recorded child only
  const out = []; child.stdout.on('data', (c) => out.push(String(c))); child.stderr.on('data', (c) => out.push(String(c)));
  const stop = () => new Promise((res) => { if (child.exitCode !== null) return res(); child.once('exit', res); child.kill('SIGTERM'); setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000); });
  try { await waitFor(async () => { try { return (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok; } catch (_) { return false; } }, 15000, 'armd up'); } catch (e) { await stop(); throw new Error(e.message + out.join('')); }
  return { port, pid, stop, out };
}

/* ---------- WebSocket proxy: passive recorder + explicit fault injection ---------- */
function makeProxy() {
  const px = {
    dropStop: false, modelRev: null,
    frames: [], sentAll: [], obs: [], stops: [], serverRejects: [], client: null,
  };
  px.fromClient = (raw, server) => {
    let m; try { m = JSON.parse(String(raw)); } catch (_) { server.send(raw); return; }
    const now = Date.now();
    px.sentAll.push({ t: now, type: m.type, path: m.path, jog: !!m.jog, rev: m.model_rev !== undefined });
    if (m.type === 'servo') {
      px.frames.push({ t: now, jog: m.jog || null, model_rev: m.model_rev, positions: m.positions, generation: m.generation });
    }
    if (m.type === 'command' && m.path === '/api/v1/motion/stop') {
      px.stops.push({ t: now, request_id: m.request_id });
      if (px.dropStop) return;
    }
    server.send(raw);
  };
  px.fromServer = (raw) => {
    let o; try { o = JSON.parse(String(raw)); } catch (_) { px.client.send(raw); return; }
    if (o.type === 'servo_reject' || o.type === 'command_reject') { px.serverRejects.push(o); }
    let rewrite = false;
    if (!o.type && Array.isArray(o.positions) && o.safety_state !== undefined) {
      if (px.modelRev) { o.model_rev = px.modelRev; rewrite = true; }
      px.obs.push({ t: Date.now(), ts: o.timestamp, tcp: o.tcp, positions: o.positions, commanded: o.commanded_positions, jog_gen: o.jog_gen, stop_generation: o.stop_generation, jog_cause: o.jog_cause, jog_echo: o.jog_echo, velocities: o.velocities });
      if (px.obs.length > 4000) px.obs.splice(0, 1000);
    }
    px.client.send(rewrite ? JSON.stringify(o) : raw);
  };
  return px;
}

// a page fulfilled by the route has no network origin; Chrome's local network access checks would block its
// WebSocket to 127.0.0.1
const LAUNCH = { args: ['--disable-features=LocalNetworkAccessChecks,LocalNetworkAccessChecksWebSockets,BlockInsecurePrivateNetworkRequests'] };
let CURRENT_PAGE = null;
const currentPage = () => (CURRENT_PAGE ||= require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(path.join(ROOT, 'src/api')));

async function openCockpit(browser, armd, prof, { query = '?ui=expert&cart=wasm&wj_trace=1', lang = 'en', width = 1280, height = 900, model = null, wasm404 = false, page: oldPage = null } = {}) {
  const ctx = await browser.newContext({ viewport: { width, height }, locale: lang === 'zh' ? 'zh-CN' : 'en-US' });
  await ctx.addInitScript((l) => {
    try { localStorage.setItem('lang', l); } catch (_) {}
    window.__sent = []; window.__rel = []; window.__blur = [];
    const send = WebSocket.prototype.send;
    WebSocket.prototype.send = function (d) { try { const m = JSON.parse(String(d)); window.__sent.push({ t: performance.now(), type: m.type, path: m.path, jog: m.jog || null, model_rev: m.model_rev, keys: Object.keys(m).join(',') }); } catch (_) {} return send.call(this, d); };
    window.addEventListener('keyup', () => window.__rel.push(performance.now()), true);
    window.addEventListener('blur', (e) => { if (e.target === window) window.__blur.push(performance.now()); }, true);
  }, lang);
  const page = await ctx.newPage();
  const errors = [], consoleErrors = [], http = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('console', (m) => { if (m.type() === 'error') consoleErrors.push(m.text()); });
  page.on('request', (r) => { const u = new URL(r.url()); if (r.method() === 'POST') http.push({ t: Date.now(), path: u.pathname }); });
  const px = makeProxy();
  const port = armd.port;
  await page.route('**/*', async (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    // the page of this working tree (assembled now), or the baseline of T16; EMBEDDED=1 uses the page built into armd
    const pageBody = oldPage || (process.env.EMBEDDED ? null : currentPage());
    if (pageBody && (u.pathname === '/' || u.pathname === '/index.html')) return route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: pageBody });
    if (!process.env.EMBEDDED && u.pathname === '/assets/jog_wasm.js') return route.fulfill({ status: 200, contentType: 'application/javascript; charset=utf-8', body: fs.readFileSync(path.join(ROOT, 'src/api/jog_wasm.js'), 'utf8') });
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    if (u.pathname === '/api/v1/kinematics/jog.wasm' && wasm404) return route.fulfill({ status: 404, contentType: 'application/json', body: '{"code":"NOT_FOUND"}' });
    if (u.pathname === '/api/v1/kinematics/model' && model) {
      const res = await route.fetch();
      const body = model(await res.json());
      return route.fulfill({ status: res.status(), contentType: 'application/json', headers: { 'cache-control': 'no-store' }, body: JSON.stringify(body) });
    }
    return route.continue();
  });
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    if (!/\/api\/v1\/ws$/.test(new URL(ws.url()).pathname)) { ws.onMessage((raw) => server.send(raw)); server.onMessage((raw) => ws.send(raw)); return; }
    px.client = ws;
    ws.onMessage((raw) => { if (px.client === ws) px.fromClient(raw, server); else server.send(raw); });
    server.onMessage((raw) => { if (px.client === ws) px.fromServer(raw); else ws.send(raw); });
  });
  page.on('console', (m) => { if (process.env.WJ_DEBUG) console.log('console', m.type(), m.text().slice(0, 300)); });
  await page.goto(`http://127.0.0.1:${port}/${query}`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 })
    .catch((e) => { throw new Error(`${e.message}; page errors: ${errors.join(' | ')}`); });
  return { ctx, page, px, errors, consoleErrors, http };
}

async function enable(page) {
  for (let i = 0; i < 3; i++) {
    await page.waitForFunction(() => { const e = document.getElementById('btn-enable'); return e && !e.disabled && obsFresh() && S.state === 'Idle'; }, null, { timeout: 8000 });
    const b = await (await page.waitForSelector('#btn-enable', { state: 'visible', timeout: 5000 })).boundingBox();
    await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2); await page.mouse.down(); await sleep(900); await page.mouse.up();
    if (await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null, null, { timeout: 3000 }).then(() => true, () => false)) break;
  }
  await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null && S.obs?.is_torqued === true, null, { timeout: 8000 });
}
// Start pose: SO-ARM101 the mock start, B601-DM a raised pose (the folded rest saturates a forward move).
const START = { so: [0, -0.2, 0.5, 0.5, 0, 0], dm: [0, -0.8, -1.2, 0.4, 0, 0, 0] };
const A4_SCALE = Number(process.env.A4_SCALE) || 0.1; // cockpit speed fraction of the A4 holds (CFG.speeds[0])
async function toStart(c, prof) {
  await c.page.evaluate(() => setMode('joint'));
  await c.page.evaluate((q) => api('/api/v1/motion/jog', { target_positions: q, epoch_id: S.epoch }), START[prof]);
  await waitFor(() => c.page.evaluate((q) => S.obs.positions.every((x, i) => Math.abs(x - q[i]) < 0.02) && S.obs.action?.state !== 'running', START[prof]), 15000, 'start pose');
  await c.page.evaluate(() => setMode('cart'));
  await sleep(300);
}
async function prepare(c, prof, { wasm = true } = {}) {
  await enable(c.page);
  await c.page.evaluate(() => { setSpeed(0); setMode('cart'); });
  if (START[prof]) {
    await c.page.evaluate((q) => api('/api/v1/motion/jog', { target_positions: q, epoch_id: S.epoch }), START[prof]);
    await waitFor(() => c.page.evaluate((q) => S.obs.positions.every((x, i) => Math.abs(x - q[i]) < 0.02) && S.obs.action?.state !== 'running', START[prof]), 15000, 'start pose');
    await sleep(300);
  }
  if (wasm) await c.page.waitForFunction(() => WJ.load === 'ready' && WJ.owns, null, { timeout: 15000 }).catch(async (e) => { throw new Error(`${e.message}; WJ ${JSON.stringify(await c.page.evaluate(() => ({ load: WJ.load, reason: WJ.reason, vars: WJ.reasonVars, owns: WJ.owns })))}`); });
}
// Every servo frame the page sent, as received by the proxy (before the stub refuses or forwards it), Node clock.
// window.__sent records only what reaches the server socket (Playwright's connectToServer copy), so it is not used here.
const jogSent = (c, from = 0) => c.px.frames.filter((f) => f.t >= from);
const pnow = () => Date.now();
const wj = (page) => page.evaluate(() => ({ vars: WJ.reasonVars, state: WJ.state, gate: WJ.gate, owns: WJ.owns, load: WJ.load, reason: WJ.reason, endedAt: WJ.endedAt, lastEnd: WJ.lastEnd, fallbackPending: WJ.fallbackPending, inputs: [...WJ.inputs.keys()] }));
async function waitIdle(page) { await waitFor(() => page.evaluate(() => WJ.state === 'Idle' && !wjStopOutstanding()), 4000, 'WASM Idle'); }
async function waitArmable(page) {
  await waitFor(() => page.evaluate(() => WJ.state === 'Idle' && !wjStopOutstanding() && WJ.gate === 'Open' && !wjGuard(S.obs)), 6000, 'armable')
    .catch(async (e) => { throw new Error(e.message + ' ' + JSON.stringify(await page.evaluate(() => ({ state: WJ.state, gate: WJ.gate, stop: wjStopOutstanding(), guard: wjGuard(S.obs), inputs: [...WJ.inputs.keys()], obsRev: S.obs.model_rev, rev: WJ.modelRev, jg: S.obs.jog_gen, ended: WJ.endedAt, sstate: S.state, lease: S.leaseGeneration, live: isLive(), fresh: obsFresh(), canMove: canMove() })))); });
}
async function holdUntilActive(page, code) {
  await page.keyboard.down(code);
  await waitFor(() => page.evaluate(() => WJ.state === 'Active'), 3000, 'Active after ' + code);
}

async function dumpLog(c) {
  if (!process.env.WJ_DEBUG) return;
  try { log('WJ.log ' + JSON.stringify(await c.page.evaluate(() => WJ.log.slice(-60)))); log('trace limited ' + JSON.stringify(await c.page.evaluate(() => { const h = {}; for (const x of WJ.trace) h[x.limited + '/' + x.st] = (h[x.limited + '/' + x.st] || 0) + 1; return h; })));
    log('server rejects ' + JSON.stringify((c.px.serverRejects || []).slice(-5)));
    const fr = c.px.frames.filter((f) => f.jog); const ob = c.px.obs.slice(-1)[0];
    log('last frame ' + JSON.stringify(fr.slice(-1)[0]) + ' obs ' + JSON.stringify(ob && { p: ob.positions, c: ob.commanded, tcp: ob.tcp, jog_gen: ob.jog_gen, jog_cause: ob.jog_cause })); } catch (_) {}
}
/* ---------- A4 ---------- */
async function caseA4(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof);
  try {
    await prepare(c, prof);
    await c.page.evaluate((k) => { CFG.speeds[0] = k; setSpeed(0); }, A4_SCALE);
    const period = await c.page.evaluate(() => WJ.period);
    const caps = await c.page.evaluate(() => WJ.caps);
    const scale = await c.page.evaluate(() => speedScale());
    const wantCaps = prof === 'so' ? { linear_mps: 0.09, angular_rps: 0.3 } : { linear_mps: 0.3, angular_rps: 1.0 };
    check(Math.abs(caps.linear_mps - wantCaps.linear_mps) < 1e-6 && Math.abs(caps.angular_rps - wantCaps.angular_rps) < 1e-6,
      `A4 ${prof}: published jog caps (${caps.linear_mps} m/s, ${caps.angular_rps} rad/s), want (${wantCaps.linear_mps}, ${wantCaps.angular_rps})`);
    // translation x+ for 3 s
    await waitArmable(c.page);
    const o0 = c.px.obs.length, f0 = c.px.frames.length;
    await holdUntilActive(c.page, 'KeyW');
    const tActive = Date.now();
    await sleep(2000);
    await c.page.keyboard.up('KeyW');
    const rel = (await c.page.evaluate(() => window.__rel)).slice(-1)[0];
    await sleep(600);
    const obs = c.px.obs.slice(o0).filter((o) => o.t >= tActive + 500 && o.t <= tActive + 2000);
    const d = (a, b) => Math.hypot(...[0, 1, 2].map((i) => b.tcp.xyz_m[i] - a.tcp.xyz_m[i]));
    const v = obs.length > 2 ? d(obs[0], obs[obs.length - 1]) / (obs[obs.length - 1].ts - obs[0].ts) : NaN;
    const vWant = caps.linear_mps * scale;
    const trace = await c.page.evaluate(() => WJ.trace.slice());
    const lim = trace.filter((x) => x.limited !== 0).length;
    check(lim === 0, `A4 ${prof}: no limited bit on the forward move (${lim} of ${trace.length} frames limited)`);
    check(Math.abs(v - vWant) <= 0.1 * vWant, `A4 ${prof}: TCP speed after 0.5 s ${(v * 1000).toFixed(1)} mm/s, want ${(vWant * 1000).toFixed(1)} ±10 %`);
    const frames = c.px.frames.slice(f0).filter((f) => f.jog);
    const gaps = frames.slice(1).map((f, i) => f.t - frames[i].t);
    const tr = trace.slice(1).map((x, i) => x.t - trace[i].t); // page send times
    const maxGap = Math.max(...tr);
    check(maxGap <= 2 * period, `A4 ${prof}: inter-frame gap max ${maxGap.toFixed(1)} ms (page send times, ${trace.length} frames) <= 2 x ${period} ms; proxy receipt max ${Math.max(...gaps)} ms`);
    // page clock: WJ.trace has the send time of every WASM frame, WJ.log the Stop send (api() sends synchronously)
    const after = trace.filter((x) => x.t > rel);
    check(after.length === 0, `A4 ${prof}: no frame sent after the release event (${after.length}; last frame ${(rel - trace[trace.length - 1].t).toFixed(1)} ms before it)`);
    const stop = (await c.page.evaluate(() => WJ.log.filter((e) => e.ev === 'stop_sent'))).find((e) => e.t >= rel);
    check(!!stop && stop.t - rel <= 50, `A4 ${prof}: Stop request ${stop ? (stop.t - rel).toFixed(1) : '-'} ms after the release (<= 50 ms)`);
    const ends = (await c.page.evaluate(() => WJ.log.filter((e) => e.ev === 'first_echo').map((e) => e.ms)));
    results.metrics[`a4_${prof}`] = { period_ms: period, caps, speed_mm_s: +(v * 1000).toFixed(2), want_mm_s: +(vWant * 1000).toFixed(2), frames: trace.length, max_gap_ms: +maxGap.toFixed(1), stop_after_release_ms: stop ? +(stop.t - rel).toFixed(1) : null, first_echo_ms: ends, echo_source: 'armd' };
    check(ends.length > 0, `A4 ${prof}: first frame -> first matching echo ${ends.map((x) => x + ' ms').join(', ')} (armd jog_echo)`);
    // pitch-only hold (Q = pitch down) for 3 s, from the start pose
    await toStart(c, prof);
    await waitArmable(c.page);
    const o1 = c.px.obs.length, tr1 = trace.length;
    await holdUntilActive(c.page, 'KeyQ');
    const tP = Date.now();
    await sleep(3000);
    await c.page.keyboard.up('KeyQ');
    await sleep(400);
    const po = c.px.obs.slice(o1).filter((o) => o.t >= tP + 500 && o.t <= tP + 3000);
    const pitchRate = po.length > 2 ? (po[po.length - 1].tcp.rpy_rad[1] - po[0].tcp.rpy_rad[1]) / (po[po.length - 1].ts - po[0].ts) : NaN;
    // measured TCP after the 0.5 s ramp (the follower lags the target by a near-constant joint offset), and the
    // module's target TCP over the whole hold
    const drift = po.length > 1 ? Math.max(...po.map((o) => d(po[0], o))) : NaN;
    const wWant = caps.angular_rps * scale;
    const ptrace = (await c.page.evaluate(() => WJ.trace.slice())).slice(tr1);
    check(ptrace.every((x) => x.limited === 0), `A4 ${prof}: no limited bit on the pitch hold (${ptrace.filter((x) => x.limited).length} of ${ptrace.length})`);
    check(Math.abs(Math.abs(pitchRate) - wWant) <= 0.1 * wWant, `A4 ${prof}: pitch rate ${pitchRate.toFixed(3)} rad/s, want ${wWant.toFixed(3)} ±10 %`);
    const tt = ptrace.filter((x) => x.tcp);
    const tdrift = tt.length > 1 ? Math.max(...tt.map((x) => Math.hypot(...[0, 1, 2].map((i) => x.tcp[i] - tt[0].tcp[i])))) : NaN;
    check(drift <= 0.002, `A4 ${prof}: measured TCP drift during the pitch hold ${(drift * 1000).toFixed(2)} mm from 0.5 s to 3 s (<= 2 mm); target TCP drift over 3 s ${(tdrift * 1000).toFixed(2)} mm`);
    Object.assign(results.metrics[`a4_${prof}`], { pitch_rate: +pitchRate.toFixed(4), pitch_want: wWant, pitch_drift_mm: +(drift * 1000).toFixed(3), target_pitch_drift_mm: +(tdrift * 1000).toFixed(3) });
    check(c.errors.length === 0, `A4 ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.consoleErrors.push(...c.consoleErrors.map((e) => `a4_${prof}: ${e}`));
  } finally { await dumpLog(c); await c.ctx.close(); await armd.stop(); }
}

/* ---------- A5: fences end the gesture; restart needs a press edge with the gate open ---------- */
async function caseA5(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof);
  const P = c.page;
  const restartNeedsEdge = async (label, key, recover) => {
    // the key is still held: no frame from the WASM path
    const t0 = pnow(); await sleep(700);
    const held = (jogSent(c, t0)).length;
    check(held === 0, `A5 ${prof} ${label}: key held after the fence sends no jog frame (${held})`);
    if (recover) await recover(key);
    await P.keyboard.up(key);
    await waitArmable(P);
    await holdUntilActive(P, key);
    const t1 = pnow(); await sleep(300);
    const fresh = (jogSent(c, t1)).length;
    check(fresh > 0, `A5 ${prof} ${label}: a new press with the gate open moves again (${fresh} frames)`);
  };
  try {
    await prepare(c, prof);
    const oInit = c.px.obs[c.px.obs.length - 1];
    check(typeof oInit?.jog_gen === 'number' && typeof oInit?.stop_generation === 'number', `A5 ${prof}: armd publishes jog_gen (${oInit?.jog_gen}) and stop_generation (${oInit?.stop_generation})`);
    const events = [
      ['blur', async () => { await P.evaluate(() => window.dispatchEvent(new Event('blur'))); }, async () => { await P.evaluate(() => window.dispatchEvent(new Event('focus'))); }],
      ['hide', async () => { await P.evaluate(() => { Object.defineProperty(document, 'hidden', { value: true, configurable: true }); document.dispatchEvent(new Event('visibilitychange')); }); },
        async (key) => { await P.evaluate(() => { Object.defineProperty(document, 'hidden', { value: false, configurable: true }); document.dispatchEvent(new Event('visibilitychange')); }); await sleep(500); if (await P.evaluate(() => S.leaseGeneration == null)) { await P.keyboard.up(key); await enable(P); await P.evaluate(() => setMode('cart')); await P.keyboard.down(key); } }],
      ['mode change', async () => { await P.evaluate(() => setMode('joint')); }, async () => { await P.evaluate(() => setMode('cart')); }],
      ['epoch change (E-stop)', async () => { await P.evaluate(() => eStop()); await waitFor(() => P.evaluate(() => S.state === 'EStop'), 3000, 'EStop'); },
        async (key) => { await P.evaluate(() => clearFault({ directLease: true })); await waitFor(() => P.evaluate(() => S.state !== 'EStop'), 5000, 'cleared'); await P.keyboard.up(key); await sleep(300); if (await P.evaluate(() => S.state !== 'Armed' || S.leaseGeneration == null)) await enable(P); await P.evaluate(() => setMode('cart')); await P.keyboard.down(key); }],
      ['model change', async () => { c.px.modelRev = 'changed-model-rev'; },
        async () => { c.px.modelRev = null; await sleep(300); }],
      ['lease takeover', async () => {
        const ws = new WebSocket(`ws://127.0.0.1:${armd.port}/api/v1/ws`);
        await new Promise((r) => { ws.onopen = r; });
        ws.send(JSON.stringify({ type: 'acquire_lease', seq: 1, client_id: 'test-taker', force: true }));
        await waitFor(() => P.evaluate(() => S.leaseGeneration == null), 4000, 'lease lost');
        c.taker = ws;
      }, async (key) => {
        c.taker.close();
        await waitFor(() => P.evaluate(() => S.obs.lease_holder == null), 8000, 'taker lease gone');
        await P.keyboard.up(key);
        await waitFor(() => P.evaluate(() => S.state === 'Idle' || S.state === 'Armed'), 8000, 'arm settled');
        if (await P.evaluate(() => S.state === 'Idle')) await enable(P); else await P.evaluate(() => acquireLeaseDirect());
        await waitFor(() => P.evaluate(() => S.leaseGeneration != null), 5000, 'lease back');
        await P.evaluate(() => setMode('cart')); await P.keyboard.down(key);
      }],
    ];
    for (let idx = 0; idx < events.length; idx++) {
      const [label, fire, recover] = events[idx];
      const key = idx % 2 === 0 ? 'KeyW' : 'KeyS';
      await waitArmable(P);
      await holdUntilActive(P, key);
      await sleep(200);
      await fire();
      await waitFor(() => P.evaluate(() => WJ.state !== 'Active'), 2000, label + ' ends the gesture').catch(() => {});
      const st = await wj(P);
      check(st.state !== 'Active' && st.gate === 'Closed', `A5 ${prof} ${label}: gesture ended (${st.lastEnd && st.lastEnd.cause}), gate ${st.gate}`);
      await restartNeedsEdge(label, key, recover);
      await P.keyboard.up(key); await sleep(300);
    }
    check(c.errors.length === 0, `A5 ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.consoleErrors.push(...c.consoleErrors.map((e) => `a5_${prof}: ${e}`));
  } finally { await c.ctx.close(); await armd.stop(); }
}

/* ---------- T12: input gate ---------- */
async function caseT12(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof);
  const P = c.page;
  const zeroFor = async (ms, label, { moveRel = false } = {}) => {
    const t0 = pnow(), h0 = c.http.length; await sleep(ms);
    const n = (jogSent(c, t0)).length;
    check(n === 0, `T12 ${prof} ${label}: zero servo frames (${n})`);
    if (moveRel) { const mr = c.px.sentAll.filter((m) => m.t >= t0 && m.type === 'command' && m.path === '/api/v1/action/move_relative').length + c.http.slice(h0).filter((h) => h.path === '/api/v1/action/move_relative').length; check(mr === 0, `T12 ${prof} ${label}: zero move_relative requests (${mr})`); }
  };
  try {
    await prepare(c, prof);
    const oInit = c.px.obs[c.px.obs.length - 1];
    check(typeof oInit?.jog_gen === 'number' && typeof oInit?.stop_generation === 'number', `T12 ${prof}: armd publishes jog_gen (${oInit?.jog_gen}) and stop_generation (${oInit?.stop_generation})`);
    // E-stop + Clear with the key held
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    await P.evaluate(() => eStop()); await waitFor(() => P.evaluate(() => S.state === 'EStop'), 3000, 'EStop');
    await P.evaluate(() => clearFault({ directLease: true })); await waitFor(() => P.evaluate(() => S.state !== 'EStop'), 5000, 'clear');
    await zeroFor(800, 'key held across E-stop + Clear');
    await P.keyboard.up('KeyW'); await sleep(300);
    if (await P.evaluate(() => S.state !== 'Armed' || S.leaseGeneration == null)) await enable(P);
    await P.evaluate(() => setMode('cart'));
    // Stop timeout: the Stop is dropped, key held
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    c.px.dropStop = true;
    await P.evaluate(() => stopMotion());
    await zeroFor(900, 'key held across a Stop that is never acknowledged (Stop timeout)');
    c.px.dropStop = false;
    await P.keyboard.up('KeyW'); await sleep(300);
    // blur / focus cycle with the key held, then a second key pressed while fenced, then re-arm with a key held
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    await P.evaluate(() => window.dispatchEvent(new Event('blur'))); await sleep(50); await P.evaluate(() => window.dispatchEvent(new Event('focus')));
    await zeroFor(700, 'key held across blur / focus');
    await P.keyboard.down('KeyA');
    await zeroFor(500, 'second key pressed while fenced');
    check((await wj(P)).gate === 'Closed', `T12 ${prof}: gate stays Closed while keys are held`);
    await P.locator('#wj-line .wj-rearm').click();
    check((await wj(P)).gate === 'Open', `T12 ${prof}: re-arm tap opens the gate`);
    await zeroFor(500, 're-arm tap with keys held (held keys stay dead)');
    await P.keyboard.down('KeyD');
    await waitFor(() => P.evaluate(() => WJ.state === 'Active'), 2000, 'fresh press after re-arm').catch(() => {});
    const t2 = pnow(); await sleep(300);
    check((jogSent(c, t2)).length > 0, `T12 ${prof}: a press made after the re-arm tap moves (${jogSent(c, t2).length} frames)`);
    for (const k of ['KeyD', 'KeyA', 'KeyW']) await P.keyboard.up(k);
    await sleep(300);
    // reconnect with the key held
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    await P.evaluate(() => S.ws.close());
    await waitFor(() => P.evaluate(() => S.ws && S.ws.readyState === 1 && obsFresh()), 8000, 'reconnected');
    await zeroFor(800, 'key held across a reconnect');
    await P.keyboard.up('KeyW'); await sleep(300);
    if (await P.evaluate(() => S.leaseGeneration == null)) await enable(P).catch(async () => { await P.evaluate(() => acquireLeaseDirect()); });
    await waitFor(() => P.evaluate(() => S.leaseGeneration != null), 5000, 'lease after reconnect');
    await P.evaluate(() => setMode('cart'));
    // with the flag: cartStep and the joint interval send nothing while the WASM state is not Idle / the gate is Closed
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    const goal0 = await P.evaluate(() => C.lastInput);
    const tc = pnow(), hc = c.http.length;
    await P.evaluate(() => { cartStep('x', 1); cartStep('z', 1); });
    await sleep(300);
    const mr = c.px.sentAll.filter((m) => m.t >= tc && m.type === 'command' && (m.path === '/api/v1/action/move_relative' || m.path === '/api/v1/motion/jog')).length + c.http.slice(hc).filter((h) => /move_relative|motion\/jog/.test(h.path)).length;
    check(mr === 0 && goal0 === (await P.evaluate(() => C.lastInput)), `T12 ${prof}: cartStep refused while Active (${mr} requests, no step queued)`);
    await P.evaluate(() => window.dispatchEvent(new Event('blur'))); await P.evaluate(() => window.dispatchEvent(new Event('focus')));
    await P.evaluate(() => setMode('joint'));
    await P.keyboard.down('KeyD'); // J1 key in joint mode
    await zeroFor(600, 'joint interval refused while the gate is Closed');
    await P.keyboard.up('KeyD'); await P.keyboard.up('KeyW'); await sleep(400);
    await P.evaluate(() => setMode('cart'));
    // forced WASM trap with a key held
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    await P.evaluate(() => { WJ.mod.step = () => { throw new Error('forced trap'); }; });
    await waitFor(() => P.evaluate(() => WJ.fallbackPending), 2000, 'trap -> fallback pending');
    await zeroFor(900, 'forced trap with the key held', { moveRel: true });
    check((await wj(P)).owns === true, `T12 ${prof}: no fallback switch while the key is held`);
    await P.keyboard.up('KeyW');
    await waitFor(() => P.evaluate(() => !WJ.owns), 3000, 'fallback switch after release');
    check(true, `T12 ${prof}: fallback family active only after the release`);
    await zeroFor(400, 'after the switch, before a new press', { moveRel: true });
    const tl = pnow(), hl = c.http.length, fl = c.px.frames.length;
    await P.keyboard.down('KeyW'); await sleep(700); await P.keyboard.up('KeyW'); await sleep(300);
    const legacyServo = (jogSent(c, tl)).length;
    const legacyMr = c.px.sentAll.filter((m) => m.t >= tl && m.type === 'command' && m.path === '/api/v1/action/move_relative').length + c.http.slice(hl).filter((h) => h.path === '/api/v1/action/move_relative').length;
    const moved = prof === 'so' ? legacyMr > 0 : legacyServo > 0;
    check(moved, `T12 ${prof}: the fallback family moves on the next press (${prof === 'so' ? legacyMr + ' move_relative' : legacyServo + ' servo frames'})`);
    check(c.px.frames.slice(fl).every((f) => !f.jog && f.model_rev === undefined), `T12 ${prof}: fallback frames carry no jog tag or model_rev (${c.px.frames.length - fl} frames at the proxy)`);
    check(c.errors.length === 0, `T12 ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.consoleErrors.push(...c.consoleErrors.map((e) => `t12_${prof}: ${e}`));
  } finally { await c.ctx.close(); await armd.stop(); }
}

/* ---------- T17: blur with the Stop dropped ---------- */
async function caseT17(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof);
  const P = c.page;
  try {
    await prepare(c, prof);
    const period = await P.evaluate(() => WJ.period);
    await waitArmable(P); await holdUntilActive(P, 'KeyW');
    await sleep(800);
    c.px.dropStop = true;
    await P.evaluate(() => window.dispatchEvent(new Event('blur')));
    const blurT = (await P.evaluate(() => window.__blur)).slice(-1)[0];
    await sleep(1500);
    const after = (await P.evaluate(() => WJ.trace.slice())).filter((x) => x.t > blurT);
    check(after.length === 0, `T17 ${prof}: no frame sent after the blur event (${after.length}, page clock)`);
    const jogFrames = c.px.frames.filter((f) => f.jog);
    const last = jogFrames[jogFrames.length - 1];
    // release: the first observation after which the measured TCP stops changing (< 0.05 mm per observation)
    const obs = c.px.obs.filter((o) => o.t >= last.t - 100);
    let stopAt = null;
    for (let i = 1; i < obs.length; i++) {
      const dd = Math.hypot(...[0, 1, 2].map((k) => obs[i].tcp.xyz_m[k] - obs[i - 1].tcp.xyz_m[k]));
      if (obs[i].t > last.t && dd < 0.00005) { stopAt = obs[i]; break; }
    }
    const i0 = obs.findIndex((o) => o.t >= last.t);
    const travel = stopAt && i0 >= 0 ? Math.hypot(...[0, 1, 2].map((k) => stopAt.tcp.xyz_m[k] - obs[i0].tcp.xyz_m[k])) : NaN;
    const dt = stopAt ? stopAt.t - last.t : NaN;
    check(c.px.stops.length > 0 && c.px.dropStop, `T17 ${prof}: the blur sent a Stop and the proxy dropped it (${c.px.stops.length})`);
    check(dt <= 400 + period + 60, `T17 ${prof}: arm still ${dt} ms after the last frame's receipt (<= 400 + ${period} ms, +60 ms observation slack), travel ${(travel * 1000).toFixed(2)} mm`);
    // Injected delay between the RT TTL check and servo_slice_rt is covered by the Rust RT tests (tests/test_jog_fence_rt.rs).
    results.metrics[`t17_${prof}`] = { stop_after_last_frame_ms: dt, travel_mm: +(travel * 1000).toFixed(3), period_ms: period };
    c.px.dropStop = false;
    await P.keyboard.up('KeyW');
    results.consoleErrors.push(...c.consoleErrors.map((e) => `t17_${prof}: ${e}`));
  } finally { await c.ctx.close(); await armd.stop(); }
}

/* ---------- T18: fences in Idle and the button hold end (review 2026-12-03) ---------- */
async function caseT18(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof);
  const P = c.page;
  try {
    await prepare(c, prof);
    const period = await P.evaluate(() => WJ.period);
    // (1) a key held in joint mode, then the mode switch to Cartesian: no WASM jog frame until a fresh press
    await waitArmable(P);
    await P.evaluate(() => setMode('joint')); await sleep(200);
    await P.keyboard.down('KeyW'); await sleep(300);
    const tm = pnow();
    await P.evaluate(() => setMode('cart'));
    await sleep(800);
    const held = jogSent(c, tm).filter((f) => f.jog).length;
    check(held === 0, `T18 ${prof}: key held across the mode switch sends no WASM jog frame (${held}, state ${(await wj(P)).state})`);
    await P.keyboard.up('KeyW'); await sleep(300);
    await waitArmable(P);
    const tf = pnow();
    await holdUntilActive(P, 'KeyW'); await sleep(200); await P.keyboard.up('KeyW');
    check(jogSent(c, tf).filter((f) => f.jog).length > 0, `T18 ${prof}: a fresh press after the release moves`);
    await waitIdle(P);
    // (2) pointerdown on an expert Cartesian button, then lostpointercapture without pointerup
    await waitArmable(P);
    const sel = '.cbtn[data-ax="z"][data-s="1"]';
    const box = await (await P.waitForSelector(sel, { state: 'visible', timeout: 5000 })).boundingBox();
    await P.mouse.move(box.x + box.width / 2, box.y + box.height / 2); await P.mouse.down();
    await waitFor(() => P.evaluate(() => WJ.state === 'Active'), 3000, 'Active on the held button');
    await sleep(300);
    const evT = await P.evaluate((s) => { const b = document.querySelector(s); const t = performance.now(); b.dispatchEvent(new PointerEvent('lostpointercapture', { pointerId: 1, bubbles: true })); return t; }, sel);
    await sleep(period + 10);
    const st = await wj(P);
    const after = (await P.evaluate(() => WJ.trace.slice())).filter((x) => x.t > evT);
    check(st.state !== 'Active' && st.lastEnd && st.lastEnd.at - evT <= period, `T18 ${prof}: lostpointercapture ends the gesture within one period (state ${st.state}, end ${st.lastEnd && (st.lastEnd.at - evT).toFixed(1)} ms after, cause ${st.lastEnd && st.lastEnd.cause})`);
    check(after.length === 0, `T18 ${prof}: no frame after lostpointercapture (${after.length}, page clock)`);
    check(!st.inputs.some((k) => k.startsWith('btn:')), `T18 ${prof}: the button input is released (${st.inputs})`);
    await sleep(600);
    const t2 = pnow(); await sleep(400);
    check(jogSent(c, t2).filter((f) => f.jog).length === 0, `T18 ${prof}: the still-pressed pointer moves nothing`);
    await P.mouse.up();
    check(c.errors.length === 0, `T18 ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.consoleErrors.push(...c.consoleErrors.map((e) => `t18_${prof}: ${e}`));
  } finally { await c.ctx.close(); await armd.stop(); }
}

/* ---------- A7: fallback ---------- */
async function caseA7(browser, prof) {
  const variants = [
    ['wasm 404', { wasm404: true }, 'wj.r.wasm404'],
    ['build_id mismatch', { model: (b) => ({ ...b, build_id: 'jog1-other', wasm_jog: { ...b.wasm_jog, build_id: 'jog1-other' } }) }, 'wj.r.build'],
    ['init error', { model: (b) => ({ ...b, snapshot: { ...b.snapshot, arm_dof: 99 } }) }, 'wj.r.init'],
  ];
  {
    for (const [label, opts, key] of variants) {
      const armd = await startArmd(PROFILES[prof]); // fresh per variant: a closed page leaves the arm parked by the watchdog
      const c = await openCockpit(browser, armd, prof, opts);
      const P = c.page;
      try {
        await prepare(c, prof, { wasm: false });
        await waitFor(() => P.evaluate(() => !WJ.owns), 8000, label + ' fallback');
        const st = await wj(P);
        check(!st.owns && st.reason === key, `A7 ${prof} ${label}: profile family active (reason ${st.reason})`);
        const line = await P.evaluate(() => document.querySelector('#wj-line .wj-msg')?.textContent || '');
        check(line.length > 20, `A7 ${prof} ${label}: status names the cause and the action: "${line}"`);
        const t0 = pnow(), h0 = c.http.length;
        await P.keyboard.down('KeyW'); await sleep(700); await P.keyboard.up('KeyW'); await sleep(300);
        const servo = (jogSent(c, t0)).length;
        const mr = c.http.slice(h0).filter((h) => h.path === '/api/v1/action/move_relative').length + c.px.sentAll.filter((m) => m.t >= t0 && m.type === 'command' && m.path === '/api/v1/action/move_relative').length;
        check(prof === 'so' ? mr > 0 : servo > 0, `A7 ${prof} ${label}: the profile family moves (${servo} servo, ${mr} move_relative)`);
        if (prof === 'dm') {
          await P.evaluate(() => cwOpen(true)); await sleep(300);
          check(await P.evaluate(() => CWZ.open && !$('cwiz').hidden), `A7 ${prof} ${label}: calibration wizard entry opens`);
          await P.evaluate(() => cwOpen(false));
          await P.evaluate(() => calOpen(true)); await sleep(300);
          check(await P.evaluate(() => armUi.allows('calib.hand_eye') && [...document.querySelectorAll('#calib, .calib-drawer')].some((e) => !e.hidden)), `A7 ${prof} ${label}: hand-eye entry opens`);
          await P.evaluate(() => calOpen(false));
        }
        check(c.errors.length === 0, `A7 ${prof} ${label}: no page errors (${c.errors.join(' | ')})`);
        results.consoleErrors.push(...c.consoleErrors.map((e) => `a7_${prof}_${label}: ${e}`));
      } finally { await c.ctx.close(); await armd.stop(); }
    }
  }
}

/* ---------- U1: operator unlock loads the WASM jog without a page reload ---------- */
// armd enforces a PIN: the page opened before the unlock falls back (wj.r.operator). Unlock through the dialog, no
// reload: the model loads, the WASM path owns Cartesian input again and the next press sends jog-tagged frames.
// Variant held: KeyW held across the unlock stays with the profile family; no WASM frame until a fresh press.
async function caseU1(browser, prof) {
  for (const held of [false, true]) {
    const label = held ? 'held key' : 'plain';
    const armd = await startArmd(PROFILES[prof], { operatorPin: '2468' });
    const c = await openCockpit(browser, armd, prof);
    const P = c.page;
    try {
      await P.evaluate(() => { window.__noReload = 1; });
      await prepare(c, prof, { wasm: false });
      await waitFor(() => P.evaluate(() => WJ.load === 'failed' && WJ.reason === 'wj.r.operator' && !WJ.owns), 8000, label + ' operator fallback');
      check(true, `U1 ${prof} ${label}: before the unlock the profile family is active (wj.r.operator)`);
      if (held) { await P.keyboard.down('KeyW'); await sleep(300); }
      await P.click('#btn-op');
      await P.fill('#op-pin', '2468');
      await P.click('#op-unlock');
      await waitFor(() => P.evaluate(() => S.auth.role === 'operator'), 5000, 'unlocked');
      const tU = pnow();
      await waitFor(() => P.evaluate(() => WJ.load === 'ready'), 8000, label + ' model ready after unlock')
        .catch(async (e) => { throw new Error(e.message + ' ' + JSON.stringify(await wj(P))); });
      check(await P.evaluate(() => window.__noReload === 1), `U1 ${prof} ${label}: no page reload`);
      if (held) {
        await sleep(500);
        const st = await wj(P);
        const jf = jogSent(c, tU).filter((f) => f.jog).length;
        check(!st.owns && jf === 0, `U1 ${prof} ${label}: key held across the unlock: no WASM ownership, no jog frame (owns ${st.owns}, ${jf} jog frames)`);
        const line = await P.evaluate(() => document.querySelector('#wj-line .wj-msg')?.textContent || '');
        check(/WASM jog loaded/.test(line), `U1 ${prof} ${label}: status says WASM jog loaded: "${line}"`);
        await P.keyboard.up('KeyW');
      }
      await waitFor(() => P.evaluate(() => WJ.owns), 4000, label + ' owns after the gate');
      const tO = pnow();
      await sleep(300);
      check(jogSent(c, held ? tU : tO).filter((f) => f.jog).length === 0, `U1 ${prof} ${label}: no jog frame before a fresh press`);
      const badge = await P.evaluate(() => document.querySelector('#wj-line .wj-badge')?.textContent || '');
      check(true, `U1 ${prof} ${label}: status badge "${badge}"`);
      await waitArmable(P);
      const t0 = pnow();
      await holdUntilActive(P, 'KeyW'); await sleep(300); await P.keyboard.up('KeyW');
      const jf = jogSent(c, t0).filter((f) => f.jog);
      check(jf.length > 0 && jf.every((f) => typeof f.model_rev === 'string' && Number.isSafeInteger(f.jog.armed)), `U1 ${prof} ${label}: fresh press sends WASM jog frames (${jf.length}, armed ${jf[0] && jf[0].jog.armed})`);
      await waitIdle(P);
      check(c.errors.length === 0, `U1 ${prof} ${label}: no page errors (${c.errors.join(' | ')})`);
      results.consoleErrors.push(...c.consoleErrors.map((e) => `u1_${prof}_${label}: ${e}`));
    } finally { await dumpLog(c); await c.ctx.close(); await armd.stop(); }
  }
}

/* ---------- T16: no change without the flag ---------- */
async function legacyRun(browser, prof, oldPage, query = '?ui=expert') {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof, { query, page: oldPage });
  const P = c.page;
  try {
    await prepare(c, prof, { wasm: false });
    await sleep(400);
    const s0 = c.px.sentAll.length, h0 = c.http.length;
    await P.keyboard.down('KeyW'); await sleep(1000); await P.keyboard.up('KeyW'); await sleep(800);
    await P.keyboard.down('KeyQ'); await sleep(600); await P.keyboard.up('KeyQ'); await sleep(800);
    const sent = c.px.sentAll.slice(s0).filter((m) => m.type !== 'heartbeat');
    const seq = sent.map((m) => m.type + (m.path ? ':' + m.path : '') + (m.jog ? ':jog' : '') + (m.rev ? ':rev' : ''));
    const collapse = (a) => a.filter((x, i) => i === 0 || x !== a[i - 1]);
    const posts = c.http.slice(h0).map((h) => h.path);
    return { seq: collapse(seq), servo: sent.filter((m) => m.type === 'servo').length, posts: collapse(posts), errors: c.errors.slice(), wjDefined: await P.evaluate(() => typeof WJ !== 'undefined' ? WJ.owns : 'absent'), wjFlag: await P.evaluate(() => typeof WJ !== 'undefined' ? WJ.flag : 'absent') };
  } finally { await c.ctx.close(); await armd.stop(); }
}
// The baseline is the cockpit before the WASM jog branch (origin/main), not HEAD: a HEAD baseline would hide a
// legacy change already committed on the branch. T16_BASE=<rev> overrides.
const T16_BASE = process.env.T16_BASE || 'origin/main';
async function caseT16(browser, prof) {
  const oldDir = path.join(tmp, 'old-api');
  if (!fs.existsSync(oldDir)) {
    fs.mkdirSync(oldDir, { recursive: true });
    const sha = execFileSync('git', ['-C', ROOT, 'rev-parse', '--verify', T16_BASE + '^{commit}'], { encoding: 'utf8' }).trim();
    log(`T16 baseline ${T16_BASE} = ${sha}`);
    execFileSync('sh', ['-c', `git -C "${ROOT}" archive ${sha} src/api | tar -x -C "${oldDir}"`]);
  }
  const oldPage = require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(path.join(oldDir, 'src/api'));
  const a = await legacyRun(browser, prof, oldPage);
  log(`T16 ${prof} baseline ${JSON.stringify(a.seq)} servo ${a.servo} posts ${JSON.stringify(a.posts)}`);
  results.metrics[`t16_${prof}`] = { baseline: a };
  // no flag, and ?cart=legacy (which wins over ?cart=wasm): the legacy family is unchanged
  for (const [label, query] of [['no flag', '?ui=expert'], ['cart=legacy', '?ui=expert&cart=legacy'], ['cart=wasm&cart=legacy', '?ui=expert&cart=wasm&cart=legacy']]) {
    const b = await legacyRun(browser, prof, null, query);
    log(`T16 ${prof} ${label} current  ${JSON.stringify(b.seq)} servo ${b.servo} posts ${JSON.stringify(b.posts)}`);
    check(JSON.stringify(a.seq) === JSON.stringify(b.seq), `T16 ${prof} ${label}: legacy hold / release frame sequence equals the baseline`);
    check(JSON.stringify(a.posts) === JSON.stringify(b.posts), `T16 ${prof} ${label}: legacy HTTP command sequence equals the baseline`);
    check(Math.abs(a.servo - b.servo) <= Math.max(3, 0.1 * a.servo), `T16 ${prof} ${label}: servo frame count ${b.servo} vs baseline ${a.servo} (timing tolerance)`);
    // WJ.flag false: the WASM path is off from the start (not only after a fallback, which also clears WJ.owns)
    check(b.wjDefined === false && b.wjFlag === false, `T16 ${prof} ${label}: the WASM path is off (WJ.flag ${b.wjFlag}, WJ.owns ${b.wjDefined})`);
    results.metrics[`t16_${prof}`][label] = b;
  }
}

/* ---------- screenshots: jog panel, EN / ZH, desktop / 400 px ---------- */
async function caseShots(browser) {
  {
    for (const lang of ['en', 'zh']) for (const [w, h] of [[1280, 900], [400, 860]]) {
      const armd = await startArmd(PROFILES.dm);
      const c = await openCockpit(browser, armd, 'dm', { lang, width: w, height: h });
      try {
        await prepare(c, 'dm');
        // a fenced state with a held key shows the cause, the recovery and the re-arm button
        await waitArmable(c.page); await holdUntilActive(c.page, 'KeyW');
        await c.page.evaluate(() => window.dispatchEvent(new Event('blur'))); await c.page.evaluate(() => window.dispatchEvent(new Event('focus')));
        await sleep(400);
        const zone = c.page.locator('#cart-zone');
        await zone.scrollIntoViewIfNeeded();
        const f = path.join(SHOT_DIR, `wasm-jog-${lang}-${w}.png`);
        await zone.screenshot({ path: f }); log('shot', f);
        const txt = await c.page.evaluate(() => document.querySelector('#wj-line').innerText);
        check(txt.length > 10, `shots ${lang} ${w}: status line "${txt.replace(/\n/g, ' | ')}"`);
        const over = await c.page.evaluate(() => { const l = document.querySelector('#wj-line'); return l.scrollWidth > l.clientWidth + 1 || document.documentElement.scrollWidth > innerWidth + 1; });
        check(!over, `shots ${lang} ${w}: status line does not overflow`);
        await c.page.keyboard.up('KeyW');
        results.consoleErrors.push(...c.consoleErrors.map((e) => `shots_${lang}_${w}: ${e}`));
      } finally { await c.ctx.close(); await armd.stop(); }
    }
  }
}

/* ---------- Floor (1.6.5 A3): calibrated table floor + jog_floor_margin_m ---------- */
async function caseFloor(browser, prof) {
  const tableZ = prof === 'dm' ? 0.0098 : 0.025;
  const wantMargin = prof === 'dm' ? 0.005 : 0.010;
  // Over-table inspect poses (tool pointing down over the table, matching real-world table approach).
  const floorStart = prof === 'dm' ? [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0] : [0.0, -0.45, 0.45, 1.35, 0.0, 0.0];
  const calibPath = path.join(tmp, `calib-floor-${prof}.json`);
  const camOffset = prof === 'dm' ? [-0.07693966, 0.0050158147, 0.06891869] : [-0.047563, -0.0079, 0.043112];
  fs.writeFileSync(calibPath, JSON.stringify({
    camera_mount: {
      flip: false, rot_deg: 0.0, tilt_deg: -36.99534,
      offset_m: camOffset,
      q_end_cam: [0.3046742640999801, -0.6364661370609692, 0.6289449528719083, -0.32636282788757687],
    },
    intrinsics: { fx: 803.8447, fy: 802.1145, cx: 320.4257, cy: 184.8627, k1: 0.0, k2: 0.0, p1: 0.0, p2: 0.0, k3: 0.0, width: 640, height: 360 },
    table_z_m: tableZ,
    table_z_source: 'camera',
  }));
  const armd = await startArmd(PROFILES[prof], { extraEnv: { ARMD_CALIBRATION: calibPath } });
  const c = await openCockpit(browser, armd, prof, { lang: 'en', width: 1280, height: 900 });
  const P = c.page;
  const minCpZ = () => P.evaluate(() => {
    const tcp = S.obs && S.obs.tcp;
    const pts = [[0, 0, 0], ...((WJ.body && WJ.body.snapshot && WJ.body.snapshot.workspace && WJ.body.snapshot.workspace.check_points_end_m) || [])];
    const [x, y, z] = tcp.xyz_m;
    const [r, p, yaw] = tcp.rpy_rad;
    const R = wjRpyR(r, p, yaw);
    let best = Infinity;
    for (const pt of pts) {
      const pz = z + R[2][0] * pt[0] + R[2][1] * pt[1] + R[2][2] * pt[2];
      if (pz < best) best = pz;
    }
    return { minZ: best, tcpZ: z, tcpY: y };
  });
  try {
    await prepare(c, prof);
    await P.evaluate(() => setMode('joint'));
    await P.evaluate((q) => api('/api/v1/motion/jog', { target_positions: q, epoch_id: S.epoch }), floorStart);
    await waitFor(() => P.evaluate((q) => S.obs.positions.every((x, i) => Math.abs(x - q[i]) < 0.02) && S.obs.action?.state !== 'running', floorStart), 15000, `${prof} floor start pose`);
    await P.evaluate(() => { setMode('cart'); setSpeed(2); });
    await sleep(300);
    const cal = await (await fetch(`http://127.0.0.1:${armd.port}/api/v1/calibration`)).json();
    const effFloor = cal.floor && cal.floor.effective_floor_z_m;
    const margin = await P.evaluate(() => WJ.body.snapshot.jog_floor_margin_m);
    const jogFloor = effFloor + margin;
    check(cal.floor && cal.floor.source === 'calibration_camera', `Floor ${prof}: calibration floor source=${cal.floor && cal.floor.source}`);
    check(Math.abs(effFloor - (tableZ - 0.003)) < 1e-4, `Floor ${prof}: effective_floor_z_m=${effFloor} vs ${tableZ - 0.003}`);
    check(Math.abs(margin - wantMargin) < 1e-9, `Floor ${prof}: jog_floor_margin_m=${margin} vs ${wantMargin}`);

    // 1. Jog down over the table until FLOOR bit binds and holds steadily.
    await waitArmable(P);
    const tr0 = await P.evaluate(() => WJ.trace.length);
    await holdUntilActive(P, 'ArrowDown');
    await waitFor(() => P.evaluate((i0) => WJ.trace.slice(i0).some((x) => (x.limited & (1 << 15)) !== 0), tr0), 8000, `${prof} reach floor`);
    await sleep(600);
    const activeAtFloor = await P.evaluate(() => ({ state: WJ.state, stepNote: WJ.stepNote, msg: document.querySelector('#wj-line .wj-msg')?.textContent || '', zhMsg: I18N.zh['wj.st.floor'] || '' }));
    const zStop = await minCpZ();
    const downTrace = await P.evaluate((i0) => WJ.trace.slice(i0), tr0);
    const lagHoldCount = downTrace.filter((x) => (x.limited & (1 << 14)) !== 0).length;
    const floorFrames = downTrace.filter((x) => (x.limited & (1 << 15)) !== 0).length;
    const zone = P.locator('#cart-zone');
    await zone.scrollIntoViewIfNeeded();
    const shotPath = path.join(SHOT_DIR, `wasm-jog-floor-${prof}-en.png`);
    await zone.screenshot({ path: shotPath });
    log('shot', shotPath);
    await P.keyboard.up('ArrowDown');
    await waitIdle(P);

    const errMm = (zStop.minZ - jogFloor) * 1000;
    check(activeAtFloor.state === 'Active', `Floor ${prof}: stayed Active at floor (state=${activeAtFloor.state})`);
    check(activeAtFloor.stepNote === 'wj.st.floor' && /table floor/i.test(activeAtFloor.msg), `Floor ${prof}: refusal text visible "${activeAtFloor.msg}" (zh="${activeAtFloor.zhMsg}")`);
    check(Math.abs(errMm) <= 2.0, `Floor ${prof}: min_cp_z=${zStop.minZ.toFixed(5)} m vs floor+margin=${jogFloor.toFixed(5)} m (err ${errMm.toFixed(2)} mm <= 2 mm)`);
    check(lagHoldCount === 0, `Floor ${prof}: zero LAG_HOLD frames (${lagHoldCount}) and ${floorFrames} FLOOR frames`);
    const unexpectedRejects = c.px.serverRejects.filter((r) => r.code !== 'STOPPED');
    check(unexpectedRejects.length === 0, `Floor ${prof}: zero unexpected server rejects (${unexpectedRejects.length})`);

    // 2. Lateral motion (+Y) at the floor continues without dropping below floor+margin.
    await waitArmable(P);
    const lat0 = await minCpZ();
    await holdUntilActive(P, 'KeyA');
    await sleep(900);
    const lat1 = await minCpZ();
    const latState = await P.evaluate(() => WJ.state);
    await P.keyboard.up('KeyA');
    await waitIdle(P);
    const latDyMm = (lat1.tcpY - lat0.tcpY) * 1000;
    check(latState === 'Active' && Math.abs(latDyMm) >= 10.0, `Floor ${prof}: lateral motion at floor continued (dy=${latDyMm.toFixed(1)} mm)`);
    check(lat1.minZ >= jogFloor - 0.002, `Floor ${prof}: lateral motion stayed above floor (minZ=${lat1.minZ.toFixed(5)} m)`);

    // 2b. Lateral at floor WITH pitch (Base frame: KeyD + KeyE held together) makes lateral progress
    // instead of stalling to zero when pitch would dip into the floor.
    await P.evaluate(() => { if (typeof setCartFrame === 'function') setCartFrame('base'); else C.frame = 'base'; });
    await waitArmable(P);
    const lp0 = await minCpZ();
    await P.keyboard.down('KeyE');
    await holdUntilActive(P, 'KeyD');
    await sleep(900);
    const lp1 = await minCpZ();
    const lpState = await P.evaluate(() => WJ.state);
    await P.keyboard.up('KeyD');
    await P.keyboard.up('KeyE');
    await waitIdle(P);
    const lpDyMm = (lp1.tcpY - lp0.tcpY) * 1000;
    check(lpState === 'Active' && Math.abs(lpDyMm) >= 10.0, `Floor ${prof}: lateral+pitch at floor continued (dy=${lpDyMm.toFixed(1)} mm)`);
    check(lp1.minZ >= jogFloor - 0.002, `Floor ${prof}: lateral+pitch stayed above floor (minZ=${lp1.minZ.toFixed(5)} m)`);

    // 3. Up WITH pitch at floor (Base frame: ArrowUp + KeyE held together) lifts cleanly off floor.
    await waitArmable(P);
    const upP0 = await minCpZ();
    await P.keyboard.down('KeyE');
    await holdUntilActive(P, 'ArrowUp');
    await sleep(800);
    const upP1 = await minCpZ();
    const upPState = await P.evaluate(() => WJ.state);
    await P.keyboard.up('ArrowUp');
    await P.keyboard.up('KeyE');
    await waitIdle(P);
    const upPDzMm = (upP1.tcpZ - upP0.tcpZ) * 1000;
    check(upPState === 'Active' && upPDzMm >= 10.0, `Floor ${prof}: up+pitch at floor lifted (tcp_dz=+${upPDzMm.toFixed(1)} mm)`);
    check(upP1.minZ >= jogFloor - 0.002, `Floor ${prof}: up+pitch stayed above floor (minZ=${upP1.minZ.toFixed(5)} m)`);

    // 3b. Pure UP always works and clears FLOOR bit.
    await waitArmable(P);
    const up0 = await minCpZ();
    const trUp0 = await P.evaluate(() => WJ.trace.length);
    await holdUntilActive(P, 'ArrowUp');
    await sleep(700);
    const up1 = await minCpZ();
    const upTrace = await P.evaluate((i0) => WJ.trace.slice(i0), trUp0);
    await P.keyboard.up('ArrowUp');
    await waitIdle(P);
    const upDzMm = (up1.minZ - up0.minZ) * 1000;
    check(upDzMm >= 10.0 && upTrace.every((x) => (x.limited & (1 << 15)) === 0), `Floor ${prof}: up motion worked (dz=+${upDzMm.toFixed(1)} mm, floor_bits=${upTrace.filter((x) => (x.limited & (1 << 15)) !== 0).length})`);

    // 4. SO wrist-low pose at floor: non-end capsule (`wrist_link`/`lower_arm_link`) hits floor
    // while TCP/check_points are still well above jog_floor -> client FLOOR fires before any daemon refusal.
    let wristLow = null;
    if (prof === 'so') {
      const wristWaypoints = [
        [0.0, -0.20, 0.40, 0.50, 0.0, 0.0],
        [0.0, 0.30, -0.20, -0.20, 0.0, 0.0],
        [0.0, 0.75, -0.75, -0.70, 0.0, 0.0],
      ];
      await waitFor(() => P.evaluate(() => (S.obs.velocities || []).every((v) => Math.abs(v) < 0.02)), 3000, 'so zero velocity before wrist-low');
      await P.evaluate(() => setMode('joint'));
      for (const wp of wristWaypoints) {
        await P.evaluate((q) => api('/api/v1/motion/jog', { target_positions: q, epoch_id: S.epoch }), wp);
        await waitFor(() => P.evaluate((q) => S.obs.positions.every((x, i) => Math.abs(x - q[i]) < 0.02) && S.obs.action?.state !== 'running', wp), 15000, 'so wrist-low staging pose');
      }
      await P.evaluate(() => { setMode('cart'); setSpeed(2); });
      await sleep(300);
      await waitArmable(P);
      const trW0 = await P.evaluate(() => WJ.trace.length);
      await holdUntilActive(P, 'ArrowDown');
      await waitFor(() => P.evaluate((i0) => WJ.trace.slice(i0).some((x) => (x.limited & (1 << 15)) !== 0), trW0), 8000, 'so wrist-low reach floor');
      await sleep(500);
      const wState = await P.evaluate(() => ({ state: WJ.state, stepNote: WJ.stepNote }));
      const wPos = await minCpZ();
      const wTrace = await P.evaluate((i0) => WJ.trace.slice(i0), trW0);
      await P.keyboard.up('ArrowDown');
      await waitIdle(P);
      const wFloorFrames = wTrace.filter((x) => (x.limited & (1 << 15)) !== 0).length;
      const wLagHold = wTrace.filter((x) => (x.limited & (1 << 14)) !== 0).length;
      check(wState.state === 'Active' && wState.stepNote === 'wj.st.floor' && wFloorFrames > 0, `Floor so wrist-low: client FLOOR fired (state=${wState.state}, note=${wState.stepNote}, frames=${wFloorFrames})`);
      check(wLagHold === 0, `Floor so wrist-low: zero LAG_HOLD (${wLagHold})`);
      check(wPos.minZ > jogFloor + 0.015, `Floor so wrist-low: clamped by non-end capsule while check_points stayed high (min_cp_z=${wPos.minZ.toFixed(5)} m > ${(jogFloor + 0.015).toFixed(5)} m)`);
      wristLow = { floor_frames: wFloorFrames, lag_hold_frames: wLagHold, min_cp_z_m: +wPos.minZ.toFixed(5) };
    }

    const totalUnexpectedRejects = c.px.serverRejects.filter((r) => r.code !== 'STOPPED');
    check(totalUnexpectedRejects.length === 0, `Floor ${prof}: zero unexpected server rejects across all checks (${totalUnexpectedRejects.length})`);
    check(c.errors.length === 0, `Floor ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.metrics[`floor_${prof}`] = {
      table_z_m: tableZ,
      effective_floor_z_m: +effFloor.toFixed(5),
      jog_floor_margin_m: margin,
      floor_plus_margin_m: +jogFloor.toFixed(5),
      stop_min_cp_z_m: +zStop.minZ.toFixed(5),
      stop_tcp_z_m: +zStop.tcpZ.toFixed(5),
      stop_err_mm: +errMm.toFixed(2),
      floor_frames: floorFrames,
      lag_hold_frames: lagHoldCount,
      lateral_dy_mm: +latDyMm.toFixed(2),
      lateral_pitch_dy_mm: +lpDyMm.toFixed(2),
      up_pitch_tcp_dz_mm: +upPDzMm.toFixed(2),
      up_dz_mm: +upDzMm.toFixed(2),
      ...(wristLow ? { wrist_low: wristLow } : {}),
      msg_en: activeAtFloor.msg,
      msg_zh: activeAtFloor.zhMsg,
      screenshot: shotPath,
    };
    results.consoleErrors.push(...c.consoleErrors.map((e) => `floor_${prof}: ${e}`));
  } finally { await dumpLog(c); await c.ctx.close(); await armd.stop(); }
}

/* ---------- Joint limits (1.6.5 A4): "stop" mode, 0.10 rad taper, joint-named UI text, immediate escape ---------- */
async function caseLimits(browser, prof) {
  const armd = await startArmd(PROFILES[prof]);
  const c = await openCockpit(browser, armd, prof, { lang: 'en', width: 1280, height: 900 });
  const P = c.page;
  const cases = prof === 'dm'
    ? [
      { name: 'J1', j: 0, upper: true, ui: 'simple', frame: null, q0: [3.14159 - 0.14, -1.167, -1.565, 1.435, 0, 0, 0], toward: 'KeyA', away: 'KeyD', shot: 'j1-turn' },
      { name: 'J2', j: 1, upper: false, ui: 'expert', frame: 'base', q0: [0, -2.0944 + 0.12, -2.10, 1.40, 0, 0, 0], toward: 'KeyW', away: 'KeyS', shot: null },
      { name: 'J3', j: 2, upper: false, ui: 'expert', frame: 'base', q0: [0, -0.80, -2.61799 + 0.12, 1.50, 0, 0, 0], toward: 'ArrowUp', away: 'ArrowDown', shot: null },
      { name: 'J4', j: 3, upper: true, ui: 'expert', frame: null, q0: [0, -1.167, -1.565, 3.14159 - 0.14, 0, 0, 0], toward: 'KeyQ', away: 'KeyE', shot: null },
      { name: 'J5', j: 4, upper: true, ui: 'expert', frame: null, q0: [0, -1.167, -1.565, 1.435, 2.0944 - 0.14, 0, 0], toward: 'ArrowRight', away: 'ArrowLeft', shot: 'j5' },
    ]
    : [
      { name: 'J1', j: 0, upper: true, ui: 'simple', frame: null, q0: [1.91986 - 0.14, -0.45, 0.45, 0.95, 0, 0], toward: 'KeyD', away: 'KeyA', shot: 'j1-turn' },
      { name: 'J2', j: 1, upper: false, ui: 'expert', frame: 'base', q0: [0, -2.10 + 0.12, 1.40, 0.50, 0, 0], toward: 'KeyS', away: 'KeyW', shot: null },
      { name: 'J3', j: 2, upper: true, ui: 'expert', frame: 'base', q0: [0, -1.55, 1.80 - 0.12, 0.20, 0, 0], toward: 'ArrowDown', away: 'ArrowUp', shot: null },
      { name: 'J4', j: 3, upper: true, ui: 'expert', frame: null, q0: [0, -0.45, 0.45, 1.65806 - 0.14, 0, 0], toward: 'KeyQ', away: 'KeyE', shot: null },
      { name: 'J5', j: 4, upper: true, ui: 'expert', frame: null, q0: [0, -0.45, 0.45, 0.95, 2.74 - 0.14, 0], toward: 'ArrowRight', away: 'ArrowLeft', shot: 'j5' },
    ];
  const rows = [];
  const shots = [];
  try {
    await prepare(c, prof);
    const limitMode = await P.evaluate(() => WJ.body && WJ.body.snapshot && WJ.body.snapshot.jog_limit_mode);
    check(limitMode === 'stop', `Limits ${prof}: snapshot jog_limit_mode=${limitMode} (want stop)`);
    const snapLimits = await P.evaluate(() => WJ.body.snapshot.position_limits);

    for (const tc of cases) {
      const limVal = snapLimits[tc.j][tc.upper ? 1 : 0];
      // Wait for residual velocity from previous escape to settle before planned staging jog.
      await waitFor(() => P.evaluate(() => (S.obs.velocities || []).every((v) => Math.abs(v) < 0.02)), 3000, `${prof} ${tc.name} pre-stage zero velocity`);
      // Stage pose in joint mode.
      await P.evaluate(() => { setUi('expert'); setMode('joint'); });
      await P.evaluate((q) => api('/api/v1/motion/jog', { target_positions: q, epoch_id: S.epoch }), tc.q0);
      await waitFor(() => P.evaluate((q) => S.obs.positions.every((x, i) => Math.abs(x - q[i]) < 0.02) && S.obs.action?.state !== 'running', tc.q0), 15000, `${prof} ${tc.name} stage pose`);
      await waitFor(() => P.evaluate(() => (S.obs.velocities || []).every((v) => Math.abs(v) < 0.02)), 3000, `${prof} ${tc.name} settled`);

      await P.evaluate(({ ui, frame }) => {
        setUi(ui);
        if (ui === 'expert') {
          setMode('cart');
          if (frame) { if (typeof setCartFrame === 'function') setCartFrame(frame); else C.frame = frame; }
        }
        setSpeed(2);
      }, { ui: tc.ui, frame: tc.frame });
      await sleep(250);
      await waitArmable(P);

      // Hold toward joint limit until POSITION_LIMIT | joint binds with scale == 0.
      const tr0 = await P.evaluate(() => WJ.trace.length);
      const bitJ = 1 << tc.j;
      await holdUntilActive(P, tc.toward);
      await waitFor(() => P.evaluate(({ i0, bj }) => WJ.trace.slice(i0).some((x) => (x.limited & (1 << 13)) !== 0 && (x.limited & bj) !== 0 && x.scale < 1e-6), { i0: tr0, bj: bitJ }), 10000, `${prof} ${tc.name} reach limit`);
      await sleep(400);

      const lineSel = tc.ui === 'simple' ? '#s-wj-line' : '#wj-line';
      const atLim = await P.evaluate(({ sel, j }) => ({
        state: WJ.state,
        stepNote: WJ.stepNote,
        stepNoteVars: WJ.stepNoteVars,
        msg: document.querySelector(sel + ' .wj-msg')?.textContent || '',
        badgeCls: document.querySelector(sel + ' .wj-badge')?.className || '',
        qMeas: S.obs.positions[j],
        qCmd: (S.obs.commanded_positions || S.obs.positions)[j],
      }), { sel: lineSel, j: tc.j });
      const trace = await P.evaluate((i0) => WJ.trace.slice(i0), tr0);
      const refusedCount = trace.filter((x) => x.st === 2 || x.st === 3).length;
      const lagHoldCount = trace.filter((x) => (x.limited & (1 << 14)) !== 0).length;
      const posLimFrames = trace.filter((x) => (x.limited & (1 << 13)) !== 0 && (x.limited & bitJ) !== 0).length;

      let msgZh = '';
      if (tc.shot) {
        const enShot = path.join(SHOT_DIR, `wasm-jog-limit-${prof}-${tc.shot}-en.png`);
        if (tc.ui === 'simple') {
          await P.locator('#s-wj-line').waitFor({ state: 'visible', timeout: 5000 });
          await P.screenshot({ path: enShot });
        } else {
          const boxLoc = P.locator('#cart-zone');
          await boxLoc.scrollIntoViewIfNeeded();
          await boxLoc.screenshot({ path: enShot });
        }
        shots.push(enShot);
        log('shot', enShot);
        if (tc.shot === 'j5') {
          await P.evaluate(() => { setLang('zh'); wjRender(); });
          await sleep(150);
          msgZh = await P.evaluate((sel) => document.querySelector(sel + ' .wj-msg')?.textContent || '', lineSel);
          const zhShot = path.join(SHOT_DIR, `wasm-jog-limit-${prof}-${tc.shot}-zh.png`);
          await P.locator('#cart-zone').screenshot({ path: zhShot });
          shots.push(zhShot);
          log('shot', zhShot);
          await P.evaluate(() => { setLang('en'); wjRender(); });
          await sleep(100);
        }
      }

      await P.keyboard.up(tc.toward);
      await waitIdle(P);

      const distMeas = Math.abs(atLim.qMeas - limVal);
      const distCmd = Math.abs(atLim.qCmd - limVal);
      const wantEn = `${tc.name} at its limit. Move in another direction.`;
      const wantZh = `${tc.name} 已到限位，请换个方向移动。`;
      check(atLim.state === 'Active', `Limits ${prof} ${tc.name}: stayed Active at limit (state=${atLim.state})`);
      check(atLim.stepNote === 'wj.st.limit' && atLim.stepNoteVars?.j === tc.name && atLim.msg === wantEn,
        `Limits ${prof} ${tc.name}: EN message "${atLim.msg}" (want "${wantEn}")`);
      check(atLim.badgeCls.includes('is-warn'), `Limits ${prof} ${tc.name}: warning badge (${atLim.badgeCls})`);
      if (tc.shot === 'j5') {
        check(msgZh === wantZh, `Limits ${prof} ${tc.name}: ZH message "${msgZh}" (want "${wantZh}")`);
      }
      check(distMeas <= 0.01 && distCmd <= 0.01,
        `Limits ${prof} ${tc.name}: stop dist meas=${distMeas.toFixed(5)} rad cmd=${distCmd.toFixed(5)} rad (<= 0.01 rad; lim=${limVal.toFixed(5)})`);
      check(refusedCount === 0 && lagHoldCount === 0 && posLimFrames > 0,
        `Limits ${prof} ${tc.name}: refused=${refusedCount}, lag_hold=${lagHoldCount}, pos_limit_frames=${posLimFrames}`);

      // Moving away works immediately with zero POSITION_LIMIT frames.
      await waitArmable(P);
      const trAway0 = await P.evaluate(() => WJ.trace.length);
      const qBeforeAway = await P.evaluate((j) => S.obs.positions[j], tc.j);
      await holdUntilActive(P, tc.away);
      await sleep(500);
      const awayState = await P.evaluate(() => WJ.state);
      const qAfterAway = await P.evaluate((j) => S.obs.positions[j], tc.j);
      const awayTrace = await P.evaluate((i0) => WJ.trace.slice(i0), trAway0);
      await P.keyboard.up(tc.away);
      await waitIdle(P);
      const awayDelta = tc.upper ? (qBeforeAway - qAfterAway) : (qAfterAway - qBeforeAway);
      const awayPosLim = awayTrace.filter((x) => (x.limited & (1 << 13)) !== 0).length;
      check(awayState === 'Active' && awayDelta >= 0.02 && awayPosLim === 0,
        `Limits ${prof} ${tc.name}: immediate escape moved ${awayDelta.toFixed(4)} rad (state=${awayState}, pos_lim=${awayPosLim})`);

      rows.push({
        joint: tc.name,
        ui: tc.ui,
        limit_rad: +limVal.toFixed(5),
        stop_meas_rad: +atLim.qMeas.toFixed(5),
        stop_cmd_rad: +atLim.qCmd.toFixed(5),
        dist_meas_rad: +distMeas.toFixed(5),
        dist_cmd_rad: +distCmd.toFixed(5),
        refused_frames: refusedCount,
        lag_hold_frames: lagHoldCount,
        pos_limit_frames: posLimFrames,
        escape_delta_rad: +awayDelta.toFixed(4),
        msg_en: atLim.msg,
        ...(msgZh ? { msg_zh: msgZh } : {}),
      });
    }

    const unexpectedRejects = c.px.serverRejects.filter((r) => r.code !== 'STOPPED');
    check(unexpectedRejects.length === 0, `Limits ${prof}: zero unexpected server rejects (${unexpectedRejects.length})`);
    check(c.errors.length === 0, `Limits ${prof}: no page errors (${c.errors.join(' | ')})`);
    results.metrics[`limits_${prof}`] = { jog_limit_mode: limitMode, joints: rows, screenshots: shots };
    results.consoleErrors.push(...c.consoleErrors.map((e) => `limits_${prof}: ${e}`));
  } finally { await dumpLog(c); await c.ctx.close(); await armd.stop(); }
}

/* ---------- A8: pre-gzipped assets, WebAssembly.instantiateStreaming, uncompressed digest ---------- */
function rawGet(port, reqPath, headers = {}) {
  return new Promise((res, rej) => {
    const req = http.get({ hostname: '127.0.0.1', port, path: reqPath, headers }, (r) => {
      const chunks = [];
      r.on('data', (c) => chunks.push(c));
      r.on('end', () => res({ status: r.statusCode, headers: r.headers, body: Buffer.concat(chunks) }));
    });
    req.on('error', rej);
  });
}

async function caseA8(browser) {
  const armd = await startArmd(PROFILES.dm);
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 900 }, locale: 'en-US' });
  const page = await ctx.newPage();
  const errors = [], seen = {};
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('response', (res) => {
    const u = new URL(res.url());
    if (u.hostname === '127.0.0.1' && Number(u.port) === armd.port) {
      seen[u.pathname] = { status: res.status(), headers: res.headers() };
    }
  });
  try {
    await page.goto(`http://127.0.0.1:${armd.port}/?ui=expert&cart=wasm`);
    await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 });
    await page.waitForFunction(() => WJ.load === 'ready' && WJ.owns, null, { timeout: 15000 });

    const routes = [
      ['/', 'text/html; charset=utf-8'],
      ['/assets/jmuxer.min.js', 'application/javascript; charset=utf-8'],
      ['/assets/jog_wasm.js', 'application/javascript; charset=utf-8'],
      ['/api/v1/kinematics/jog.wasm', 'application/wasm'],
    ];
    const bytes = {};
    for (const [p, wantCt] of routes) {
      const plain = await rawGet(armd.port, p, {});
      const gz = await rawGet(armd.port, p, { 'Accept-Encoding': 'gzip, deflate, br' });
      bytes[p] = { plain: plain.body.length, gzip: gz.body.length };
      check(plain.status === 200 && !plain.headers['content-encoding'], `A8 ${p}: plain 200 without Content-Encoding (${plain.body.length} B)`);
      check(gz.status === 200 && gz.headers['content-encoding'] === 'gzip', `A8 ${p}: gzip 200 with Content-Encoding: gzip (${gz.body.length} B)`);
      check(gz.headers['vary'] === 'Accept-Encoding' && plain.headers['vary'] === 'Accept-Encoding', `A8 ${p}: Vary: Accept-Encoding on both encodings`);
      check(gz.headers['etag'] && plain.headers['etag'] && gz.headers['etag'] !== plain.headers['etag'], `A8 ${p}: distinct ETags (${plain.headers['etag']} vs ${gz.headers['etag']})`);
      check(gz.body.length < plain.body.length, `A8 ${p}: gzip ${gz.body.length} < plain ${plain.body.length}`);
      if (seen[p]) {
        check(seen[p].headers['content-encoding'] === 'gzip' && seen[p].headers['content-type'] === wantCt,
          `A8 browser ${p}: content-encoding=${seen[p].headers['content-encoding']} content-type=${seen[p].headers['content-type']}`);
      }
    }
    check(!!seen['/'] && !!seen['/assets/jog_wasm.js'] && !!seen['/api/v1/kinematics/jog.wasm'],
      `A8 browser loaded /, /assets/jog_wasm.js, /api/v1/kinematics/jog.wasm directly from armd`);

    // Verify both WebAssembly.instantiateStreaming and fetch()->arrayBuffer() work over gzip and match uncompressed sha256.
    const plainWasm = await rawGet(armd.port, '/api/v1/kinematics/jog.wasm', {});
    const expectedSha = crypto.createHash('sha256').update(plainWasm.body).digest('hex');
    const browserCheck = await page.evaluate(async () => {
      const r1 = await fetch('/api/v1/kinematics/jog.wasm', { cache: 'no-store' });
      const streamed = await WebAssembly.instantiateStreaming(r1, {});
      const abi = streamed.instance.exports.armd_jog_abi();
      const r2 = await fetch('/api/v1/kinematics/jog.wasm', { cache: 'no-store' });
      const buf = await r2.arrayBuffer();
      const digest = Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256', buf)), (b) => b.toString(16).padStart(2, '0')).join('');
      return { abi, byteLength: buf.byteLength, digest };
    });
    check(browserCheck.abi === 2, `A8 WebAssembly.instantiateStreaming over gzip succeeded (abi=${browserCheck.abi})`);
    check(browserCheck.byteLength === plainWasm.body.length && browserCheck.digest === expectedSha,
      `A8 browser fetch digest matches uncompressed jog.wasm (${browserCheck.byteLength} B, sha256=${browserCheck.digest.slice(0, 16)}...)`);
    check(errors.length === 0, `A8: no page errors (${errors.join(' | ')})`);
    results.metrics.a8_gzip = { routes: bytes, jog_wasm_sha256: expectedSha };
  } finally { await ctx.close(); await armd.stop(); }
}

module.exports = { LAUNCH, startArmd, openCockpit, prepare, enable, sleep, waitFor };
if (require.main === module) (async () => {
  if (!fs.existsSync(ARMD_BIN)) throw new Error(`armd binary missing: ${ARMD_BIN}`);
  const browser = await chromium.launch(LAUNCH);
  try {
    for (const prof of ['so', 'dm']) {
      for (const [name, fn] of [['a4', caseA4], ['a5', caseA5], ['floor', caseFloor], ['limits', caseLimits], ['t12', caseT12], ['t17', caseT17], ['t18', caseT18], ['a7', caseA7], ['t16', caseT16], ['u1', caseU1]]) {
        if (!CASES.has(name)) continue;
        log(`== ${name} ${prof}`);
        try { await fn(browser, prof); } catch (e) { fails++; log(`FAIL ${name} ${prof}: ${e.stack || e.message}`); }
      }
    }
    if (CASES.has('a8')) { log('== a8'); try { await caseA8(browser); } catch (e) { fails++; log(`FAIL a8: ${e.stack || e.message}`); } }
    if (CASES.has('shots')) { try { await caseShots(browser); } catch (e) { fails++; log(`FAIL shots: ${e.stack || e.message}`); } }
  } finally { await browser.close(); }
  log('METRICS ' + JSON.stringify(results.metrics));
  log('CONSOLE_ERRORS ' + JSON.stringify(results.consoleErrors));
  log(`screenshots in ${SHOT_DIR}`);
  log(fails ? `FAILED ${fails} check(s)` : 'PASS');
  process.exit(fails ? 1 : 0);
})();
