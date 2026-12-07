// Smoothness harness for 1.6.5 A1: drives real `armd --follower mock` with `ARMD_MOCK_SERVO_MODEL`
// through the assembled cockpit (1.6.4 WASM jog `?cart=wasm` and legacy family `?cart=legacy`),
// running identical lateral, vertical, reversal, and release inputs at 10 / 30 / 60 % on both
// `damiao_posvel` (B601-DM) and `feetech_sts3215` (SO-ARM101).
//
// Needs: armd built with ARMD_JOG_WASM (scripts/build_jog_wasm.sh).
// Run: node tests/test_jog_smoothness_playwright.js
// Env:
//   ARMD_BIN=<path>        armd binary (default target/debug/armd)
//   PRESETS=dm,so          subset of presets (default dm,so)
//   FAMILIES=wasm,legacy   subset of families (default wasm,legacy)
//   SPEEDS=10,30,60        speed percentages (default 10,30,60)
//   DM_FRAME=base|view     B601-DM cartesian frame (default base)
//   SO_MODEL_SPEC=<spec>   override ARMD_MOCK_SERVO_MODEL for so (default feetech_sts3215)
//   DM_MODEL_SPEC=<spec>   override ARMD_MOCK_SERVO_MODEL for dm (default damiao_posvel)
//   SO_NO_SPEED_CAP=1      strip jog_speed_scale_max from SO profile (diagnostic only)
//   OUT_JSON=<path>        write structured JSON results
'use strict';

const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PROFILES = {
  dm: path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json'),
  so: path.join(ROOT, 'profiles', 'so_arm101.json'),
};
const PRESET_SPECS = {
  dm: process.env.DM_MODEL_SPEC || 'damiao_posvel',
  so: process.env.SO_MODEL_SPEC || 'feetech_sts3215',
};
const PRESETS = (process.env.PRESETS || 'dm,so').split(',').filter(Boolean);
const FAMILIES = (process.env.FAMILIES || 'wasm,legacy').split(',').filter(Boolean);
const SPEEDS = (process.env.SPEEDS || '10,30,60').split(',').map(Number).filter((x) => x > 0);
const DM_FRAME = process.env.DM_FRAME || 'base';
const HOLD_MS = Number(process.env.HOLD_MS) || 2500;
const REV_LEG1_MS = Number(process.env.REV_LEG1_MS) || 1800;
const REV_LEG2_MS = Number(process.env.REV_LEG2_MS) || 2500;
const STEADY_SKIP_S = Number(process.env.STEADY_SKIP_S) || 0.5;
const BIN_S = 0.08;

// Start poses with ample lateral (Y+) and vertical (Z+) travel room before joint/workspace bounds.
const START_POSE = {
  dm_lat: [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0],
  dm_vert: [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0],
  so_lat: [-0.35, -0.45, 0.45, 0.95, 0.0, 0.0],
  so_vert: [0.0, -0.45, 0.45, 0.95, 0.0, 0.0],
};

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
async function waitFor(fn, ms, label) {
  const end = Date.now() + ms;
  for (;;) {
    const v = await fn();
    if (v) return v;
    if (Date.now() > end) throw new Error(`timeout waiting for ${label}`);
    await sleep(25);
  }
}
async function freePort() {
  for (;;) {
    const port = await new Promise((res, rej) => {
      const s = net.createServer();
      s.once('error', rej);
      s.listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => res(p)); });
    });
    if (!FORBIDDEN_PORTS.has(port)) return port;
  }
}

const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-jog-smooth-'));
let CURRENT_PAGE = null;
const currentPage = () => (CURRENT_PAGE ||= require(path.join(ROOT, 'src/api/cockpit/assembler/assemble.cjs')).assemble(path.join(ROOT, 'src/api')));
const LAUNCH = { args: ['--disable-features=LocalNetworkAccessChecks,LocalNetworkAccessChecksWebSockets,BlockInsecurePrivateNetworkRequests'] };

function profileFor(prof) {
  if (prof === 'so' && process.env.SO_NO_SPEED_CAP === '1') {
    const raw = JSON.parse(fs.readFileSync(PROFILES.so, 'utf8'));
    raw.jog_speed_scale_max = 1.0;
    raw.urdf = path.resolve(path.dirname(PROFILES.so), raw.urdf);
    const out = path.join(tmp, 'so_arm101_uncapped.json');
    fs.writeFileSync(out, JSON.stringify(raw, null, 2));
    return out;
  }
  return PROFILES[prof];
}

async function startArmd(prof, modelSpec) {
  const port = await freePort();
  const cfgPath = profileFor(prof);
  const child = spawn(ARMD_BIN, [
    '--follower', 'mock', '--config', cfgPath, '--port', String(port),
    '--no-operator-auth', '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off',
  ], {
    cwd: ROOT,
    stdio: ['ignore', 'pipe', 'pipe'],
    env: {
      ...process.env,
      RUST_LOG: 'warn',
      ARMD_APP_CONFIG: 'off',
      ARMD_MOCK_SERVO_MODEL: modelSpec,
      ARMD_POSES: path.join(tmp, `poses-${port}.json`),
      ARMD_SEQUENCES: path.join(tmp, `seq-${port}.json`),
    },
  });
  const out = [];
  child.stdout.on('data', (c) => out.push(String(c)));
  child.stderr.on('data', (c) => out.push(String(c)));
  const stop = () => new Promise((res) => {
    if (child.exitCode !== null) return res();
    child.once('exit', res);
    child.kill('SIGTERM');
    setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000);
  });
  try {
    await waitFor(async () => {
      try { return (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok; } catch (_) { return false; }
    }, 15000, 'armd up');
  } catch (e) {
    await stop();
    throw new Error(`${e.message}\n${out.join('')}`);
  }
  return { port, stop, out };
}

function makeProxy() {
  const px = { frames: [], obs: [], rejects: [], client: null };
  px.fromClient = (raw, server) => {
    try {
      const m = JSON.parse(String(raw));
      if (m.type === 'servo') px.frames.push({ t: Date.now(), jog: m.jog || null, positions: m.positions });
    } catch (_) {}
    server.send(raw);
  };
  px.fromServer = (raw) => {
    try {
      const o = JSON.parse(String(raw));
      if (o.type === 'servo_reject' || o.type === 'command_reject') px.rejects.push(o);
      else if (!o.type && Array.isArray(o.positions) && o.safety_state !== undefined) {
        px.obs.push({
          t: Date.now(), ts: o.timestamp,
          p: o.positions, c: o.commanded_positions, v: o.velocities,
          tcp: o.tcp ? o.tcp.xyz_m : null,
          ml: o.motion_limit || null,
          echo: o.jog_echo || null,
          action: o.action ? o.action.state : null,
        });
        if (px.obs.length > 20000) px.obs.splice(0, 5000);
      }
    } catch (_) {}
    px.client.send(raw);
  };
  return px;
}

async function openCockpit(browser, armd, family) {
  const query = family === 'wasm' ? '?ui=expert&cart=wasm&wj_trace=1' : '?ui=expert&cart=legacy';
  const ctx = await browser.newContext({ viewport: { width: 1280, height: 900 }, locale: 'en-US' });
  await ctx.addInitScript((frame) => {
    try {
      localStorage.setItem('lang', 'en');
      localStorage.setItem('rebot.cart.frame', frame);
    } catch (_) {}
  }, DM_FRAME);
  const page = await ctx.newPage();
  const px = makeProxy();
  const port = armd.port;
  await page.route('**/*', async (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (u.pathname === '/' || u.pathname === '/index.html') {
      return route.fulfill({ status: 200, contentType: 'text/html; charset=utf-8', body: currentPage() });
    }
    if (u.pathname === '/assets/jog_wasm.js') {
      return route.fulfill({ status: 200, contentType: 'application/javascript; charset=utf-8', body: fs.readFileSync(path.join(ROOT, 'src/api/jog_wasm.js'), 'utf8') });
    }
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) {
      return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    }
    return route.continue();
  });
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    if (!/\/api\/v1\/ws$/.test(new URL(ws.url()).pathname)) {
      ws.onMessage((raw) => server.send(raw));
      server.onMessage((raw) => ws.send(raw));
      return;
    }
    px.client = ws;
    ws.onMessage((raw) => { if (px.client === ws) px.fromClient(raw, server); else server.send(raw); });
    server.onMessage((raw) => { if (px.client === ws) px.fromServer(raw); else ws.send(raw); });
  });
  await page.goto(`http://127.0.0.1:${port}/${query}`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 });
  return { ctx, page, px };
}

async function enable(page) {
  for (let i = 0; i < 3; i++) {
    await page.waitForFunction(() => { const e = document.getElementById('btn-enable'); return e && !e.disabled && obsFresh() && S.state === 'Idle'; }, null, { timeout: 8000 });
    const b = await (await page.waitForSelector('#btn-enable', { state: 'visible', timeout: 5000 })).boundingBox();
    await page.mouse.move(b.x + b.width / 2, b.y + b.height / 2);
    await page.mouse.down(); await sleep(900); await page.mouse.up();
    if (await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null, null, { timeout: 3000 }).then(() => true, () => false)) break;
  }
  await page.waitForFunction(() => S.state === 'Armed' && S.leaseGeneration != null && S.obs?.is_torqued === true, null, { timeout: 8000 });
}

async function moveToPose(page, q) {
  await page.evaluate(() => setMode('joint'));
  await page.evaluate((tgt) => api('/api/v1/motion/jog', { target_positions: tgt, epoch_id: S.epoch }), q);
  await waitFor(() => page.evaluate((tgt) => {
    const c = S.obs?.commanded_positions;
    return Array.isArray(c) && c.every((x, i) => Math.abs(x - tgt[i]) < 0.015) && S.obs?.action?.state !== 'running';
  }, q), 15000, 'moveToPose');
  // Allow servo lag to settle before starting next gesture.
  await sleep(900);
  await page.evaluate(() => setMode('cart'));
  await sleep(200);
}

async function waitReady(page, family) {
  if (family === 'wasm') {
    await waitFor(() => page.evaluate(() => WJ.load === 'ready' && WJ.owns && WJ.state === 'Idle' && !wjStopOutstanding() && WJ.gate === 'Open' && !wjGuard(S.obs)), 8000, 'WASM ready');
  } else {
    await waitFor(() => page.evaluate(() => S.state === 'Armed' && S.obs?.action?.state !== 'running'), 5000, 'legacy ready');
  }
}

function dist3(a, b) {
  return Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
}

function stats(xs) {
  if (!xs.length) return { mean: 0, std: 0, cv: 0 };
  const mean = xs.reduce((a, b) => a + b, 0) / xs.length;
  if (mean <= 1e-12) return { mean: 0, std: 0, cv: 0 };
  const variance = xs.reduce((a, x) => a + (x - mean) ** 2, 0) / xs.length;
  const std = Math.sqrt(variance);
  return { mean, std, cv: std / mean };
}

function analyzeWindow(obsSlice, armDof, tPressWall, tReleaseWall, traceSlice, endCause, tPressPerf, tReleasePerf) {
  const nTr = traceSlice.length;
  const bit10 = traceSlice.filter((x) => (x.limited & (1 << 10)) !== 0).length;
  const bit11 = traceSlice.filter((x) => (x.limited & (1 << 11)) !== 0).length;
  const bit12 = traceSlice.filter((x) => (x.limited & (1 << 12)) !== 0).length;
  const bit13 = traceSlice.filter((x) => (x.limited & (1 << 13)) !== 0).length;
  const bit14 = traceSlice.filter((x) => (x.limited & (1 << 14)) !== 0).length;
  const inGesture = obsSlice.filter((o) => o.t >= tPressWall && o.t <= tReleaseWall);
  if (inGesture.length < 6) {
    return { bins: 0, dom: -1, cv_cmd: 0, mean_cmd: 0, cv_tcp: 0, mean_tcp_mm: 0, stall_frac: 1, max_lag: 0, frames: nTr, bit11, bit11_pct: nTr ? (100 * bit11) / nTr : 0, bit10, bit12, bit13, bit14, steadyBit14: null, armd_lead: 0, end_cause: endCause || '-' };
  }
  const ts0 = inGesture[0].ts + STEADY_SKIP_S;
  const tsEnd = inGesture[inGesture.length - 1].ts;
  const win = inGesture.filter((o) => o.ts >= ts0 && o.ts <= tsEnd);
  if (win.length < 4) {
    return { bins: 0, dom: -1, cv_cmd: 0, mean_cmd: 0, cv_tcp: 0, mean_tcp_mm: 0, stall_frac: 1, max_lag: 0, frames: nTr, bit11, bit11_pct: nTr ? (100 * bit11) / nTr : 0, bit10, bit12, bit13, bit14, steadyBit14: null, armd_lead: 0, end_cause: endCause || '-' };
  }
  // Dominant arm joint by total commanded travel in steady window.
  let dom = 0, maxTravel = -1;
  for (let j = 0; j < armDof; j++) {
    let travel = 0;
    for (let k = 1; k < win.length; k++) travel += Math.abs(win[k].c[j] - win[k - 1].c[j]);
    if (travel > maxTravel) { maxTravel = travel; dom = j; }
  }
  // Non-overlapping 80 ms bins on daemon timestamp clock; keep zero-speed samples inside steady window.
  const cmdSpeeds = [];
  const tcpSpeeds = [];
  let startIdx = 0;
  for (let k = 1; k < win.length; k++) {
    const dt = win[k].ts - win[startIdx].ts;
    if (dt >= BIN_S - 0.005) {
      cmdSpeeds.push(Math.abs(win[k].c[dom] - win[startIdx].c[dom]) / dt);
      tcpSpeeds.push(win[k].tcp && win[startIdx].tcp ? dist3(win[startIdx].tcp, win[k].tcp) / dt : 0);
      startIdx = k;
    }
  }
  const cs = stats(cmdSpeeds);
  const ts = stats(tcpSpeeds);
  const stallThresh = Math.max(0.002, 0.10 * ts.mean);
  const stalls = tcpSpeeds.filter((v) => v < stallThresh).length;
  let maxLag = 0, armdLead = 0;
  for (const o of win) {
    for (let j = 0; j < armDof; j++) maxLag = Math.max(maxLag, Math.abs(o.c[j] - o.p[j]));
    if (o.ml && o.ml.reason === 'lead') armdLead++;
  }
  const trSteadyStart = Number.isFinite(tPressPerf) ? tPressPerf + STEADY_SKIP_S * 1000 : Infinity;
  const trSteadyEnd = Number.isFinite(tReleasePerf) ? tReleasePerf : Infinity;
  const steadyBit14 = traceSlice.filter((x) => x.t >= trSteadyStart && x.t <= trSteadyEnd && (x.limited & (1 << 14)) !== 0).length;
  if (process.env.DUMP_BINS === '1') {
    console.log('  BINS cmd(rad/s):', cmdSpeeds.map((x) => x.toFixed(3)).join(' '));
    console.log('  BINS tcp(mm/s): ', tcpSpeeds.map((x) => (x * 1000).toFixed(1)).join(' '));
  }
  return {
    bins: cmdSpeeds.length,
    dom,
    cv_cmd: cs.cv,
    mean_cmd: cs.mean,
    cv_tcp: ts.cv,
    mean_tcp_mm: ts.mean * 1000,
    stall_frac: tcpSpeeds.length ? stalls / tcpSpeeds.length : 1,
    max_lag: maxLag,
    frames: nTr,
    bit10, bit11,
    bit11_pct: nTr ? (100 * bit11) / nTr : 0,
    bit12, bit13, bit14, steadyBit14,
    armd_lead: armdLead,
    end_cause: endCause || '-',
  };
}

function analyzeRelease(obsSlice, framesSlice, armDof, tReleaseWall) {
  const after = obsSlice.filter((o) => o.t >= tReleaseWall && o.t <= tReleaseWall + 1000);
  const framesAfter = framesSlice.filter((f) => f.t > tReleaseWall + 5).length;
  if (after.length < 3 || !after[0].tcp) {
    return { stop_dist_mm: 0, cmd_stop_ms: 0, settle_ms: 0, frames_after: framesAfter };
  }
  const p0 = after[0].tcp;
  const pLast = after[after.length - 1].tcp;
  const stopDistMm = dist3(p0, pLast) * 1000;
  const ts0 = after[0].ts;
  let cmdStopMs = 0;
  for (let k = 1; k < after.length; k++) {
    const dt = after[k].ts - after[k - 1].ts;
    if (dt <= 0) continue;
    let maxVc = 0;
    for (let j = 0; j < armDof; j++) maxVc = Math.max(maxVc, Math.abs(after[k].c[j] - after[k - 1].c[j]) / dt);
    if (maxVc > 0.005) cmdStopMs = (after[k].ts - ts0) * 1000;
  }
  let settleMs = 0;
  for (let k = 1; k < after.length; k++) {
    const dt = after[k].ts - after[k - 1].ts;
    if (dt <= 0 || !after[k].tcp || !after[k - 1].tcp) continue;
    const vt = dist3(after[k - 1].tcp, after[k].tcp) / dt;
    if (vt > 0.002) settleMs = (after[k].ts - ts0) * 1000;
  }
  return { stop_dist_mm: stopDistMm, cmd_stop_ms: cmdStopMs, settle_ms: settleMs, frames_after: framesAfter };
}

async function runSingleHold(c, family, armDof, key, holdMs) {
  await waitReady(c.page, family);
  const o0 = c.px.obs.length;
  const f0 = c.px.frames.length;
  const tr0 = family === 'wasm' ? await c.page.evaluate(() => WJ.trace.length) : 0;
  const tPressPerf = await c.page.evaluate(() => performance.now());
  const tPress = Date.now();
  await c.page.keyboard.down(key);
  await sleep(holdMs);
  const tRel = Date.now();
  const tRelPerf = await c.page.evaluate(() => performance.now());
  await c.page.keyboard.up(key);
  await sleep(950);
  const trace = family === 'wasm' ? await c.page.evaluate((n) => WJ.trace.slice(n), tr0) : [];
  const endCause = family === 'wasm' ? await c.page.evaluate(() => (WJ.lastEnd && WJ.lastEnd.cause) || '-') : 'release';
  const obsSlice = c.px.obs.slice(o0);
  const frameSlice = c.px.frames.slice(f0);
  const steady = analyzeWindow(obsSlice, armDof, tPress, tRel, trace, endCause, tPressPerf, tRelPerf);
  const rel = analyzeRelease(obsSlice, frameSlice, armDof, tRel);
  return { steady, rel };
}

async function runReversal(c, family, armDof, key1, key2) {
  await waitReady(c.page, family);
  const o0 = c.px.obs.length;
  const f0 = c.px.frames.length;
  const tr0 = family === 'wasm' ? await c.page.evaluate(() => WJ.trace.length) : 0;
  await c.page.keyboard.down(key1);
  await sleep(REV_LEG1_MS);
  await c.page.keyboard.up(key1);
  // Brief release-to-reverse turnaround (one tick) so both WASM and legacy arm cleanly in reverse.
  await sleep(60);
  if (family === 'wasm') {
    await waitFor(() => c.page.evaluate(() => WJ.state === 'Idle' && !wjStopOutstanding() && WJ.gate === 'Open' && !wjGuard(S.obs)), 2000, 'WASM rev armable').catch(() => {});
  }
  const trRev0 = family === 'wasm' ? await c.page.evaluate(() => WJ.trace.length) : 0;
  const tRevPressPerf = await c.page.evaluate(() => performance.now());
  const tRevPress = Date.now();
  await c.page.keyboard.down(key2);
  await sleep(REV_LEG2_MS);
  const tRevRel = Date.now();
  const tRevRelPerf = await c.page.evaluate(() => performance.now());
  await c.page.keyboard.up(key2);
  await sleep(950);
  const trace = family === 'wasm' ? await c.page.evaluate((n) => WJ.trace.slice(n), trRev0) : [];
  const endCause = family === 'wasm' ? await c.page.evaluate(() => (WJ.lastEnd && WJ.lastEnd.cause) || '-') : 'release';
  const obsSlice = c.px.obs.slice(o0);
  const frameSlice = c.px.frames.slice(f0);
  const steady = analyzeWindow(obsSlice, armDof, tRevPress, tRevRel, trace, endCause, tRevPressPerf, tRevRelPerf);
  const rel = analyzeRelease(obsSlice, frameSlice, armDof, tRevRel);
  return { steady, rel };
}

function fmtLine(tag, m, rel) {
  const base = `METRIC ${tag} bins=${m.bins} dom=J${m.dom + 1} cv_cmd=${m.cv_cmd.toFixed(3)} mean_cmd=${m.mean_cmd.toFixed(3)}rad/s cv_tcp=${m.cv_tcp.toFixed(3)} mean_tcp=${m.mean_tcp_mm.toFixed(1)}mm/s stall=${(m.stall_frac * 100).toFixed(1)}% max_lag=${m.max_lag.toFixed(3)}rad bit11=${m.bit11}/${m.frames}(${m.bit11_pct.toFixed(1)}%) bit14=${m.bit14} steady_bit14=${m.steadyBit14 ?? 'na'} bit10=${m.bit10} bit12=${m.bit12} bit13=${m.bit13} armd_lead=${m.armd_lead} end=${m.end_cause}`;
  if (!rel) return base;
  return `${base} | REL stop_dist=${rel.stop_dist_mm.toFixed(1)}mm cmd_stop=${rel.cmd_stop_ms.toFixed(0)}ms settle=${rel.settle_ms.toFixed(0)}ms frames_after=${rel.frames_after}`;
}

(async () => {
  const browser = await chromium.launch(LAUNCH);
  const all = [];
  try {
    for (const prof of PRESETS) {
      const modelSpec = PRESET_SPECS[prof];
      const armDof = prof === 'dm' ? 6 : 5;
      for (const family of FAMILIES) {
        const armd = await startArmd(prof, modelSpec);
        const c = await openCockpit(browser, armd, family);
        try {
          await enable(c.page);
          await c.page.evaluate(() => setMode('cart'));
          if (family === 'wasm') {
            await c.page.waitForFunction(() => WJ.load === 'ready' && WJ.owns, null, { timeout: 15000 });
          }
          const caps = family === 'wasm'
            ? await c.page.evaluate(() => WJ.caps)
            : { linear_mps: 0.3, angular_rps: 1.5 };
          console.log(`# RUN preset=${modelSpec} prof=${prof} family=${family} frame=${prof === 'dm' ? DM_FRAME : 'base'} caps=${JSON.stringify(caps)}`);
          for (const pct of SPEEDS) {
            await c.page.evaluate((k) => { CFG.speeds[0] = k; setSpeed(0); }, pct / 100);
            // 1. Lateral (Y+, KeyA) + Release
            await moveToPose(c.page, START_POSE[`${prof}_lat`]);
            const lat = await runSingleHold(c, family, armDof, 'KeyA', HOLD_MS);
            const latTag = `preset=${modelSpec} family=${family} speed=${pct}% motion=lateral`;
            console.log(fmtLine(latTag, lat.steady, lat.rel));
            all.push({ prof, preset: modelSpec, family, speed_pct: pct, motion: 'lateral', ...lat.steady, release: lat.rel });

            // 2. Vertical (Z+, ArrowUp) + Release
            await moveToPose(c.page, START_POSE[`${prof}_vert`]);
            const vert = await runSingleHold(c, family, armDof, 'ArrowUp', HOLD_MS);
            const vertTag = `preset=${modelSpec} family=${family} speed=${pct}% motion=vertical`;
            console.log(fmtLine(vertTag, vert.steady, vert.rel));
            all.push({ prof, preset: modelSpec, family, speed_pct: pct, motion: 'vertical', ...vert.steady, release: vert.rel });

            // 3. Reversal (Y+ -> Y-, KeyA -> KeyD) + Release
            await moveToPose(c.page, START_POSE[`${prof}_lat`]);
            const rev = await runReversal(c, family, armDof, 'KeyA', 'KeyD');
            const revTag = `preset=${modelSpec} family=${family} speed=${pct}% motion=reversal`;
            console.log(fmtLine(revTag, rev.steady, rev.rel));
            all.push({ prof, preset: modelSpec, family, speed_pct: pct, motion: 'reversal', ...rev.steady, release: rev.rel });
          }
        } finally {
          await c.ctx.close();
          await armd.stop();
        }
      }
    }
    if (process.env.OUT_JSON) {
      fs.writeFileSync(process.env.OUT_JSON, JSON.stringify({ dm_frame: DM_FRAME, so_no_speed_cap: process.env.SO_NO_SPEED_CAP === '1', results: all }, null, 2));
    }
  } finally {
    await browser.close();
    fs.rmSync(tmp, { recursive: true, force: true });
  }
})().catch((e) => {
  console.error(e);
  process.exit(1);
});
