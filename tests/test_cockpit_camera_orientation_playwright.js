// Camera image orientation in the cockpit (ux-spec E1-E7), Playwright against `armd --follower mock` with a fake of the
// orientation contract (tasks/contract.md: GET/POST /api/v1/vision/orientation, /restart, observation.camera_orientation)
// served by a local front server, and a fake camera image (MJPEG ?video=) that follows the fake orientation (camera mounted upside
// down: 0° shows the table turned over, 180° upright).
// Walks: first-run chip, Settings idle, confirm, applying, success, failure (+ Restart camera), busy (grasp running),
// mixed (mirror-only set elsewhere), changed elsewhere, a late GET reply older than the observation (ignored), VISION_BUSY,
// wizard cue, a camera restart mid-calibration (views dropped), grasp settings row, OPERATOR_REQUIRED -> operator
// dialog, and an armd without the capability (everything hidden). The fake reports generation and deadline_ms (amendment 2). Screenshots at 1280 and 400 px (EN; ZH for confirm,
// failure, mixed) go to SHOT_DIR (default: a temp dir).
// Run: cargo build --bin armd && node tests/test_cockpit_camera_orientation_playwright.js   (ARMD_BIN overrides the binary)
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
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-camo-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PAGE = assemble(path.join(ROOT, 'src', 'api'));
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let passed = 0;
const pass = (name) => { passed++; console.log(`PASS ${name}`); };
fs.mkdirSync(SHOT_DIR, { recursive: true });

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

async function startArmd(port, extraEnv = {}) {
  assert(fs.existsSync(ARMD_BIN), `armd binary not found at ${ARMD_BIN} (cargo build --bin armd)`);
  const state = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-camo-state-'));
  const args = ['--follower', 'mock', '--config', B601_CONFIG, '--port', String(port), '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'];
  const logs = [];
  const child = spawn(ARMD_BIN, args, { cwd: ROOT, stdio: ['ignore', 'pipe', 'pipe'], env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_POSES: path.join(state, 'poses.json'), ARMD_SEQUENCES: path.join(state, 'sequences.json'), ...extraEnv } });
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

/* ---- fake of the orientation contract ---- */
function makeFake() {
  const f = {
    mirror: 0, flip: 0, rotation: 0, revision: 1, state: 'ready', code: null, applied: 'deg0', changed_at_ms: Date.now(), source: 'armd',
    hold: false, failNext: false, restartMs: 900, forced: [], posts: [], action: null, timer: null,
    inst: 1, seq: 100, deadline: null, getDelay: 0, cal: null, pub: 1, pubKey: '', hits: 0,
  };
  f.effective = () => { const r = f.rotation === 180 ? 1 : 0, h = f.mirror ^ r, v = f.flip ^ r; return h && v ? 'deg180' : h ? 'mirrored' : v ? 'flipped' : 'deg0'; };
  // generation: a new vision instance per restart, frame_seq advancing while it delivers frames (contract amendment 2)
  f.gen = () => (f.state === 'ready' ? { instance_id: 'v' + f.inst, frame_seq: f.seq++ } : { instance_id: null, frame_seq: null });
  // amendment 5: seq = publication counter, bumps when the published state changes
  f.seqNow = () => { const k = [f.mirror, f.flip, f.rotation, f.revision, f.state, f.code, f.applied, f.inst, JSON.stringify(f.cal)].join(); if (k !== f.pubKey) { f.pubKey = k; f.pub++; } return f.pub; };
  f.codeNow = () => f.code;
  f.view = () => ({ seq: f.seqNow(), configured: { mirror: f.mirror, flip: f.flip, rotation: f.rotation }, effective: f.effective(), applied: f.applied, revision: f.revision, state: f.state, code: f.codeNow(), changed_at_ms: f.changed_at_ms, source: f.source, generation: f.gen(), deadline_ms: f.deadline, calibration: f.cal ? { present: true, orientation: f.cal.o } : { present: false, orientation: null } });
  f.ws = () => ({ seq: f.seqNow(), effective: f.effective(), applied: f.applied, revision: f.revision, state: f.state, code: f.codeNow(), generation: f.gen(), deadline_ms: f.deadline, calibration: f.cal ? { present: true, orientation: f.cal.o } : { present: false, orientation: null } });
  f.finish = () => {
    clearTimeout(f.timer); f.timer = null; f.deadline = null;
    if (f.failNext) { f.failNext = false; f.state = 'failed'; f.code = 'VISION_RESTART_TIMEOUT'; f.applied = null; return; }
    f.inst++; f.seq = 1; f.state = 'ready'; f.code = null; f.applied = f.effective();
  };
  f.restart = () => { f.state = 'restarting'; f.code = null; f.applied = null; f.deadline = Date.now() + 40000; clearTimeout(f.timer); if (!f.hold) f.timer = setTimeout(f.finish, f.restartMs); };
  f.release = () => { f.hold = false; f.finish(); };
  f.rev = async () => f.revision;
  f.retires = 0;
  f.retire = () => { f.retires++; f.cal = null; return 'b' + f.retires; }; // WS /api/v1/calibration/retire (amendment 9)
  // a change in the reCamera console (supervisor): the app restarts
  f.external = (patch) => { Object.assign(f, patch); f.revision++; f.source = 'external'; f.changed_at_ms = Date.now(); f.restart(); };
  f.post = (p, body) => {
    f.posts.push([p, body]);
    if (f.forced.length) return f.forced.shift();
    if (p.endsWith('/restart')) { f.restart(); return { status: 202, body: { revision: f.revision, state: 'restarting', deadline_ms: f.deadline } }; }
    if (body.rotation !== 0 && body.rotation !== 180) return { status: 400, body: { code: 'INVALID_CAMERA_ORIENTATION', message: 'rotation 0 or 180' } };
    if (f.action) return { status: 409, body: { code: 'MOTION_BUSY', kind: f.action.kind, message: 'an action is running' } };
    // CO-D4 R4: a calibration exists -> turning retires it (flag required); turning back to its orientation does not
    if (f.cal && body.rotation !== f.cal.o) return { status: 409, body: { code: 'CALIBRATION_WOULD_BE_RETIRED', message: 'turning removes the camera calibration' } };
    if (f.state === 'restarting') return { status: 409, body: { code: 'CAMERA_ORIENTATION_BUSY', message: 'apply in progress' } };
    if (!f.mirror && !f.flip && f.rotation === body.rotation && f.state === 'ready') return { status: 200, body: { revision: f.revision, state: 'ready' } };
    f.mirror = 0; f.flip = 0; f.rotation = body.rotation; f.revision++; f.source = 'armd'; f.changed_at_ms = Date.now(); f.restart();
    return { status: 202, body: { revision: f.revision, state: 'restarting', deadline_ms: f.deadline } };
  };
  return f;
}

/* ---- the fake camera: a table seen from the wrist, jaws at the bottom; the camera is mounted upside down ---- */
const SCENE = `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 360" width="640" height="360">
  <rect width="640" height="360" fill="#9aa3ad"/><rect width="640" height="62" fill="#c9ced4"/>
  <rect y="78" width="640" height="282" fill="#d8c9ab"/><line x1="0" y1="78" x2="640" y2="78" stroke="#7d6e57" stroke-width="3"/>
  <rect x="400" y="150" width="58" height="52" rx="4" fill="#d9534f"/><circle cx="520" cy="110" r="18" fill="#4f81bd"/>
  <path d="M170 210 q60 -50 120 -10 q-60 -25 -120 22z" fill="#f2c84b" stroke="#b8902a" stroke-width="2"/>
  <g fill="#3a3f47" stroke="#22262c" stroke-width="2"><path d="M232 360 L262 268 L296 268 L300 360z"/><path d="M408 360 L378 268 L344 268 L340 360z"/></g>
  <rect x="200" y="344" width="240" height="16" fill="#2b2f35"/></svg>`;
async function sceneImages(browser) {
  const p = await browser.newPage({ viewport: { width: 640, height: 360 } });
  const out = {};
  // raw sensor (setting 0°) = upright turned 180°; armd's effective orientation turns it back
  for (const [eff, tr] of [['deg0', 'rotate(180deg)'], ['deg180', 'none'], ['mirrored', 'scaleY(-1)'], ['flipped', 'scaleX(-1)']]) {
    await p.setContent(`<body style="margin:0"><div style="transform:${tr};width:640px;height:360px">${SCENE}</div></body>`);
    out[eff] = await p.screenshot({ type: 'png' });
  }
  await p.close();
  return out;
}

/* ---- CAMO_REAL=1: the real armd orientation service (ARMD_CAMERA_ORIENTATION=on, camera.conf in a temp dir) with a
   fake rebot-vision (ARMD_DETECTOR_URL /api/status: instance_id + the orientation it latched from camera.conf at its
   start + frame_seq) restarted by ARMD_VISION_RESTART_CMD (a script that calls it). ---- */
const CONF_KEYS = { mirror: 'CAM_MIRROR', flip: 'CAM_FLIP', rotation: 'CAM_ROTATION' };
function readConf(file) {
  const b = { mirror: 0, flip: 0, rotation: 0 };
  for (const l of fs.readFileSync(file, 'utf8').split('\n')) for (const [k, key] of Object.entries(CONF_KEYS)) { const m = l.match(new RegExp('^' + key + '=(\\d+)')); if (m) b[k] = Number(m[1]); }
  return b;
}
const confEff = (b) => { const r = b.rotation === 180 ? 1 : 0, h = b.mirror ^ r, v = b.flip ^ r; return h && v ? 'deg180' : h ? 'mirrored' : v ? 'flipped' : 'deg0'; };
async function startVision(confPath) {
  const http = require('node:http');
  const v = { inst: 1, seq: 0, up: true, hold: false, failNext: false, restartMs: 900, latched: confEff(readConf(confPath)), timer: null, restarts: 0,
    intr: { fx: 505.2, fy: 504.8, cx: 331.5, cy: 176.2, k1: 0.012, k2: -0.003, p1: 0.0004, p2: -0.0002, k3: 0, width: 640, height: 360, revision: 1 }, intrPuts: 0 };
  v.come = () => { v.inst++; v.seq = 0; v.latched = confEff(readConf(confPath)); v.up = true; };
  v.restart = () => {
    v.restarts++; v.up = false; clearTimeout(v.timer);
    if (v.failNext) { v.failNext = false; return; } // never comes back: armd's budget runs out
    if (!v.hold) v.timer = setTimeout(v.come, v.restartMs);
  };
  v.release = () => { v.hold = false; if (!v.up) v.come(); };
  const srv = http.createServer((req, res) => {
    if (req.url === '/restart' && req.method === 'POST') { v.restart(); res.end('ok\n'); return; }
    // rebot-vision's video server: the JPEG snapshot armd proxies (ARMD_SNAPSHOT_PORT points here)
    if (req.url.startsWith('/snapshot.jpg')) {
      if (!v.up) { res.writeHead(503); res.end(); return; }
      res.writeHead(200, { 'content-type': 'image/jpeg' }); res.end((v.imgs && v.imgs[v.latched]) || Buffer.from([0xff, 0xd8, 0xff, 0xd9])); return; // the scene picture (the grip picker shows it)
    }
    // rebot-vision's ArUco intrinsics (armd's calibration apply / retire read and write them)
    if (req.url === '/api/calibration/intrinsics') {
      if (req.method === 'GET') { res.writeHead(200, { 'content-type': 'application/json' }); res.end(JSON.stringify(v.intr)); return; }
      const b = []; req.on('data', (c) => b.push(c));
      req.on('end', () => {
        let j = {}; try { j = JSON.parse(String(Buffer.concat(b)) || '{}'); } catch (_) {}
        const json = (st, o) => { res.writeHead(st, { 'content-type': 'application/json' }); res.end(JSON.stringify(o)); };
        if (j.expected_revision !== v.intr.revision) return json(409, { code: 'REVISION_MISMATCH', revision: v.intr.revision });
        delete j.expected_revision; Object.assign(v.intr, j, { revision: v.intr.revision + 1 }); v.intrPuts++;
        return json(200, v.intr);
      });
      return;
    }
    // detection frames (armd proxies /api/v1/detection/trigger and /latest here): stamped per delivered frame
    if (req.url.startsWith('/api/trigger') || req.url.startsWith('/api/results/latest')) {
      if (!v.up) { res.writeHead(503); res.end(); return; }
      const seq = v.seq++;
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ success: true, instance_id: 'i' + v.inst, frame_seq: seq, frame_id: seq + 1, ts_ms: Date.now(), age_ms: 0, width: 640, height: 360, mode: 'yolo', boxes: [], detections: [] }));
      return;
    }
    if (req.url === '/api/status') {
      if (!v.up) { res.writeHead(503); res.end(); return; }
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({ instance_id: 'i' + v.inst, camera_orientation: { effective: v.latched, frame_seq: v.seq++ } }));
      return;
    }
    res.writeHead(404, { 'content-type': 'application/json' }); res.end('{}');
  });
  v.port = await freePort();
  await new Promise((r) => srv.listen(v.port, '127.0.0.1', r));
  v.close = () => new Promise((r) => { srv.closeAllConnections(); srv.close(r); });
  return v;
}
// the scenario's handle on the real backend (same shape as makeFake)
function makeReal(armdPort, vision, confPath) {
  const http = require('node:http');
  const get = () => new Promise((resolve, reject) => http.get({ host: '127.0.0.1', port: armdPort, path: '/api/v1/vision/orientation' }, (r) => { const b = []; r.on('data', (c) => b.push(c)); r.on('end', () => { try { resolve(JSON.parse(String(Buffer.concat(b)))); } catch (e) { reject(e); } }); }).on('error', reject));
  const f = { real: true, posts: [], replies: [], forced: [], action: null, getDelay: 0, applied: null };
  Object.defineProperty(f, 'hold', { get: () => vision.hold, set: (x) => { vision.hold = x; } });
  Object.defineProperty(f, 'failNext', { get: () => vision.failNext, set: (x) => { vision.failNext = x; } });
  f.release = () => vision.release();
  f.restart = () => vision.restart(); // the camera process restarts (new instance, same camera.conf)
  // a change in the reCamera console: camera.conf rewritten, the supervisor restarts the camera app
  f.external = (patch) => { const b = { ...readConf(confPath), ...patch }; fs.writeFileSync(confPath, `# edited ${Date.now()}\n` + Object.entries(CONF_KEYS).map(([k, key]) => `${key}=${b[k]}`).join('\n') + '\n'); setTimeout(() => vision.restart(), 150); }; // the content always changes (revision bump)
  f.rev = async () => (await get()).revision;
  f.get = get;
  // every scenario starts at 0°, ready
  f.reset = async () => {
    vision.hold = false; vision.failNext = false;
    if (confEff(readConf(confPath)) !== 'deg0') f.external({ mirror: 0, flip: 0, rotation: 0 });
    for (let i = 0; i < 100; i++) { const g = await get(); if (g.state === 'ready' && g.applied === 'deg0') return; await sleep(200); }
    throw new Error('real armd did not reach deg0 ready: ' + JSON.stringify(await get()));
  };
  return f;
}

/* A local HTTP server in front of armd: the page, the fake orientation contract, the fake camera and the schema with
   (or without) the capability; every other request and the WebSocket upgrade go to armd unchanged. (Playwright's
   page.route breaks the page's WebSocket handshake in this Playwright build, so no page routes are used.) */
async function startFront(armdPort, fake, imgs) {
  const port = await freePort();
  const http = require('node:http');
  const st = { cap: true };
  const json = (res, status, body) => { res.writeHead(status, { 'content-type': 'application/json', 'cache-control': 'no-store', date: new Date().toUTCString() }); res.end(JSON.stringify(body)); };
  const srv = http.createServer((req, res) => {
    const u = new URL(req.url, 'http://x');
    const chunks = [];
    req.on('data', (c) => chunks.push(c));
    req.on('end', () => {
      const body = Buffer.concat(chunks);
      if (u.pathname === '/' || u.pathname === '/index.html') { res.writeHead(200, { 'content-type': 'text/html; charset=utf-8' }); res.end(PAGE); return; }
      if (u.pathname === '/fake-cam.png' && fake.real) {
        fake.get().then((g) => { if (!g.applied) { res.writeHead(503); res.end(); return; } res.writeHead(200, { 'content-type': 'image/png', 'cache-control': 'no-store' }); res.end(imgs[g.applied]); }, () => { res.writeHead(502); res.end(); });
        return;
      }
      if (u.pathname === '/fake-cam.png') {
        if (!fake.applied) { res.writeHead(503); res.end(); return; }
        res.writeHead(200, { 'content-type': 'image/png', 'cache-control': 'no-store' }); res.end(imgs[fake.applied]); return;
      }
      if (u.pathname === '/api/v1/calibration' && req.method === 'GET') return json(res, 200, { calibrated: false });
      // armd's stamped camera snapshot (X-Camera-Instance-Id / X-Camera-Epoch); the real run goes through armd
      if (u.pathname === '/api/v1/camera/snapshot' && !fake.real) {
        if (fake.state !== 'ready' || !fake.applied) { res.writeHead(503); res.end(); return; }
        res.writeHead(200, { 'content-type': 'image/png', 'cache-control': 'no-store', 'x-camera-instance-id': 'v' + fake.inst, 'x-camera-epoch': String(fake.inst * 10) });
        res.end(imgs[fake.applied]); return;
      }
      if (u.pathname.startsWith('/api/v1/vision/orientation') && fake.real) {
        if (req.method === 'POST') { fake.posts.push([u.pathname, JSON.parse(String(body) || '{}')]); if (fake.forced.length) { const r = fake.forced.shift(); return json(res, r.status, r.body); } }
        const delay = req.method === 'GET' ? fake.getDelay : 0;
        const up = http.request({ host: '127.0.0.1', port: armdPort, method: req.method, path: req.url, headers: req.headers }, (ur) => {
          const b = []; ur.on('data', (c) => b.push(c));
          ur.on('end', () => {
            let j = null; try { j = JSON.parse(String(Buffer.concat(b))); } catch (_) {}
            fake.replies.push({ method: req.method, path: u.pathname, status: ur.statusCode, body: j, date: ur.headers.date || null });
            const send = () => { res.writeHead(ur.statusCode, ur.headers); res.end(Buffer.concat(b)); }; if (delay) setTimeout(send, delay); else send();
          });
        });
        up.on('error', () => { try { res.writeHead(502); res.end(); } catch (_) {} });
        up.end(body); return;
      }
      if (u.pathname.startsWith('/api/v1/vision/orientation')) {
        fake.hits++;
        if (!st.cap) return json(res, 404, { code: 'NOT_FOUND' });
        if (req.method === 'GET') { const v = fake.view(); if (fake.getDelay) { setTimeout(() => json(res, 200, v), fake.getDelay); return; } return json(res, 200, v); }
        const r = fake.post(u.pathname, JSON.parse(String(body) || '{}'));
        return json(res, r.status, r.body);
      }
      const realDet = fake.real && (u.pathname === '/api/v1/detection/trigger' || u.pathname === '/api/v1/detection/latest'); // through armd to the fake vision
      if (!realDet && (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/'))) return json(res, 200, { enabled: false, mode: 'off', available: {} });
      const up = http.request({ host: '127.0.0.1', port: armdPort, method: req.method, path: req.url, headers: req.headers }, (ur) => {
        if (u.pathname === '/api/v1/observation/schema' && ur.statusCode === 200 && !fake.real) {
          const b = []; ur.on('data', (c) => b.push(c));
          ur.on('end', () => { const sc = JSON.parse(String(Buffer.concat(b))); sc.capabilities = sc.capabilities || {}; if (st.cap) sc.capabilities.camera_orientation = { version: 1 }; else delete sc.capabilities.camera_orientation; json(res, 200, sc); });
          return;
        }
        res.writeHead(ur.statusCode, ur.headers); ur.pipe(res);
      });
      up.on('error', () => { try { res.writeHead(502); res.end(); } catch (_) {} });
      up.end(body);
    });
  });
  const upgraded = new Set();
  srv.on('upgrade', (req, sock, head) => {
    upgraded.add(sock); sock.on('close', () => upgraded.delete(sock));
    const up = net.connect(armdPort, '127.0.0.1', () => {
      up.write(`${req.method} ${req.url} HTTP/1.1\r\n` + Object.entries(req.headers).map(([k, v]) => `${k}: ${v}`).join('\r\n') + '\r\n\r\n');
      if (head && head.length) up.write(head);
      sock.pipe(up); up.pipe(sock);
    });
    const end = () => { sock.destroy(); up.destroy(); };
    up.on('error', end); sock.on('error', end); up.on('close', end); sock.on('close', end);
  });
  return new Promise((resolve) => srv.listen(port, '127.0.0.1', () => resolve({ port, st, close: () => new Promise((r) => { for (const k of upgraded) k.destroy(); srv.closeAllConnections(); srv.close(r); }) })));
}
// observations get camera_orientation (and a faked running action) in the page, before the cockpit reads them
const OBS_PATCH = () => {
  const N = window.WebSocket;
  class W extends N {
    set onmessage(fn) {
      super.onmessage = !fn ? fn : (ev) => {
        if (typeof ev.data === 'string' && this.url.includes('/api/v1/ws') && window.__camo) {
          try {
            const j = JSON.parse(ev.data);
            if (!j.type && Array.isArray(j.positions)) {
              if (window.__camo.obs) j.camera_orientation = window.__camo.obs;
              if (window.__camo.action) j.action = window.__camo.action;
              return fn.call(this, new MessageEvent('message', { data: JSON.stringify(j) }));
            }
          } catch (_) {}
        }
        return fn.call(this, ev);
      };
    }
    get onmessage() { return super.onmessage; }
  }
  window.WebSocket = W;
  // fake mode: the WS command /api/v1/calibration/retire is answered here (the mock armd does not have it)
  const send = N.prototype.send;
  W.prototype.send = function (data) {
    let j = null; try { j = JSON.parse(data); } catch (_) {}
    if (j && j.type === 'command' && j.path === '/api/v1/calibration/retire' && window.__camoFakeRetire) {
      window.__camoFakeRetire().then((id) => { const ev = new MessageEvent('message', { data: JSON.stringify({ type: 'command_ack', request_id: j.request_id, epoch_id: j.epoch_id, backup_id: id }) }); if (this.onmessage) this.onmessage(ev); });
      return;
    }
    return send.call(this, data);
  };
};

async function openCockpit(browser, front, fake, { width = 1280, lang = 'en', cap = true } = {}) {
  front.st.cap = cap;
  const context = await browser.newContext({ viewport: { width, height: width < 600 ? 860 : 800 }, locale: lang === 'zh' ? 'zh-CN' : 'en-US', hasTouch: width < 600 });
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', (e) => errors.push(e.message || String(e)));
  await page.addInitScript(OBS_PATCH);
  if (!fake.real) await page.exposeFunction('__camoFakeRetire', async () => fake.retire());
  await page.goto(`http://127.0.0.1:${front.port}/?video=/fake-cam.png`);
  // the fake's state goes to the page at 10 Hz (the observation patch reads it)
  const sync = setInterval(() => { page.evaluate((v) => { window.__camo = v; }, { obs: cap && !fake.real ? fake.ws() : null, action: fake.action }).catch(() => {}); }, 100);
  context.on('close', () => clearInterval(sync));
  await page.waitForFunction(() => typeof S !== 'undefined' && S.obs && S.caps, null, { timeout: 15000 }).catch(async (e) => { console.log(errors); throw e; });
  return { page, context, errors };
}

const shot = async (page, name, width, lang) => {
  await sleep(250);
  const f = path.join(SHOT_DIR, `camo-${name}-${width}${lang === 'zh' ? '-zh' : ''}.png`);
  await page.screenshot({ path: f });
  return f;
};
const text = (page, sel) => page.$eval(sel, (e) => e.textContent.trim()).catch(() => null);
const visible = (page, sel) => page.$eval(sel, (e) => !e.hidden && !!(e.offsetWidth || e.offsetHeight || e.getClientRects().length)).catch(() => false);
async function waitFor0(fn, what, ms = 15000) { const end = Date.now() + ms; for (;;) { try { if (await fn()) return; } catch (_) {} if (Date.now() > end) throw new Error('timeout: ' + what); await sleep(200); } }
async function waitFor(page, fn, arg, ms = 8000) { await page.waitForFunction(fn, arg, { timeout: ms }); }

async function scenario(browser, armdPort, imgs, width, lang, mk = makeFake) {
  const fake = mk();
  if (fake.reset) await fake.reset();
  const front = await startFront(armdPort, fake, imgs);
  const { page, context, errors } = await openCockpit(browser, front, fake, { width, lang });
  const zh = lang === 'zh', want = (k) => (zh ? ZH[k] : EN[k]);
  const ZH_ONLY = new Set(['confirm', 'failure', 'mixed', 'mismatch', 'retire', 'retire-postfail', 'wizard-mm']);
  const snap = async (name) => { if (!zh || ZH_ONLY.has(name)) shots.push(await shot(page, name, width, lang)); };
  // first run: chip on the video, dot on Settings
  await waitFor(page, () => !document.getElementById('camo-chip').hidden);
  assert.equal(await text(page, '#camo-chip'), want('chip'));
  assert.ok(await page.$eval('#btn-sset', (e) => !e.hidden && e.classList.contains('attn')));
  await waitFor(page, () => V.playing);
  await snap('first');
  // idle: Settings opens at the section with the preview and the guide
  await page.click('#camo-chip');
  await waitFor(page, () => !document.getElementById('sset').hidden && !document.getElementById('camo-guide').hidden);
  assert.equal(await text(page, '#camo-status'), want('idle0'));
  assert.equal(await page.$eval('#camo-seg button[data-v="0"]', (e) => e.getAttribute('aria-checked')), 'true');
  await snap('idle');
  // confirm: the other option dashed + pending, confirm box, focus on Apply
  await page.click('#camo-seg button[data-v="180"]');
  await waitFor(page, () => document.getElementById('camo-apply'));
  assert.ok(await page.$eval('#camo-seg button[data-v="180"]', (e) => e.classList.contains('pending') && e.getAttribute('aria-checked') === 'true'));
  assert.ok(await page.$eval('#camo-seg button[data-v="0"]', (e) => e.classList.contains('on')));
  assert.equal(await page.evaluate(() => document.activeElement && document.activeElement.id), 'camo-apply');
  assert.match(await text(page, '.camo-confirm'), zh ? /把画面转到 180°？/ : /Turn the image to 180°\?/);
  assert.equal(await page.$('.camo-retire'), null, 'no camera calibration: no retire line');
  await snap('confirm');
  // Escape cancels the pending choice, the drawer stays open
  await page.keyboard.press('Escape');
  await waitFor(page, () => !document.getElementById('camo-apply') && !document.getElementById('sset').hidden);
  // arrows move the selection without applying
  await page.focus('#camo-seg button[data-v="0"]');
  await page.keyboard.press('ArrowRight');
  await waitFor(page, () => document.getElementById('camo-apply'));
  assert.equal(fake.posts.length, 0, 'arrows do not apply');
  // applying: hold the restart
  fake.hold = true;
  await page.click('#camo-apply');
  await waitFor(page, () => document.querySelector('.camo-prog'));
  assert.ok(await page.$eval('#camo-seg', (e) => e.classList.contains('off')));
  assert.ok(await page.$eval('#btn-det', (e) => e.disabled));
  await waitFor(page, () => document.getElementById('cam-chip').classList.contains('is-warn'));
  assert.equal(await text(page, '#cam-chip'), want('vrestart'));
  assert.equal(await text(page, '#vhint-title'), want('vrestart'));
  assert.deepEqual(fake.posts[0], ['/api/v1/vision/orientation', { rotation: 180 }]);
  // CO-D2: camera-view jog is fenced while the camera geometry is not usable
  assert.deepEqual(await page.evaluate(() => [CFG.view.Rec, camoViewReady()]), [null, false], 'jog fenced while applying (wjGuard: unit test; the WASM module is not loaded here)');
  await sleep(1200);
  await snap('applying');
  // success: the new image, Looks right focused, Back to 0°
  fake.release();
  await waitFor(page, () => document.getElementById('camo-looks'));
  assert.match(await text(page, '#camo-extra'), zh ? /画面已转到 180°/ : /Image turned to 180°/);
  assert.equal(await page.evaluate(() => document.activeElement && document.activeElement.id), 'camo-looks');
  await waitFor(page, () => !document.getElementById('camo-guide').hidden);
  await snap('success');
  assert.ok(await page.evaluate(() => Array.isArray(CFG.view.Rec) && camoViewReady()), 'jog available again with the new generation');
  if (fake.real) {
    const post = fake.replies.find((r) => r.method === 'POST' && r.path === '/api/v1/vision/orientation');
    assert.equal(post.status, 202, JSON.stringify(post));
    assert.ok(Number.isSafeInteger(post.body.revision) && post.body.state === 'restarting' && Number.isFinite(post.body.deadline_ms), '202 {revision, state, deadline_ms}: ' + JSON.stringify(post.body));
    const get = fake.replies.find((r) => r.method === 'GET');
    assert.ok(get && get.date && Number.isFinite(Date.parse(get.date)), 'GET has a Date header');
    for (const k of ['configured', 'effective', 'applied', 'revision', 'state', 'code', 'changed_at_ms', 'source', 'generation', 'deadline_ms']) assert.ok(k in get.body, 'GET field ' + k);
    const o = await page.evaluate(() => S.obs.camera_orientation);
    for (const k of ['effective', 'applied', 'revision', 'state', 'code', 'generation', 'deadline_ms']) assert.ok(o && k in o, 'observation field ' + k + ': ' + JSON.stringify(o));
    assert.ok(o.generation.instance_id && Number.isSafeInteger(o.generation.frame_seq) && o.applied === 'deg180', 'new generation reported: ' + JSON.stringify(o));
    assert.ok(Number.isSafeInteger(o.seq), 'observation carries seq (amendment 5): ' + JSON.stringify(o));
    // a detection frame through armd's proxy carries the vision instance and frame_seq; the box body sends them
    const det = await page.evaluate(async () => { const d = await detTriggerReq(1500, ['yolo']); return { gen: camoFrameGen(d), body: camoGenBody(camoFrameGen(d)), cur: CAMO.srv.generation }; });
    assert.equal(det.gen.instance_id, det.cur.instance_id, 'frame instance = current generation: ' + JSON.stringify(det));
    assert.ok(Number.isSafeInteger(det.gen.frame_seq) && det.gen.frame_seq > 0, 'frame_seq per frame: ' + JSON.stringify(det));
    assert.deepEqual(det.body, { generation: { instance_id: det.gen.instance_id, frame_seq: det.gen.frame_seq } });
  }
  await page.click('#camo-looks');
  await waitFor(page, () => !document.getElementById('camo-looks'));
  assert.equal(await text(page, '#camo-status'), want('idle180'));
  assert.ok(await page.$eval('#camo-chip', (e) => e.hidden), 'chip gone after the check');
  // failure: no image, error + Restart camera, vhint error with the same button
  fake.failNext = true;
  await page.click('#camo-seg button[data-v="0"]');
  await page.click('#camo-apply');
  await waitFor(page, () => document.getElementById('camo-restart'), null, 20000);
  assert.equal(await page.$eval('#camo-extra .tools-warn', (e) => e.getAttribute('role')), 'alert');
  if (fake.real) assert.deepEqual(await page.evaluate(() => [CAMO.srv.state, CAMO.srv.code]), ['failed', 'VISION_RESTART_TIMEOUT'], 'armd reports the timeout itself');
  assert.ok(await visible(page, '#vhint-camo'));
  await snap('failure');
  await page.click('#camo-restart');
  await waitFor(page, () => !document.getElementById('camo-restart') && /0°/.test(document.getElementById('camo-status').textContent));
  assert.equal(fake.posts.at(-1)[0], '/api/v1/vision/orientation/restart');
  if (fake.real) { const r = fake.replies.filter((x) => x.path.endsWith('/restart')).at(-1); assert.ok(r.status === 202 && Number.isSafeInteger(r.body.revision) && Number.isFinite(r.body.deadline_ms), 'restart 202 {revision, state, deadline_ms}: ' + JSON.stringify(r)); }
  await waitFor(page, () => V.playing);
  // busy: a grasp is running -> segment off, names the action
  fake.action = { id: 'a1', kind: 'grasp', state: 'running', phase: 'descend', progress: 0.5 };
  await waitFor(page, () => document.getElementById('camo-seg').classList.contains('off'));
  assert.equal(await text(page, '#camo-status'), want('busy'));
  await snap('busy');
  fake.action = null;
  await waitFor(page, () => !document.getElementById('camo-seg').classList.contains('off'));
  // mixed: mirror-only set in the console -> warning, fixes, banner, grasp off
  fake.external({ mirror: 1, flip: 0, rotation: 0 });
  await waitFor(page, () => document.getElementById('camo-fix-keep') && !document.getElementById('camo-banner').hidden && !document.getElementById('camo-guide').hidden, null, 10000);
  assert.equal(await text(page, '#camo-fix-keep'), want('fixkeep'));
  assert.equal(await text(page, '#camo-now'), want('mirroredLabel'));
  assert.equal(await page.$eval('#camo-banner', (e) => e.getAttribute('role')), 'alert');
  assert.equal(await text(page, '#camo-banner-open'), want('banner'));
  assert.equal(await page.evaluate(() => camoGateWhy()), want('graspoff'));
  assert.ok(await page.$eval('#btn-sset', (e) => e.classList.contains('attn')));
  await snap('mixed');
  // the primary fix keeps top and bottom: 0° for mirror-only, through the confirm box
  await page.click('#camo-fix-keep');
  await waitFor(page, () => document.getElementById('camo-apply'));
  await page.click('#camo-apply');
  await waitFor(page, () => document.getElementById('camo-banner').hidden && document.getElementById('camo-looks'), null, 10000);
  assert.deepEqual(fake.posts.at(-1), ['/api/v1/vision/orientation', { rotation: 0 }]);
  await page.click('#camo-looks');
  // changed elsewhere with a pending choice: segment follows, note, ext.drop + toast
  await page.click('#camo-seg button[data-v="180"]');
  await waitFor(page, () => document.getElementById('camo-apply'));
  fake.external({ rotation: 180 });
  await waitFor(page, () => !document.getElementById('camo-apply') && document.querySelector('#toasts .toast'), null, 10000);
  await waitFor(page, () => /180/.test(document.getElementById('camo-now').textContent) && document.getElementById('camo-status').classList.contains('warn'), null, 10000);
  assert.ok((await text(page, '#camo-status')).startsWith(want('ext')), 'note: changed elsewhere (the same value the user chose, no "not applied")');
  const toasts = await page.$$eval('#toasts .toast', (xs) => xs.map((x) => x.textContent));
  assert.ok(toasts.some((x) => x.includes(want('ext'))), JSON.stringify(toasts));
  assert.ok(!toasts.some((x) => x.includes(want('drop'))), 'no "not applied" toast: ' + JSON.stringify(toasts));
  await snap('external');
  if (!fake.real) {
    // CO-D3: the camera calibration was made with the image at 0°, the image is now 180°: no conversion; grasp,
    // measure and camera-view jog are off, two ways out
    fake.cal = { o: 0 };
    await waitFor(page, () => document.getElementById('camo-mm-back'));
    assert.equal(await page.$eval('#camo-banner', (e) => !e.hidden && e.getAttribute('role')), 'alert');
    assert.equal(await text(page, '#camo-banner-open'), want('mmBanner'));
    assert.equal(await text(page, '#camo-mm-back'), want('mmBack'));
    assert.equal(await text(page, '#camo-mm-recal'), want('mmRecal'));
    assert.equal(await page.evaluate(() => camoGateWhy()), want('mmGate'));
    assert.deepEqual(await page.evaluate(() => [camoViewReady(), CFG.view.Rec, camoJogWhy()]), [false, null, 'camo.mm.jog'], 'camera-view jog refuses with the reason');
    await snap('mismatch');
    // fix 6: the 0/180 segment back to the calibration's own orientation is a plain turn (no retire line)
    await page.evaluate(() => camoSelect(0, true));
    await waitFor(page, () => document.getElementById('camo-apply'));
    assert.equal(await page.$('.camo-retire'), null, 'no retire when turning to the calibration orientation');
    await page.keyboard.press('Escape');
    await waitFor(page, () => document.getElementById('camo-mm-back'));
    // Turn image back to 0°: a normal apply without the retire flag (refused here as busy, the request is what counts)
    fake.forced.push({ status: 409, body: { code: 'MOTION_BUSY', action_kind: 'grasp', message: 'busy' } });
    await page.click('#camo-mm-back');
    await waitFor(page, () => document.getElementById('camo-status').classList.contains('warn'));
    assert.deepEqual(fake.posts.at(-1), ['/api/v1/vision/orientation', { rotation: 0 }]);
    // a legacy calibration of unknown orientation: only "Remove camera calibration and recalibrate"
    fake.cal = { o: null };
    await waitFor(page, () => !document.getElementById('camo-mm-back') && document.getElementById('camo-mm-recal'), null, 10000);
    assert.equal(await text(page, '#camo-banner-open'), want('mmBannerU'));
    // the wizard opened during the mismatch says recalibration starts with removing the old calibration
    await page.evaluate(() => { CWZ.mode = 'camera'; CWZ.modeChosen = true; CWZ.step = 'board'; cwOpen(true); });
    await waitFor(page, () => document.getElementById('camo-cw-mm-btn'));
    assert.equal(await text(page, '#camo-cw-mm-btn'), want('mmRecal'));
    await snap('wizard-mm');
    await page.evaluate(() => cwOpen(false));
    // Remove camera calibration and recalibrate: the WS command /api/v1/calibration/retire needs control of the arm: the
    // first tap opens the take-control dialog, the tap after taking control retires and opens the wizard
    await page.click('#camo-mm-recal');
    await waitFor(page, () => !document.getElementById('take-modal').hidden);
    assert.equal(fake.retires, 0, 'nothing retired before taking control');
    assert.equal(await page.$('#camo-extra .calib-live.err'), null, 'no error text for the take-control dialog');
    await page.click('#take-confirm');
    await waitFor(page, () => S.leaseGeneration != null, null, 10000);
    await page.click('#camo-mm-recal');
    await waitFor(page, () => !document.getElementById('cwiz').hidden && document.getElementById('camo-banner').hidden, null, 10000);
    assert.equal(fake.retires, 1, 'retired through the WS command');
    assert.ok((await page.$$eval('#toasts .toast', (xs) => xs.map((x) => x.textContent))).some((x) => x.includes('b1')), 'backup id in the retire toast (fix 5 I)');
    assert.ok(await page.evaluate(() => camoViewReady() && Array.isArray(CFG.view.Rec)), 'no calibration: jog available');
    await page.evaluate(() => cwOpen(false));
    // CO-D4 R4: with a calibration, turning the image says it removes the calibration; armd's 409 shows that confirm
    fake.cal = { o: 180 };
    await waitFor(page, () => CAMO.srv.calibration && CAMO.srv.calibration.present);
    await page.evaluate(() => { camoOpen(); camoApply(0); });
    await waitFor(page, () => document.querySelector('.camo-retire'));
    assert.equal(await text(page, '.camo-retire'), want('retire'));
    assert.deepEqual(fake.posts.at(-1), ['/api/v1/vision/orientation', { rotation: 0 }], '409 CALIBRATION_WOULD_BE_RETIRED shows the retire confirm');
    await snap('retire');
    // Apply: the WS retire first, then the POST (no flag); the image turns to 0° and no mismatch follows
    const n = fake.posts.length;
    await page.click('#camo-apply');
    await waitFor(page, () => document.getElementById('camo-looks'), null, 15000);
    assert.equal(fake.retires, 2);
    assert.deepEqual(fake.posts.slice(n), [['/api/v1/vision/orientation', { rotation: 0 }]], 'POST after the retire, no flag');
    assert.match(await text(page, '#camo-extra'), zh ? /相机标定已删除（备份 b2）/ : /camera calibration was removed \(backup b2\)/, 'backup id in the success box (fix 5 I)');
    await page.click('#camo-looks');
    // back to 180° for the rest of the walk (no calibration now: a plain apply)
    await page.click('#camo-seg button[data-v="180"]');
    await page.click('#camo-apply');
    await waitFor(page, () => document.getElementById('camo-looks'), null, 15000);
    await page.click('#camo-looks');
    // fix 5 J: the retire succeeds, then the turn is refused: the calibration is gone, the text names the backup
    fake.cal = { o: 180 };
    await waitFor(page, () => CAMO.srv.calibration && CAMO.srv.calibration.present);
    await page.evaluate(() => { camoOpen(); camoSelect(0, true); });
    await waitFor(page, () => document.getElementById('camo-apply'));
    assert.equal(await page.$('.camo-retire'), null, 'POST first: no retire line before armd answers (fix 7: 11)');
    await page.click('#camo-apply'); // POST -> 409 CALIBRATION_WOULD_BE_RETIRED -> the retire confirm
    await waitFor(page, () => document.querySelector('.camo-retire'));
    fake.forced.push({ status: 409, body: { code: 'MOTION_BUSY', action_kind: 'grasp', message: 'busy' } });
    await page.click('#camo-apply');
    await waitFor(page, () => document.getElementById('camo-status').classList.contains('err'), null, 10000);
    assert.equal(fake.retires, 3);
    assert.match(await text(page, '#camo-status'), zh ? /相机标定已删除（备份 b3），但画面没有转动/ : /The camera calibration was removed \(backup b3\), but the image was not turned/);
    assert.equal(await page.evaluate(() => CAMO.srv.effective), 'deg180', 'image not turned');
    await snap('retire-postfail');
  }
  // out of order: a GET answered late with the state from before an external save must not win
  fake.getDelay = 1500;
  await page.evaluate(() => camoGet());
  await sleep(100);
  fake.external({ mirror: 0 });
  await waitFor(page, (r) => CAMO.srv.revision >= r, await fake.rev(), 10000);
  await sleep(1800);
  assert.equal(await page.evaluate(() => CAMO.srv.revision), await fake.rev(), 'late GET reply ignored');
  fake.getDelay = 0;
  await waitFor(page, () => CAMO.srv.state === 'ready' && V.playing, null, 10000);
  // VISION_BUSY: own message, not a write failure
  fake.forced.push({ status: 409, body: { code: 'VISION_BUSY', message: 'model switch' } });
  await page.click('#camo-seg button[data-v="0"]');
  await page.click('#camo-apply');
  await waitFor(page, (w) => document.getElementById('camo-status').textContent === w, want('visionBusy'));
  await page.click('#sset-close');
  // grasp settings row -> opens Settings at the section
  if (!zh) {
    await page.evaluate(() => gsetOpen(true));
    await waitFor(page, () => !document.getElementById('gset').hidden && !document.getElementById('gset-camo').hidden);
    assert.equal(await text(page, '#gset-camo-v'), '180°');
    await snap('gset');
    await page.click('#gset-camo-btn');
    await waitFor(page, () => !document.getElementById('sset').hidden && document.activeElement && document.activeElement.closest('#camo-seg'));
    await page.click('#sset-close');
    // grip point picker (fix 9: 8): a stamped snapshot is the picking image; the tap is bound to its generation; a view
    // change discards it and asks for a new one
    await page.evaluate(() => { window.__gw = []; const w = gsetWrite; window.gsetWrite = (p, g) => { window.__gw.push({ p, g }); return w(p, g); }; gpStart(); });
    await waitFor(page, () => GP.state === 'shown' && document.getElementById('grip-snap').naturalWidth > 0, null, 10000);
    assert.ok(await visible(page, '#grip-snap'), 'the picture is shown over the video');
    const [g1, inst1] = await page.evaluate(() => [GP.gen, CAMO.srv.generation && CAMO.srv.generation.instance_id]);
    assert.equal(g1.kind, 'snapshot'); assert.ok(Number.isSafeInteger(g1.camera_epoch) && g1.instance_id === inst1, 'picture generation: ' + JSON.stringify([g1, inst1]));
    await snap('grip-pick');
    fake.restart(); // camera restart: the picture of the old view is dropped
    await waitFor(page, () => GP.state === 'changed', null, 10000);
    assert.equal(await visible(page, '#grip-snap'), false);
    assert.ok(await visible(page, '#grasp-pick-new'), 'asks for a new picture');
    await waitFor(page, () => CAMO.srv.state === 'ready', null, 10000);
    await snap('grip-changed');
    const vb = await page.$eval('#video-box', (e) => { const r = e.getBoundingClientRect(); return { x: r.x + r.width / 2, y: r.y + r.height / 2 }; });
    await page.mouse.click(vb.x, vb.y);
    await sleep(300);
    assert.equal(await page.evaluate(() => window.__gw.length), 0, 'a tap without a current picture is not sent');
    await page.click('#grasp-pick-new');
    await waitFor(page, () => GP.state === 'shown' && document.getElementById('grip-snap').naturalWidth > 0, null, 10000);
    const g2 = await page.evaluate(() => GP.gen);
    assert.notEqual(g2.instance_id, g1.instance_id, 'new picture of the new camera instance');
    await page.mouse.click(vb.x, vb.y);
    await waitFor(page, () => window.__gw.length === 1 && !GR.pickGrip);
    const w1 = await page.evaluate(() => window.__gw[0]);
    assert.deepEqual(w1.g, g2, 'write bound to the picture tapped in');
    assert.ok(w1.p.grip_pixel_norm.every((v) => v > 0.3 && v < 0.7), 'tap position in the picture: ' + JSON.stringify(w1.p));
    await sleep(300);
    if (await visible(page, '#take-modal')) await page.click('#take-cancel'); // real armd: the write needs control (stored in the calibrated scenario)
    await waitFor(page, () => !document.getElementById('gset').hidden, null, 10000);
    await page.evaluate(() => gsetOpen(false));
    // wizard place step: board-arrow cue, button preselects the other value
    await page.evaluate(() => { CWZ.mode = 'camera'; CWZ.modeChosen = true; CWZ.step = 'place'; cwOpen(true); });
    const cue = await page.waitForSelector('#camo-cw', { timeout: 5000 }).catch(() => null);
    if (cue) {
      assert.equal(await text(page, '#camo-cw-btn'), want('cwbtn0'));
      await snap('wizard');
      // a camera restart (new vision instance) mid-calibration drops the captured views with a message
      await page.evaluate(() => { CWZ.views.push({ markers: [], generation: camoFrameGen({}) }); });
      await sleep(300);
      assert.equal(await page.evaluate(() => CWZ.views.length), 1, 'same generation: kept');
      fake.restart();
      await waitFor(page, () => CWZ.views.length === 0, null, 10000);
      assert.equal(await page.evaluate(() => CWZ.status), want('cwDropped'));
      await waitFor(page, () => CAMO.srv.state === 'ready', null, 10000);
      await snap('wizard-dropped');
      await page.click('#camo-cw-btn');
      await waitFor(page, () => !document.getElementById('sset').hidden && document.getElementById('camo-apply'));
      await page.keyboard.press('Escape');
      await page.click('#sset-close');
      await page.evaluate(() => cwOpen(false));
    } else console.log(`note: wizard unavailable on this armd (${width}); cue not shot`);
  }
  // OPERATOR_REQUIRED -> operator dialog (last: the page then knows the session is locked)
  fake.forced.push({ status: 403, body: { code: 'OPERATOR_REQUIRED', message: 'operator session required' } });
  await page.evaluate(() => camoOpen({ pending: 0 }));
  await page.click('#camo-apply');
  await waitFor(page, () => !document.getElementById('op-modal').hidden);
  assert.match(await text(page, '#op-why'), zh ? /画面方向/ : /camera image orientation/);
  await page.click('#op-cancel');
  await waitFor(page, () => document.getElementById('op-modal').hidden && document.getElementById('camo-apply'));
  assert.equal(fake.posts.filter((p) => p[0].endsWith('/orientation')).at(-1)[1].rotation, 0);
  assert.deepEqual(errors, [], 'page errors');
  await context.close();
  await front.close();
}

/* CAMO_REAL=1, CO-D5 migration at 0°: a calibration from before 1.6.8 (no record) on a unit at 0° gets record 0 and
   the marker on the first start; a later start does not migrate again. */
async function realMigration0() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-camo-mig-'));
  const confPath = path.join(dir, 'camera.conf'), calPath = path.join(dir, 'calibration.json');
  fs.writeFileSync(confPath, 'CAM_MIRROR=0\nCAM_FLIP=0\nCAM_ROTATION=0\n');
  fs.writeFileSync(calPath, JSON.stringify({ camera_mount: { offset_m: [-0.0728, 0.0012, 0.0655], q_end_cam: [0.5, 0.5, 0.5, 0.5] }, solved_at: '2026-12-01T00:00:00Z' }));
  const vision = await startVision(confPath);
  const port = await freePort();
  const env = { ARMD_CAMERA_ORIENTATION: 'on', ARMD_CAMERA_CONF: confPath, ARMD_CALIBRATION: calPath, ARMD_GRASP_SETUP: path.join(dir, 'grasp_setup.json'), ARMD_CALIBRATION_BACKUPS: path.join(dir, 'calibration-backups'), ARMD_CALIBRATION_SESSIONS: path.join(dir, 'calibration-sessions'), ARMD_DETECTOR_URL: `http://127.0.0.1:${vision.port}`, ARMD_SNAPSHOT_PORT: String(vision.port) };
  let armd = await startArmd(port, env);
  try {
    const get = async () => (await (await fetch(`http://127.0.0.1:${port}/api/v1/vision/orientation`)).json()).calibration;
    assert.deepEqual(await get(), { present: true, orientation: 0 }, 'legacy at 0°: record 0');
    assert.equal(JSON.parse(fs.readFileSync(calPath, 'utf8')).orientation, 0, 'calibration.json carries record 0');
    assert.ok(fs.existsSync(path.join(dir, 'camera-orientation-migrated')), 'migration marker written');
    await armd.stop(); armd = await startArmd(port, env);
    assert.deepEqual(await get(), { present: true, orientation: 0 }, 'second start: record kept');
  } finally { await armd.stop(); await vision.close(); }
}

/* CAMO_REAL=1, calibrated arm (CO-D4): calibration.json with a calibrated camera mount (no record, image at 0°: made at
   0°). A console change to 180° leaves the mismatch; armd refuses geometry with CALIBRATION_ORIENTATION_MISMATCH;
   "Turn image back to 0°" ends it and keeps the calibration; turning from the cockpit retires it (retire_calibration). */
async function realMismatchScenario(browser, imgs, width, lang, legacy = false) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-camo-cal-'));
  const confPath = path.join(dir, 'camera.conf'), calPath = path.join(dir, 'calibration.json');
  // legacy: a calibration from before 1.6.8 (no record) on a unit whose image is already at 180° when armd 1.6.8 first
  // starts: the migration (CO-D5) leaves it unknown. Else the record made at 0°, image at 0°.
  fs.writeFileSync(confPath, `CAM_MIRROR=0\nCAM_FLIP=0\nCAM_ROTATION=${legacy ? 180 : 0}\n`);
  fs.writeFileSync(calPath, JSON.stringify({ camera_mount: { offset_m: [-0.0728, 0.0012, 0.0655], q_end_cam: [0.5, 0.5, 0.5, 0.5] }, solved_at: '2026-12-01T00:00:00Z', ...(legacy ? {} : { orientation: 0 }) }));
  const vision = await startVision(confPath);
  vision.imgs = imgs;
  const cmd = path.join(dir, 'restart-vision.sh');
  fs.writeFileSync(cmd, `#!/bin/sh\nexec curl -s -X POST http://127.0.0.1:${vision.port}/restart\n`, { mode: 0o755 });
  const port = await freePort();
  const armdEnv = { ARMD_CAMERA_ORIENTATION: 'on', ARMD_CAMERA_CONF: confPath, ARMD_CALIBRATION: calPath, ARMD_GRASP_SETUP: path.join(dir, 'grasp_setup.json'), ARMD_CALIBRATION_BACKUPS: path.join(dir, 'calibration-backups'), ARMD_CALIBRATION_SESSIONS: path.join(dir, 'calibration-sessions'), ARMD_VISION_RESTART_CMD: cmd, ARMD_DETECTOR_URL: `http://127.0.0.1:${vision.port}`, ARMD_SNAPSHOT_PORT: String(vision.port), ARMD_VISION_RESTART_TIMEOUT_S: '4' };
  let armd = await startArmd(port, armdEnv);
  const fake = makeReal(port, vision, confPath);
  const front = await startFront(port, fake, imgs);
  const zh = lang === 'zh', want = (k) => (zh ? ZH[k] : EN[k]);
  let ctx = null;
  try {
    await fake.reset();
    const g0 = await fake.get();
    assert.deepEqual(g0.calibration, { present: true, orientation: legacy ? null : 0 }, (legacy ? 'no record, first start at 180°: unknown (CO-D5): ' : 'record 0: ') + JSON.stringify(g0));
    if (legacy) {
      assert.ok(fs.existsSync(path.join(dir, 'camera-orientation-migrated')), 'migration marker written');
      assert.equal(JSON.parse(fs.readFileSync(calPath, 'utf8')).orientation, undefined, 'no record written at 180°');
    }
    const { page, context, errors } = await openCockpit(browser, front, fake, { width, lang });
    ctx = context;
    await page.evaluate(() => camoOpen());
    await waitFor(page, (lg) => CAMO.srv && CAMO.srv.calibration && CAMO.srv.calibration.present && (lg || document.getElementById('camo-status').textContent.length > 0), legacy);
    if (!legacy) {
      assert.equal(await page.evaluate(() => camoCur().state), 'idle', 'at 0°: no mismatch');
      // a change in the console (camera.conf + vision restart) leaves a mismatch (CO-D4 R5)
      fake.external({ rotation: 180 });
    }
    if (legacy) {
      // armd: a calibration without a record is unknown (CO-D5): only "Remove camera calibration and recalibrate"
      await waitFor(page, () => document.getElementById('camo-mm-recal'), null, 20000);
      assert.deepEqual((await fake.get()).calibration, { present: true, orientation: null });
      assert.equal(await page.$('#camo-mm-back'), null, 'never "Turn image back" for an unknown legacy calibration');
      assert.equal(await text(page, '#camo-banner-open'), want('mmBannerU'));
      shots.push(await shot(page, 'real-mismatch-legacy', width, lang));
      // the wizard opened under the mismatch: recalibration starts with the retire, from the wizard itself
      await page.evaluate(() => { ssetOpen(false); CWZ.mode = 'camera'; CWZ.modeChosen = true; CWZ.step = 'board'; cwOpen(true); });
      await waitFor(page, () => document.getElementById('camo-cw-mm-btn'), null, 10000);
      shots.push(await shot(page, 'real-wizard-mm', width, lang));
      await page.click('#camo-cw-mm-btn'); // without control: the take-control dialog first
      await waitFor(page, () => !document.getElementById('take-modal').hidden, null, 10000);
      await page.click('#take-confirm');
      await waitFor(page, () => S.leaseGeneration != null, null, 10000);
      await page.click('#camo-cw-mm-btn');
      await waitFor(page, () => !document.getElementById('cwiz').hidden && document.getElementById('camo-banner').hidden, null, 15000);
      const g = await fake.get();
      assert.deepEqual(g.calibration, { present: false, orientation: null }, 'retired through the real WS command: ' + JSON.stringify(g));
      // amendment 9: retire resets the camera fields of rebot-vision's intrinsics (principal point, distortion), fx/fy may stay
      assert.ok(vision.intrPuts >= 1 && vision.intr.cx === 320 && vision.intr.cy === 180 && vision.intr.k1 === 0 && vision.intr.fx === 505.2, 'vision intrinsics reset: ' + JSON.stringify(vision.intr));
      // fix 13 (8): the retire reloads the camera mount; jog stays fenced until the mount of the retired state is installed
      await waitFor(page, () => camoViewReady() && CAMO.mountWait == null && Array.isArray(CFG.view.Rec), null, 10000)
        .catch(async () => { throw new Error('mount reload: ' + JSON.stringify(await page.evaluate(() => ({ wait: CAMO.mountWait, ready: camoViewReady(), q: CFG.view.qEndCam })))); });
      const qAfter = await page.evaluate(() => CFG.view.qEndCam);
      console.log('note: mount after the retire: q_end_cam ' + JSON.stringify(qAfter));
      assert.notDeepEqual(qAfter, [0.5, 0.5, 0.5, 0.5], 'Rec from the reloaded mount, not the retired quaternion');
      assert.deepEqual(errors, [], 'page errors');
      return;
    }
    await waitFor(page, () => document.getElementById('camo-mm-back'), null, 20000);
    const o = await page.evaluate(() => S.obs.camera_orientation);
    assert.deepEqual(o.calibration, { present: true, orientation: 0 }, 'observation carries calibration: ' + JSON.stringify(o));
    assert.equal(await text(page, '#camo-banner-open'), want('mmBanner'));
    assert.equal(await page.evaluate(() => camoGateWhy()), want('mmGate'));
    assert.deepEqual(await page.evaluate(() => [camoViewReady(), CFG.view.Rec, camoJogWhy()]), [false, null, 'camo.mm.jog']);
    // armd refuses camera geometry with the mismatch code and both orientations (top level, amendment 7/8)
    const r = await page.evaluate(async () => { const x = await fetch('/api/v1/grasp/measure', { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify({ label: 'cup' }) }); return { status: x.status, body: await x.json().catch(() => null) }; });
    assert.equal(r.status, 409, JSON.stringify(r));
    assert.equal(r.body.code, 'CALIBRATION_ORIENTATION_MISMATCH', JSON.stringify(r));
    assert.deepEqual([r.body.calibration_rotation, r.body.image_rotation], [0, 180], 'calibration_rotation / image_rotation at the top level: ' + JSON.stringify(r.body));
    await page.evaluate((b) => toast(b.message, 'err', b.code), r.body);
    await waitFor(page, () => [...document.querySelectorAll('#toasts .toast')].some((x) => x.querySelector('.toast-act')));
    const why = await page.$eval('#toasts .toast .toast-why', (e) => e.textContent);
    assert.equal(why, want('mmGate'), 'toast explanation filled in'); assert.doesNotMatch(why, /\{[ab]\}/);
    shots.push(await shot(page, 'real-mismatch', width, lang));
    // Turn image back to 0° (no retire flag: the calibration's own orientation)
    await page.click('#camo-mm-back');
    await waitFor(page, () => CAMO.srv.state === 'ready' && CAMO.srv.applied === 'deg0' && !document.getElementById('camo-mm-back'), null, 20000);
    assert.equal(await page.evaluate(() => camoMismatch()), false);
    assert.deepEqual((await fake.get()).calibration, { present: true, orientation: 0 }, 'turning back keeps the calibration');
    await waitFor(page, () => document.getElementById('camo-looks'), null, 15000); // the turn back finishes with its success box
    await page.click('#camo-looks');
    // turning from the cockpit with a calibration (amendment 9): the confirm says it is removed; Apply = WS
    // /api/v1/calibration/retire (needs control: the first Apply opens the take-control dialog), then the POST
    await page.evaluate(() => camoSelect(180, true));
    await waitFor(page, () => document.getElementById('camo-apply'));
    assert.equal(await page.$('.camo-retire'), null, 'POST first (fix 7: 11)');
    await page.click('#camo-apply'); // the real POST -> 409 CALIBRATION_WOULD_BE_RETIRED
    await waitFor(page, () => document.querySelector('.camo-retire'), null, 10000);
    assert.equal(await text(page, '.camo-retire'), want('retire'));
    await page.click('#camo-apply');
    await waitFor(page, () => !document.getElementById('take-modal').hidden || document.getElementById('camo-looks'), null, 10000);
    if (!(await page.evaluate(() => document.getElementById('take-modal').hidden))) {
      await page.click('#take-confirm');
      await waitFor(page, () => S.leaseGeneration != null && document.getElementById('camo-apply'), null, 10000);
      await page.click('#camo-apply');
    }
    await waitFor(page, () => document.getElementById('camo-looks'), null, 20000);
    assert.deepEqual(fake.posts.at(-1), ['/api/v1/vision/orientation', { rotation: 180 }], 'POST without a flag after the WS retire');
    const g1 = await fake.get();
    assert.deepEqual(g1.calibration, { present: false, orientation: null }, 'calibration retired: ' + JSON.stringify(g1));
    assert.equal(await page.evaluate(() => camoMismatch()), false, 'no mismatch after an armd-initiated change');
    await page.click('#camo-looks');
    await waitFor(page, () => camoViewReady() && Array.isArray(CFG.view.Rec), null, 10000);
    // recalibration at 180°. Real: captures through armd's detection proxy (each trigger reply carries the vision
    // instance and frame_seq, stamped into the views), the preview dry-run and the apply over WS through cwCaptureBody,
    // armd's checks and writes (calibration.json record, grasp setup, rebot-vision intrinsics PUT). Faked: the marker
    // detections (the fake vision returns no markers), so the solve is replaced by a fixed result like armd's own test
    // body; hover acceptance needs motion over a real board and is skipped.
    const recal = await page.evaluate(async () => {
      const views = [];
      for (let i = 0; i < 3; i++) { const d = await detTriggerReq(1500, ['aruco']); views.push({ markers: [], G: null, q: null, joints: S.obs.positions.slice(), frame_id: d.frame_id, generation: camoFrameGen(d) }); }
      CWZ.views = views; CWZ.mode = 'camera';
      CWZ.solve = { ok: true, apply: { intrinsics: { fx: 831.5, fy: 829.0, cx: 318.2, cy: 183.4, k1: 0.05, k2: -0.1, p1: 0, p2: 0, k3: 0, width: 640, height: 360, marker_size: 0.0495 },
        camera_mount: { offset_m: [-0.0728, 0.0012, 0.0655], q_end_cam: [0.5, 0.5, 0.5, 0.5] }, table_z_m: 0.012, rms: { intrinsics_px: 0.21, hand_eye_mm: 1.4, hand_eye_deg: 0.3 } } };
      const body = cwApplyBody();
      const out = { capture: body.capture };
      try { out.dry = await commandRPC('/api/v1/calibration/apply', { ...body, dry_run: true }, true, 15000); } catch (e) { out.dryErr = { code: e.code, msg: e.message }; }
      try { out.apply = await commandRPC('/api/v1/calibration/apply', { ...cwApplyBody(), dry_run: false }, true, 30000); } catch (e) { out.applyErr = { code: e.code, msg: e.message }; }
      out.droppedText = out.apply ? camoDroppedText(out.apply) : null;
      return out;
    });
    const inst = (await fake.get()).generation.instance_id;
    assert.equal(recal.capture.orientation, 180, 'capture orientation = the image now: ' + JSON.stringify(recal.capture));
    assert.ok(recal.capture.generations.length === 3 && recal.capture.generations.every((g) => g.instance_id === inst && Number.isSafeInteger(g.frame_seq)), 'every view carries the ready instance and its frame_seq: ' + JSON.stringify(recal.capture));
    assert.ok(!recal.dryErr, 'preview (dry run) accepted: ' + JSON.stringify(recal.dryErr));
    assert.ok(!recal.applyErr, 'apply accepted: ' + JSON.stringify(recal.applyErr));
    // fix 10: the apply reply lists the image-space task overrides it dropped (none here: no task overrides)
    assert.deepEqual(recal.apply.dropped_task_overrides, [], 'apply reply dropped_task_overrides: ' + JSON.stringify(recal.apply).slice(0, 300));
    assert.equal(recal.droppedText, '', 'no dropped overrides: success text unchanged');
    await waitFor(page, () => CAMO.srv.calibration && CAMO.srv.calibration.present && CAMO.srv.calibration.orientation === 180, null, 15000);
    assert.deepEqual((await fake.get()).calibration, { present: true, orientation: 180 }, 'record written with the camera calibration');
    await waitFor(page, () => !camoMismatch() && camoViewReady() && camoGateWhy() == null && Array.isArray(CFG.view.Rec), null, 10000); // after the mount reload (fix 13: 8)
    const mnt = await page.evaluate(async () => ({ q: CFG.view.qEndCam, sc: (await (await fetch('/api/v1/observation/schema')).json()).camera_mount, seq: schemaLoadSeq }));
    assert.deepEqual(mnt.q, [0.5, 0.5, 0.5, 0.5], 'mount of the new calibration installed: ' + JSON.stringify(mnt));
    const m2 = await page.evaluate(async () => { const x = await fetch('/api/v1/grasp/measure', { method: 'POST', headers: { 'content-type': 'application/json' }, body: JSON.stringify({ label: 'cup' }) }); return { status: x.status, body: await x.json().catch(() => null) }; });
    assert.ok(!['CALIBRATION_ORIENTATION_MISMATCH', 'CAMERA_ORIENTATION_UNSUPPORTED', 'VISION_UNAVAILABLE'].includes(m2.body && m2.body.code), 'armd admits camera geometry after the recalibration: ' + JSON.stringify(m2));
    console.log('note: measure after the recalibration (no object in the fake camera): ' + m2.status + ' ' + (m2.body && m2.body.code));
    shots.push(await shot(page, 'real-recalibrated-180', width, lang));
    // grip-point picker at 180 (fix 9: 8): the picker shows armd's stamped snapshot, the tap is bound to that picture's
    // generation {instance_id, camera_epoch, kind: "snapshot"} and armd stores the point
    if (await visible(page, '#sset')) await page.click('#sset-close'); // Settings drawer of the earlier steps
    await page.evaluate(async () => { await graspLoadSetup(true); window.__gw = []; const w = gsetWrite; window.gsetWrite = (p, g) => { window.__gw.push({ p, g }); return w(p, g); }; gpStart(); });
    await waitFor(page, () => GP.state === 'shown' && document.getElementById('grip-snap').naturalWidth > 0, null, 10000)
      .catch(async (e) => { throw new Error('picker: ' + JSON.stringify(await page.evaluate(() => ({ GP: { state: GP.state, err: GP.err, gen: GP.gen }, ready: camoViewReady(), key: camoViewKey(), srv: CAMO.srv && CAMO.srv.generation })))); });
    const ib = await page.$eval('#grip-snap', (e) => { const r = e.getBoundingClientRect(), k = Math.min(r.width / e.naturalWidth, r.height / e.naturalHeight);
      const x0 = r.x + (r.width - e.naturalWidth * k) / 2, y0 = r.y + (r.height - e.naturalHeight * k) / 2; return { x: x0 + 0.52 * e.naturalWidth * k, y: y0 + 0.61 * e.naturalHeight * k }; });
    // the tap lands on the picture once transient layers (toasts) above it are gone
    await waitFor(page, (p) => { const e = document.elementFromPoint(p.x, p.y); return e && e.id === 'grip-snap'; }, ib, 10000).catch(() => {});
    const hit = await page.evaluate((p) => { const e = document.elementFromPoint(p.x, p.y); return e && (e.id || e.className || e.tagName + ' in ' + (e.closest('[id]') || {}).id); }, ib);
    await page.mouse.click(ib.x, ib.y);
    await waitFor(page, () => window.__gw.length === 1 && !document.getElementById('gset').hidden, null, 10000)
      .catch(async () => { throw new Error('picker write (hit ' + hit + '): ' + JSON.stringify(await page.evaluate((ib) => ({ gw: window.__gw, GP: { state: GP.state, err: GP.err }, pick: GR.pickGrip, gset: !document.getElementById('gset').hidden, take: !document.getElementById('take-modal').hidden, top: (() => { const r = document.getElementById('grip-snap').getBoundingClientRect(); const e = document.elementFromPoint(r.x + r.width * 0.52, r.y + r.height * 0.61); return e && (e.id || e.className); })(), pt: gpPoint({ clientX: ib.x, clientY: ib.y }), same: GP.view === camoViewKey(), ready: camoViewReady() }), ib))); });
    const pick = await page.evaluate(async () => { await graspLoadSetup(true); return { gen: window.__gw[0].g, sent: window.__gw[0].p.grip_pixel_norm, stored: GR.setup && GR.setup.grip_pixel_norm }; });
    await page.evaluate(() => gsetOpen(false));
    assert.equal(pick.gen && pick.gen.kind, 'snapshot', 'picker provenance from the shown picture: ' + JSON.stringify(pick));
    assert.ok(Number.isSafeInteger(pick.gen.camera_epoch));
    assert.equal(pick.gen.instance_id, (await fake.get()).generation.instance_id);
    assert.ok(pick.sent.every((v, i) => Math.abs(v - [0.52, 0.61][i]) < 0.01), 'tap position: ' + JSON.stringify(pick));
    assert.deepEqual(pick.stored, pick.sent, 'grip point stored by armd: ' + JSON.stringify(pick));
    // a grasp dry-run on a box from a real detection frame (generation from the frame) is not refused for camera reasons
    const dry = await page.evaluate(async () => {
      const d = await detTriggerReq(1500, ['yolo']); const gen = camoFrameGen(d);
      try { const r = await commandRPC('/api/v1/action/grasp', { label: 'cup', box_norm: [0.4, 0.4, 0.6, 0.6], ts_ms: Date.now(), tag: 'cockpit', dry_run: true, ...camoGenBody(gen) }, true, 8000); return { ok: true, r, gen }; }
      catch (e) { return { ok: false, code: e.code, msg: e.message, gen }; }
    });
    assert.ok(dry.gen && dry.gen.instance_id && Number.isSafeInteger(dry.gen.frame_seq), 'box from a frame with provenance: ' + JSON.stringify(dry.gen));
    assert.ok(!['CALIBRATION_ORIENTATION_MISMATCH', 'CAMERA_GENERATION_REQUIRED', 'CAMERA_GENERATION_CHANGED', 'CAMERA_ORIENTATION_UNSUPPORTED', 'VISION_UNAVAILABLE'].includes(dry.code), 'dry-run not refused for camera reasons: ' + JSON.stringify(dry));
    console.log('note: grasp dry-run at 180 after the recalibration: ' + (dry.ok ? 'ok ' + JSON.stringify(dry.r).slice(0, 160) : dry.code + ' ' + (dry.msg || '').slice(0, 160)));
    assert.deepEqual(errors, [], 'page errors');
    await context.close();
    // fix 9 (1): armd restarted after the pick at 180 loads grasp_setup.json (with its image_orientation): the picked grip
    // point and the table height survive
    const gsGet = async () => { const j = await (await fetch(`http://127.0.0.1:${port}/api/v1/grasp/setup`, { cache: 'no-store' })).json(); return j.setup || j; };
    const b4 = await gsGet();
    const file = JSON.parse(fs.readFileSync(path.join(dir, 'grasp_setup.json'), 'utf8'));
    await armd.stop(); armd = await startArmd(port, armdEnv);
    const af = await gsGet();
    console.log('note: armd restart: grasp_setup.json ' + JSON.stringify(file).slice(0, 200) + ' | before ' + JSON.stringify({ grip: b4.grip_pixel_norm, table_z_m: b4.table_z_m }) + ' after ' + JSON.stringify({ grip: af.grip_pixel_norm, table_z_m: af.table_z_m }));
    assert.deepEqual(af.grip_pixel_norm, pick.sent, 'picked grip point survives an armd restart: ' + JSON.stringify(af));
    assert.equal(af.table_z_m, b4.table_z_m, 'table height survives an armd restart');
    // the calibration record (180) covers the pick, so armd writes no image_orientation of its own (setup_write.rs)
    assert.equal(file.image_orientation, undefined, 'record from the calibration, none in grasp_setup.json');
    await waitFor0(async () => { const g = await fake.get(); return g && g.state === 'ready' && g.calibration && g.calibration.present && g.calibration.orientation === 180; }, 'calibration {present, 180} after the restart');
  } finally {
    if (ctx) await ctx.close().catch(() => {});
    await front.close(); await armd.stop(); await vision.close();
  }
}

const EN = {
  chip: 'Check image orientation', idle0: 'Current: 0°', idle180: 'Current: 180°', vrestart: 'Camera restarting',
  busy: 'A grasp is running. Change the orientation when it has finished or after Stop.',
  fixkeep: 'Set 0° (keeps top and bottom as now)', banner: 'Camera image is mirrored: grasp and measure are off. Fix in Settings › Camera image',
  graspoff: 'Grasp off: the camera image is mirrored. Fix in Settings › Camera image.',
  drop: 'Your change to 180° was not applied: the orientation was changed elsewhere.', ext: 'Image orientation changed to 180° in the reCamera console.',
  cwbtn0: 'Turn image to 0°', mmBack: 'Turn image back to 0°', mmRecal: 'Remove camera calibration and recalibrate',
  mmBannerU: 'Camera calibration orientation unknown: grasp and measure are off. Recalibrate in Settings › Camera image',
  retire: 'Turning the image removes the camera calibration (a backup is kept). Recalibrate afterwards.', mmBanner: 'Camera calibration was made with the image at 0°: grasp and measure are off. Fix in Settings › Camera image',
  mmGate: 'Grasp off: the camera calibration was made with the image at 0°; the image is now 180°. Recalibrate, or turn the image back in Settings › Camera image.', mirroredLabel: 'Mirrored left–right', visionBusy: 'The camera is switching its detection model. Change the orientation when it has finished.',
  cwDropped: 'The camera image changed (orientation or camera restart): the captured views were removed. Capture them again.',
};
const ZH = {
  chip: '检查画面方向', idle0: '当前：0°', idle180: '当前：180°', vrestart: '相机重启中', busy: '正在执行抓取。结束后或按「停止」后再改方向。',
  fixkeep: '设为 0°（上下方向不变）', banner: '相机画面被镜像：抓取和测量已停用。到「设置 › 相机画面方向」修正',
  graspoff: '抓取不可用：相机画面被镜像。到「设置 › 相机画面方向」修正。',
  drop: '你选择的 180° 没有应用：方向已在别处修改。', ext: '画面方向已在 reCamera 控制台改为 180°。', cwbtn0: '画面转到 0°', mmBack: '画面转回 0°', mmRecal: '删除相机标定并重新标定',
  mmBannerU: '相机标定方向未知：抓取和测量已停用。到「设置 › 相机画面方向」重新标定', retire: '转动画面会删除相机标定（保留备份）。之后请重新标定。', mmBanner: '相机标定是在画面为 0° 时做的：抓取和测量已停用。到「设置 › 相机画面方向」修正',
  mmGate: '抓取不可用：相机标定是在画面为 0° 时做的，现在画面是 180°。请重新标定，或在「设置 › 相机画面方向」把画面转回来。', mirroredLabel: '左右镜像', visionBusy: '相机正在切换识别模型。切换完成后再改方向。',
  cwDropped: '相机画面变了（方向改变或相机重启）：已采集的视图已删除，请重新采集。',
};
const shots = [];

const REAL = process.env.CAMO_REAL === '1';
(async () => {
  const port = await freePort();
  let vision = null, confPath = null, mk = makeFake, env = {};
  if (REAL) {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-camo-conf-'));
    confPath = path.join(dir, 'camera.conf');
    fs.writeFileSync(confPath, 'CAM_MIRROR=0\nCAM_FLIP=0\nCAM_ROTATION=0\n');
    vision = await startVision(confPath);
    const cmd = path.join(dir, 'restart-vision.sh');
    fs.writeFileSync(cmd, `#!/bin/sh\nexec curl -s -X POST http://127.0.0.1:${vision.port}/restart\n`, { mode: 0o755 });
    env = { ARMD_CAMERA_ORIENTATION: 'on', ARMD_CAMERA_CONF: confPath, ARMD_VISION_RESTART_CMD: cmd, ARMD_DETECTOR_URL: `http://127.0.0.1:${vision.port}`, ARMD_SNAPSHOT_PORT: String(vision.port), ARMD_VISION_RESTART_TIMEOUT_S: '4' };
    mk = () => makeReal(port, vision, confPath);
    console.log(`real armd: ${ARMD_BIN}, camera.conf ${confPath}, fake vision :${vision.port}`);
  }
  const armd = await startArmd(port, env);
  const browser = await chromium.launch();
  try {
    const imgs = await sceneImages(browser);
    if (vision) vision.imgs = imgs;
    if (REAL) {
      const sc = await (await fetch(`http://127.0.0.1:${port}/api/v1/observation/schema`)).json();
      assert.ok(sc.capabilities && sc.capabilities.camera_orientation, 'real armd advertises camera_orientation');
      pass('real armd advertises capabilities.camera_orientation ' + JSON.stringify(sc.capabilities.camera_orientation));
    }
    for (const [w, l] of process.env.CAMO_MM_ONLY ? [] : [[1280, 'en'], [400, 'en'], [1280, 'zh'], [400, 'zh']]) { // CAMO_MM_ONLY=1: only the real mismatch scenario
      await scenario(browser, port, imgs, w, l, mk);
      pass(`states ${w} px ${l}: first, idle, confirm, applying, success, failure, busy, mixed, external, late GET ignored, mismatch (+ unknown legacy, take control + WS retire), retire confirm -> WS retire -> POST (+ refused turn names the backup), VISION_BUSY, gset, wizard (+ restart drops views), operator, jog fence`);
    }
    if (REAL) {
      await realMigration0();
      pass('real armd, CO-D5 migration: legacy calibration at 0° on the first start -> record 0 + marker, kept on the next start');
      for (const [w, l] of [[1280, 'en'], [400, 'zh']]) {
        await realMismatchScenario(browser, imgs, w, l, true);
        pass(`real armd, legacy calibration without a record, first start at 180° (${w} px ${l}): unknown orientation, only Remove and recalibrate, also from the wizard (take control, WS retire) -> calibration absent`);
        await realMismatchScenario(browser, imgs, w, l);
        pass(`real armd, calibrated at 0° (${w} px ${l}): console turn -> mismatch (calibration in GET/WS, gate, jog fence, 409 {0, 180}), turn back keeps it, cockpit turn retires it (take control, WS retire, POST), recalibration at 180 (real captures + preview + apply, faked solve, no hover) -> {present, 180}, geometry available, grip pick (survives an armd restart) write + grasp dry-run with generation`);
      }
      return;
    }
    // older armd: no capability -> nothing of the feature shows
    const fake = makeFake();
    const front = await startFront(port, fake, imgs);
    const { page, context, errors } = await openCockpit(browser, front, fake, { width: 1280, cap: false });
    await sleep(1500);
    for (const id of ['camo-set', 'gset-camo', 'camo-chip', 'camo-banner']) assert.equal(await page.$eval('#' + id, (e) => e.hidden), true, id);
    assert.equal(fake.posts.length, 0);
    assert.equal(fake.hits, 0, 'no request to /api/v1/vision/orientation without the capability');
    assert.deepEqual(errors, []);
    await context.close();
    await front.close();
    pass('armd without camera_orientation: every entry point hidden');
  } finally {
    await browser.close();
    await armd.stop();
    if (vision) await vision.close();
  }
  console.log(`screenshots (${shots.length}) in ${SHOT_DIR}`);
  for (const s of shots) console.log('  ' + path.basename(s));
  console.log(`${passed} passed`);
})().catch((e) => { console.error(e); process.exit(1); });
