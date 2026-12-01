// Cockpit 3D view: the packaged arm models (1.6.3 milestone 3; Playwright against a mock armd).
//
// scripts/stage_model_assets.sh stages the package layout (/usr/share/rebot-teleop: profile/ + assets/) into a temp dir
// outside the checkout; armd runs from another temp dir with ARMD_ASSET_DIR=<staged>/assets and --config <staged profile>.
// For B601-DM, SO-ARM101 and B601-RS, each in zh at 390 px and en at 1024 px:
//   the URDF, manifest.json and arm.bin are fetched through armd's /assets/model/ (HTTP 200), the view is in mesh mode,
//   and raising one armd joint in the observation frames turns the named URDF joint of the measured figure by that angle
//   (model_joint_map sign) and moves the tip link, while the commanded (ghost) figure keeps the old angle.
// Then SO-ARM101 with its arm.bin removed from the staged package: no figure, the "3D model unavailable" note.
// Model selection: a custom six-axis RebotDevArm profile without a declaration gets no model; a schema `ui` block (armd with
// the profile ui declaration) without ui.model gets none, with the RS declaration the RS mesh. A manifest missing one link the
// URDF draws: B601-DM stick figure, SO-ARM101 unavailable note. One failed schema GET of the panel: the next open retries.
// Console errors and 3D / mesh warnings fail the positive cases.
// Screenshots go to SHOT_DIR (default: a temp dir).
// Run: RUSTC_WRAPPER= cargo build --bin armd && node tests/test_cockpit_view3d_models_playwright.js
'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const { spawn, execFileSync } = require('node:child_process');
let chromium;
try { ({ chromium } = require('playwright')); } catch (_) { ({ chromium } = require('/usr/local/lib/node_modules/@playwright/cli/node_modules/playwright')); }

const ROOT = path.resolve(__dirname, '..');
const ARMD_BIN = process.env.ARMD_BIN || path.join(ROOT, 'target', 'debug', 'armd');
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-cockpit-view3d-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const BUMP = 0.4; // rad added to one joint of the measured positions

// profile file in the package, URDF + mesh folder, the URDF joint the bumped armd joint drives
const ARMS = [
  { name: 'b601dm', profile: 'rebot-b601dm.json', urdf: 'reBot-DevArm_gripper.urdf', dir: 'meshes', joint: 1, urdfJoint: 'joint2' },
  { name: 'so101', profile: 'so_arm101.json', urdf: 'so101_new_calib.urdf', dir: 'so101_meshes', joint: 1, urdfJoint: 'shoulder_lift' },
  { name: 'b601rs', profile: 'rebot_b601_rs.json', urdf: 'ReBot_Arm_RS.urdf', dir: 'b601rs_meshes', joint: 1, urdfJoint: 'joint2' },
];
const NOTE = { en: '3D model unavailable for this profile.', zh: '此配置没有可用的 3D 模型。' };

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

function stagePackage() {
  const share = path.join(fs.mkdtempSync(path.join(os.tmpdir(), 'armd-view3d-pkg-')), 'usr/share/rebot-teleop');
  execFileSync('bash', [path.join(ROOT, 'scripts/stage_model_assets.sh'), ROOT, share], { stdio: ['ignore', 'pipe', 'inherit'] });
  assert(!share.startsWith(ROOT + path.sep), 'staged package must be outside the checkout');
  return share;
}

async function startArmd(share, profile) {
  assert(fs.existsSync(ARMD_BIN), `armd binary not found at ${ARMD_BIN} (cargo build --bin armd)`);
  const port = await freePort();
  const cwd = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-view3d-run-')); // no assets/ here: only ARMD_ASSET_DIR serves models
  const child = spawn(ARMD_BIN, ['--follower', 'mock', '--config', path.join(share, 'profile', profile), '--port', String(port), '--no-operator-auth',
    '--log-dir', 'off', '--blackbox-dir', 'off', '--episodes-dir', 'off'], {
    cwd, stdio: ['ignore', 'pipe', 'pipe'],
    env: { ...process.env, RUST_LOG: 'warn', ARMD_APP_CONFIG: 'off', ARMD_ASSET_DIR: path.join(share, 'assets'),
      ARMD_POSES: path.join(cwd, 'poses.json'), ARMD_SEQUENCES: path.join(cwd, 'sequences.json') },
  });
  const logs = []; child.stdout.on('data', (c) => logs.push(String(c))); child.stderr.on('data', (c) => logs.push(String(c)));
  const stop = () => new Promise((resolve) => {
    const done = () => { fs.rmSync(cwd, { recursive: true, force: true }); resolve(); };
    if (child.exitCode !== null || child.signalCode !== null) { done(); return; }
    const kt = setTimeout(() => { try { child.kill('SIGKILL'); } catch (_) {} }, 3000);
    child.once('exit', () => { clearTimeout(kt); done(); });
    child.kill('SIGTERM');
  });
  try {
    await waitFor(async () => { try { return (await fetch(`http://127.0.0.1:${port}/api/v1/observation`)).ok; } catch (_) { return false; } }, { timeoutMs: 15000, label: 'armd up' });
  } catch (e) { await stop(); throw new Error(e.message + '\n' + logs.join('')); }
  return { port, stop };
}

async function openView3d(browser, port, { width, lang, open = true, routes = null }) {
  const ctx = await browser.newContext({ viewport: { width, height: width < 600 ? 844 : 900 }, locale: lang === 'zh' ? 'zh-CN' : 'en-US', hasTouch: width < 600 });
  await ctx.addInitScript((l) => { try { localStorage.setItem('lang', l); } catch (_) {} }, lang);
  const page = await ctx.newPage();
  const pageErrors = [], models = [], consoleMsgs = [], schemaGets = [];
  page.on('pageerror', (e) => pageErrors.push(e.message || String(e)));
  // console errors and every 3D / mesh warning: the positive cases must have none
  page.on('console', (m) => { if (m.type() === 'error' || (m.type() === 'warning' && /3D|mesh|urdf/i.test(m.text()))) consoleMsgs.push(`${m.type()}: ${m.text()}`); });
  page.on('request', (r) => { if (new URL(r.url()).pathname === '/api/v1/observation/schema') schemaGets.push(Date.now()); });
  page.on('response', (r) => { const u = new URL(r.url()); if (u.pathname.startsWith('/assets/model/')) models.push({ path: u.pathname.slice('/assets/model/'.length), status: r.status() }); });
  await page.route('**/*', (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    return route.continue();
  });
  if (routes) await routes(page); // after the catch-all route: later routes take precedence
  const link = { bump: null }; // { joint, rad }: added to the measured positions of every observation frame
  await page.routeWebSocket(/.*/, (ws) => {
    // only armd's socket is proxied; any other (the camera stream on 8001) is closed without connecting
    if (Number(new URL(ws.url()).port) !== port) { ws.close(); return; }
    const server = ws.connectToServer();
    ws.onMessage((raw) => server.send(raw));
    server.onMessage((raw) => {
      if (link.bump) {
        let j = null; try { j = JSON.parse(String(raw)); } catch (_) {}
        if (j && !j.type && Array.isArray(j.positions)) {
          if (!Array.isArray(j.commanded_positions)) j.commanded_positions = j.positions.slice();
          j.positions[link.bump.joint] += link.bump.rad;
          ws.send(JSON.stringify(j)); return;
        }
      }
      ws.send(raw);
    });
  });
  await page.goto(`http://127.0.0.1:${port}/`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.dof > 0 && S.schemaLoaded, null, { timeout: 15000 })
    .catch((e) => { throw new Error(`${e.message}; page errors: ${pageErrors.join(' | ')}`); });
  const res = { ctx, page, link, pageErrors, models, consoleMsgs, schemaGets };
  if (open) await open3d(res);
  return res;
}
async function open3d({ page, pageErrors }) {
  await page.click('#vs-3d');
  await page.waitForFunction(() => ['mesh', 'stick', 'none'].includes(document.getElementById('view3d').dataset.model), null, { timeout: 20000 })
    .catch((e) => { throw new Error(`${e.message}; page errors: ${pageErrors.join(' | ')}`); });
}

// angle of `name` in the measured and ghost figures, the measured tip link position (URDF base frame)
const figures = (page, name) => page.evaluate((n) => {
  V3.scene.updateMatrixWorld(true);
  const s = V3.solid.obj, g = V3.ghost.obj;
  const p = s.links[V3.spec.tip].getWorldPosition(new V3.T.Vector3());
  V3.root.worldToLocal(p);
  return { solid: s.joints[n].angle, ghost: g.joints[n].angle, ghostVisible: g.visible, tip: [p.x, p.y, p.z], status: document.getElementById('v3-status').textContent };
}, name);

async function shot(page, name) {
  await sleep(300);
  const file = path.join(SHOT_DIR, name + '.png');
  await page.screenshot({ path: file });
  log('screenshot', file);
}

async function checkArm(browser, share, arm) {
  const sign = (JSON.parse(fs.readFileSync(path.join(share, 'profile', arm.profile), 'utf8')).chain || { joints: [] }).joints[arm.joint]?.sign ?? 1;
  const armd = await startArmd(share, arm.profile);
  try {
    for (const [lang, width] of [['zh', 390], ['en', 1024]]) {
      const { ctx, page, link, pageErrors, models, consoleMsgs } = await openView3d(browser, armd.port, { width, lang });
      try {
        assert.equal(await page.evaluate(() => document.getElementById('view3d').dataset.model), 'mesh', `${arm.name}: mesh mode`);
        for (const f of [arm.urdf, `${arm.dir}/manifest.json`, `${arm.dir}/arm.bin`]) {
          assert(models.some((m) => m.path === f && m.status === 200), `${arm.name}: ${f} fetched through armd: ${JSON.stringify(models)}`);
        }
        assert(await page.locator('#view3d').isVisible(), `${arm.name}: 3D view visible`);
        const before = await figures(page, arm.urdfJoint);
        assert.equal(before.status, '', `${arm.name}: no status note in mesh mode`);
        link.bump = { joint: arm.joint, rad: BUMP };
        const after = await waitFor(async () => { const f = await figures(page, arm.urdfJoint); return Math.abs(f.solid - before.solid) > BUMP / 2 ? f : null; },
          { label: `${arm.name}: ${arm.urdfJoint} follows the observation` })
          .catch(async (e) => { throw new Error(`${e.message}: ${JSON.stringify(await page.evaluate(() => ({ obs: S.obs && S.obs.positions, cmd: S.obs && S.obs.commanded_positions,
            key: V3.key, open: V3.open, raf: V3.raf, renders: V3.renders })))} before ${JSON.stringify(before)}`); });
        assert(Math.abs(after.solid - before.solid - sign * BUMP) < 0.02, `${arm.name}: ${arm.urdfJoint} turned ${after.solid - before.solid}, want ${sign * BUMP}`);
        assert(Math.abs(after.ghost - before.ghost) < 0.02, `${arm.name}: ghost keeps the commanded angle (${before.ghost} -> ${after.ghost})`);
        assert(after.ghostVisible, `${arm.name}: ghost shown while measured and commanded differ`);
        const moved = Math.hypot(...after.tip.map((v, i) => v - before.tip[i]));
        assert(moved > 0.02, `${arm.name}: tip link moved ${moved} m`);
        log(`${arm.name} ${lang}-${width}: ${arm.urdfJoint} ${before.solid.toFixed(3)} -> ${after.solid.toFixed(3)} rad, tip moved ${(moved * 1000).toFixed(0)} mm`);
        await shot(page, `${arm.name}-${lang}-${width}`);
        assert.deepEqual(pageErrors, [], `${arm.name}: page errors`);
        assert.deepEqual(consoleMsgs, [], `${arm.name}: console errors / mesh warnings`);
      } finally { await ctx.close(); }
    }
  } finally { await armd.stop(); }
}

async function checkMissingSoAsset(browser, share) {
  fs.rmSync(path.join(share, 'assets/so101_meshes/arm.bin'));
  const armd = await startArmd(share, 'so_arm101.json');
  try {
    for (const [lang, width] of [['zh', 390], ['en', 1024]]) {
      const { ctx, page, pageErrors, models, consoleMsgs } = await openView3d(browser, armd.port, { width, lang });
      try {
        assert(models.some((m) => m.path === 'so101_meshes/arm.bin' && m.status === 404), `arm.bin 404: ${JSON.stringify(models)}`);
        assert.deepEqual(consoleMsgs.filter((m) => !/404/.test(m)), [], 'console: only the expected arm.bin 404');
        const st = await page.evaluate(() => ({ model: document.getElementById('view3d').dataset.model, solid: !!V3.solid, ghost: !!V3.ghost,
          figures: V3.root.children.filter((o) => o.isURDFRobot).length }));
        assert.deepEqual(st, { model: 'none', solid: false, ghost: false, figures: 0 }, 'no figure without the SO bundle');
        await waitFor(async () => (await page.locator('#v3-status').textContent()) === NOTE[lang], { label: `unavailable note (${lang})` });
        assert(await page.locator('#v3-status').isVisible(), 'note visible');
        log(`so101 without arm.bin ${lang}-${width}: "${NOTE[lang]}"`);
        await shot(page, `so101-missing-${lang}-${width}`);
        assert.deepEqual(pageErrors, [], 'page errors');
      } finally { await ctx.close(); }
    }
  } finally { await armd.stop(); }
}

const modelState = (page) => page.evaluate(() => ({ model: document.getElementById('view3d').dataset.model, status: document.getElementById('v3-status').textContent,
  figures: V3.root.children.filter((o) => o.isURDFRobot).length, key: V3.spec ? V3.spec.key : null }));

// Model selection: schema.ui.model (armd with the profile ui block) decides; without `ui` only the known profile ids map.
async function checkSelection(browser, share) {
  const custom = JSON.parse(fs.readFileSync(path.join(share, 'profile', 'rebot-b601dm.json'), 'utf8'));
  custom.profile_id = 'custom_six_axis'; // six arm axes, RebotDevArm kinematics, no model declaration
  delete custom.ui; // the B601-DM kit profile declares its ui block (model included) since the descriptor merge
  fs.writeFileSync(path.join(share, 'profile', 'custom_six.json'), JSON.stringify(custom));
  const w = { width: 1024, lang: 'en' };
  let armd = await startArmd(share, 'custom_six.json');
  try {
    const c = await openView3d(browser, armd.port, w);
    try {
      const st = await modelState(c.page);
      assert.equal(st.model, 'none', `custom six-axis without a model declaration: no packaged model (${JSON.stringify(st)})`);
      await waitFor(async () => (await c.page.locator('#v3-status').textContent()) === NOTE.en, { label: 'custom: unavailable note' });
      log(`custom six-axis RebotDevArm, no declaration: model=${st.model}, note shown`);
    } finally { await c.ctx.close(); }
  } finally { await armd.stop(); }
  armd = await startArmd(share, 'rebot_b601_rs.json');
  try {
    // schema with a `ui` block (as armd with M1 publishes it): no model declared -> none; RS declaration -> RS mesh
    const rsDecl = JSON.parse(fs.readFileSync(path.join(share, 'profile', 'rebot_b601_rs.json'), 'utf8')).ui.model;
    for (const [label, ui, want] of [['ui without model', { declared: true, cartesian: 'joint_only', presets: {}, model: null }, 'none'],
      ['ui with the RS model', { declared: true, cartesian: 'joint_only', presets: {}, model: rsDecl }, 'mesh']]) {
      const c = await openView3d(browser, armd.port, { ...w, routes: (page) => page.route('**/api/v1/observation/schema', async (route) => {
        const r = await route.fetch(); const j = await r.json(); j.ui = ui; return route.fulfill({ response: r, json: j });
      }) });
      try {
        const st = await modelState(c.page);
        assert.equal(st.model, want, `RS, ${label}: ${JSON.stringify(st)}`);
        assert.deepEqual(c.consoleMsgs, [], `RS, ${label}: console`);
        log(`RS schema ${label}: model=${st.model}${st.key ? ' (' + st.key + ')' : ''}`);
      } finally { await c.ctx.close(); }
    }
  } finally { await armd.stop(); }
}

// A manifest without one link the URDF draws: DM falls back to the stick figure, SO shows the unavailable note.
async function checkMissingPart(browser, share) {
  for (const [profile, dir, want] of [['rebot-b601dm.json', 'meshes', 'stick'], ['so_arm101.json', 'so101_meshes', 'none']]) {
    const armd = await startArmd(share, profile);
    try {
      let dropped = null;
      const c = await openView3d(browser, armd.port, { width: 1024, lang: 'en', routes: (page) => page.route(`**/assets/model/${dir}/manifest.json`, async (route) => {
        const r = await route.fetch(); const j = await r.json();
        dropped = Object.keys(j.links)[1]; delete j.links[dropped];
        return route.fulfill({ response: r, json: j });
      }) });
      try {
        const st = await modelState(c.page);
        assert(dropped, `${dir}: manifest intercepted`);
        assert.equal(st.model, want, `${dir} without link ${dropped}: ${JSON.stringify(st)}`);
        assert.equal(st.figures, 0, `${dir}: no URDF figure drawn`);
        if (want === 'none') await waitFor(async () => (await c.page.locator('#v3-status').textContent()) === NOTE.en, { label: `${dir}: unavailable note` });
        assert(c.consoleMsgs.some((m) => m.includes('mesh bundle lacks ' + dropped)), `${dir}: rejection logged (${JSON.stringify(c.consoleMsgs)})`);
        log(`${dir} manifest without ${dropped}: model=${st.model}, status ${JSON.stringify(st.status)}`);
        await shot(c.page, `missing-part-${dir}`);
      } finally { await c.ctx.close(); }
    } finally { await armd.stop(); }
  }
}

// One failed schema GET of the 3D panel: an error, then the next open reads the schema again and shows the model.
async function checkSchemaRetry(browser, share) {
  const armd = await startArmd(share, 'so_arm101.json');
  try {
    const c = await openView3d(browser, armd.port, { width: 1024, lang: 'en', open: false });
    try {
      let failOnce = true;
      await c.page.route('**/api/v1/observation/schema', (route) => {
        if (failOnce) { failOnce = false; return route.fulfill({ status: 503, contentType: 'application/json', body: '{"error":{"code":"UNAVAILABLE","message":"x"}}' }); }
        return route.continue();
      });
      const g0 = c.schemaGets.length;
      await c.page.click('#vs-3d');
      await waitFor(async () => /schema HTTP 503/.test(await c.page.locator('#v3-status').textContent()), { label: 'error status after the failed GET' });
      await c.page.click('#vs-video'); await sleep(200);
      await open3d(c);
      const st = await modelState(c.page);
      assert.equal(st.model, 'mesh', `reopen after a failed schema GET: ${JSON.stringify(st)}`);
      const gets = c.schemaGets.length - g0;
      assert(gets >= 2, `schema read again on reopen (${gets} GETs)`);
      assert.deepEqual(c.consoleMsgs.filter((m) => !/503/.test(m)), [], 'console: only the injected 503');
      log(`schema 503 once: reopen -> model=${st.model}, ${gets} schema GETs`);
    } finally { await c.ctx.close(); }
  } finally { await armd.stop(); }
}

(async () => {
  const share = stagePackage();
  const browser = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  let failed = false;
  try {
    for (const arm of ARMS) { log('arm', arm.name); await checkArm(browser, share, arm); }
    await checkSelection(browser, share);
    await checkMissingPart(browser, share);
    await checkSchemaRetry(browser, share);
    await checkMissingSoAsset(browser, share);
    log('PASS: 3D view models (B601-DM, SO-ARM101, B601-RS), model selection, missing parts, schema retry and the unavailable note');
  } catch (e) {
    failed = true;
    console.error('FAIL', e);
  } finally {
    await browser.close();
    fs.rmSync(path.resolve(share, '../../..'), { recursive: true, force: true });
    log('screenshots in', SHOT_DIR);
  }
  process.exit(failed ? 1 : 0);
})();
