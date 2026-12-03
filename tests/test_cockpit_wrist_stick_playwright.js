// Cockpit wrist sticks (1.6.4) against real `armd --follower mock`, SO-ARM101 and B601-DM.
//
// Simple mode: the right wrist stick #pad-srot is shown on both families and the Pose button is hidden; on SO-ARM101
// up / down jogs J4 (wrist pitch) and left / right J5 (wrist roll), on B601-DM (camera-view frame) it moves J4 / J5 only.
// Expert Cartesian stick input: the wrist pad #pad-cp is 2-D; left / right drives J5 (SO: roll, B601 base frame: swing,
// view frame: turn), up / down pitch. Every motion check reads the page's outbound WebSocket servo frames.
// Layout: at phone sizes (390 x 844, 430 x 932 portrait, 844 x 390, 932 x 430 landscape) the Simple sticks and sliders do
// not overlap and stay inside the viewport (portrait: horizontally, the page scrolls vertically); the expert stick row
// does not overlap either.
// Screenshots (1280 x 800 and 390 x 844, Simple and Expert, both arms) go to SHOT_DIR (default: a temp dir).
// Run: RUSTC_WRAPPER= cargo build --bin armd && node tests/test_cockpit_wrist_stick_playwright.js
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
const SHOT_DIR = process.env.SHOT_DIR || fs.mkdtempSync(path.join(os.tmpdir(), 'armd-wrist-stick-'));
const FORBIDDEN_PORTS = new Set([18765, 18001, 18990, 8001, 8090, 8765]);
const PROFILES = { so: path.join(ROOT, 'profiles', 'so_arm101.json'), dm: path.join(ROOT, 'kits', 'recamera-b601dm', 'profile', 'rebot-b601dm.json') };
let fails = 0;
const log = (...a) => console.log(`[${new Date().toISOString().slice(11, 23)}]`, ...a);
const check = (ok, msg) => { if (ok) log(`ok   ${msg}`); else { fails++; log(`FAIL-ASSERT ${msg}`); } };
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
const tmp = fs.mkdtempSync(path.join(os.tmpdir(), 'armd-wrist-'));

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

async function openCockpit(browser, port, { query = '?ui=simple', width = 390, height = 844, lang = 'zh' } = {}) {
  const ctx = await browser.newContext({ viewport: { width, height }, locale: lang === 'zh' ? 'zh-CN' : 'en-US' });
  await ctx.addInitScript((l) => { try { localStorage.setItem('lang', l); } catch (_) {} }, lang);
  const page = await ctx.newPage();
  const errors = [], sent = [];
  page.on('pageerror', (e) => errors.push(e.message));
  await page.route('**/*', (route) => {
    const u = new URL(route.request().url());
    if (u.protocol === 'data:' || u.protocol === 'blob:') return route.continue();
    if (u.hostname !== '127.0.0.1' || Number(u.port) !== port) return route.abort('blockedbyclient');
    if (u.pathname.startsWith('/api/v1/detection/') || u.pathname.startsWith('/api/v1/vision/')) return route.fulfill({ status: 200, contentType: 'application/json', body: '{"enabled":false,"mode":"off","available":{}}' });
    return route.continue();
  });
  await page.routeWebSocket(/.*/, (ws) => {
    const server = ws.connectToServer();
    ws.onMessage((raw) => { try { sent.push(JSON.parse(String(raw))); } catch (_) {} server.send(raw); });
    server.onMessage((raw) => ws.send(raw));
  });
  await page.goto(`http://127.0.0.1:${port}/${query}`);
  await page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 });
  const servo = (from) => sent.slice(from).filter((m) => m.type === 'servo').map((m) => m.positions);
  return { ctx, page, sent, errors, servo };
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
const visible = (page, sel) => page.evaluate((s) => { const e = document.querySelector(s); if (!e) return false; const r = e.getBoundingClientRect(); return r.width > 0 && r.height > 0 && getComputedStyle(e).visibility !== 'hidden'; }, sel);
const measured = (page) => page.evaluate(() => S.obs.positions.slice());
// Drag a stick from its centre by (fx, fy) of its radius and hold, then release; returns the servo frames sent meanwhile.
async function drag(c, sel, fx, fy, ms = 900) {
  await c.page.locator(sel).scrollIntoViewIfNeeded();
  const b = await c.page.locator(sel).boundingBox();
  const cx = b.x + b.width / 2, cy = b.y + b.height / 2, r = Math.min(b.width, b.height) / 2;
  const m = c.sent.length;
  await c.page.mouse.move(cx, cy); await c.page.mouse.down();
  await c.page.mouse.move(cx + fx * r, cy + fy * r, { steps: 4 });
  await sleep(ms);
  await c.page.mouse.up();
  await sleep(400);
  return c.servo(m);
}
const span = (frames, j) => frames.length ? [Math.min(...frames.map((f) => f[j])), Math.max(...frames.map((f) => f[j]))] : [NaN, NaN];
const f3 = (x) => (Number.isFinite(x) ? x.toFixed(3) : String(x));
// max |frame[j] - start[j]| over the frames, per joint
const drift = (frames, p0, n) => Array.from({ length: n }, (_, j) => frames.length ? Math.max(...frames.map((f) => Math.abs(f[j] - p0[j]))) : 0);

async function shot(page, name) { const f = path.join(SHOT_DIR, name + '.png'); await page.screenshot({ path: f }); log('shot', f); }

// Rects of the visible Simple-mode sticks / sliders; pairs that overlap and rects that leave the viewport.
async function layoutIssues(page) {
  return page.evaluate(() => {
    const ids = ['pad-sxy', 'pad-srot', 'pad-sz', 'pad-sgrip'];
    const rects = ids.map((id) => { const e = document.getElementById(id); const r = e && e.getBoundingClientRect(); return r && r.width > 0 && r.height > 0 && getComputedStyle(e).display !== 'none' ? { id, l: r.left, t: r.top, r: r.right, b: r.bottom } : null; }).filter(Boolean);
    const issues = [];
    for (let i = 0; i < rects.length; i++) {
      const a = rects[i];
      // portrait phones scroll the Simple page vertically (as before this change); landscape is a fixed HUD
      const tall = innerHeight > innerWidth;
      if (a.l < -0.5 || a.r > innerWidth + 0.5 || (!tall && (a.t < -0.5 || a.b > innerHeight + 0.5))) issues.push(`${a.id} outside viewport ${JSON.stringify(a)}`);
      for (let k = i + 1; k < rects.length; k++) {
        const b = rects[k];
        if (a.l < b.r - 0.5 && b.l < a.r - 0.5 && a.t < b.b - 0.5 && b.t < a.b - 0.5) issues.push(`${a.id} overlaps ${b.id}`);
      }
    }
    return { shown: rects.map((r) => r.id), issues };
  });
}

async function caseSimple(browser, fam) {
  const armd = await startArmd(PROFILES[fam]);
  const c = await openCockpit(browser, armd.port, { query: '?ui=simple' });
  const tag = `${fam} simple`;
  try {
    check(await visible(c.page, '#pad-srot'), `${tag}: wrist stick #pad-srot visible`);
    check(!(await visible(c.page, '#btn-pose')), `${tag}: Pose button hidden`);
    const lab = await c.page.evaluate(() => ({ aria: document.getElementById('pad-srot').getAttribute('aria-label'), dirs: [...document.querySelectorAll('#pad-srot .dir .lbl')].map((e) => e.textContent) }));
    const expLab = fam === 'so' ? ['上抬', '下压', '左旋', '右旋'] : ['抬头', '低头', '左转', '右转'];
    check(JSON.stringify(lab.dirs) === JSON.stringify(expLab), `${tag}: stick labels ${JSON.stringify(lab.dirs)}`);
    check(fam === 'so' ? lab.aria.startsWith('手腕摇杆') : lab.aria.startsWith('视角摇杆'), `${tag}: aria label "${lab.aria}"`);
    await shot(c.page, `zh-390-${fam}-simple`);
    await enable(c.page);
    await sleep(400);
    // up: J4 only
    let p0 = await measured(c.page);
    let fr = await drag(c, '#pad-srot', 0, -0.9);
    let [lo, hi] = span(fr, 3), d = drift(fr, p0, 6);
    if (fam === 'so') check(fr.length > 3 && lo < p0[3] - 0.02, `${tag}: stick up lowers J4 (start ${f3(p0[3])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
    else check(fr.length > 3 && d[3] > 0.02, `${tag}: stick up moves J4 (start ${f3(p0[3])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
    check(fr.length > 0 && Math.max(d[0], d[1], d[2], d[4]) < 0.01, `${tag}: stick up keeps J1-J3 and J5 (max drift ${f3(Math.max(d[0], d[1], d[2], d[4]))})`);
    await sleep(600);
    // right: J5 only
    p0 = await measured(c.page);
    fr = await drag(c, '#pad-srot', 0.9, 0);
    [lo, hi] = span(fr, 4); d = drift(fr, p0, 6);
    if (fam === 'so') check(fr.length > 3 && hi > p0[4] + 0.02, `${tag}: stick right raises J5 (start ${f3(p0[4])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
    else check(fr.length > 3 && d[4] > 0.02, `${tag}: stick right moves J5 (start ${f3(p0[4])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
    check(fr.length > 0 && Math.max(d[0], d[1], d[2], d[3]) < 0.01, `${tag}: stick right keeps J1-J4 (max drift ${f3(Math.max(d[0], d[1], d[2], d[3]))})`);
    // left stick still translates (no Pose mode left over)
    await sleep(600);
    check(await c.page.evaluate(() => S.poseMode === false), `${tag}: left stick not in Pose mode`);
    await c.page.keyboard.down('ShiftLeft'); await sleep(100);
    check(await c.page.evaluate(() => S.poseMode === false), `${tag}: Shift does not switch the left stick to Pose mode`);
    await c.page.keyboard.up('ShiftLeft');
    check(c.errors.length === 0, `${tag}: no page errors (${c.errors.join(' | ')})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

async function setExpertCartStick(page) {
  await page.evaluate(() => setMode('cart', 'stick'));
  await page.waitForFunction(() => S.mode === 'cart' && document.body.classList.contains('input-stick'));
}

async function caseExpert(browser, fam) {
  const armd = await startArmd(PROFILES[fam]);
  const c = await openCockpit(browser, armd.port, { query: '?ui=expert' });
  const tag = `${fam} expert`;
  try {
    await setExpertCartStick(c.page);
    check(await visible(c.page, '#pad-cp'), `${tag}: wrist pad #pad-cp visible`);
    const pad = await c.page.evaluate(() => { const e = document.getElementById('pad-cp'); const r = e.getBoundingClientRect(); return { w: r.width, h: r.height, dirs: [...e.querySelectorAll('.dir')].map((d) => d.dataset.ax + d.dataset.s + ':' + d.textContent), cap: e.parentElement.querySelector('.stick-cap').textContent }; });
    check(Math.abs(pad.w - pad.h) < 1 && pad.dirs.length === 4, `${tag}: wrist pad is round with 4 directions (${pad.w}x${pad.h}; ${pad.dirs.join(' ')}; cap "${pad.cap}")`);
    const frames = fam === 'dm' ? ['base', 'view'] : [null];
    await enable(c.page);
    await setExpertCartStick(c.page);
    for (const fr0 of frames) {
      const t2 = fr0 ? `${tag} ${fr0} frame` : tag;
      if (fr0) { await c.page.evaluate((f) => setFrame(f), fr0); await sleep(300); }
      const capNow = await c.page.evaluate(() => document.getElementById('pad-cp').parentElement.querySelector('.stick-cap').textContent);
      const ariaNow = await c.page.evaluate(() => document.getElementById('pad-cp').getAttribute('aria-label'));
      const expCap = fam === 'so' ? '腕转' : fr0 === 'view' ? '环视' : '腕摆';
      check(capNow.includes(expCap), `${t2}: caption names the roll axis "${expCap}" ("${capNow}", aria "${ariaNow}")`);
      if (!fr0 || fr0 === 'base') { await c.page.locator('#pad-cp').scrollIntoViewIfNeeded(); await sleep(200); await shot(c.page, `zh-390-${fam}-expert-stick`); }
      await sleep(500);
      let p0 = await measured(c.page);
      let fr = await drag(c, '#pad-cp', 0.9, 0);
      let [lo, hi] = span(fr, 4), d = drift(fr, p0, 6);
      if (fr0 === 'view') check(fr.length > 3 && d[4] > 0.02, `${t2}: pad right moves J5 (start ${f3(p0[4])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
      else check(fr.length > 3 && hi > p0[4] + 0.02, `${t2}: pad right raises J5 (start ${f3(p0[4])}, sent ${f3(lo)}..${f3(hi)}, ${fr.length} frames)`);
      check(fr.length > 0 && Math.max(d[0], d[1], d[2]) < 0.01, `${t2}: pad right keeps J1-J3 (max drift ${f3(Math.max(d[0], d[1], d[2]))})`);
      await sleep(600);
      p0 = await measured(c.page);
      fr = await drag(c, '#pad-cp', 0, -0.9);
      d = drift(fr, p0, 6);
      check(fr.length > 3 && d[3] > 0.02, `${t2}: pad up moves J4 (max |dJ4| ${f3(d[3])}, ${fr.length} frames)`);
      await sleep(600);
    }
    check(c.errors.length === 0, `${tag}: no page errors (${c.errors.join(' | ')})`);
  } finally { await c.ctx.close(); await armd.stop(); }
}

async function caseLayout(browser, fam) {
  const armd = await startArmd(PROFILES[fam]);
  try {
    for (const [w, h] of [[390, 844], [430, 932], [844, 390], [932, 430], [360, 740]]) {
      const c = await openCockpit(browser, armd.port, { query: '?ui=simple', width: w, height: h });
      try {
        await sleep(300);
        const r = await layoutIssues(c.page);
        check(r.shown.includes('pad-srot') && r.shown.includes('pad-sxy') && r.issues.length === 0, `${fam} simple ${w}x${h}: sticks ${r.shown.join(',')} do not overlap (${r.issues.join('; ') || 'none'})`);
        if (w === 844) await shot(c.page, `zh-${w}x${h}-${fam}-simple`);
        if (w <= 430) {
          await c.page.goto(`http://127.0.0.1:${armd.port}/?ui=expert`);
          await c.page.waitForFunction(() => typeof obsFresh === 'function' && obsFresh() && S.schemaLoaded, null, { timeout: 15000 });
          await setExpertCartStick(c.page);
          const ex = await c.page.evaluate(() => {
            const rs = ['pad-cxy', 'pad-cz', 'pad-cp'].map((id) => { const r = document.getElementById(id).getBoundingClientRect(); return { id, l: r.left, t: r.top, r: r.right, b: r.bottom }; });
            const out = [];
            for (let i = 0; i < rs.length; i++) {
              if (rs[i].r - rs[i].l <= 0) out.push(rs[i].id + ' not shown');
              if (rs[i].l < -0.5 || rs[i].r > innerWidth + 0.5) out.push(rs[i].id + ' outside viewport');
              for (let k = i + 1; k < rs.length; k++) { const a = rs[i], b = rs[k]; if (a.l < b.r - 0.5 && b.l < a.r - 0.5 && a.t < b.b - 0.5 && b.t < a.b - 0.5) out.push(`${a.id} overlaps ${b.id}`); }
            }
            return { out, sw: document.documentElement.scrollWidth, iw: innerWidth };
          });
          check(ex.out.length === 0 && ex.sw <= ex.iw, `${fam} expert ${w}x${h}: stick row does not overlap (${ex.out.join('; ') || 'none'}; scrollWidth ${ex.sw} <= ${ex.iw})`);
        }
      } finally { await c.ctx.close(); }
    }
    // 1280 px screenshots (desktop), Simple and Expert stick input, en
    for (const ui of ['simple', 'expert']) {
      const c = await openCockpit(browser, armd.port, { query: `?ui=${ui}`, width: 1280, height: 800, lang: 'en' });
      try {
        if (ui === 'expert') { await setExpertCartStick(c.page); await c.page.locator('#pad-cp').scrollIntoViewIfNeeded(); }
        await sleep(300);
        if (ui === 'simple') {
          const r = await layoutIssues(c.page);
          check(r.shown.includes('pad-srot') && r.issues.length === 0, `${fam} simple 1280x800: sticks ${r.shown.join(',')} do not overlap (${r.issues.join('; ') || 'none'})`);
          const dirs = await c.page.evaluate(() => [...document.querySelectorAll('#pad-srot .dir .lbl')].map((e) => e.textContent));
          check(JSON.stringify(dirs) === JSON.stringify(fam === 'so' ? ['Up', 'Down', 'Roll L', 'Roll R'] : ['Up', 'Down', 'Left', 'Right']), `${fam} simple en: stick labels ${JSON.stringify(dirs)}`);
        } else {
          const aria = await c.page.evaluate(() => document.getElementById('pad-cp').getAttribute('aria-label'));
          check(aria.startsWith(fam === 'so' ? 'Wrist stick (up / down pitch, left / right roll)' : 'Look stick') || aria.includes('swing'), `${fam} expert en: wrist pad aria "${aria}"`);
        }
        await shot(c.page, `en-1280-${fam}-${ui}`);
      } finally { await c.ctx.close(); }
    }
  } finally { await armd.stop(); }
}

(async () => {
  if (!fs.existsSync(ARMD_BIN)) throw new Error(`armd binary not found at ${ARMD_BIN}`);
  const browser = await chromium.launch();
  const only = process.env.CASES ? process.env.CASES.split(',') : null;
  try {
    for (const [name, fn] of [['so-simple', (b) => caseSimple(b, 'so')], ['dm-simple', (b) => caseSimple(b, 'dm')],
      ['so-expert', (b) => caseExpert(b, 'so')], ['dm-expert', (b) => caseExpert(b, 'dm')],
      ['so-layout', (b) => caseLayout(b, 'so')], ['dm-layout', (b) => caseLayout(b, 'dm')]]) {
      if (only && !only.includes(name)) continue;
      try { await fn(browser); } catch (e) { fails++; log(`FAIL ${name}: ${e.stack || e}`); }
    }
  } finally { await browser.close(); fs.rmSync(tmp, { recursive: true, force: true }); }
  log(`screenshots in ${SHOT_DIR}`);
  log(fails ? `FAILED ${fails} check(s)` : 'PASS all wrist stick checks');
  process.exit(fails ? 1 : 0);
})();
