// Run with node; verifies the cockpit Motor settings commissioning panel (#ms-panel inside #sset)
// against the real assembled cockpit source (index.html + i18n zh/en + motor_settings.js + motor_settings.css).
'use strict';

const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');
const { assemble, cockpitScripts } = require('../src/api/cockpit/assembler/assemble.cjs');

const html = assemble();
const scripts = cockpitScripts();

function section(start, end) {
  const first = scripts.indexOf(start);
  assert.notEqual(first, -1, 'missing ' + start);
  const last = scripts.indexOf(end, first + start.length);
  assert.notEqual(last, -1, 'missing ' + end);
  return scripts.slice(first, last);
}

function fnSource(name) {
  const plain = scripts.indexOf('function ' + name + '(');
  assert.notEqual(plain, -1, 'missing function ' + name);
  return scripts.slice(plain, scripts.indexOf('\n}', plain) + 2);
}

// Structural checks on the assembled page
for (const id of [
  'id="ms-panel"', 'class="gset-row ms-comm-panel"', 'id="ms-unqualified"',
  'id="ms-scan-btn"', 'data-op="/api/v1/commissioning/motor_scan"', 'id="ms-scan-hint"',
  'id="ms-scan-err"', 'id="ms-scan-meta"', 'id="ms-scan-table"', 'id="ms-scan-tbody"',
  'id="ms-sw-zero-btn"', 'data-op="/api/v1/calibration/motor_zero"',
  'id="ms-cap-why"', 'id="ms-hw-zero-status"', 'id="ms-hw-zero-reason"',
  'id="ms-wd-status"', 'id="ms-wd-reason"',
  'id="ms-telem-item"', 'id="ms-telem-status"', 'id="ms-telem-reason"',
]) {
  assert(html.includes(id), `assembled HTML missing ${id}`);
}
const ssetStart = html.indexOf('<div class="calib-mask" id="sset"');
const ssetEnd = html.indexOf('<!-- expert: More menu drawer', ssetStart);
assert(ssetStart !== -1 && ssetEnd !== -1, 'missing #sset block');
assert(html.slice(ssetStart, ssetEnd).includes('id="ms-panel"'), '#ms-panel must live inside #sset');
assert(html.includes('.ms-scan-table-wrap') && html.includes('overflow-x: auto'), 'CSS must wrap scan table with horizontal scroll');

// Lightweight DOM mock supporting classList, listeners, children, textContent, title, hidden, disabled
function makeDomHarness() {
  const byId = new Map();
  function makeClassList(el) {
    return {
      toggle(cls, force) {
        const set = new Set(String(el.className || '').split(/\s+/).filter(Boolean));
        const on = force === undefined ? !set.has(cls) : !!force;
        if (on) set.add(cls); else set.delete(cls);
        el.className = [...set].join(' ');
        return on;
      },
      contains(cls) { return String(el.className || '').split(/\s+/).filter(Boolean).includes(cls); },
      add(cls) { this.toggle(cls, true); },
      remove(cls) { this.toggle(cls, false); },
    };
  }
  function makeNode(tag, id = '') {
    const listeners = new Map();
    const el = {
      tagName: String(tag || 'DIV').toUpperCase(),
      id,
      className: '',
      hidden: false,
      disabled: false,
      title: '',
      colSpan: 1,
      dataset: {},
      _text: '',
      children: [],
      appendChild(child) {
        this.children.push(child);
        return child;
      },
      append(...nodes) {
        for (const n of nodes) {
          if (typeof n === 'string') this.children.push({ _text: n, children: [] });
          else if (n) this.children.push(n);
        }
      },
      addEventListener(ev, fn) {
        if (!listeners.has(ev)) listeners.set(ev, []);
        listeners.get(ev).push(fn);
      },
      click() {
        if (this.disabled) return;
        for (const fn of listeners.get('click') || []) fn({ currentTarget: this, target: this, preventDefault() {} });
      },
      focus() {},
      get childElementCount() { return this.children.length; },
      get textContent() {
        if (!this.children.length) return this._text;
        return this.children.map((c) => (typeof c === 'string' ? c : c.textContent ?? c._text ?? '')).join('');
      },
      set textContent(v) {
        this._text = v == null ? '' : String(v);
        this.children = [];
      },
    };
    el.classList = makeClassList(el);
    if (id) byId.set(id, el);
    return el;
  }

  for (const [id, tag] of [
    ['btn-sset', 'button'], ['sset', 'div'],
    ['ms-panel', 'div'], ['ms-comm-title', 'span'], ['ms-unqualified', 'div'],
    ['ms-scan-btn', 'button'], ['ms-sw-zero-btn', 'button'],
    ['ms-scan-hint', 'small'], ['ms-sw-zero-reason', 'small'],
    ['ms-scan-err', 'div'], ['ms-scan-meta', 'div'],
    ['ms-scan-table-wrap', 'div'], ['ms-scan-table', 'table'], ['ms-scan-tbody', 'tbody'],
    ['ms-th-joint', 'th'], ['ms-th-model', 'th'], ['ms-th-pos', 'th'], ['ms-th-tv', 'th'], ['ms-th-status', 'th'],
    ['ms-cap-why', 'div'], ['ms-cap-title', 'div'],
    ['ms-hw-zero-lbl', 'span'], ['ms-hw-zero-status', 'span'], ['ms-hw-zero-reason', 'small'],
    ['ms-wd-lbl', 'span'], ['ms-wd-status', 'span'], ['ms-wd-reason', 'small'],
    ['ms-telem-item', 'div'], ['ms-telem-lbl', 'span'], ['ms-telem-status', 'span'], ['ms-telem-reason', 'small'],
  ]) {
    makeNode(tag, id);
  }
  byId.get('btn-sset').hidden = true;
  byId.get('sset').hidden = false;
  byId.get('ms-unqualified').hidden = true;
  byId.get('ms-sw-zero-reason').hidden = true;
  byId.get('ms-scan-err').hidden = true;
  byId.get('ms-scan-meta').hidden = true;
  byId.get('ms-scan-table-wrap').hidden = true;
  byId.get('ms-scan-table').hidden = true;
  byId.get('ms-telem-item').hidden = true;

  return {
    byId,
    document: {
      documentElement: { lang: 'zh-CN' },
      title: '',
      getElementById: (id) => byId.get(id) || null,
      createElement: (tag) => makeNode(tag),
      querySelectorAll: () => [],
    },
  };
}

const dom = makeDomHarness();
const i18nSrc = section('const I18N = {};', '\nlet LANG');
const msSrc = section('/* Motor settings recovery', '/* At-arm drawer for motor settings recovery');
const tSrc = fnSource('t');
const applyI18nSrc = fnSource('applyI18n');
const setLangSrc = fnSource('setLang');
const setTextSrc = fnSource('setText');

const fetchCalls = [];
const fetchQueue = [];
const opRequireCalls = [];
const mzOpenCalls = [];
let opLockedFlag = false;
let opRequireOutcome = true;

const context = vm.createContext({
  console,
  setTimeout,
  clearTimeout,
  AbortController,
  document: dom.document,
  store: () => null,
  fetch: async (url, init) => {
    fetchCalls.push({ url, init });
    const next = fetchQueue.shift();
    if (!next) throw new Error('unexpected fetch: ' + url);
    if (next.throwError) throw next.throwError;
    return {
      ok: next.status >= 200 && next.status < 300,
      status: next.status,
      async json() {
        if (next.badJson) throw new SyntaxError('bad json');
        return next.body;
      },
    };
  },
});

vm.runInContext(`
${i18nSrc}
let LANG = 'en', I18N_VARIANT = '', I18N_VIEW = false;
${tSrc}
const i18nHooks = [];
${applyI18nSrc}
${setLangSrc}
${setTextSrc}
const $ = (id) => document.getElementById(id);
const S = {
  obs: null,
  ownerDiag: null,
  caps: null,
  schemaLoaded: false,
  state: 'Idle',
  bootId: '0123456789abcdef',
  epoch: 1,
  auth: { enforced: false, role: 'operator' },
};
const MZ = { method: null, open: false };
const toolsCaps = () => (S.caps && S.caps.calibration_tools) || null;
const mzOpen = (open) => { globalThis.__mzOpenCalls.push(open); MZ.open = !!open; };
const isLive = () => true;
const obsFresh = () => true;
const isOperational = () => false;
const isStopped = () => false;
const leaseOther = () => null;
const opLocked = () => globalThis.__getOpLocked();
const opRefused = () => { S.auth.role = 'program'; };
const opRequire = async (path, body, opt) => {
  globalThis.__opRequireCalls.push({ path, body, opt });
  const ok = globalThis.__getOpRequireOutcome();
  if (ok) S.auth.role = 'operator';
  return ok;
};
const LEDGER = { entries: [], epoch: 1, gen: 1, run: 1, seq: 0, invalidAt: 0 };
const lgLatest = () => null;
const lgRetireAll = () => {};
const lgRetire = () => {};
const lgRunChange = () => {};
const lgInject = () => null;
const commandRPC = async () => ({});
${msSrc}
`, context);

context.__opRequireCalls = opRequireCalls;
context.__mzOpenCalls = mzOpenCalls;
context.__getOpLocked = () => opLockedFlag;
context.__getOpRequireOutcome = () => opRequireOutcome;

const run = (code) => vm.runInContext(code, context);
const el = (id) => dom.byId.get(id);

(async () => {
  // 1. All new i18n keys exist in BOTH I18N.zh and I18N.en and switch cleanly between en and zh.
  const newKeys = [
    'ms.comm.title', 'ms.comm.unqualified',
    'ms.scan.btn', 'ms.scan.busy', 'ms.scan.hint', 'ms.scan.hint_armed', 'ms.scan.hint_moving',
    'ms.scan.meta.vendor', 'ms.scan.meta.kind', 'ms.scan.meta.profile', 'ms.scan.meta.readonly', 'ms.scan.meta.writable',
    'ms.scan.torque.off', 'ms.scan.torque.on', 'ms.scan.torque.unknown', 'ms.scan.interlock.blocked',
    'ms.scan.th.joint', 'ms.scan.th.model', 'ms.scan.th.pos', 'ms.scan.th.tv', 'ms.scan.th.status',
    'ms.scan.status.ok', 'ms.scan.status.no_reply', 'ms.scan.empty',
    'ms.scan.err.network', 'ms.scan.err.generic',
    'ms.sw_zero.btn', 'ms.sw_zero.unavail',
    'ms.cap.title', 'ms.cap.avail', 'ms.cap.unavail',
    'ms.cap.hw_zero.label', 'ms.cap.hw_zero.avail', 'ms.cap.hw_zero.unavail_fallback',
    'ms.cap.wd.label', 'ms.cap.wd.avail', 'ms.cap.wd.unavail_fallback',
    'ms.cap.telem.label', 'ms.cap.telem.avail',
  ];
  // Q7-style error-code & reason-code coverage: parse canonical Rust tables in src/api/commissioning.rs
  const rustCommSrc = fs.readFileSync(path.resolve(__dirname, '../src/api/commissioning.rs'), 'utf8');
  function extractRustConstList(constName) {
    const re = new RegExp(`pub const ${constName}: &\\[&str\\] = &\\[([\\s\\S]*?)\\];`);
    const m = rustCommSrc.match(re);
    assert(m, `missing Rust const ${constName} in src/api/commissioning.rs`);
    const items = [...m[1].matchAll(/"([^"]+)"/g)].map((x) => x[1]);
    assert(items.length > 0, `empty Rust const ${constName}`);
    return items;
  }
  const reasonCodes = extractRustConstList('MOTOR_SCAN_REASON_CODES');
  const errorCodes = extractRustConstList('MOTOR_SCAN_ERROR_CODES');
  const jointErrorCodes = extractRustConstList('MOTOR_SCAN_JOINT_ERROR_CODES');
  for (const c of reasonCodes) newKeys.push('ms.reason.' + c);
  for (const c of errorCodes) newKeys.push('ms.scan.err.' + c);
  for (const c of jointErrorCodes) newKeys.push('ms.scan.jerr.' + c);
  for (const k of newKeys) {
    const zh = run(`I18N.zh[${JSON.stringify(k)}]`);
    const en = run(`I18N.en[${JSON.stringify(k)}]`);
    assert.equal(typeof zh, 'string', `missing I18N.zh[${k}]`);
    assert.equal(typeof en, 'string', `missing I18N.en[${k}]`);
    assert(zh.trim().length > 0, `empty I18N.zh[${k}]`);
    assert(en.trim().length > 0, `empty I18N.en[${k}]`);
    assert.notEqual(zh, k);
    assert.notEqual(en, k);
  }
  run("setLang('zh')");
  assert.equal(el('ms-comm-title').textContent, '电机设置');
  assert.equal(el('ms-scan-btn').textContent, '扫描电机身份');
  assert.equal(el('ms-sw-zero-btn').textContent, '软件零位标定');
  run("setLang('en')");
  assert.equal(el('ms-comm-title').textContent, 'Motor settings');
  assert.equal(el('ms-scan-btn').textContent, 'Scan motor IDs');
  assert.equal(el('ms-sw-zero-btn').textContent, 'Software zero calibration');
  console.log('PASS 1: i18n keys present in both zh/en and i18nHooks switch panel text');

  // 2. doc_based_unqualified notice shows for S.ownerDiag.startup_notice OR MS_SCAN.data.doc_based_unqualified, hides when both false.
  run('S.ownerDiag = null; MS_SCAN.data = null; renderMotorSettings();');
  assert.equal(el('ms-unqualified').hidden, true);
  run("S.ownerDiag = { startup_notice: 'Motor adapter not tested on hardware; torque state cannot be confirmed' }; renderMotorSettings();");
  assert.equal(el('ms-unqualified').hidden, false);
  assert.match(el('ms-unqualified').textContent, /not yet hardware-qualified/i);
  assert.equal(el('btn-sset').hidden, false, 'settings button becomes reachable when ownerDiag is present');
  run("setLang('zh')");
  assert.match(el('ms-unqualified').textContent, /尚未经过实机验证/);
  run("setLang('en'); S.ownerDiag = { startup_notice: null }; MS_SCAN.data = { doc_based_unqualified: false }; renderMotorSettings();");
  assert.equal(el('ms-unqualified').hidden, true);
  run('MS_SCAN.data = { doc_based_unqualified: true }; renderMotorSettings();');
  assert.equal(el('ms-unqualified').hidden, false);
  run('msResetScope(); renderMotorSettings();');
  assert.equal(el('ms-unqualified').hidden, true);
  console.log('PASS 2: doc_based_unqualified notice visibility and bilingual copy verified');

  // 3. Scan button: torqued/moving disables & refuses; GET /api/v1/commissioning/motor_scan populates table + '--' for nulls + partial no-reply
  run('S.obs = { is_torqued: true, action: null }; renderMotorSettings();');
  assert.equal(el('ms-scan-btn').disabled, true);
  assert.match(el('ms-scan-hint').textContent, /Torque is on/i);
  await run('msScanRun()');
  assert.equal(fetchCalls.length, 0, 'torqued scan must refuse client-side without fetching');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /MOTOR_SCAN_ARMED/);

  run("S.obs = { is_torqued: false, action: { state: 'running' } }; renderMotorSettings();");
  assert.equal(el('ms-scan-btn').disabled, true);
  assert.match(el('ms-scan-hint').textContent, /Arm is moving/i);
  await run('msScanRun()');
  assert.equal(fetchCalls.length, 0, 'moving scan must refuse client-side without fetching');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /MOTION_BUSY/);

  // Operator auth lock check -> opRequire -> unlock -> fetch
  run('S.obs = { is_torqued: false, action: null }; renderMotorSettings();');
  assert.equal(el('ms-scan-btn').disabled, false);
  opLockedFlag = true;
  opRequireOutcome = false;
  await run('msScanRun()');
  assert.equal(opRequireCalls.length, 1);
  assert.equal(opRequireCalls[0].path, '/api/v1/commissioning/motor_scan');
  assert.equal(opRequireCalls[0].opt.retry, true);
  assert.equal(fetchCalls.length, 0, 'cancelled opRequire must not fetch');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /Operator access required/i);

  opRequireOutcome = true;
  const rsPayload = {
    vendor: 'robstride',
    scan_kind: 'robstride_type0',
    profile_id: 'rebot_b601_rs',
    read_only: true,
    torque_state: 'unknown',
    daemon_torque_intent: false,
    motion_admission_blocked: false,
    doc_based_unqualified: true,
    startup_notice: 'Motor adapter not tested on hardware; torque state cannot be confirmed',
    software_zero: { supported: true, reason_code: null, detail: null, reason: null },
    hardware_zero: {
      supported: false,
      reason_code: 'HW_ZERO_UNVERIFIED',
      detail: 'RobStride: TYPE_SET_ZERO unverified on hardware',
      reason: 'RobStride: TYPE_SET_ZERO unverified on hardware',
    },
    watchdog_restore: {
      supported: false,
      reason_code: 'WATCHDOG_RESTORE_UNVERIFIED',
      detail: 'RobStride startup watchdog restore is disabled until hardware verification is complete (doc_based_unqualified).',
      reason: 'RobStride startup watchdog restore is disabled until hardware verification is complete (doc_based_unqualified).',
    },
    telemetry: { supported: true, reason_code: null, detail: null, reason: null },
    joints: [
      {
        joint: 1, name: 'joint1', motor_id: 1, responded: true, torque_state: 'unknown', model: 'RS04',
        firmware: null, uid: '0102030405060708', position_rad: 0.0123,
        feedback_age_ms: 14, temperature_c: 29.5, voltage_v: 24.1, error: null,
      },
      {
        joint: 2, name: 'joint2', motor_id: 2, responded: true, torque_state: 'unknown', model: 'RS03',
        firmware: '1.4.2', uid: null, position_rad: null,
        feedback_age_ms: 18, temperature_c: null, voltage_v: null, error: null,
      },
      {
        joint: 3, name: 'joint3', motor_id: 3, responded: false, torque_state: 'unknown', model: null,
        firmware: null, uid: null, position_rad: null,
        feedback_age_ms: null, temperature_c: null, voltage_v: null, error: 'No reply from motor ID 3',
      },
    ],
  };
  fetchQueue.push({ status: 200, body: rsPayload });
  el('ms-scan-btn').click();
  await new Promise((r) => setTimeout(r, 10));
  assert.equal(fetchCalls.length, 1);
  assert.equal(fetchCalls[0].url, '/api/v1/commissioning/motor_scan');
  assert.equal(fetchCalls[0].init.method, 'GET');
  assert.equal(el('ms-scan-err').hidden, true);
  assert.equal(el('ms-unqualified').hidden, false);
  assert.equal(el('ms-scan-meta').hidden, false);
  assert.match(el('ms-scan-meta').textContent, /robstride/);
  assert.match(el('ms-scan-meta').textContent, /robstride_type0/);
  assert.match(el('ms-scan-meta').textContent, /rebot_b601_rs/);
  assert.match(el('ms-scan-meta').textContent, /Read-only scan/);
  assert.doesNotMatch(el('ms-scan-meta').textContent, /no torque/i);
  assert.match(el('ms-scan-meta').textContent, /Torque: Unknown/);
  assert.equal(el('ms-scan-table').hidden, false);
  const rows = el('ms-scan-tbody').children;
  assert.equal(rows.length, 3);
  // Row 1 cells (compact 5-column layout wrapping secondary values)
  const r1 = rows[0].children;
  assert.equal(r1.length, 5);
  assert.match(r1[0].textContent, /J1#1joint1/);
  assert.match(r1[1].textContent, /RS0401020304…/);
  assert.equal(r1[1].title, '0102030405060708');
  assert.match(r1[2].textContent, /0\.7°0\.012 rad · 14 ms/);
  assert.match(r1[3].textContent, /29\.5 °C24\.1 V/);
  assert.match(r1[4].textContent, /OK.*Torque: Unknown/);
  // Row 2 nulls -> '--'
  const r2 = rows[1].children;
  assert.match(r2[1].textContent, /RS031\.4\.2/);
  assert.match(r2[2].textContent, /^--18 ms$/);
  assert.equal(r2[3].textContent, '----');
  // Row 3 partial no-reply
  const r3 = rows[2].children;
  assert.equal(rows[2].className, 'is-no-reply');
  assert.equal(r3[1].textContent, '--');
  assert.equal(r3[2].textContent, '--');
  assert.equal(r3[3].textContent, '----');
  assert.match(r3[4].textContent, /No reply.*No reply from motor ID 3/);
  // Verify zh toggle updates table status badges & meta honestly (no false '无力矩')
  run("setLang('zh')");
  const zhRows = el('ms-scan-tbody').children;
  assert.match(zhRows[0].children[4].textContent, /正常.*力矩：未知/);
  assert.match(zhRows[2].children[4].textContent, /无应答/);
  assert.match(el('ms-scan-meta').textContent, /只读扫描/);
  assert.doesNotMatch(el('ms-scan-meta').textContent, /无力矩/);
  assert.match(el('ms-scan-meta').textContent, /力矩：未知/);
  // Interlock badge shows honestly in both en and zh when motion_admission_blocked === true
  run('MS_SCAN.data = Object.assign({}, MS_SCAN.data, { motion_admission_blocked: true }); renderMotorSettings();');
  assert.match(el('ms-scan-meta').textContent, /已禁止上电/);
  run("setLang('en')");
  assert.match(el('ms-scan-meta').textContent, /Enable blocked/);
  console.log('PASS 3: GET /api/v1/commissioning/motor_scan populates metadata, compact 5-column wrapped layout, nulls as --, partial no-reply, and torqued/moving gating');

  // 4. Error states: 501 UNSUPPORTED (FashionStar), 409 MOTOR_SCAN_ARMED, 403 retry, network error
  opLockedFlag = false;
  fetchQueue.push({
    status: 501,
    body: { error: 'UNSUPPORTED', code: 'UNSUPPORTED', message: 'FashionStar read-only motor scan is not implemented' },
  });
  await run('msScanRun()');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /not supported.*FashionStar/i);
  assert.equal(el('ms-scan-table').hidden, true, '501 UNSUPPORTED hides stale scan table');
  run("setLang('zh')");
  assert.match(el('ms-scan-err').textContent, /不支持.*FashionStar/);
  run("setLang('en')");

  fetchQueue.push({
    status: 409,
    body: { error: 'MOTOR_SCAN_ARMED', code: 'MOTOR_SCAN_ARMED', message: 'Torque is enabled' },
  });
  await run('msScanRun()');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /MOTOR_SCAN_ARMED/);

  // 403 OPERATOR_REQUIRED -> opRequire unlocks -> retries -> 200 OK
  opRequireCalls.length = 0;
  fetchQueue.push({ status: 403, body: { error: 'operator_required', code: 'OPERATOR_REQUIRED', message: 'Unlock needed' } });
  fetchQueue.push({ status: 200, body: rsPayload });
  await run('msScanRun()');
  assert.equal(opRequireCalls.length, 1);
  assert.equal(el('ms-scan-err').hidden, true);
  assert.equal(el('ms-scan-table').hidden, false);

  // Network failure
  fetchQueue.push({ throwError: new TypeError('Failed to fetch') });
  await run('msScanRun()');
  assert.equal(el('ms-scan-err').hidden, false);
  assert.match(el('ms-scan-err').textContent, /Failed to fetch/);
  console.log('PASS 4: 501 UNSUPPORTED, 409 MOTOR_SCAN_ARMED, 403 OPERATOR_REQUIRED retry, and network failure handled cleanly');

  // 5. Software Zero workflow: MZ.method = 'software', closes #sset, calls mzOpen(true); disabled when unsupported
  run("S.caps = { calibration_tools: { motor_zero: { supported: true, methods: ['software'], notes: ['motor zero: RobStride: software-only'] } } }; MS_SCAN.data = null; renderMotorSettings();");
  assert.equal(el('ms-sw-zero-btn').disabled, false);
  el('sset').hidden = false;
  mzOpenCalls.length = 0;
  el('ms-sw-zero-btn').click();
  assert.equal(run('MZ.method'), 'software');
  assert.equal(el('sset').hidden, true);
  assert.deepEqual(mzOpenCalls, [true]);

  run("MS_SCAN.data = { software_zero: { supported: false, reason_code: 'SW_ZERO_NO_REFERENCE', detail: 'Profile defines no zero_reference for software zeroing.' } }; renderMotorSettings();");
  assert.equal(el('ms-sw-zero-btn').disabled, true);
  assert.equal(el('ms-sw-zero-reason').hidden, false);
  assert.match(el('ms-sw-zero-reason').textContent, /zero reference/i);
  assert.equal(el('ms-sw-zero-reason').title, 'Profile defines no zero_reference for software zeroing.');
  run("setLang('zh')");
  assert.match(el('ms-sw-zero-reason').textContent, /未定义零位参考/);
  assert.doesNotMatch(el('ms-sw-zero-reason').textContent, /Profile defines/);
  run("setLang('en')");

  run("MS_SCAN.data = null; S.caps = { calibration_tools: { motor_zero: { supported: true, methods: ['motor'] } } }; renderMotorSettings();");
  assert.equal(el('ms-sw-zero-btn').disabled, true);
  assert.equal(el('ms-sw-zero-reason').hidden, false);
  console.log('PASS 5: Software Zero workflow sets MZ.method=software, closes #sset, calls mzOpen(true), and disables with localized reason_code');

  // 6. Hardware zero, Watchdog restore, and Telemetry availability reasons (reason_code -> en/zh i18n, no English leak in zh)
  // Pre-scan fallback via reason_code + missing restore_target
  run("S.caps = { calibration_tools: { motor_zero: { supported: true, methods: ['software'], motor: false, reason_code: 'HW_ZERO_UNVERIFIED', notes: ['motor zero: RobStride: TYPE_SET_ZERO not verified'] } } }; S.obs = { is_torqued: false }; MS_SCAN.data = null; renderMotorSettings();");
  assert.equal(el('ms-hw-zero-status').textContent, 'Unavailable');
  assert.match(el('ms-hw-zero-reason').textContent, /not yet verified on hardware/i);
  assert.equal(el('ms-hw-zero-reason').title, 'RobStride: TYPE_SET_ZERO not verified');
  assert.equal(el('ms-wd-status').textContent, 'Unavailable');
  assert.match(el('ms-wd-reason').textContent, /watchdog restore is disabled/i);
  run("setLang('zh')");
  assert.match(el('ms-hw-zero-reason').textContent, /尚未经过实机验证/);
  assert.doesNotMatch(el('ms-hw-zero-reason').textContent, /TYPE_SET_ZERO/);
  run("setLang('en')");

  // Pre-scan fallback via motor.reason_code + restore_target present
  run("S.caps = { calibration_tools: { motor_zero: { supported: true, methods: ['software'], motor: { reason_code: 'HW_ZERO_UNSUPPORTED', detail: 'FashionStar: no zero command' } } } }; S.obs = { is_torqued: false, motor_settings: { restore_target: { joints: [1,2,3,4,5,6], timeout_counts: 2000 } } }; renderMotorSettings();");
  assert.equal(el('ms-hw-zero-status').textContent, 'Unavailable');
  assert.match(el('ms-hw-zero-reason').textContent, /does not support a hardware motor zero/i);
  assert.equal(el('ms-hw-zero-reason').title, 'FashionStar: no zero command');
  assert.equal(el('ms-wd-status').textContent, 'Available');

  // Pre-scan fallback when toolsCaps has no reason_code -> i18n fallback in both en and zh
  run("S.caps = { calibration_tools: { motor_zero: { supported: true, methods: ['software'] } } }; S.obs = { is_torqued: false }; renderMotorSettings();");
  assert.equal(el('ms-hw-zero-status').textContent, 'Unavailable');
  assert.match(el('ms-hw-zero-reason').textContent, /Software zero calibration/i);
  run("setLang('zh')");
  assert.equal(el('ms-hw-zero-status').textContent, '不可用');
  assert.match(el('ms-hw-zero-reason').textContent, /软件零位标定/);
  assert.equal(el('ms-wd-status').textContent, '不可用');
  assert.match(el('ms-wd-reason').textContent, /启动看门狗恢复/);

  // Scan response overrides pre-scan fallback and translates reason codes in both en and zh (never leaks English detail into zh)
  run("setLang('en'); MS_SCAN.data = " + JSON.stringify(rsPayload) + '; renderMotorSettings();');
  assert.equal(el('ms-hw-zero-status').textContent, 'Unavailable');
  assert.match(el('ms-hw-zero-reason').textContent, /not yet verified on hardware/i);
  assert.equal(el('ms-hw-zero-reason').title, rsPayload.hardware_zero.detail);
  assert.equal(el('ms-wd-status').textContent, 'Unavailable');
  assert.match(el('ms-wd-reason').textContent, /Startup watchdog restore is disabled/i);
  assert.equal(el('ms-telem-item').hidden, true);
  run("setLang('zh')");
  assert.match(el('ms-hw-zero-reason').textContent, /尚未经过实机验证/);
  assert.doesNotMatch(el('ms-hw-zero-reason').textContent, /RobStride:/);
  assert.match(el('ms-wd-reason').textContent, /已禁用启动看门狗恢复/);
  assert.doesNotMatch(el('ms-wd-reason').textContent, /RobStride startup/);

  // TELEMETRY_UNAVAILABLE renders localized en/zh row in #ms-cap-why
  run("setLang('en'); MS_SCAN.data = { hardware_zero: { supported: true, reason_code: null }, watchdog_restore: { supported: true, reason_code: null }, telemetry: { supported: false, reason_code: 'TELEMETRY_UNAVAILABLE', detail: 'No telemetry yet' } }; renderMotorSettings();");
  assert.equal(el('ms-hw-zero-status').textContent, 'Available');
  assert.equal(el('ms-wd-status').textContent, 'Available');
  assert.equal(el('ms-telem-item').hidden, false);
  assert.equal(el('ms-telem-status').textContent, 'Unavailable');
  assert.match(el('ms-telem-reason').textContent, /No cached or live/i);
  assert.equal(el('ms-telem-reason').title, 'No telemetry yet');
  run("setLang('zh')");
  assert.equal(el('ms-telem-status').textContent, '不可用');
  assert.match(el('ms-telem-reason').textContent, /暂无可用的缓存或实时/);
  assert.doesNotMatch(el('ms-telem-reason').textContent, /No telemetry/);

  run('msResetScope(); renderMotorSettings();');
  assert.equal(run('MS_SCAN.data'), null);
  assert.equal(run('MS_SCAN.err'), null);
  console.log('PASS 6: Hardware zero, watchdog restore, and telemetry reason_codes verified in en/zh with Q7 coverage');
})().catch((err) => {
  console.error(err);
  process.exit(1);
});
