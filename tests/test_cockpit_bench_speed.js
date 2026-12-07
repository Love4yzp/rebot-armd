// Run with node; verifies Cockpit bench-only speed presets (5% / 10%, default 5%)
// when adapter is doc_based_unqualified, and unchanged [30%, 60%, 100%] on qualified arms.
'use strict';

const assert = require('node:assert/strict');
const vm = require('node:vm');

const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();

function extractFn(name) {
  const marker = 'function ' + name + '(';
  const idx = html.indexOf(marker);
  assert.notEqual(idx, -1, `missing ${marker}`);
  let depth = 0;
  let inBlock = false;
  for (let i = idx; i < html.length; i++) {
    const ch = html[i];
    if (ch === '{') { depth++; inBlock = true; }
    else if (ch === '}') {
      depth--;
      if (inBlock && depth === 0) return html.slice(idx, i + 1);
    }
  }
  throw new Error(`unterminated function ${name}`);
}

function makeEl(tag = 'div') {
  const attrs = new Map();
  const classes = new Set();
  const el = {
    tagName: tag.toUpperCase(),
    dataset: {},
    textContent: '',
    children: [],
    setAttribute(k, v) { attrs.set(k, String(v)); },
    getAttribute(k) { return attrs.get(k) ?? null; },
    appendChild(child) { this.children.push(child); return child; },
    replaceChildren(...nodes) { this.children = nodes.slice(); },
    classList: {
      toggle(cls, on) { if (on) classes.add(cls); else classes.delete(cls); },
      contains(cls) { return classes.has(cls); },
    },
  };
  return el;
}

function makeHarness(initialStorage = {}) {
  const storage = new Map(Object.entries(initialStorage));
  const elems = {
    'speed-seg': makeEl('div'),
    'speed-pill': makeEl('button'),
    'ex-speed-btn': makeEl('button'),
  };
  const ctx = vm.createContext({
    console,
    Math,
    Number,
    String,
    Array,
    document: {
      createElement: (tag) => makeEl(tag),
      getElementById: (id) => elems[id] || null,
    },
    $: (id) => elems[id] || null,
    clamp: (v, a, b) => Math.min(b, Math.max(a, v)),
    t: (_k, vars) => `Speed ${vars?.p ?? ''}%`,
    store: (k, v) => {
      if (v === undefined) return storage.has(k) ? storage.get(k) : null;
      storage.set(k, String(v));
      return String(v);
    },
  });

  // Confirm the assembled HTML defines defaultSpeeds / benchSpeeds and hooks safety/describe.
  assert.ok(html.includes('benchSpeeds: [0.05, 0.1]'), 'assembled cockpit must declare benchSpeeds: [0.05, 0.1]');
  assert.ok(html.includes('applyBenchSpeedMode'), 'assembled cockpit must wire applyBenchSpeedMode');

  vm.runInContext(`
    const CFG = {
      speeds: [0.3, 0.6, 1.0],
      defaultSpeeds: [0.3, 0.6, 1.0],
      benchSpeeds: [0.05, 0.1],
    };
    const S = { speedIdx: 1, docBasedUnqualified: false };
    const speedScale = () => CFG.speeds[S.speedIdx];
    ${extractFn('renderSpeedSeg')}
    ${extractFn('applyBenchSpeedMode')}
    ${extractFn('setSpeed')}
    renderSpeedSeg();
    { const sp = store('rebot.speed'); setSpeed(sp != null && /^[0-2]$/.test(sp) ? Number(sp) : 1); }
  `, ctx);

  return { ctx, elems, storage };
}

// 1. Qualified arm (default): unchanged 30% / 60% / 100%, defaults to 60% (0.6).
{
  const { ctx, elems } = makeHarness();
  assert.deepEqual(elems['speed-seg'].children.map((b) => b.textContent), ['30%', '60%', '100%']);
  assert.equal(vm.runInContext('speedScale()', ctx), 0.6);
  assert.equal(elems['speed-pill'].textContent, '60% ▾');

  // Calling applyBenchSpeedMode(false) keeps qualified presets untouched.
  vm.runInContext('applyBenchSpeedMode(false)', ctx);
  assert.deepEqual(elems['speed-seg'].children.map((b) => b.textContent), ['30%', '60%', '100%']);
  assert.equal(vm.runInContext('speedScale()', ctx), 0.6);
}

// 2. Unqualified adapter (doc_based_unqualified = true): offers 5% and 10%, defaults to 5% (0.05).
{
  const { ctx, elems, storage } = makeHarness({ 'rebot.speed': '2' }); // saved 100% for qualified arm must NOT carry over
  vm.runInContext('applyBenchSpeedMode(true)', ctx);
  assert.deepEqual(elems['speed-seg'].children.map((b) => b.textContent), ['5%', '10%']);
  assert.equal(vm.runInContext('speedScale()', ctx), 0.05);
  assert.equal(elems['speed-pill'].textContent, '5% ▾');
  assert.equal(elems['ex-speed-btn'].textContent, 'Speed 5%');
  assert.equal(elems['speed-seg'].children[0].getAttribute('aria-checked'), 'true');
  assert.equal(elems['speed-seg'].children[1].getAttribute('aria-checked'), 'false');
  assert.equal(storage.get('rebot.speed'), '2', 'qualified speed preference must not be overwritten');
  assert.equal(storage.get('rebot.bench_speed'), '0');

  // Selecting 10% maps to speed_scale = 0.1.
  vm.runInContext('setSpeed(1)', ctx);
  assert.equal(vm.runInContext('speedScale()', ctx), 0.1);
  assert.equal(elems['speed-pill'].textContent, '10% ▾');
  assert.equal(elems['ex-speed-btn'].textContent, 'Speed 10%');
  assert.equal(elems['speed-seg'].children[0].getAttribute('aria-checked'), 'false');
  assert.equal(elems['speed-seg'].children[1].getAttribute('aria-checked'), 'true');
  assert.equal(storage.get('rebot.bench_speed'), '1');

  // Out-of-range index clamps to 10% (0.1), never exceeding bench cap.
  vm.runInContext('setSpeed(2)', ctx);
  assert.equal(vm.runInContext('speedScale()', ctx), 0.1);

  // Returning to a qualified arm restores 30% / 60% / 100% and its saved rebot.speed = 2 (100%).
  vm.runInContext('applyBenchSpeedMode(false)', ctx);
  assert.deepEqual(elems['speed-seg'].children.map((b) => b.textContent), ['30%', '60%', '100%']);
  assert.equal(vm.runInContext('speedScale()', ctx), 1.0);
}

console.log('PASS: Cockpit bench speed presets (5%/10%, default 5%) for doc_based_unqualified; qualified arms unchanged');
