// Run with node: verifies cockpit graspGo() sends `strategy` only when no task is selected,
// and renderGrasp() displays the selected task's planner and disables the manual strategy toggle.
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const assert = require('node:assert/strict');

const graspJs = fs.readFileSync(
  path.resolve(__dirname, '../src/api/cockpit/panels/vision/grasp.js'),
  'utf8',
);

// Extract the exact top-level functions we want to test from grasp.js.
function sliceFn(src, sig) {
  const start = src.indexOf(sig);
  assert.ok(start >= 0, `missing ${sig}`);
  let depth = 0, inStr = null, esc = false, i = src.indexOf('{', start);
  for (; i < src.length; i++) {
    const ch = src[i];
    if (inStr) {
      if (esc) esc = false;
      else if (ch === '\\') esc = true;
      else if (ch === inStr) inStr = null;
      continue;
    }
    if (ch === "'" || ch === '"' || ch === '`') { inStr = ch; continue; }
    if (ch === '{') depth++;
    else if (ch === '}') { depth--; if (depth === 0) return src.slice(start, i + 1); }
  }
  throw new Error(`unterminated ${sig}`);
}

const els = {};
const mkEl = (id) => {
  const el = {
    id, hidden: false, disabled: false, textContent: '', style: {},
    classList: { toggle() {} },
    querySelector: () => ({ classList: { toggle() {} } }),
  };
  els[id] = el;
  return el;
};
const taskListChildren = [];
const mkTaskEl = (tag) => ({
  tagName: tag.toUpperCase(),
  type: '',
  className: '',
  disabled: false,
  textContent: '',
  attrs: {},
  children: [],
  setAttribute(k, v) { this.attrs[k] = v; },
  append(...kids) { this.children.push(...kids); },
  appendChild(kid) { this.children.push(kid); },
  addEventListener() {},
});
for (const id of [
  'grasp-bar', 'grasp-pick', 'btn-gset', 'grasp-info', 'grasp-label', 'grasp-score',
  'grasp-src', 'grasp-sub', 'meas-sub', 'grasp-task', 'grasp-task-name',
  'grasp-orient', 'grasp-orient-name', 'grasp-prog', 'grasp-go', 'grasp-cancel',
  'grasp-stop', 'meas-go', 'grasp-phase', 'grasp-fill',
  'gset-tasks', 'gset-task-list', 'gset-tasks-note',
]) mkEl(id);
els['gset-task-list'].appendChild = (kid) => taskListChildren.push(kid);
Object.defineProperty(els['gset-task-list'], 'textContent', {
  set() { taskListChildren.length = 0; },
  get() { return ''; },
});

const sent = [];
const toasts = [];
const ctx = {
  $: (id) => els[id] || null,
  t: (k) => k,
  toast: (msg, lvl) => { toasts.push({ msg, lvl }); },
  setText: (el, txt) => { if (el) el.textContent = txt; },
  S: { ui: 'expert', leaseGeneration: 1, caps: { grasp: true } },
  VM: { kind: 'segment', models: { resident: { detector: 'seg' } } },
  MS: { state: null },
  MS_REQ: { baseline_m: 0.06 },
  GR: {
    sel: { label: 'banana', score: 0.9, box: [0.2, 0.3, 0.5, 0.6] },
    id: null,
    sending: false,
    pickGrip: false,
    supported: true,
    strategy: 'legacy',
    task: null,
    invalidTasks: {},
    setup: {
      tasks: {
        plain: { overrides: {} },
        oblique: { planner: 'adaptive', overrides: {} },
      },
    },
  },
  document: { createElement: (tag) => mkTaskEl(tag) },
  cwEl: (tag, cls, txt) => { const e = mkTaskEl(tag); e.className = cls; e.textContent = txt; return e; },
  store() {},
  armUi: { allows: () => true, why: () => '' },
  armRefusal() {},
  isLocked: () => false,
  lockReason: () => '',
  flashLock() {},
  leaseModalOrPending: () => false,
  promptTakeControl() {},
  releaseAll() {},
  graspRunningAction: () => null,
  graspDetOn: () => true,
  placeObjCard() {},
  selContour: () => null,
  graspLoadSetup() {},
  graspRPC: async (p, body) => { sent.push({ path: p, body }); return { action_id: 1 }; },
  Date, Math, Object,
};

vm.createContext(ctx);
const snippet = [
  sliceFn(graspJs, 'function graspTasks()'),
  sliceFn(graspJs, 'function taskInvalidReason(name)'),
  sliceFn(graspJs, 'function graspSelectedInvalid()'),
  sliceFn(graspJs, 'function taskUsable(tk, name)'),
  sliceFn(graspJs, 'function graspTaskCur()'),
  sliceFn(graspJs, 'function gsetTasksRender()'),
  sliceFn(graspJs, 'async function graspGo()'),
  sliceFn(graspJs, 'function renderGrasp()'),
].join('\n\n');
vm.runInContext(snippet, ctx);

(async () => {
  // 1. No task selected -> sends strategy, no task; orient toggle enabled.
  ctx.GR.task = null;
  ctx.GR.strategy = 'adaptive';
  ctx.renderGrasp();
  assert.equal(els['grasp-orient'].disabled, false);
  assert.equal(els['grasp-orient-name'].textContent, 'oc.orient.adaptive');
  await ctx.graspGo();
  assert.equal(sent.length, 1);
  assert.equal(sent[0].body.strategy, 'adaptive');
  assert.equal('task' in sent[0].body, false);

  // 2. Adaptive task selected -> sends task, omits strategy; shows adaptive & disables toggle.
  ctx.GR.task = 'oblique';
  ctx.GR.strategy = 'legacy';
  ctx.renderGrasp();
  assert.equal(els['grasp-orient'].disabled, true);
  assert.equal(els['grasp-orient-name'].textContent, 'oc.orient.adaptive');
  await ctx.graspGo();
  assert.equal(sent.length, 2);
  assert.equal(sent[1].body.task, 'oblique');
  assert.equal('strategy' in sent[1].body, false);

  // 3. Default-planner task selected -> sends task, omits strategy; shows legacy & disables toggle.
  ctx.GR.task = 'plain';
  ctx.GR.strategy = 'adaptive';
  ctx.renderGrasp();
  assert.equal(els['grasp-orient'].disabled, true);
  assert.equal(els['grasp-orient-name'].textContent, 'oc.orient.legacy');
  await ctx.graspGo();
  assert.equal(sent.length, 3);
  assert.equal(sent[2].body.task, 'plain');
  assert.equal('strategy' in sent[2].body, false);

  // 4. Prototype property names are never misclassified as invalid (Minor 1).
  ctx.GR.invalidTasks = {};
  assert.equal(ctx.taskInvalidReason('constructor'), null);
  assert.equal(ctx.taskInvalidReason('__proto__'), null);

  // 5. Invalid saved task keeps selection, shows reason, disables Go, and NEVER falls back to Default (M3).
  ctx.GR.setup.tasks.bad_legacy = { models: { depth: null }, requires: { depth: 'metric' } };
  ctx.GR.invalidTasks = { bad_legacy: 'grasp task bad_legacy: models.depth unloads depth' };
  ctx.GR.task = 'bad_legacy';
  assert.equal(ctx.graspTaskCur(), null);
  ctx.renderGrasp();
  assert.equal(els['grasp-task-name'].textContent, 'bad_legacy — grasp task bad_legacy: models.depth unloads depth');
  assert.equal(els['grasp-go'].disabled, true, 'Go must stay disabled while invalid task is selected');
  assert.equal(els['grasp-orient'].disabled, true);
  await ctx.graspGo();
  assert.equal(sent.length, 3, 'graspGo must never fall back to standalone strategy for invalid task');
  assert.equal(toasts.length, 1);
  assert.equal(toasts[0].msg, 'grasp task bad_legacy: models.depth unloads depth');
  ctx.gsetTasksRender();
  const badRow = taskListChildren.find((b) => b.children[0].children[0].textContent === 'bad_legacy');
  assert.ok(badRow, 'invalid task must be listed');
  assert.equal(badRow.disabled, true);
  assert.equal(badRow.attrs['aria-disabled'], 'true');
  assert.equal(badRow.attrs['aria-checked'], 'true', 'invalid saved task stays highlighted until user switches');
  assert.equal(badRow.children[0].children[1].textContent, 'grasp task bad_legacy: models.depth unloads depth');

  // Selecting Default explicitly re-enables Go and dispatches normally.
  ctx.GR.task = null;
  ctx.renderGrasp();
  assert.equal(els['grasp-go'].disabled, false);
  assert.equal(els['grasp-task-name'].textContent, 'oc.task.def');

  console.log('PASS cockpit grasp planner: strategy omitted with task, shown per task planner, invalid tasks block Go without fallback');
})();
