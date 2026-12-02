'use strict';

const assert = require('node:assert/strict');
const vm = require('node:vm');
const html = require('../src/api/cockpit/assembler/assemble.cjs').assemble();

function section(start, end) {
  const first = html.indexOf(start);
  const last = html.indexOf(end, first + start.length);
  assert(first >= 0 && last > first, `missing section ${start}`);
  return html.slice(first, last);
}

const context = vm.createContext({});
const run = (code) => vm.runInContext(code, context);
run(`
  ${section('const I18N = {};', 'let LANG =')}
  let LANG = 'en', I18N_VARIANT = '', I18N_VIEW = false;
  ${section('function t(key, vars)', 'const i18nHooks')}
  const S = { obs: null, ownerDiag: null, epoch: 6 };
  const notice = { hidden: true };
  const $ = (id) => id === 'feetech-qualification-notice' ? notice : null;
  const effectiveOwnerState = () => ({ owner: null });
  const ownerHoldWarning = () => null;
  const jointMeta = () => null;
  const presentations = [];
  const toast = (text, kind, code, opts) => {
    presentations.push({ text, kind, code, opts });
    return { classList: { add() {} } };
  };
  ${section('const LEDGER =', 'function formatFeetechLimitRefusal')}
  ${section('function formatFeetechLimitRefusal', '\n}') + '\n}'}
  ${section('function renderOwnerStatus', '\n}') + '\n}'}
`);

assert.match(html, /id="feetech-qualification-notice" role="status" data-i18n="feetech.qualification" hidden>Feetech 检查已启用：启动时核验舵机存储设置，使能时在发送目标前检查关节位置是否在舵机限位范围内。<\/div>/);
assert.equal(run('renderOwnerStatus(); notice.hidden'), true);
assert.equal(run('S.obs = { feetech_qualification: true }; renderOwnerStatus(); notice.hidden'), false);
assert.equal(run('S.obs = {}; S.ownerDiag = { feetech_qualification: true }; renderOwnerStatus(); notice.hidden'), false);
assert.equal(run('S.ownerDiag = { feetech_qualification: false }; renderOwnerStatus(); notice.hidden'), true);
assert.equal(run(`t('feetech.qualification')`), 'Feetech checks are active: startup verifies the stored servo settings, and Enable checks joint positions against the servo limits before sending a goal.');
assert.equal(run(`LANG = 'zh'; t('feetech.qualification')`), 'Feetech 检查已启用：启动时核验舵机存储设置，使能时在发送目标前检查关节位置是否在舵机限位范围内。');

const rows = [
  { joint: 2, present: 800, min: 856, max: 3300, mode: 0 },
  { joint: 6, present: 320, min: 100, max: 3800, mode: 1 },
];
const refusal = { status: 409, code: 'FEETECH_POSITION_OUTSIDE_LIMITS', epoch_id: 6, message: 'server fallback' };
function present(lang, source, data) {
  const request = JSON.stringify({ ...refusal, ...data });
  const result = run(`LANG = '${lang}'; lgInject('${source}', ${request}).incident`);
  const shown = JSON.parse(run('JSON.stringify(presentations.at(-1))'));
  assert.equal(shown.opts.incident, result);
  assert.equal(shown.code, refusal.code);
  assert.equal(run(`LEDGER.entries.find((e) => e.id === ${result}).owner`), 'toast');
  return shown.text;
}

const en = present('en', 'main', { joints: rows }); // flattened WebSocket reply
assert.match(en, /Move J2 inside their servo limits by hand with torque off/);
assert.match(en, /Check the servo mode for J6\. Position mode \(mode 0\) is required/);
assert.match(en, /J2: raw position 800, min 856, max 3300, mode 0/);
assert.match(en, /J6: raw position 320, min 100, max 3800, mode 1/);
assert.doesNotMatch(en, /server fallback/);

const zh = present('zh', 'rest', { details: { joints: rows } });
assert.match(zh, /在扭矩关闭时手动将 J2 移入舵机限位范围/);
assert.match(zh, /请确认 J6 已设置为位置模式/);
assert.match(zh, /J2：原始位置 800，下限 856，上限 3300，模式 0/);
assert.match(zh, /J6：原始位置 320，下限 100，上限 3800，模式 1/);

assert.match(present('en', 'latch', { joints: [{ ...rows[1], mode: 3 }] }), /Position mode \(mode 0\)/);
assert.doesNotMatch(run('presentations.at(-1).text'), /by hand/);
assert.match(present('en', 'main', { joints: [null, { ...rows[0], joint: 0 }] }), /affected joints/);
assert.match(present('en', 'main', { unreadable_joints: [2, 6] }), /Could not verify servo settings or position for J2, J6/);
assert.match(present('zh', 'rest', { details: { unreadable_joints: [2, 6] } }), /无法核实 J2、J6 的舵机设置或位置/);
const setting_mismatch = { servo_id: 6, setting: 'overload torque', expected: 40, observed: 25 };
assert.match(present('en', 'main', { setting_mismatch }), /Servo 6 overload torque \(expected 40, observed 25\)/);
assert.match(present('zh', 'rest', { details: { setting_mismatch } }), /舵机 6 的过载扭矩不匹配（预期 40，读回 25）/);
const bound_mismatch = { servo_id: 2, setting: 'minimum angle limit', expected: 400, observed: 500 };
assert.match(present('en', 'main', { setting_mismatch: bound_mismatch }), /Servo 2 minimum angle limit is 500; it must be at most 400/);
assert.match(present('zh', 'main', { setting_mismatch: bound_mismatch }), /舵机 2 的最小角度限位读回 500，应不大于 400/);
assert.equal(run('presentations.length'), 10);
assert.equal(run(`LANG = 'en'; t('owner.reason.auto_qualified')`), 'auto: the executor was selected for this follower and profile');
assert.equal(run(`LANG = 'zh'; t('owner.reason.auto_qualified')`), '自动选择：此从手与配置使用实时执行器');
console.log('PASS cockpit Feetech qualification notice and EN/ZH refusal ledger');

const mismatch = { ...refusal, code: 'FEETECH_GOAL_MISMATCH' };
const goal_mismatch = { servo_id: 4, expected: 2114, observed: 0, register: 'goal' };
run(`LANG = 'en'; lgInject('main', ${JSON.stringify({ ...mismatch, goal_mismatch })})`);
assert.match(run('presentations.at(-1).text'), /Servo 4 goal reads 0 steps, expected 2114/);
run(`LANG = 'zh'; lgInject('rest', ${JSON.stringify({ ...mismatch, details: { goal_mismatch } })})`);
assert.match(run('presentations.at(-1).text'), /舵机 4 的目标位置读回为 0 步，预期为 2114 步/);
assert.match(run('presentations.at(-1).text'), /已请求保护性断扭/);

assert.match(run(`LANG = 'en'; t('owner.hold.FEETECH_GOAL_MISMATCH')`), /Protective torque disable requested/);
assert.match(run(`LANG = 'zh'; t('owner.hold.FEETECH_GOAL_MISMATCH')`), /已请求保护性断扭/);
