import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { runInNewContext } from 'node:vm';

const source = (file) => readFileSync(new URL('../src/api/cockpit/' + file, import.meta.url), 'utf8');
const messages = {
  en: 'CAN transmission appears stalled. Check motor power and wiring. If it stays stalled with power on, restart the arm service in the reCamera console (rebot-teleop).',
  zh: 'CAN 发送可能已停滞。请检查电机供电和接线。供电正常仍停滞时，请在 reCamera 控制台重启机械臂服务（rebot-teleop）。',
};
const html = readFileSync(new URL('../src/api/index.html', import.meta.url), 'utf8');
assert.match(html, /<div class="sc-card safety" id="safety">[\s\S]*?<div class="owner-banner" id="can-stall-msg" role="status" hidden><\/div>[\s\S]*?id="ms-no-reply"/);
for (const [locale, message] of Object.entries(messages)) {
  const banner = { textContent: '', hidden: true };
  const context = {
    S: { obs: { feedback_valid: false } },
    $: (id) => { assert.equal(id, 'can-stall-msg'); return banner; },
    locale,
  };
  runInNewContext(source('i18n/zh.js') + '\n' + source('i18n/en.js') + '\nfunction t(key) { return I18N[locale][key]; }' + '\n' + source('shared/render.js').split('// Expose core detection')[0], context);
  context.renderCanStall(true);
  assert.equal(banner.hidden, true);
  context.S.obs.can = { state: 'ERROR-ACTIVE', tx_error_counter: 256, suspected_tx_stall: true };
  context.renderCanStall(true);
  assert.equal(banner.hidden, false);
  assert.equal(banner.textContent, message);
  context.renderCanStall(false);
  assert.equal(banner.hidden, true);
  assert.equal(banner.textContent, '');
  context.S.obs.can.suspected_tx_stall = false;
  context.renderCanStall(true);
  assert.equal(banner.hidden, true);
  assert.equal(banner.textContent, '');
  console.log(locale + ': CAN stall advisory appeared with exact copy and cleared on plain RX silence');
}
