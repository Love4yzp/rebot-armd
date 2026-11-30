/* At-arm drawer for motor settings recovery away from rest (p0-spec-r3 "Restore and at-arm workflow").
   Variant from the latest fresh torque evidence: torque positively off -> move the arm by hand to folded rest;
   otherwise (holding or unconfirmed) -> support, power off, fold, power on. The onsite person ticks the physical
   steps; the final check is automatic (fresh feedback, advisory rest envelope, torque off). Progress (arm identity,
   variant, ticked steps) is kept in sessionStorage so a same-tab reload after the shared power cycle resumes it. */
const MSD_KEY = 'rebot.msr.drawer.v1';
const MSD_STEPS = { manual: ['ack', 'place'], power: ['ack', 'support', 'off', 'fold', 'on'] };
const MSD = { open: false, saved: null };
const msdArm = () => location.origin + '|' + (S.profileId || '');
function msdLoad() {
  try { const v = JSON.parse(sessionStorage.getItem(MSD_KEY) || 'null'); return v && MSD_STEPS[v.variant] && v.checks ? v : null; } catch (_) { return null; }
}
function msdSave() { try { if (MSD.saved) sessionStorage.setItem(MSD_KEY, JSON.stringify(MSD.saved)); else sessionStorage.removeItem(MSD_KEY); } catch (_) {} }
const msdSaved = () => !!MSD.saved;
function msdOpen() {
  if (msGate() === 'settling') return; // a joint is still settling at rest: no manual placement
  if (!MSD.saved) {
    const ev = msEvidence();
    MSD.saved = { arm: msdArm(), variant: ev.torque === 'off' ? 'manual' : 'power', checks: {} };
    msdSave();
  }
  MSD.open = true;
  $('msd').hidden = false;
  renderMsDrawer();
  const first = $('msd').querySelector('input:not([disabled]):not(:checked)') || $('msd-close');
  first.focus({ preventScroll: true });
}
function msdClose(finish = false) {
  MSD.open = false;
  $('msd').hidden = true;
  if (finish) { MSD.saved = null; msdSave(); msDrawerFinished(); }
  const back = $('ms-banner') && !$('ms-banner').hidden ? $('ms-drawer-open') : $('btn-enable');
  if (back && !back.hidden) back.focus({ preventScroll: true });
}
function msdCheck(step, on) {
  const s = MSD.saved;
  if (!s) return;
  // Before advising hand placement with torque assumed off: re-check the latest fresh torque evidence.
  if (s.variant === 'manual' && step === 'ack' && on && msEvidence().torque !== 'off') s.variant = 'power';
  s.checks[step] = on;
  if (!on) for (const x of MSD_STEPS[s.variant].slice(MSD_STEPS[s.variant].indexOf(step) + 1)) s.checks[x] = false;
  msdSave();
  renderMsDrawer();
}
const MSD_TXT = { ack: 'msd.ack', place: 'msd.place', support: 'msd.p1', off: 'msd.p2', fold: 'msd.p3', on: 'msd.p4' };
function renderMsDrawer() {
  const s = MSD.saved;
  if (s && S.profileId && s.arm !== msdArm()) { MSD.saved = null; msdSave(); if (MSD.open) msdClose(); return; }
  if (!MSD.open || !s) return;
  // A joint still settling at rest is not a placement case: keep the saved progress, hide the drawer.
  if (msGate() === 'settling') { MSD.open = false; $('msd').hidden = true; return; }
  // Hand placement is permitted only while current, positive torque-off evidence exists. A saved
  // acknowledgement is not physical evidence; fail over to the support/power-off sequence immediately.
  // Evidence older than armd's 250 ms positive-evidence limit counts as lost, also while the socket stays open.
  if (s.variant === 'manual' && msEvidence().torque !== 'off') {
    s.variant = 'power';
    delete s.checks.place;
    s.evidenceLost = msEvStalled() ? 'stalled' : 'lost';
    msdSave();
  }
  const steps = MSD_STEPS[s.variant];
  $('msd-preface').hidden = s.variant !== 'power';
  if (s.variant === 'power') setText($('msd-preface'), t(s.evidenceLost === 'stalled' ? 'msd.evidence_stalled' : s.evidenceLost ? 'msd.evidence_lost' : 'msd.preface'));
  const list = $('msd-steps');
  if (list.dataset.variant !== s.variant) {
    list.dataset.variant = s.variant;
    list.textContent = '';
    for (const step of steps) {
      const li = document.createElement('li');
      const lab = document.createElement('label');
      const cb = document.createElement('input');
      cb.type = 'checkbox'; cb.dataset.step = step;
      cb.addEventListener('change', () => msdCheck(step, cb.checked));
      const sp = document.createElement('span');
      lab.append(cb, sp); li.appendChild(lab);
      if (step === 'off' || step === 'on') { const n = document.createElement('small'); n.className = 'msd-note'; li.appendChild(n); }
      list.appendChild(li);
    }
  }
  let firstOpen = -1;
  steps.forEach((step, i) => {
    const li = list.children[i], cb = li.querySelector('input');
    cb.checked = !!s.checks[step];
    cb.disabled = i > 0 && !s.checks[steps[i - 1]];
    if (firstOpen < 0 && !cb.checked) firstOpen = i;
    li.classList.toggle('is-current', firstOpen === i);
    setText(li.querySelector('span'), t(MSD_TXT[step]));
    const n = li.querySelector('.msd-note');
    if (n) setText(n, t('msd.reconnect'));
  });
  const allDone = firstOpen < 0;
  const ev = msEvidence();
  const placing = allDone || steps[firstOpen] === 'place' || steps[firstOpen] === 'fold';
  const passed = ev.stillAtRest && !isStopped()
    && msField()?.restore_gate === 'ready';
  $('msd-place').hidden = !placing || passed;
  if (placing && !passed) {
    const ul = $('msd-joints');
    if (ul.children.length !== 6) { ul.textContent = ''; for (let i = 0; i < 6; i++) ul.appendChild(document.createElement('li')); }
    for (let i = 0; i < 6; i++) {
      const x = ev.joints[i], li = ul.children[i];
      const k = !x || !x.valid ? 'msd.j.wait' : x.ok ? 'msd.j.ok' : 'msd.j.move';
      li.className = 'msd-j ' + (k === 'msd.j.ok' ? 'ok' : k === 'msd.j.move' ? 'bad' : '');
      setText(li, t(k, { j: i + 1 }));
    }
    // armd's failing rest check (for example support torque on J2) is named; else the combined-envelope hint.
    const comb = ev.joints.length === 6 && ev.joints.every((x) => x.valid && x.ok) && ev.combined === false;
    $('msd-combined').hidden = !ev.fail && !comb;
    setText($('msd-combined'), ev.fail || t('msd.combined'));
  }
  const fin = $('msd-final');
  fin.hidden = !allDone;
  setText(fin, passed ? t(msIncident() ? 'msd.done' : 'ms.enable_follow') : t('msd.verifying'));
  fin.classList.toggle('ok', passed);
  $('msd-finish').hidden = !(allDone && passed);
}

(() => {
  if (!$('msd')) return;
  $('msd-close').addEventListener('click', () => msdClose(false));
  $('msd-min').addEventListener('click', () => msdClose(false));
  $('msd-finish').addEventListener('click', () => msdClose(true));
  $('msd').addEventListener('keydown', (e) => { if (e.key === 'Escape') msdClose(false); });
  MSD.saved = msdLoad();
  if (MSD.saved) { MSD.open = true; $('msd').hidden = false; }
})();
