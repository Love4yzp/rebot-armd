/* Motor settings recovery (MOTOR_TIMEOUT_UNSET, p0-spec-r3 "Observation and cockpit state").
   One L1 banner in the safety card opens from observation.motor_settings (state "mismatch") or from an Enable
   refusal with code MOTOR_TIMEOUT_UNSET (the field may be absent). Restore sends one WS command
   /api/v1/calibration/mit_timeout with the backend's six TIMEOUT targets; armd's transaction stays authoritative.
   The banner only advises; the existing lease, PIN, Clear fault, Torque off and held Enable handlers act. */
const MS_PATH = '/api/v1/calibration/mit_timeout';
const MS_VERIFY_MS = 10000; // two sweep periods after a Restore terminal
const MSR = { refusal: null, j7: null, op: null, confirm: false, fails: 0, seq: 0, epoch: null, version: null, copiedAt: 0, copyFallback: false };
const msField = () => (S.obs && S.obs.motor_settings && typeof S.obs.motor_settings === 'object' ? S.obs.motor_settings : null);
const msObj = (v) => (v && typeof v === 'object' && !Array.isArray(v) ? v : {});
const msFlat = (r) => Object.assign({}, msObj(r && r.details), msObj(r));
const msSweepAt = (f) => (f && f.watermark && Number.isFinite(f.watermark.sweep_start_uptime_ms) ? f.watermark.sweep_start_uptime_ms : null);
const msHealthy = (f) => !!(f && (f.state === 'ok' || f.state === 'ready_to_enable'));

// A MOTOR_TIMEOUT_UNSET reply (REST body, WS command_reject, older replies without details): opens L1.
function msNoteRefusal(reply) {
  const d = msFlat(reply);
  MSR.refusal = {
    id: ++MSR.seq, epoch: S.obs ? S.obs.epoch_id : S.epoch, at: new Date().toISOString(), resolved: false,
    message: String(d.message || d.error || ''), repair: typeof d.repair === 'string' ? d.repair : '',
    action: typeof d.recovery_action === 'string' ? d.recovery_action : '',
    joints: Array.isArray(d.joints) ? d.joints.map(String) : [], expected: msObj(d.expected), observed: msObj(d.observed),
    sweepAt: msSweepAt(msField()),
  };
  msFetchVersion();
}
// L3 "Enable did not run." shown for 6 s at the top of the banner, next to its reason (not a floating toast).
function msFlashNotRun() { MSR.flashAt = Date.now(); setText($('ms-flash'), t('ms.enable_not_run')); }
// ENABLE_FAILED with details.ctrl_mode_readback_mismatch {joint, expected, observed}: typed Gripper (J7) copy.
function msNoteEnableFailed(reply) {
  const m = msFlat(reply).ctrl_mode_readback_mismatch;
  MSR.j7 = m && typeof m === 'object' ? { joint: Number(m.joint), expected: m.expected, observed: m.observed, epoch: S.obs ? S.obs.epoch_id : S.epoch } : null;
}
function msJ7Fault() {
  const f = S.obs && S.obs.fault;
  const m = f && msObj(f.details).ctrl_mode_readback_mismatch;
  if (m && typeof m === 'object') return { joint: Number(m.joint), expected: m.expected, observed: m.observed };
  return MSR.j7 && S.faultCode === 'ENABLE_FAILED' && MSR.j7.epoch === (S.obs && S.obs.epoch_id) ? MSR.j7 : null;
}
async function msFetchVersion() {
  if (MSR.version) return;
  try {
    const d = await (await fetch('/api/v1/safety/describe', { cache: 'no-store' })).json();
    const find = (o, n = 0) => { if (!o || typeof o !== 'object' || n > 4) return null; if (typeof o.armd_version === 'string') return o.armd_version; for (const v of Object.values(o)) { const r = find(v, n + 1); if (r) return r; } return null; };
    MSR.version = find(d);
  } catch (_) {}
}

// Six homogeneous positive TIMEOUT targets from the backend: observation.restore_target, else the refusal's
// `expected` counts on the supported six-axis shape. Never a browser constant.
function msTarget() {
  const tg = msField() && msField().restore_target;
  if (tg && Array.isArray(tg.joints) && tg.joints.length === 6 && Number.isInteger(tg.timeout_counts) && tg.timeout_counts > 0) return { joints: tg.joints.slice(), counts: tg.timeout_counts };
  const vals = MSR.refusal ? Object.values(MSR.refusal.expected) : [];
  if (GRIP !== 6 || !vals.length || !vals.every((v) => Number.isInteger(v) && v > 0 && v === vals[0])) return null;
  return { joints: [1, 2, 3, 4, 5, 6], counts: vals[0] };
}

// Advisory rest/torque evidence: server projection when present, else the schema's resting_pose tolerances.
function msEvidence() {
  const f = msField(), fresh = obsFresh();
  const torque = !fresh ? 'unknown' : f ? f.torque_evidence : S.obs.is_torqued ? 'on' : 'off';
  const joints = [];
  let rest = 'unknown', combined = null;
  if (f && f.rest_placement) {
    const p = f.rest_placement;
    for (let i = 0; i < 6; i++) joints.push({ j: i + 1, valid: fresh && !!(p.feedback_valid_mask & (1 << i)), ok: !!(p.in_range_mask & (1 << i)) });
    combined = !!p.combined_in_envelope;
  } else if (S.obs && Array.isArray(S.rest) && Array.isArray(S.restTol)) {
    const age = S.obs.feedback_age_ms;
    let dev = 0;
    for (let i = 0; i < Math.min(6, S.restTol.length); i++) {
      const q = S.obs.positions[i], d = Math.abs(q - S.rest[i]);
      const valid = fresh && Number.isFinite(q) && (!Array.isArray(age) || (Number.isFinite(age[i]) && age[i] <= 250));
      joints.push({ j: i + 1, valid, ok: valid && d <= S.restTol[i] });
      dev += d;
    }
    combined = Number.isFinite(S.restMaxDev) ? dev <= S.restMaxDev : true;
  }
  if (f) rest = fresh ? f.rest_evidence : 'unknown';
  else if (joints.length === 6 && joints.every((x) => x.valid)) rest = joints.every((x) => x.ok) && combined ? 'in_envelope' : 'off_rest';
  return { torque, rest, joints, combined };
}

// Gate priority (first applicable): unsupported, stopped, busy, feedback_stale, off_rest, torque_on, ready.
function msGate() {
  const f = msField();
  if ((f && f.restore_gate === 'unsupported') || !msTarget()) return 'unsupported';
  if (isStopped()) return 'stopped';
  if ((MSR.op && MSR.op.phase === 'pending') || S.state === 'Moving' || (S.obs && (S.obs.disable_pending || (S.obs.action && S.obs.action.state === 'running')))) return 'busy';
  if (!obsFresh()) return 'feedback_stale';
  if (f) return f.restore_gate;
  const ev = msEvidence();
  return ev.rest === 'unknown' ? 'feedback_stale' : ev.rest === 'off_rest' ? 'off_rest' : ev.torque === 'on' ? 'torque_on' : 'ready';
}
// Then the access order: control lease, operator PIN, confirmation.
function msAccess() {
  const g = msGate();
  if (g !== 'ready') return g;
  if (leaseOther() != null || S.leaseGeneration == null) return 'lease';
  return opLocked() ? 'pin' : 'ready';
}

// Precedence 1: a confirmed mismatch or a current refusal not yet retired by a newer all-match sweep or Restore.
function msIncident() {
  const f = msField(), ep = S.obs ? S.obs.epoch_id : null;
  if (isLive() && ep != null && MSR.epoch !== ep) {
    if (MSR.epoch != null) { MSR.refusal = null; MSR.op = null; MSR.j7 = null; MSR.fails = 0; MSR.confirm = false; }
    MSR.epoch = ep;
  }
  if (f && f.state === 'mismatch') return true;
  const r = MSR.refusal;
  if (!r || r.resolved) return false;
  const at = msSweepAt(f);
  if (msHealthy(f) && at != null && (r.sweepAt == null || at > r.sweepAt)) { r.resolved = true; return false; }
  return true;
}

function msSafetyLine(ev) {
  if (!obsFresh()) return t(ev.rest === 'in_envelope' || (MSR.lastRest === 'in_envelope') ? 'ms.safe.stale' : 'ms.safe.unconfirmed');
  if (ev.torque === 'on') return t('ms.safe.holding');
  if (ev.torque === 'off') return t(ev.rest === 'in_envelope' ? 'ms.safe.off_rest' : 'ms.safe.off');
  return t('ms.safe.unconfirmed');
}
const MS_WHY = { unsupported: 'ms.why.unsupported', busy: 'ms.why.busy', feedback_stale: 'ms.why.stale', off_rest: 'ms.why.off_rest', torque_on: 'ms.why.torque_on', lease: 'ms.why.lease' };
function msWhy(a) {
  if (a === 'stopped') return msJ7Fault() && leaseOther() == null ? t('ms.j7.fault') : t(leaseOther() == null ? 'ms.why.stopped' : 'ms.why.stopped_na');
  if (a === 'pin') return t('ms.locked_hint');
  return MS_WHY[a] ? t(MS_WHY[a]) : '';
}
const msAxes = (list) => list.map((j) => 'J' + j).join(', ');

function msDetailsText() {
  const r = MSR.refusal, op = MSR.op, j7 = msJ7Fault();
  const lines = ['code: MOTOR_TIMEOUT_UNSET'];
  if (r) {
    lines.push('message: ' + (r.message || '-'), 'repair: ' + (r.repair || '-'), 'recovery_action: ' + (r.action || '-'), 'time (browser): ' + r.at);
    for (const j of r.joints) lines.push(`${j}: observed ${r.observed[j] ?? '?'}, expected ${r.expected[j] ?? '?'}`);
  }
  const f = msField();
  if (f) lines.push('motor_settings: ' + JSON.stringify(f));
  if (op) lines.push(`restore #${op.id}: ${op.phase}, timeout_counts ${op.counts}, ` + op.joints.map((j) => `J${j}=${op.res[j] || 'pending'}`).join(' ') + (op.code ? `, ${op.code}: ${op.message}` : ''));
  if (j7) lines.push(`ENABLE_FAILED ctrl_mode_readback_mismatch: J${j7.joint} expected ${j7.expected}, observed ${j7.observed}`);
  lines.push('armd: ' + (MSR.version || 'unknown') + ', boot ' + (S.bootId || '-') + ', epoch ' + (S.obs ? S.obs.epoch_id : '-') + ', profile ' + (S.profileId || '-'));
  return lines.join('\n');
}
function msCopy() {
  const txt = msDetailsText(), pre = $('ms-details-pre');
  setText(pre, txt);
  const done = () => { MSR.copiedAt = Date.now(); MSR.copyFallback = false; renderMotorSettings(); };
  const fallback = () => {
    MSR.copyFallback = true; $('ms-details').open = true;
    const sel = window.getSelection(), rg = document.createRange(); rg.selectNodeContents(pre); sel.removeAllRanges(); sel.addRange(rg);
    renderMotorSettings();
  };
  try { navigator.clipboard.writeText(txt).then(done, fallback); } catch (_) { fallback(); }
}

/* ---- Restore ---- */
function msOnRestore() {
  const a = msAccess();
  if (a === 'pin') { opRequire(MS_PATH, null, { retry: false }).then((ok) => { if (ok) { MSR.confirm = true; renderMotorSettings(); $('ms-confirm-ok').focus(); } }); return; }
  if (a !== 'ready') return;
  MSR.confirm = true;
  renderMotorSettings();
  $('ms-confirm-ok').focus();
}
async function msRun() {
  MSR.confirm = false;
  const tg = msTarget();
  if (msAccess() !== 'ready' || !tg) { renderMotorSettings(); return; }
  const op = { id: ++MSR.seq, phase: 'pending', joints: tg.joints, counts: tg.counts, res: {}, code: '', message: '', refused: '', doneAt: 0 };
  MSR.op = op;
  renderMotorSettings();
  let reply = null, err = null;
  try { reply = await commandRPC(MS_PATH, { joints: tg.joints, timeout_counts: tg.counts, dry_run: false }, false, 15000); }
  catch (e) { err = e; reply = e && e.reply; }
  if (MSR.op !== op) return; // a late reply never moves to a later request
  op.phase = 'done'; op.doneAt = Date.now();
  for (const j of op.joints) op.res[j] = 'unconfirmed';
  const rows = reply && Array.isArray(reply.commissioning) ? reply.commissioning : [];
  for (const c of rows) {
    const j = Number(c && c.readback ? c.readback.joint : NaN);
    if (op.joints.includes(j) && c.readback.timeout_raw === op.counts) op.res[j] = 'verified';
  }
  if (err) {
    op.code = String(err.code || ''); op.message = String(err.message || '');
    const perAxis = reply && ('applied' in reply || 'not_attempted' in reply || 'uncertain' in reply);
    if (perAxis) { for (const j of reply.not_attempted || []) if (op.res[j] !== 'verified') op.res[j] = 'not_attempted'; }
    else if (reply && !/TIMEOUT|CONNECTION|CANCEL|LEASE_LOST/.test(op.code)) { for (const j of op.joints) op.res[j] = 'not_attempted'; op.refused = msRefusalText(op.code, op.message); }
  }
  op.ready = op.joints.every((j) => op.res[j] === 'verified');
  if (op.ready) { if (MSR.refusal) MSR.refusal.resolved = true; MSR.fails = 0; } else if (!op.refused) MSR.fails++;
  renderMotorSettings();
}
// Restore transaction refusal -> the next action; other refusals keep armd's own diagnostic.
function msRefusalText(code, message) {
  if (code === 'OPERATOR_REQUIRED') return t('ms.locked_hint');
  if (/LEASE/.test(code)) return t('ms.why.lease');
  if (/BUSY/.test(code)) return t('ms.why.busy');
  if (/MOVING|SETTL/.test(code)) return t('ms.why.moving');
  if (/ARMED|TORQUE/.test(code)) return t('ms.why.torque_on');
  if (/REST/.test(code)) return t('ms.why.off_rest');
  if (/STALE|FEEDBACK|PROBE/.test(code)) return t('ms.why.stale');
  if (/FAULT|ESTOP|STOPPED/.test(code)) return t('ms.why.stopped');
  return message || code;
}
function msOnGateAct() {
  const a = msAccess();
  if (a === 'lease') promptTakeControl();
  else if (a === 'torque_on') disableTorque({ fallback: false });
  else if (a === 'off_rest') msdOpen();
  else if (a === 'stopped' && leaseOther() == null) {
    if (opLocked() && clearNeedsOperator()) opRequire('/api/v1/safety/clear_fault', undefined, { retry: true }).then((ok) => { if (ok) clearFault({ directLease: true }); });
    else clearFault({ directLease: true });
  }
}
function msGateActLabel(a) {
  if (a === 'lease') return t('ms.act.lease');
  if (a === 'torque_on') return t('ms.act.torque_off');
  if (a === 'off_rest') return t(msdSaved() ? 'ms.act.continue' : 'ms.act.start');
  if (a === 'stopped' && leaseOther() == null) return t(opLocked() && clearNeedsOperator() ? 'ms.act.clear_locked' : 'ms.act.clear');
  return '';
}

/* ---- render (render.js frame, ~16 Hz; text and state only, so focus is kept) ---- */
function msSetReq(id, ok, txt) { const el = $(id); setText(el, txt); el.classList.toggle('ok', ok); }
function renderMotorSettings() {
  const box = $('ms-banner');
  if (!box) return;
  const live = isLive(), incident = live || S.connLost ? msIncident() : false, op = MSR.op, f = msField();
  const healthyAfterOp = op && op.phase === 'done' && !incident && (op.ready || msHealthy(f));
  if (op && op.phase === 'done' && isOperational()) MSR.op = null; // Enable ran: the receipt is done
  const showReady = !!(healthyAfterOp && !isOperational());
  box.hidden = !(incident || showReady || (op && op.phase === 'pending'));
  if (box.hidden) { MSR.confirm = false; return; }
  const ev = msEvidence();
  if (obsFresh() && ev.rest !== 'unknown') MSR.lastRest = ev.rest;
  const a = msAccess();
  box.classList.toggle('is-ok', showReady);
  setText($('ms-title'), t(showReady ? 'ms.ready' : 'ms.l1'));
  $('ms-safety').hidden = showReady;
  setText($('ms-safety'), msSafetyLine(ev));
  const gate = msGate();
  const opRan = !!(op && op.phase === 'done'); // the result panel then owns the next step (Retry / Enable)
  const next = !showReady && !opRan && !MSR.confirm && !(op && op.phase === 'pending') && (a === 'ready' || a === 'pin');
  $('ms-next').hidden = !next;
  if (next) setText($('ms-next'), t(a === 'pin' ? 'ms.next.unlock' : 'ms.next.restore'));
  const fl = $('ms-flash');
  fl.hidden = showReady || !!op || !(MSR.flashAt && Date.now() - MSR.flashAt < 6000);
  $('ms-reqs').hidden = showReady;
  // met: the state ("At rest"); not met: the requirement ("At rest pose only")
  const rOk = ev.rest === 'in_envelope', tOk = ev.torque === 'off', lOk = S.leaseGeneration != null;
  msSetReq('ms-req-rest', rOk, t(rOk ? 'ms.req.rest_ok' : 'ms.req.rest'));
  msSetReq('ms-req-torque', tOk, t(tOk ? 'ms.req.torque_ok' : 'ms.req.torque'));
  msSetReq('ms-req-pin', !opLocked(), t(!S.auth.enforced ? 'ms.req.no_pin' : opLocked() ? 'ms.req.pin' : 'ms.req.pin_ok'));
  msSetReq('ms-req-lease', lOk, t(lOk ? 'ms.req.lease_ok' : 'ms.req.lease'));
  msSetReq('ms-req-fresh', obsFresh(), t('ms.req.fresh'));
  $('ms-req-fresh').hidden = obsFresh(); // "Waiting for motor feedback" is only a requirement while it is missing
  const pending = !!(op && op.phase === 'pending');
  $('ms-acts').hidden = showReady;
  const rb = $('ms-restore');
  setText(rb, t(a === 'pin' ? 'ms.act.unlock' : 'ms.act.restore'));
  rb.disabled = pending || MSR.confirm || !(a === 'ready' || a === 'pin');
  rb.hidden = opRan; // one primary action: Retry in the result panel replaces Restore
  const gl = msGateActLabel(a), ga = $('ms-gate-act');
  ga.hidden = !gl; if (gl) setText(ga, gl);
  ga.disabled = a === 'lease' ? !!leaseModalOrPending() : a === 'torque_on' ? torqueOffInflight : false;
  const dr = $('ms-drawer-open');
  dr.hidden = showReady || a === 'off_rest' || !(ev.torque === 'unknown' || msdSaved());
  setText(dr, t(msdSaved() ? 'ms.act.continue' : 'ms.act.start'));
  const why = $('ms-why');
  setText(why, showReady ? '' : pending ? t('ms.pending') : msWhy(a));
  why.classList.toggle('is-pending', pending);
  $('ms-pin-help').hidden = showReady || !(a === 'pin' || (gate !== 'unsupported' && opLocked()));
  $('ms-confirm').hidden = !MSR.confirm;
  if (MSR.confirm && a !== 'ready') MSR.confirm = false;
  renderMsResult(op, showReady, a, f);
  const det = $('ms-details');
  setText($('ms-copy'), t(Date.now() - MSR.copiedAt < 2500 ? 'ms.copied' : 'ms.copy'));
  $('ms-copy-fallback').hidden = !MSR.copyFallback;
  if (det.open) setText($('ms-details-pre'), msDetailsText());
}
function renderMsResult(op, showReady, a, f) {
  const res = $('ms-result');
  res.hidden = !op || op.phase !== 'done';
  if (res.hidden) return;
  const unresolved = op.joints.filter((j) => op.res[j] !== 'verified');
  const detectorOn = !!(f && f.last_sample_at_ms != null);
  const verifying = !showReady && !op.refused && unresolved.length && detectorOn && Date.now() - op.doneAt < MS_VERIFY_MS;
  setText($('ms-result-h'), showReady ? '' : verifying ? t('ms.verifying') : op.refused ? op.refused : t('ms.unconfirmed'));
  $('ms-result-h').hidden = showReady;
  op.joints.forEach((j, i) => {
    const li = $('ms-axes').children[i];
    if (!li) return;
    const st = op.res[j];
    li.hidden = verifying && st !== 'verified';
    li.className = 'ms-axis is-' + st;
    setText(li, t(st === 'verified' ? 'ms.ax.ok' : st === 'not_attempted' ? 'ms.ax.na' : 'ms.ax.unk', { j }));
  });
  const j7row = f && Array.isArray(f.rows) ? f.rows.find((r) => r.joint === 7) : null;
  const j7ok = (j7row && j7row.status === 'match') || (f && f.state === 'ok');
  $('ms-j7').hidden = !showReady;
  setText($('ms-j7'), t(j7ok ? 'ms.j7.ok' : 'ms.j7.pending'));
  const sub = $('ms-result-sub');
  const retryable = !showReady && !verifying && !op.refused && unresolved.length > 0;
  setText(sub, showReady ? t('ms.enable_follow') : retryable ? t(MSR.fails >= 2 ? 'ms.repeat' : 'ms.retry_txt', { axes: msAxes(unresolved) }) : '');
  sub.hidden = !sub.textContent;
  const rt = $('ms-retry');
  rt.hidden = showReady || verifying || !(unresolved.length || op.refused);
  rt.disabled = !(a === 'ready' || a === 'pin') || MSR.confirm;
  $('ms-copy-inline').hidden = !(MSR.fails >= 2) || showReady;
}

(() => {
  const ul = $('ms-axes');
  if (!ul) return;
  for (let i = 0; i < 6; i++) { const li = document.createElement('li'); li.className = 'ms-axis'; ul.appendChild(li); }
  $('ms-restore').addEventListener('click', msOnRestore);
  $('ms-retry').addEventListener('click', msOnRestore);
  $('ms-gate-act').addEventListener('click', msOnGateAct);
  $('ms-drawer-open').addEventListener('click', () => msdOpen());
  $('ms-confirm-ok').addEventListener('click', msRun);
  $('ms-confirm-cancel').addEventListener('click', () => { MSR.confirm = false; renderMotorSettings(); $('ms-restore').focus(); });
  $('ms-copy').addEventListener('click', msCopy);
  $('ms-copy-inline').addEventListener('click', msCopy);
  $('ms-details').addEventListener('toggle', () => renderMotorSettings());
})();
