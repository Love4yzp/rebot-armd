/* Motor settings recovery (MOTOR_TIMEOUT_UNSET, p0-spec-r3 "Observation and cockpit state").
   One L1 banner in the safety card opens from observation.motor_settings (state "mismatch") or from an Enable
   refusal with code MOTOR_TIMEOUT_UNSET (the field may be absent). Restore sends one WS command
   /api/v1/calibration/mit_timeout with the backend's six TIMEOUT targets; armd's transaction stays authoritative.
   The banner only advises; the existing lease, PIN, Clear fault, Torque off and held Enable handlers act. */
const MS_PATH = '/api/v1/calibration/mit_timeout';
// Refusals, typed J7 refusals and Restore results live in the incident ledger (shared/core.js); MSR keeps the pending
// Restore, drawer/confirmation input and display caches only.
const MSR = { pending: null, confirm: false, fails: 0, scope: null, version: null, copiedAt: 0, copyFallback: false };
const msField = () => (S.obs && S.obs.motor_settings && typeof S.obs.motor_settings === 'object' ? S.obs.motor_settings : null);
const msObj = (v) => (v && typeof v === 'object' && !Array.isArray(v) ? v : {});
// armd has no idle scan: evidence comes from Enable refusals (mismatch rows) and Restore readbacks. All stamps are
// armd uptime in ms; `ready_to_enable` carries the oldest of the six matching readbacks.
const msUp = (v) => (Number.isSafeInteger(v) && v >= 0 ? v : null);
const msWm = (f) => msObj(f && f.watermark);
const msHealthyAt = (f) => (f && f.state === 'ready_to_enable' ? msUp(msWm(f).oldest_sample_uptime_ms) : null);
const msMismatchAt = (f) => (f && f.state === 'mismatch' ? msUp(msWm(f).last_mismatch_uptime_ms) : null);
// A frame without motor_settings says nothing about the driver generation: the last one seen in this armd run holds.
const msDriverGeneration = () => {
  const w = msField() && msField().watermark;
  return w && Number.isSafeInteger(w.driver_generation) && w.driver_generation >= 0 ? w.driver_generation : LEDGER.gen;
};
const msScope = () => ({ boot: S.bootId || null, epoch: S.epoch ?? S.obs?.epoch_id, driverGeneration: msDriverGeneration() });
const msSameScope = (a, b) => !!(a && b && a.boot === b.boot && a.epoch === b.epoch && a.driverGeneration === b.driverGeneration);
// A Restore request and its result belong to one armd run and driver generation, not to one safety epoch:
// a partial Restore latches a fault and advances the epoch, and the operator must still see its per-axis result.
const msSameRun = (a, b) => !!(a && b && a.boot === b.boot && a.driverGeneration === b.driverGeneration);
// A new boot or driver generation (or a test reset) retires every ledger entry of the old run and the pending Restore.
function msResetScope(scope = msScope()) {
  lgRunChange();
  MSR.pending = null; MSR.fails = 0; MSR.confirm = false; MSR.lastRest = null; MSR.healthyAt = null;
  MSR.scope = scope;
}
// A new epoch discards the confirmation and display caches (the ledger retires epoch-scoped refusals itself).
function msSyncScope(scope = msScope()) {
  if (msSameScope(MSR.scope, scope)) return;
  MSR.confirm = false; MSR.lastRest = null; MSR.healthyAt = null;
  MSR.scope = scope;
}
// Ledger selectors (shared/core.js): the current refusal, typed J7 refusal and Restore result of this banner.
const msRefusal = () => lgLatest((e) => e.kind === 'timeout');
const msJ7Entry = () => lgLatest((e) => e.kind === 'j7');
const msRestoreEntry = () => lgLatest((e) => e.kind === 'restore');
const msOp = () => MSR.pending || (msRestoreEntry() || {}).evidence || null;
// Older armd or test injection of a MOTOR_TIMEOUT_UNSET / ENABLE_FAILED reply through the same reducer.
const msNoteRefusal = (reply) => lgInject(null, reply);
// Ledger evidence of a MOTOR_TIMEOUT_UNSET or typed J7 terminal (validated from the current reply only).
function msEvidenceFor(e, d) {
  if (e.kind === 'j7') return lgJ7(d);
  if (e.kind === 'no_reply') return { joints: d.joints };
  const op = msRestoreEntry();
  return {
    at: new Date(e.received_at).toISOString(), message: String(d.message || d.error || ''), repair: typeof d.repair === 'string' ? d.repair : '',
    action: typeof d.recovery_action === 'string' ? d.recovery_action : '',
    joints: Array.isArray(d.joints) ? d.joints.map(String) : [], expected: msObj(d.expected), observed: msObj(d.observed),
    // Telemetry at or below this stamp predates the refusal (queued frames, an earlier Restore) and cannot retire it.
    floor: Math.max(MSR.healthyAt ?? -1, op?.evidence.retiredAt ?? -1), evidenceAt: null,
  };
}
// A successful Enable verified J7, so the refusal no longer applies once the arm is operational.
const msJ7Refused = () => !!msJ7Entry() && !isOperational();
function msJ7Fault() {
  const f = S.obs && S.obs.fault;
  const m = lgJ7(f && msObj(f.details));
  if (m) return m;
  const j = msJ7Entry();
  return j ? j.evidence : null;
}
async function msFetchVersion() {
  if (MSR.version) return;
  try {
    const d = await (await fetch('/api/v1/safety/describe', { cache: 'no-store' })).json();
    const find = (o, n = 0) => { if (!o || typeof o !== 'object' || n > 4) return null; if (typeof o.armd_version === 'string') return o.armd_version; for (const v of Object.values(o)) { const r = find(v, n + 1); if (r) return r; } return null; };
    MSR.version = find(d);
  } catch (_) {}
}

// armd publishes restore_target only for a complete, uniform J1..J6 profile; anything else fails closed.
function msTarget() {
  const tg = msField() && msField().restore_target;
  if (!tg || !Array.isArray(tg.joints) || tg.joints.length !== 6 || !tg.joints.every((j, i) => j === i + 1)) return null;
  return Number.isSafeInteger(tg.timeout_counts) && tg.timeout_counts > 0 ? { joints: tg.joints.slice(), counts: tg.timeout_counts } : null;
}

// armd's positive-evidence limit (src/supervisor/motor_settings.rs MOTOR_SETTINGS_EVIDENCE_MS): torque and rest
// evidence is unknown once the feedback age armd published with it (motor_settings.sample_age_ms, at send time)
// plus the time since this tab received it exceeds this limit.
const MS_EVIDENCE_MS = 250;
function msSampleAge() {
  const a = msField() && msField().sample_age_ms;
  if (Number.isSafeInteger(a) && a >= 0) return a;
  // Older armd: the observation's oldest fresh per-joint feedback age.
  const ages = Array.isArray(S.obs && S.obs.feedback_age_ms) ? S.obs.feedback_age_ms.filter((x) => Number.isFinite(x) && x <= MS_EVIDENCE_MS) : [];
  return ages.length ? Math.max(...ages) : 0;
}
function msEvFresh() {
  if (!obsFresh() || !S.obs) return false;
  if (S.obs.timestamp !== MSR.evTs) { MSR.evTs = S.obs.timestamp; MSR.evRx = S.obsAt; MSR.evAge = msSampleAge(); }
  return MSR.evAge + Date.now() - MSR.evRx <= MS_EVIDENCE_MS;
}
// The socket is open and observations are not yet stale for the controls, but none arrived within the evidence limit.
const msEvStalled = () => obsFresh() && !msEvFresh();
// rest_placement.failing_check (armd's canonical rest predicate): which check failed, on which joint.
const MS_FAIL_JOINT = new Set(['position', 'velocity', 'support_torque', 'support_load']);
function msRestFailText(fc) {
  if (!fc || typeof fc.check !== 'string') return '';
  if (MS_FAIL_JOINT.has(fc.check)) return Number.isSafeInteger(fc.joint) && fc.joint >= 1 && fc.joint <= 7 ? t('ms.fail.' + fc.check, { j: fc.joint }) : t('ms.fail.other');
  return fc.check === 'total_deviation' || fc.check === 'feedback_unavailable' ? t('ms.fail.' + fc.check) : t('ms.fail.other');
}

// Advisory rest/torque evidence. With observation.motor_settings, rest and torque come only from armd's projection
// (no browser estimate that could disagree); without it (older armd), the schema's resting_pose tolerances.
function msEvidence() {
  const f = msField(), fresh = msEvFresh();
  // `is_torqued=false` is a software command/state projection, not positive hardware-disabled evidence.
  // Manual placement requires the detector's fresh, explicit torque_evidence="off".
  const torque = !fresh ? 'unknown' : f && f.torque_evidence === 'off' ? 'off' : (f && f.torque_evidence === 'on') || (S.obs && S.obs.is_torqued) ? 'on' : 'unknown';
  const joints = [];
  let rest = 'unknown', combined = null, fail = '';
  if (f) {
    const p = msObj(f.rest_placement);
    if (f.rest_placement) for (let i = 0; i < 6; i++) joints.push({ j: i + 1, valid: fresh && !!(p.feedback_valid_mask & (1 << i)), ok: !!(p.in_range_mask & (1 << i)) });
    combined = f.rest_placement ? !!p.combined_in_envelope : null;
    if (fresh) { rest = f.rest_evidence === 'in_envelope' || f.rest_evidence === 'off_rest' ? f.rest_evidence : 'unknown'; fail = rest === 'in_envelope' ? '' : msRestFailText(p.failing_check); }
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
    if (joints.length === 6 && joints.every((x) => x.valid)) rest = joints.every((x) => x.ok) && combined ? 'in_envelope' : 'off_rest';
  }
  // "The arm will not move" only on armd's own fresh evidence: rest_evidence in_envelope and torque_evidence off.
  const stillAtRest = !!(f && fresh && f.rest_evidence === 'in_envelope' && f.torque_evidence === 'off');
  return { torque, rest, joints, combined, fail, fresh, stillAtRest };
}

// Current cockpit telemetry is required to use armd's gate. Ready allows the
// transaction to verify idle motor feedback before it writes.
function msGate() {
  const f = msField();
  if (!f) return 'no_field';
  if (f.restore_gate === 'unsupported' || !msTarget()) return 'unsupported';
  if (isStopped()) return 'stopped';
  if (MSR.pending || S.state === 'Moving' || (S.obs && (S.obs.disable_pending || (S.obs.action && S.obs.action.state === 'running')))) return 'busy';
  if (!obsFresh()) return 'feedback_stale';
  return f.restore_gate;
}
// Then the access order: control lease, operator PIN, confirmation.
function msAccess(g = msGate()) {
  if (g !== 'ready') return g;
  if (leaseOther() != null || S.leaseGeneration == null) return 'lease';
  return opLocked() ? 'pin' : 'ready';
}

// Highest mismatch stamp already answered by a retired refusal: queued frames up to it do not reopen the incident.
const msQuietAt = () => Math.max(-1, ...LEDGER.entries.filter((e) => e.kind === 'timeout' && e.run === LEDGER.run && (e.retired === 'readback' || e.retired === 'receipt' || e.retired === 'replaced')).map((e) => e.evidence.evidenceAt ?? -1));
// Precedence 1: a mismatch or a current refusal (pure: the ledger changes only on events, see msObserve).
function msIncident() {
  const f = isLive() || S.connLost ? msField() : null, rs = msRestoreEntry(), op = rs && rs.evidence;
  if (msJ7Refused() || msRefusal()) return true; // the refusal stays visible before telemetry arrives
  if (!f || f.state !== 'mismatch') return false;
  const at = msMismatchAt(f);
  // Queued telemetry from before this tab's Restore receipt or an answered refusal.
  if (op?.receiptReady && op.retiredAt != null && at != null && at <= op.retiredAt) return false;
  return !(at != null && at <= msQuietAt());
}
// Accepted observation: driver generation, receipt promotion, refusal evidence and retirement, rest-refusal clearing.
function msObserve() {
  const f = msField(), w = f && f.watermark;
  const g = w && Number.isSafeInteger(w.driver_generation) && w.driver_generation >= 0 ? w.driver_generation : null;
  if (g != null) { if (LEDGER.gen != null && g !== LEDGER.gen) msResetScope(); LEDGER.gen = g; }
  const scope = msScope();
  if (isLive() && scope.epoch != null) msSyncScope(scope);
  const healthyAt = msHealthyAt(f), rs = msRestoreEntry(), op = rs && rs.evidence, r = msRefusal();
  if (healthyAt != null) MSR.healthyAt = Math.max(MSR.healthyAt ?? -1, healthyAt);
  // A failed terminal whose rows all verified becomes a receipt only after readbacks taken after it retired, and
  // only when it was dispatched after the latest invalidating refusal.
  if (op && op.terminalVerified && op.terminalFailure && !op.receiptReady && rs.sent_seq > LEDGER.invalidAt
    && msSameRun(op.scope, scope) && healthyAt != null && healthyAt > op.retiredAt) {
    op.receiptReady = true; op.displayPersistent = false;
    lgRetireAll((x) => x.kind === 'timeout' && x.id < rs.sent_seq, 'receipt'); // Restore does not verify J7
  }
  if (f && f.state === 'mismatch') {
    const at = msMismatchAt(f);
    if (r && at != null && at > r.evidence.floor) r.evidence.evidenceAt = Math.max(r.evidence.evidenceAt ?? -1, at);
  } else if (r && healthyAt != null && r.evidence.evidenceAt != null && healthyAt > r.evidence.evidenceAt) {
    lgRetire(r, 'readback'); // six matching readbacks newer than the refusal's own mismatch rows (any client's Restore)
  }
  // A ready receipt ends when the arm is operational (any client's Enable) or newer mismatch rows disagree with it.
  if (op && op.receiptReady && (isOperational() || msFreshDisagreement(op, f))) lgRetire(rs, 'superseded');
  if (op && isLive()) msRestCleared(op, msEvidence());
}

function msSafetyLine(ev, verifies) {
  if (verifies) return t('ms.safe.verify');
  if (!ev.fresh) return t(ev.rest === 'in_envelope' || (MSR.lastRest === 'in_envelope') ? 'ms.safe.stale' : 'ms.safe.unconfirmed');
  if (ev.torque === 'on') return t('ms.safe.holding');
  if (ev.torque === 'off') return t(ev.stillAtRest ? 'ms.safe.off_rest' : 'ms.safe.off');
  return t('ms.safe.unconfirmed');
}
const MS_WHY = { no_field: 'ms.why.no_field', unsupported: 'ms.why.unsupported', busy: 'ms.why.busy', feedback_stale: 'ms.why.stale', off_rest: 'ms.why.off_rest', torque_on: 'ms.why.torque_on', lease: 'ms.why.lease' };
function msWhy(a) {
  if (a === 'stopped') return msJ7Fault() && leaseOther() == null ? t('ms.j7.fault') : t(leaseOther() == null ? 'ms.why.stopped' : 'ms.why.stopped_na');
  if (a === 'pin') return t('ms.locked_hint');
  if (a === 'off_rest') { const fx = msEvidence().fail; if (fx) return t('ms.why.off_rest_check', { why: fx }); }
  if (a === 'settling') {
    const fc = msObj(msObj(msField()).rest_placement).failing_check, j = fc && fc.joint;
    return Number.isSafeInteger(j) && j >= 1 && j <= 7 ? t('ms.why.settling', { j }) : t('ms.why.settling_any');
  }
  return MS_WHY[a] ? t(MS_WHY[a]) : '';
}
const msAxes = (list) => list.map((j) => 'J' + j).join(', ');

function msDetailsText() {
  const r = (msRefusal() || {}).evidence, op = msOp(), j7 = msJ7Fault();
  const lines = ['code: MOTOR_TIMEOUT_UNSET'];
  if (r) {
    lines.push('message: ' + (r.message || '-'), 'repair: ' + (r.repair || '-'), 'recovery_action: ' + (r.action || '-'), 'time (browser): ' + r.at);
    for (const j of r.joints) lines.push(`${j}: observed ${r.observed[j] ?? '?'}, expected ${r.expected[j] ?? '?'}`);
  }
  const f = msField();
  lines.push('motor_settings: ' + (f ? JSON.stringify(f) : 'absent (this armd does not publish it)'));
  if (op) lines.push(`restore #${(msRestoreEntry() || {}).id ?? '-'}: ${op.phase}, timeout_counts ${op.counts}, ` + op.joints.map((j) => `J${j}=${op.res[j] || 'pending'}`).join(' ') + (op.code ? `, ${op.code}: ${op.message}` : ''));
  if (j7) lines.push(`ENABLE_FAILED ctrl_mode_readback_mismatch: J${j7.joint} expected ${j7.expected}, observed ${j7.observed}`);
  lines.push('armd: ' + (MSR.version || 'unknown') + ', boot ' + (S.bootId || '-') + ', epoch ' + (S.obs ? S.obs.epoch_id : '-') + ', profile ' + (S.profileId || '-'));
  return lines.join('\n');
}
function msrCopy() {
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
function msOnRestore(e) {
  const a = msAccess();
  if (e && e.currentTarget && e.currentTarget.id === 'ms-restore' && (a === 'no_field' || a === 'unsupported')) { msrCopy(); return; }
  const openConfirm = () => {
    if (msAccess() !== 'ready') return;
    MSR.confirm = true;
    renderMotorSettings();
    $('ms-confirm-ok').focus();
  };
  if (a === 'pin') {
    const scope = msScope();
    opRequire(MS_PATH, null, { retry: false }).then((ok) => {
      if (ok && msSameScope(scope, msScope())) openConfirm();
    });
    return;
  }
  if (a === 'ready') openConfirm();
}
async function msRun() {
  if (!MSR.confirm) return;
  MSR.confirm = false;
  const tg = msTarget();
  const requestUptime = Math.floor(S.obs?.timestamp * 1000); // armd uptime of the newest observation before the request
  if (msAccess() !== 'ready' || !tg || !Number.isSafeInteger(requestUptime) || requestUptime < 0) { renderMotorSettings(); return; }
  const op = {
    scope: msScope(), phase: 'pending', joints: tg.joints, counts: tg.counts, res: {}, code: '', message: '', refused: '', nextGate: '', doneAt: 0,
    requestUptime, retiredAt: null, terminalVerified: false, terminalFailure: false, rowsVerified: false, receiptReady: false, displayPersistent: false,
  };
  lgRetireAll((e) => e.kind === 'restore', 'retry'); // Retry ends the previous result's rows
  MSR.pending = op;
  renderMotorSettings();
  // The ledger reduces the terminal (msRestoreResult) before this promise settles; nothing is presented here.
  try { await commandRPC(MS_PATH, { joints: tg.joints, timeout_counts: tg.counts, dry_run: false }, false, 15000, { keepAcrossEpoch: true, ledger: 'restore', op }); } catch (_) {}
  if (MSR.pending === op) MSR.pending = null;
  renderMotorSettings();
}
// Restore terminal -> result evidence (ledger owner motor_settings), or null for an old-run or obsolete terminal.
function msRestoreResult(req, reply, err) {
  const op = req.op;
  if (!op || MSR.pending !== op) return null;
  MSR.pending = null;
  // An old-run reply never becomes a receipt; the watermark below binds the terminal to the request's epoch.
  if (!msSameRun(op.scope, msScope())) return null;
  reply = reply || (err && err.reply);
  const rw = reply && reply.restore_watermark;
  const validWatermark = rw && Number.isSafeInteger(rw.epoch_id) && Number.isSafeInteger(rw.driver_generation)
    && Number.isSafeInteger(rw.retired_uptime_ms) && rw.retired_uptime_ms >= op.requestUptime
    && rw.epoch_id === op.scope.epoch && op.scope.driverGeneration != null && rw.driver_generation === op.scope.driverGeneration;
  // A request-correlated rest denial without per-axis results is a no-write refusal.
  const restDenied = err?.code === 'ARM_NOT_AT_RESTING_POSE' && !rw && !reply?.commissioning
    && msSameScope(op.scope, msScope());
  op.phase = 'done'; op.doneAt = Date.now();
  for (const j of op.joints) op.res[j] = 'unconfirmed';
  if (!validWatermark && !restDenied) {
    op.code = 'RESTORE_WATERMARK_UNVERIFIED';
    op.message = t('ms.watermark_unverified'); op.refused = op.message; op.displayPersistent = true;
    return op;
  }
  op.terminalVerified = !!validWatermark; op.retiredAt = rw?.retired_uptime_ms ?? null; op.terminalFailure = !!err;
  const rows = reply && Array.isArray(reply.commissioning) ? reply.commissioning : null;
  let strictRows = !!rows, invalidRow = false;
  const seen = new Set();
  for (const c of rows || []) {
    const rb = c && c.readback, j = rb && rb.joint, raw = rb && rb.timeout_raw;
    if (!Number.isSafeInteger(j) || !op.joints.includes(j) || seen.has(j) || !Number.isSafeInteger(raw) || raw <= 0 || raw !== op.counts) { invalidRow = true; continue; }
    seen.add(j); op.res[j] = 'verified';
  }
  if (invalidRow) { strictRows = false; for (const j of op.joints) op.res[j] = 'unconfirmed'; }
  op.rowsVerified = strictRows && seen.size === op.joints.length && op.joints.every((j) => op.res[j] === 'verified');
  if (err) {
    op.code = String(err.code || ''); op.message = String(err.message || '');
    const perAxis = reply && ('applied' in reply || 'not_attempted' in reply || 'uncertain' in reply);
    if (perAxis) { for (const j of reply.not_attempted || []) if (op.res[j] !== 'verified') op.res[j] = 'not_attempted'; }
    // A pre-send refusal names the next action. A failure after rows were read back (MIT_TIMEOUT_FAILED,
    // or any reply carrying readback rows) leaves the per-axis result unconfirmed instead.
    else if (reply && !(rows && rows.length) && !/COMMAND_TIMEOUT|MIT_TIMEOUT_FAILED|CONNECTION|CANCEL|LEASE_LOST/.test(op.code)) {
      for (const j of op.joints) op.res[j] = 'not_attempted';
      // armd's rest check is authoritative: the drawer (or fresh evidence that the arm went back to rest) clears it.
      op.nextGate = /REST/.test(op.code) ? 'off_rest' : '';
      op.refused = msRefusalText(op.code, op.message);
    }
  }
  // A refusal received after this Restore was dispatched makes its receipt obsolete: it never becomes Ready.
  if (!err && op.rowsVerified && req.sent_seq < LEDGER.invalidAt) return null;
  op.receiptReady = !op.terminalFailure && op.rowsVerified;
  op.displayPersistent = !op.receiptReady;
  if (op.receiptReady) MSR.fails = 0; else if (!op.refused) MSR.fails++;
  return op;
}
// Restore transaction refusal -> the next action; other refusals keep armd's own diagnostic.
function msRefusalText(code, message) {
  if (code === 'OPERATOR_REQUIRED') return t('ms.locked_hint');
  if (/LEASE/.test(code)) return t('ms.why.lease');
  if (/BUSY/.test(code)) return t('ms.why.busy');
  if (/MOVING|SETTL/.test(code)) return t('ms.why.moving');
  if (/ARMED|TORQUE/.test(code)) return t('ms.why.torque_on');
  if (code === 'ARM_NOT_AT_RESTING_POSE') return message || t('ms.why.stale');
  if (/REST/.test(code)) return t('ms.why.off_rest');
  if (/STALE|FEEDBACK|PROBE/.test(code)) return t('ms.why.stale');
  if (/FAULT|ESTOP|STOPPED/.test(code)) return t('ms.why.stopped');
  return message || code;
}
// The banner's secondary action: label, enabled state and click handler come from this one computation, made once
// per render (the click runs the action the operator saw).
function msGateAction(gate) {
  if (gate === 'lease' || (gate === 'stopped' && leaseOther() != null)) {
    const other = leaseOther() != null; // another client holds control: the cockpit's confirmed takeover
    return { key: 'lease', label: t('ms.act.lease'), disabled: !!leaseModalOrPending() || !obsFresh(), run: other ? openPreemptModal : promptTakeControl };
  }
  if (gate === 'torque_on') return { key: 'torque_on', label: t('ms.act.torque_off'), disabled: !!torqueOffInflight, run: () => disableTorque({ fallback: false }) };
  if (gate === 'off_rest') return { key: 'off_rest', label: t(msdSaved() ? 'ms.act.continue' : 'ms.act.start'), disabled: false, run: () => msdOpen() };
  if (gate === 'stopped') {
    const locked = opLocked() && clearNeedsOperator();
    return { key: 'stopped', label: t(locked ? 'ms.act.clear_locked' : 'ms.act.clear'), disabled: false,
      run: locked ? () => opRequire('/api/v1/safety/clear_fault', undefined, { retry: true }).then((ok) => { if (ok) clearFault({ directLease: true }); }) : () => clearFault({ directLease: true }) };
  }
  return null;
}
function msOnGateAct(e) {
  const act = MSR.gateAction;
  if (act && !(e && e.currentTarget && e.currentTarget.disabled)) act.run();
}

const msFreshDisagreement = (op, f) => {
  const at = msMismatchAt(f);
  return f?.state === 'mismatch' && op.retiredAt != null && at != null && at > op.retiredAt
    && msSameScope(op.scope, msScope());
};

// After a rest refusal: finishing the drawer, or fresh evidence that the arm left and came back to rest, offers Retry.
function msRestCleared(op, ev) {
  if (!op || op.phase !== 'done' || op.nextGate !== 'off_rest') return;
  if (ev.rest === 'off_rest') op.restSeenOff = true;
  if (op.restFinished || (op.restSeenOff && ev.rest === 'in_envelope' && msGate() !== 'off_rest')) { op.nextGate = ''; op.refused = ''; }
}
function msDrawerFinished() { const op = msOp(); if (op && op.nextGate === 'off_rest') { op.restFinished = true; msRestCleared(op, msEvidence()); } renderMotorSettings(); }

/* ---- render (render.js frame, ~16 Hz; text and state only, so focus is kept) ---- */
function msSetReq(id, ok, txt) { const el = $(id); setText(el, txt); el.classList.toggle('ok', ok); }
function renderMotorSettings() {
  const box = $('ms-banner');
  if (!box) return;
  // Pure projection of the ledger (refusal, typed J7 refusal, Restore result) and the latest observation.
  const incident = msIncident(), f = msField(), op = msOp(), rs = msRestoreEntry();
  const noReply = (isLive() || S.connLost) && lgLatest((e) => e.kind === 'no_reply');
  const noReplyBanner = $('ms-no-reply');
  noReplyBanner.hidden = !noReply;
  noReplyBanner.dataset.incident = noReply ? noReply.id : '';
  if (noReply) setText(noReplyBanner, formatMotorNoReply(noReply.evidence) + ' ' + t('ec.motor_no_reply'));
  const showReady = !!(op && op.phase === 'done' && op.receiptReady && !isOperational());
  box.hidden = !(incident || showReady || (op && (op.phase === 'pending' || op.displayPersistent)));
  if (box.hidden) { MSR.confirm = false; return; }
  if (!MSR.version) msFetchVersion();
  // Presentations: a TIMEOUT refusal owns the title; a typed J7 refusal owns the J7 guidance line (also next to a receipt).
  const owned = showReady ? null : msRefusal(), j7 = msJ7Refused() ? msJ7Entry() : null;
  $('ms-title').dataset.incident = owned ? owned.id : '';
  $('ms-next').dataset.incident = j7 ? j7.id : '';
  $('ms-result').dataset.incident = rs && op === rs.evidence ? rs.id : '';
  const ev = msEvidence();
  if (obsFresh() && ev.rest !== 'unknown') MSR.lastRest = ev.rest;
  const gate = msGate();
  const a = msAccess(gate);
  const pending = !!(op && op.phase === 'pending');
  const verifies = (gate === 'ready' && !op?.nextGate) || (gate === 'busy' && pending && obsFresh()
    && (f?.restore_gate === 'ready' || f?.restore_gate === 'busy'));
  // A receipt is "ready to enable" only without an active fault and with control held by this tab.
  const readyBlock = !showReady ? '' : isStopped() ? 'stopped' : leaseOther() != null || S.leaseGeneration == null ? 'lease' : '';
  // Live settling outranks a saved rest refusal (op.nextGate): wait, no "Start recovery" and no drawer.
  const actionGate = a === 'settling' ? a : op && op.phase === 'done' && op.nextGate ? op.nextGate : showReady ? readyBlock : a;
  const noRestore = a === 'no_field' || a === 'unsupported';
  box.classList.toggle('is-ok', showReady && !readyBlock);
  setText($('ms-title'), t(showReady ? (readyBlock ? 'ms.restored' : 'ms.ready') : 'ms.l1'));
  $('ms-safety').hidden = showReady;
  setText($('ms-safety'), msSafetyLine(ev, verifies));
  const opRan = !!(op && op.phase === 'done'); // the result panel then owns the next step (Retry / Enable)
  const next = !showReady && !opRan && !MSR.confirm && !(op && op.phase === 'pending') && (a === 'ready' || a === 'pin');
  $('ms-next').hidden = !next;
  if (next) setText($('ms-next'), t(a === 'pin' ? 'ms.next.unlock' : 'ms.next.restore'));
  // A current typed J7 refusal: the next step is the Gripper (J7) guidance.
  if (j7) {
    $('ms-next').hidden = false; setText($('ms-next'), t('ms.j7.fault'));
  }
  const fl = $('ms-flash');
  const nr = msRefusal(); // L3 "Enable did not run." for 6 s after an Enable (or REST) refusal, next to its reason
  fl.hidden = showReady || !!op || !(nr && owned === nr && nr.source_control && Date.now() - nr.received_at < 6000);
  if (!fl.hidden) setText(fl, t('ms.enable_not_run'));
  $('ms-reqs').hidden = showReady || noRestore;
  const rOk = !verifies && ev.rest === 'in_envelope', tOk = !verifies && ev.torque === 'off', lOk = S.leaseGeneration != null;
  msSetReq('ms-req-rest', rOk, t(verifies ? 'ms.req.verify_rest' : rOk ? 'ms.req.rest_ok' : 'ms.req.rest'));
  msSetReq('ms-req-torque', tOk, t(verifies ? 'ms.req.verify_torque' : tOk ? 'ms.req.torque_ok' : 'ms.req.torque'));
  msSetReq('ms-req-pin', !opLocked(), t(!S.auth.enforced ? 'ms.req.no_pin' : opLocked() ? 'ms.req.pin' : 'ms.req.pin_ok'));
  msSetReq('ms-req-lease', lOk, t(lOk ? 'ms.req.lease_ok' : 'ms.req.lease'));
  msSetReq('ms-req-fresh', obsFresh(), t('ms.req.fresh'));
  $('ms-req-fresh').hidden = obsFresh(); // "Waiting for motor feedback" is only a requirement while it is missing
  $('ms-acts').hidden = showReady && !actionGate;
  const rb = $('ms-restore');
  // Without a restore target the primary action copies the technical details instead of staying disabled.
  setText(rb, t(noRestore ? 'ms.copy_details' : a === 'pin' ? 'ms.act.unlock' : 'ms.act.restore'));
  rb.disabled = !noRestore && (pending || MSR.confirm || !(a === 'ready' || a === 'pin'));
  rb.hidden = opRan; // one primary action: Retry replaces Restore
  const act = msGateAction(actionGate), ga = $('ms-gate-act');
  MSR.gateAction = act;
  ga.hidden = !act; if (act) { setText(ga, act.label); ga.disabled = act.disabled; }
  const dr = $('ms-drawer-open');
  dr.hidden = showReady || noRestore || a === 'off_rest' || a === 'settling' || !(ev.torque === 'unknown' || msdSaved());
  setText(dr, t(msdSaved() ? 'ms.act.continue' : 'ms.act.start'));
  const why = $('ms-why');
  // With a receipt, the result panel states the blocking reason once (#ms-result-sub).
  setText(why, showReady ? '' : pending ? t('ms.pending') : msWhy(actionGate));
  why.classList.toggle('is-pending', pending);
  $('ms-pin-help').hidden = showReady || !(a === 'pin' || (gate !== 'unsupported' && opLocked()));
  if (MSR.confirm && a !== 'ready') MSR.confirm = false;
  $('ms-confirm').hidden = !MSR.confirm;
  renderMsResult(op, showReady, a, f, readyBlock);
  const det = $('ms-details');
  setText($('ms-copy'), t(Date.now() - MSR.copiedAt < 2500 ? 'ms.copied' : 'ms.copy'));
  $('ms-copy-fallback').hidden = !MSR.copyFallback;
  if (det.open) setText($('ms-details-pre'), msDetailsText());
  $('ms-copy-inline').hidden = !(MSR.fails >= 2) || showReady;
}
function renderMsResult(op, showReady, a, f, readyBlock) {
  const res = $('ms-result');
  res.hidden = !op || op.phase !== 'done';
  if (res.hidden) return;
  const unresolved = op.joints.filter((j) => op.res[j] !== 'verified');
  // A rest refusal's saved "Start recovery" instruction yields to live settling evidence.
  const refused = op.refused && op.nextGate && a === 'settling' ? msWhy('settling') : op.refused;
  setText($('ms-result-h'), showReady ? '' : refused ? refused : t('ms.unconfirmed'));
  $('ms-result-h').hidden = showReady;
  for (const li of $('ms-axes').children) li.hidden = true;
  op.joints.forEach((j, i) => {
    const li = $('ms-axes').children[i];
    if (!li) return;
    const st = op.res[j];
    li.hidden = false;
    li.className = 'ms-axis is-' + st;
    setText(li, t(st === 'verified' ? 'ms.ax.ok' : st === 'not_attempted' ? 'ms.ax.na' : 'ms.ax.unk', { j }));
  });
  const j7row = f && Array.isArray(f.rows) ? f.rows.find((r) => r.joint === 7) : null;
  const j7ok = (j7row && j7row.status === 'match') || (f && f.state === 'ok');
  $('ms-j7').hidden = !showReady;
  setText($('ms-j7'), t(j7ok ? 'ms.j7.ok' : 'ms.j7.pending'));
  const sub = $('ms-result-sub');
  const retryable = !showReady && !op.refused && unresolved.length > 0;
  const restRetry = unresolved.every((j) => op.res[j] === 'not_attempted') && op.code === 'ARM_NOT_AT_RESTING_POSE';
  setText(sub, showReady ? (readyBlock ? msWhy(readyBlock) : t('ms.enable_follow')) : retryable ? (restRetry ? t('ms.retry_rest') : t(MSR.fails >= 2 ? 'ms.repeat' : 'ms.retry_txt', { axes: msAxes(unresolved) })) : '');
  sub.hidden = !sub.textContent;
  const rt = $('ms-retry');
  rt.hidden = showReady || !!op.nextGate || !(unresolved.length || op.refused);
  rt.disabled = !(a === 'ready' || a === 'pin') || MSR.confirm;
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
  $('ms-copy').addEventListener('click', msrCopy);
  $('ms-copy-inline').addEventListener('click', msrCopy);
  $('ms-details').addEventListener('toggle', () => renderMotorSettings());
})();
