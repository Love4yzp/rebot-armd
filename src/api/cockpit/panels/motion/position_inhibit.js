/* Feetech per-axis position latch (T2 milestone B, t2-authority-spec-r4 §3 "Recovery Enable and user copy").
   One L1 banner in the safety card opens from observation.position_inhibits (FEETECH_POSITION_INHIBITED),
   observation.isolated_axes (silent servo excluded from holding) or a refused recovery Enable / Turn torque off.
   Recovery Enable is the ordinary leased WS torque command {enable: true}; armd's recovery gate decides.
   Authority: the owner's `recovery_ready` (rest, confirmed disarm, clear live status) is the only "ready" signal; the
   browser's rest estimate is a labelled hint that only picks which next step to offer. Motor evidence older than
   PI_FRESH_MS is unknown. The banner never sends an axis mask, never retries and never writes torque to clear a sticky
   status bit. Layout and components follow the motor-settings banner (feat/msr-cockpit motor_settings.js). */
const PI_PATH = '/api/v1/torque';
const PI_FRESH_MS = 250;
const PI_CODES = new Set(['FEETECH_POSITION_INHIBITED', 'FEETECH_POSITION_INHIBITED_DISARM_REQUIRED', 'FEETECH_POSITION_INHIBITED_REST_REQUIRED',
  'FEETECH_POSITION_INHIBITED_BLOCKING_STATUS', 'FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED', 'FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED']);
const PI_SUBKIND = { FEETECH_POSITION_INHIBITED_DISARM_REQUIRED: 'disarm_and_rest_required', FEETECH_POSITION_INHIBITED_REST_REQUIRED: 'rest_required',
  FEETECH_POSITION_INHIBITED_BLOCKING_STATUS: 'blocking_live_status', FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED: 'caller_not_authorized',
  FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED: 'recovery_unconfirmed' };
// Feetech status byte (src/driver/bus_servo/feetech/codec.rs feetech_error_name_into).
const PI_BITS = [[0x01, 'volt'], [0x02, 'sensor'], [0x04, 'heat'], [0x08, 'current'], [0x20, 'load']];
const PIX = { refusal: null, pending: false, isoSeen: null, inhSeen: null, notice: null, copiedAt: 0, steps: [false, false, false, false, false],
  open: false, version: null, lastP: null, lastIso: null, act: null };
const piInhObs = () => { const p = S.obs && S.obs.position_inhibits; return p && Array.isArray(p.entries) && p.entries.length ? p : null; };
const piIsoObs = () => { const a = S.obs && S.obs.isolated_axes; return Array.isArray(a) && a.length ? a : null; };
// While telemetry is lost the last latch stays on screen (with "cannot confirm" guidance), never a silent hide.
const piInh = () => (isLive() ? piInhObs() : PIX.lastP);
const piIso = () => (isLive() ? piIsoObs() : PIX.lastIso);
const piJ = (e) => 'J' + (Number(e.joint) + 1);
const piList = (arr) => arr.map(piJ).join(', ');
const piBitNames = (bits) => PI_BITS.filter(([m]) => bits & m).map(([, k]) => t('pi.bit.' + k));
const piHex = (b) => '0x' + (Number(b) || 0).toString(16).toUpperCase().padStart(2, '0');
const piKey = (p) => (p ? p.entries.map((e) => `${e.joint}:${e.reason}:${e.triggering_release}`).join('|') : '');
const piBit = (mask, j) => j < 53 && Math.floor((Number(mask) || 0) / 2 ** j) % 2 === 1;

// Motor evidence is current only when time since the frame arrived plus the oldest joint sample age in it is at most
// PI_FRESH_MS. Missing or empty sample ages are unknown, not fresh.
function piEvidenceAge() {
  if (!obsFresh() || !S.obs || S.obs.feedback_valid === false) return Infinity;
  const fa = S.obs.feedback_age_ms;
  if (!Array.isArray(fa) || fa.length < (S.dof || 1) || !fa.every((a) => Number.isFinite(a) && a >= 0)) return Infinity;
  return Math.max(0, Date.now() - S.obsAt) + Math.max(...fa);
}
const piFresh = () => piEvidenceAge() <= PI_FRESH_MS;

// Blocking live status: armd's mask on the observation, or a current blocking_live_status refusal (armd's egress re-read
// can find a bit the published mask does not show; an empty joint list still blocks). A refusal stops applying only on
// new owner evidence: the published mask changed after it, or a later Enable / the latch clearing.
const piMask = () => { const p = piInh(); return p ? Number(p.blocking_live_status_mask) || 0 : 0; };
// An egress-re-read refusal never outranks newer owner evidence: once the owner reports not-ready and then
// recovery_ready again after the refusal (power cycle), a retry is offered.
function piRefusalBlocks() {
  const r = PIX.refusal;
  if (!r || r.kind !== 'blocking_live_status') return false;
  // Power loss or a telemetry gap (only invalid/stale feedback) counts as "not ready" after the refusal.
  if (!piFresh()) r.sawNotReady = true;
  const p = piFresh() ? piInhObs() : null;
  if (p) {
    if (piMask() !== r.maskAt) r.stale = true;
    if (p.recovery_ready !== true) r.sawNotReady = true;
    else if (r.sawNotReady) r.stale = true;
  }
  return !r.stale;
}
// A refusal belongs to one safety epoch and one latch: a new epoch or a different latch drops it.
function piSyncRefusal() {
  const r = PIX.refusal;
  if (!r || !isLive() || !S.obs) return;
  const p = piInhObs();
  if ((r.epoch != null && S.obs.epoch_id !== r.epoch) || (r.latch && p && piKey(p) !== r.latch)) PIX.refusal = null;
  else piRefusalBlocks(); // track owner evidence every frame, also while another gate is shown
}
function piBlocked() {
  const p = piInh(), mask = piMask();
  const rows = p ? p.entries.filter((e) => piBit(mask, e.joint)) : [];
  if (rows.length) return { blocked: true, rows };
  if (piRefusalBlocks()) return { blocked: true, rows: PIX.refusal.blocking };
  return { blocked: false, rows: [] };
}

function piSetRefusal(r) {
  PIX.refusal = Object.assign({ at: new Date().toISOString(), blocking: [], raw: {}, maskAt: piMask(), stale: false, sawNotReady: false,
    latch: piKey(piInhObs()), epoch: S.obs ? S.obs.epoch_id : null }, r);
  piFetchVersion();
}
// No reply (timeout, connection loss): the outcome is unknown, never reported as refused or applied.
const piUnknownOutcome = (err) => !!err && (err.code === 'COMMAND_TIMEOUT' || (!err.status && !err.reply));
// A FEETECH_POSITION_INHIBITED* refusal (WS command_reject, details flattened into the reply), or a busy/fault refusal
// while a latch or a refusal is on screen, but the busy/fault codes only for an Enable this banner issued (`own`):
// refusals of the main Enable keep the main control's path. Returns true when the banner owns the message.
function piNoteRefusal(err, own = false) {
  const r = (err && err.reply) || {};
  const code = String(r.code || (err && err.code) || '');
  if (!PI_CODES.has(code) && !(own && (piInh() || PIX.refusal) && /^(DRIVER_BUSY|MOTION_BUSY|FAULT_ACTIVE|ESTOP_ACTIVE)$/.test(code))) return false;
  piSetRefusal({
    code, kind: typeof r.refusal_kind === 'string' ? r.refusal_kind : PI_SUBKIND[code] || code.toLowerCase(),
    message: String(r.message || (err && err.message) || ''),
    blocking: Array.isArray(r.blocking_live_joints) ? r.blocking_live_joints : [],
    inhibits: Array.isArray(r.inhibits) ? r.inhibits : [], joints: Array.isArray(r.joints) ? r.joints.map(String) : [],
    // Identity of the refused latch from the reply itself, so a refusal received before the first latch observation
    // is still compared with the latch that observation shows.
    latch: Array.isArray(r.inhibits) && r.inhibits.length ? piKey({ entries: r.inhibits }) : piKey(piInhObs()),
    raw: { refusal_kind: r.refusal_kind, joints: r.joints, inhibits: r.inhibits, blocking_live_joints: r.blocking_live_joints, prerequisites: r.prerequisites, recovery_action: r.recovery_action },
  });
  return true;
}
// A successful Enable from any control ends the refusal it answered.
function piEnableOk() { PIX.refusal = null; }
async function piFetchVersion() {
  if (PIX.version) return;
  try { const d = await (await fetch('/api/v1/safety/describe', { cache: 'no-store' })).json(); PIX.version = (d && (d.armd_version || (d.software && d.software.armd_version))) || null; } catch (_) {}
}

// Browser rest estimate from the profile's resting_pose angle tolerances. A hint only: armd's rest gate also checks
// velocity and support load, and only `recovery_ready` says the arm is ready.
function piRestHint() {
  if (!piFresh() || !Array.isArray(S.rest) || !Array.isArray(S.restTol)) return { state: 'unknown', off: [] };
  const off = [];
  for (let i = 0; i < S.restTol.length; i++) {
    const d = Math.abs(S.obs.positions[i] - S.rest[i]);
    if (!(d <= S.restTol[i])) off.push({ joint: i, dev: d });
  }
  return { state: off.length ? 'off_rest' : 'at_rest', off };
}

// The one action computation: the banner renders its label from it and a click acts only while it is unchanged.
// Order: pending, refusal without latch evidence, stale evidence, stopped, busy, lease, blocking, owner-ready (pin/ready),
// torque on (hint at rest -> Turn torque off, else on-site), not confirmed by the owner (on-site).
function piAction() {
  const p = piInh(), key = piKey(p) + '#' + (PIX.refusal ? PIX.refusal.at : '');
  const g = (gate) => ({ gate, key });
  if (PIX.pending) return g('pending');
  if (!piFresh()) return g('stale');
  if (!piInhObs()) return g('noobs');
  if (isStopped()) return g('stopped');
  if (S.state === 'Moving' || S.obs.disable_pending || (S.obs.action && S.obs.action.state === 'running')) return g('busy');
  if (leaseOther() != null) return g('lease');
  if (piBlocked().blocked) return g('blocking');
  if (p.recovery_ready === true && !S.obs.is_torqued) return g(opLocked() ? 'pin' : 'ready');
  if (p.not_ready_reason === 'settling') return g('settling');
  if (p.not_ready_reason === 'evidence_pending') return g('evidence');
  if (p.not_ready_reason === 'feedback_stale') return g('stale');
  if (p.not_ready_reason === 'busy') return g('busy');
  if (S.obs.is_torqued) {
    const refusedOff = PIX.refusal && PIX.refusal.kind === 'torque_off_refused';
    // After a refused Turn torque off armd has said the arm is not at rest: on-site recovery, no second torque-off offer.
    return g(refusedOff ? 'not_ready' : piRestHint().state === 'at_rest' ? 'torque_on' : 'off_rest');
  }
  return g(p.not_ready_reason === 'off_rest' ? 'off_rest' : 'not_ready');
}
const PI_ONSITE = new Set(['stale', 'noobs', 'blocking', 'off_rest', 'not_ready']);
const PI_NO_ONSITE = new Set(['settling', 'evidence', 'pending']);
const PI_GATE_LABEL = { lease: 'pi.act.lease', torque_on: 'pi.act.torque_off', stopped: 'pi.act.clear', pin: 'pi.act.unlock' };
function piOnGate() {
  const a = piAction();
  if (!PIX.act || a.gate !== PIX.act.gate || a.key !== PIX.act.key || !PI_GATE_LABEL[a.gate]) { renderPositionInhibit(); return; }
  if (a.gate === 'lease') promptTakeControl();
  else if (a.gate === 'torque_on') piTorqueOff();
  else if (a.gate === 'stopped') clearFault({ directLease: true });
  else if (a.gate === 'pin') opRequire(PI_PATH, null, { retry: false });
}

// Safety line: only what the evidence supports. Positive claims need fresh motor evidence plus the owner's recovery_ready
// (at rest, torque off) or a SAFE-HOLD report naming held joints; inhibited and isolated joints are never "held".
function piSafetyLine(p, iso) {
  const none = t('pi.safe.unconfirmed');
  if (!piFresh()) return none;
  if (p && p.recovery_ready === true && !S.obs.is_torqued) return t('pi.safe.rest_off');
  if (p && p.not_ready_reason === 'settling' && !S.obs.is_torqued) return t('pi.safe.settling');
  const sh = S.obs.safe_hold;
  if (!sh || sh.holding_unconfirmed || !S.obs.is_torqued) return none;
  const excluded = new Set([...(p ? p.entries : []), ...(iso || [])].map((e) => Number(e.joint)));
  const all = [...Array(S.dof || 0).keys()].map((joint) => ({ joint }));
  const held = all.filter((e) => piBit(sh.held_axis_mask, e.joint) && !excluded.has(e.joint));
  if (!held.length) return none;
  return t('pi.safe.held', { held: piList(held), unheld: piList(all.filter((e) => !held.includes(e))) });
}
function piCause(e) {
  const names = piBitNames(e.latched_status_bits | 0);
  if (e.reason === 'adverse_status' && names.length) return t('pi.cause.status', { j: piJ(e), what: names.join(t('pi.sep')) });
  return t(e.reason === 'torque_off' ? 'pi.cause.torque_off' : 'pi.cause.status_unknown', { j: piJ(e) });
}
const PI_WHY = { pending: 'pi.pending', stopped: 'pi.why.stopped', busy: 'pi.why.busy', stale: 'pi.why.stale', noobs: 'pi.why.noobs', lease: 'pi.why.lease',
  blocking: 'pi.why.blocking', torque_on: 'pi.why.torque_on', off_rest: 'pi.why.off_rest', not_ready: 'pi.why.not_ready', pin: 'pi.why.pin' };
const piJoint = (j) => (Number.isInteger(j) ? 'J' + (j + 1) : null);
// Owner reasons in cause-neutral words: settling = moving, evidence_pending = waiting for readings, off_rest names the joint.
const piWaitText = (gate) => {
  const p = piInh();
  if (gate === 'evidence') return t('pi.wait.evidence');
  const j = p && piJoint(p.settling_joint);
  return j ? t('pi.wait.settling', { j }) : t('pi.wait.settling_arm');
};
const piOffRestText = () => { const p = piInh(), j = p && p.not_ready_reason === 'off_rest' && piJoint(p.off_rest_joint); return j ? t('pi.why.off_rest_j', { j }) : t('pi.why.off_rest'); };
function piRefusalText(r) {
  switch (r.kind) {
    case 'blocking_live_status': {
      const raw = r.blocking.map((b) => t('pi.ref.blocking_row', { j: piJ(b), id: b.motor_id, bits: piHex(b.live_status_bits), what: piBitNames(b.live_status_bits | 0).join(t('pi.sep')) || '-' }));
      return raw.length ? raw.join(' ') : t('pi.l1.blocking', { joints: t('pi.the_arm') });
    }
    case 'disarm_and_rest_required': return t('pi.ref.disarm');
    case 'rest_required': return t('pi.ref.rest');
    case 'caller_not_authorized': return t('pi.ref.caller');
    case 'recovery_unconfirmed': return t('pi.ref.unconfirmed');
    case 'driver_busy': return t('pi.ref.driver_busy');
    case 'motion_busy': return t('pi.why.busy');
    case 'fault_active': case 'estop_active': return t('pi.why.stopped');
    case 'torque_off_refused': return t(/REST|DROP/.test(r.code) ? 'pi.ref.torque_rest' : 'pi.ref.torque_other', { m: r.message || r.code });
    case 'unknown_enable': return t('pi.unk.enable');
    case 'unknown_torque_off': return t('pi.unk.torque_off');
    default: return r.message || r.code;
  }
}

function piDetailsText() {
  const p = piInh(), iso = piIso(), m = S.obs && S.obs.rt_admission_metrics, r = PIX.refusal;
  const lines = ['code: FEETECH_POSITION_INHIBITED', `motor evidence: ${piFresh() ? 'fresh' : 'older than ' + PI_FRESH_MS + ' ms or missing'}`];
  for (const e of p ? p.entries : []) {
    lines.push(`${piJ(e)} ${e.joint_name} id ${e.motor_id}: ${e.reason}, latched ${piHex(e.latched_status_bits)}, live ${piHex(e.live_status_bits)}, torque ${e.last_attributable_torque}`
      + `, sample ${e.sample_age_ms ?? '-'} ms (${e.sample_source}), release ${e.triggering_release}`);
  }
  if (p) lines.push(`recovery_ready: ${p.recovery_ready === true}, blocking_live_status_mask: ${piHex(p.blocking_live_status_mask)}`);
  const hint = piRestHint();
  lines.push('rest hint (browser estimate, not used for recovery): ' + (hint.state === 'off_rest' ? hint.off.map((o) => `${piJ(o)} ${o.dev.toFixed(2)} rad`).join(', ') : hint.state));
  for (const a of iso || []) lines.push(`isolated ${piJ(a)} ${a.joint_name} id ${a.motor_id}: ${a.consecutive_clean_misses} clean misses, last sample ${a.last_sample_age_ms ?? '-'} ms, bus_loss_latched ${!!a.bus_loss_latched}`);
  lines.push(m ? `goal-write overruns: ${m.overrun_count}${m.admission_limit != null ? ' / limit ' + m.admission_limit : ''}${m.max_observed_us != null ? ', max ' + m.max_observed_us + ' µs' : ''}` : 'goal-write overruns: not reported');
  if (r) lines.push(`refused (${r.at}): ${r.code} / ${r.kind}`, 'message: ' + (r.message || '-'), 'details: ' + JSON.stringify(r.raw));
  const sh = S.obs && S.obs.safe_hold;
  lines.push(sh ? `safe_hold: held ${piHex(sh.held_axis_mask)}, unheld ${piHex(sh.unheld_axis_mask)}, holding_unconfirmed ${!!sh.holding_unconfirmed}` : 'safe_hold: not reported');
  lines.push('docs: docs/feetech_position_authority.md', 'armd: ' + (PIX.version || 'unknown') + ', epoch ' + (S.obs ? S.obs.epoch_id : '-') + ', profile ' + (S.profileId || '-'));
  return lines.join('\n');
}
function piCopy() {
  const txt = piDetailsText();
  setText($('pi-details-pre'), txt);
  const done = () => { PIX.copiedAt = Date.now(); };
  const fallback = () => { $('pi-details').open = true; const sel = window.getSelection(), rg = document.createRange(); rg.selectNodeContents($('pi-details-pre')); sel.removeAllRanges(); sel.addRange(rg); };
  try { navigator.clipboard.writeText(txt).then(done, fallback); } catch (_) { fallback(); }
}

/* ---- recovery Enable (hold 600 ms, like #btn-enable) and Turn torque off ---- */
// The latch key and readiness are checked again right before the command leaves, after any lease acquisition.
async function piEnable(key) {
  const stillReady = () => { const a = piAction(); return a.gate === 'ready' && a.key === key; };
  PIX.pending = true;
  try {
    if (S.leaseGeneration == null) await acquireLeaseDirect();
    PIX.pending = false;
    if (!stillReady()) return;
    PIX.pending = true;
    if (S.obs && S.obs.positions && S.obs.positions.length > GRIP && S.grip == null) S.grip = gripFrac(S.obs.positions[GRIP]);
    await api(PI_PATH, { enable: true }, { quiet: true, directLease: true });
    piEnableOk();
  } catch (err) {
    if (isCancelledErr(err)) return;
    if (piUnknownOutcome(err)) piSetRefusal({ code: String(err.code || 'NO_REPLY'), kind: 'unknown_enable', message: String(err.message || '') });
    // Only refusals this banner owns stay here; motor-settings refusals go to their banner, anything else is a toast.
    else if (!piNoteRefusal(err, true) && !msTakeRefusal(err)) toast(t('toast.enable_fail') + (err.message || t('toast.enable_fail_def')), 'err', err.code);
  } finally { PIX.pending = false; }
}
function piTorqueOff() {
  PIX.pending = true;
  api(PI_PATH, { enable: false }, { quiet: true, directLease: true })
    .then(() => { if (PIX.refusal && PIX.refusal.kind === 'torque_off_refused') PIX.refusal = null; })
    .catch((err) => { if (!isCancelledErr(err)) piSetRefusal({ code: String(err.code || (piUnknownOutcome(err) ? 'NO_REPLY' : '')), kind: piUnknownOutcome(err) ? 'unknown_torque_off' : 'torque_off_refused', message: String(err.message || '') }); })
    .finally(() => { PIX.pending = false; });
}

/* ---- on-site drawer ---- */
function piOpen() { PIX.open = true; $('pid').hidden = false; renderPositionInhibit(); $('pid-close').focus(); }
function piClose() { PIX.open = false; $('pid').hidden = true; const b = $('pi-onsite'); if (b && !b.hidden) b.focus(); }
function renderPiDrawer() {
  const p = piInh(), fresh = piFresh(), bl = piBlocked();
  const ol = $('pid-steps');
  PIX.steps.forEach((on, i) => { const cb = ol.querySelector(`input[data-i="${i}"]`); if (cb) cb.checked = on; ol.children[i].classList.toggle('is-current', !on && PIX.steps.slice(0, i).every(Boolean)); });
  const ready = fresh && !!piInhObs() && p.recovery_ready === true && !S.obs.is_torqued && !bl.blocked;
  const hint = piRestHint();
  const rows = [['pid-v-fresh', fresh], ['pid-v-owner', ready], ['pid-v-clear', fresh && !!piInhObs() && !bl.blocked]];
  for (const [id, ok] of rows) $(id).className = 'pid-j ' + (!fresh && id !== 'pid-v-fresh' ? 'unk' : ok ? 'ok' : 'bad');
  const hv = $('pid-v-hint');
  hv.hidden = !fresh || hint.state === 'unknown';
  setText(hv, hint.state === 'at_rest' ? t('pid.v.hint_ok') : t('pid.v.hint_off', { list: hint.off.map((o) => `${piJ(o)} ${o.dev.toFixed(2)} rad`).join(', ') }));
  const stuck = PIX.steps[4] && fresh && bl.blocked;
  const fin = $('pid-final');
  fin.hidden = false;
  fin.classList.toggle('ok', ready || (!p && !PIX.refusal));
  setText(fin, !p && !PIX.refusal ? t('pid.d.cleared') : !fresh ? t('pid.d.stale') : ready ? t('pid.d.ready') : p && p.not_ready_reason === 'settling' ? piWaitText('settling') : p && p.not_ready_reason === 'evidence_pending' ? piWaitText('evidence')
    : stuck ? t('pid.d.stuck', { joints: bl.rows.length ? piList(bl.rows) : t('pi.the_arm') }) : t(PIX.steps[4] ? 'pid.d.wait' : 'pid.d.todo'));
  $('pid-support').hidden = !(stuck || (!fresh && PIX.steps[4]));
}

/* ---- render (render.js frame, ~16 Hz) ---- */
function piSetReq(id, ok, txt) { const el = $(id); setText(el, txt); el.classList.toggle('ok', ok); }
// Short line for the enable-area fault strip (#fault-msg).
function piShortText() {
  const p = piInh(), iso = piIso();
  if (p) return t('pi.short', { joints: piList(p.entries) });
  if (PIX.refusal && !PIX.notice) return t('pi.short_refused');
  return iso ? t('pi.iso.short', { joints: piList(iso) }) : '';
}
function piTrackNotices() {
  if (!isLive() || !piFresh()) return;
  const p = piInhObs(), iso = piIsoObs(), now = Date.now();
  PIX.lastP = p; PIX.lastIso = iso;
  if (iso) PIX.isoSeen = piList(iso);
  else if (PIX.isoSeen) { PIX.notice = { key: 'pi.iso.back', joints: PIX.isoSeen, until: now + 10000 }; PIX.isoSeen = null; }
  if (p) PIX.inhSeen = piList(p.entries);
  else if (PIX.inhSeen) {
    PIX.notice = { key: 'pi.restored', joints: PIX.inhSeen, until: now + 10000 }; PIX.inhSeen = null;
    PIX.refusal = null; PIX.steps.fill(false); if (PIX.open) piClose();
  }
  if (PIX.notice && (now > PIX.notice.until || p || iso || PIX.refusal)) PIX.notice = null;
}
function piTitle(p, iso, bl) {
  if (p) return t(bl.blocked ? 'pi.l1.blocking' : 'pi.l1', { joints: bl.blocked ? (bl.rows.length ? piList(bl.rows) : t('pi.the_arm')) : piList(p.entries) });
  const r = PIX.refusal;
  if (r) {
    if (r.kind === 'blocking_live_status') return t('pi.l1.blocking', { joints: r.blocking.length ? piList(r.blocking) : t('pi.the_arm') });
    return r.inhibits && r.inhibits.length ? t('pi.l1', { joints: piList(r.inhibits) }) : t('pi.l1.refused');
  }
  return t('pi.iso.l1', { joints: piList(iso) });
}
function renderPositionInhibit() {
  const box = $('pi-banner');
  if (!box) return;
  piTrackNotices();
  piSyncRefusal();
  const p = piInh(), iso = piIso(), r = PIX.refusal;
  const notice = !p && !iso && !r ? PIX.notice : null;
  if (PIX.open) renderPiDrawer();
  box.hidden = !p && !iso && !r && !notice;
  if (box.hidden) { PIX.act = null; return; }
  box.classList.toggle('is-ok', !!notice);
  const latchUi = !!(p || r); // the recovery part of the banner
  const bl = piBlocked();
  setText($('pi-title'), notice ? t(notice.key, { joints: notice.joints }) : piTitle(p, iso, bl));
  $('pi-flash').hidden = true;
  $('pi-safety').hidden = !!notice; $('pi-causes').hidden = !p || !!notice; $('pi-iso').hidden = !iso || !!notice;
  $('pi-reqs').hidden = !latchUi || !!notice; $('pi-acts').hidden = !latchUi || !!notice; $('pi-why').hidden = !latchUi || !!notice;
  $('pi-about').hidden = !latchUi || !!notice; $('pi-details').hidden = !!notice;
  if (notice) { $('pi-refusal').hidden = true; PIX.act = null; return; }
  setText($('pi-safety'), piSafetyLine(p, iso));
  if (iso) setText($('pi-iso'), (latchUi ? t('pi.also') + ' ' : '') + t('pi.iso.fix', { joints: piList(iso) }) + ' ' + t('pi.iso.ids', { ids: iso.map((x) => x.motor_id).join(', ') }));
  const rb = $('pi-refusal');
  rb.hidden = !r || (r.kind === 'blocking_live_status' && !piRefusalBlocks() && !bl.blocked);
  if (!rb.hidden) { setText($('pi-refusal-h'), t(/^unknown_/.test(r.kind) ? 'pi.unk.h' : 'pi.not_run')); setText($('pi-refusal-txt'), piRefusalText(r)); }
  const causes = $('pi-causes'), entries = p ? p.entries : [];
  while (causes.children.length < entries.length) causes.appendChild(document.createElement('li'));
  [...causes.children].forEach((li, i) => { li.hidden = i >= entries.length; if (!li.hidden) setText(li, piCause(entries[i])); });
  if (!latchUi) { PIX.act = null; return; }
  const fresh = piFresh(), hint = piRestHint(), a = piAction();
  PIX.act = a;
  piSetReq('pi-req-owner', fresh && !!p && p.recovery_ready === true, t(fresh && p && p.recovery_ready === true ? 'pi.req.owner_ok' : 'pi.req.owner'));
  piSetReq('pi-req-rest', hint.state === 'at_rest', t(hint.state === 'at_rest' ? 'pi.req.rest_hint_ok' : 'pi.req.rest'));
  piSetReq('pi-req-pin', !opLocked(), t(!S.auth.enforced ? 'pi.req.no_pin' : opLocked() ? 'pi.req.pin' : 'pi.req.pin_ok'));
  piSetReq('pi-req-lease', leaseOther() == null, t(leaseOther() == null ? (S.leaseGeneration != null ? 'pi.req.lease_ok' : 'pi.req.lease_take') : 'pi.req.lease'));
  piSetReq('pi-req-fresh', fresh, t('pi.req.fresh'));
  $('pi-req-fresh').hidden = fresh;
  $('pi-enable').disabled = a.gate !== 'ready';
  setText($('pi-enable-txt'), t(a.gate === 'pending' ? 'pi.enabling' : 'pi.act.enable'));
  const gl = PI_GATE_LABEL[a.gate], ga = $('pi-gate-act');
  ga.hidden = !gl; if (gl) setText(ga, t(gl));
  const os = $('pi-onsite');
  os.classList.toggle('btn-primary', PI_ONSITE.has(a.gate));
  os.hidden = PI_NO_ONSITE.has(a.gate);
  setText(os, t(PIX.steps.some(Boolean) ? 'pi.act.continue' : 'pi.act.onsite'));
  const why = $('pi-why');
  const retry = a.gate === 'ready' && r && r.stale;
  setText(why, a.gate === 'ready' ? t(retry ? 'pi.retry' : 'pi.ready') : a.gate === 'pending' ? t('pi.pending') : a.gate === 'settling' || a.gate === 'evidence' ? piWaitText(a.gate) : a.gate === 'off_rest' ? t('pi.unavail', { why: piOffRestText() }) : t('pi.unavail', { why: t(PI_WHY[a.gate]) }));
  why.classList.toggle('is-pending', a.gate === 'pending');
  setText($('pi-copy'), t(Date.now() - PIX.copiedAt < 2500 ? 'pi.copied' : 'pi.copy'));
  if ($('pi-details').open) setText($('pi-details-pre'), piDetailsText());
}

(() => {
  const en = $('pi-enable');
  if (!en) return;
  let timer = null, holdKey = null;
  const cancel = () => { clearTimeout(timer); timer = null; holdKey = null; en.classList.remove('holding'); };
  holdCancels.push(cancel);
  en.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    const a = piAction();
    if (a.gate !== 'ready') return;
    holdKey = a.key;
    en.classList.add('holding');
    timer = setTimeout(() => {
      const k = holdKey, b = piAction();
      cancel();
      // The same latch must still be ready when the hold completes; otherwise nothing is sent.
      if (b.gate !== 'ready' || b.key !== k) { renderPositionInhibit(); return; }
      buzz(20); piEnable(k);
    }, 600);
  });
  for (const ev of ['pointerup', 'pointerleave', 'pointercancel']) en.addEventListener(ev, cancel);
  en.addEventListener('contextmenu', (e) => e.preventDefault());
  $('pi-gate-act').addEventListener('click', piOnGate);
  $('pi-onsite').addEventListener('click', piOpen);
  $('pi-copy').addEventListener('click', piCopy);
  $('pid-copy').addEventListener('click', piCopy);
  $('pi-details').addEventListener('toggle', () => renderPositionInhibit());
  $('pid-close').addEventListener('click', piClose);
  $('pid-done').addEventListener('click', piClose);
  const ol = $('pid-steps');
  ['pid.s1', 'pid.s2', 'pid.s3', 'pid.s4', 'pid.s5'].forEach((k, i) => {
    const li = document.createElement('li'), lb = document.createElement('label'), cb = document.createElement('input'), sp = document.createElement('span');
    cb.type = 'checkbox'; cb.dataset.i = String(i); sp.dataset.i18n = k; sp.textContent = t(k);
    cb.addEventListener('change', () => { PIX.steps[i] = cb.checked; renderPositionInhibit(); });
    lb.append(cb, sp); li.appendChild(lb); ol.appendChild(li);
  });
})();
