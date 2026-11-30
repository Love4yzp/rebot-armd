/* Feetech per-axis position latch (T2 milestone B, t2-authority-spec-r4 §3 "Recovery Enable and user copy").
   One L1 banner in the safety card opens from observation.position_inhibits (FEETECH_POSITION_INHIBITED),
   observation.isolated_axes (silent servo excluded from holding) or a refused recovery Enable. Recovery Enable is the
   ordinary leased WS torque command {enable: true}; armd's recovery gate decides. The banner only advises: it never
   sends an axis mask, never retries and never writes torque to clear a sticky status bit. Layout and components follow
   the motor-settings banner (feat/msr-cockpit motor_settings.js). */
const PI_PATH = '/api/v1/torque';
const PI_CODES = new Set(['FEETECH_POSITION_INHIBITED', 'FEETECH_POSITION_INHIBITED_DISARM_REQUIRED', 'FEETECH_POSITION_INHIBITED_REST_REQUIRED',
  'FEETECH_POSITION_INHIBITED_BLOCKING_STATUS', 'FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED', 'FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED']);
const PI_SUBKIND = { FEETECH_POSITION_INHIBITED_DISARM_REQUIRED: 'disarm_and_rest_required', FEETECH_POSITION_INHIBITED_REST_REQUIRED: 'rest_required',
  FEETECH_POSITION_INHIBITED_BLOCKING_STATUS: 'blocking_live_status', FEETECH_POSITION_INHIBITED_CALLER_NOT_AUTHORIZED: 'caller_not_authorized',
  FEETECH_POSITION_INHIBITED_RECOVERY_UNCONFIRMED: 'recovery_unconfirmed' };
// Feetech status byte (src/driver/bus_servo/feetech/codec.rs feetech_error_name_into).
const PI_BITS = [[0x01, 'volt'], [0x02, 'sensor'], [0x04, 'heat'], [0x08, 'current'], [0x20, 'load']];
const PIX = { refusal: null, pending: false, flashAt: 0, isoSeen: null, inhSeen: null, notice: null, copiedAt: 0, steps: [false, false, false, false, false], open: false, version: null };
const piInh = () => { const p = S.obs && S.obs.position_inhibits; return p && Array.isArray(p.entries) && p.entries.length ? p : null; };
const piIso = () => { const a = S.obs && S.obs.isolated_axes; return Array.isArray(a) && a.length ? a : null; };
const piJ = (e) => 'J' + (Number(e.joint) + 1);
const piList = (arr) => arr.map(piJ).join(', ');
const piBitNames = (bits) => PI_BITS.filter(([m]) => bits & m).map(([, k]) => t('pi.bit.' + k));
const piHex = (b) => '0x' + (Number(b) || 0).toString(16).toUpperCase().padStart(2, '0');

// Blocking live status: armd's mask on the observation, else the rows of a blocking_live_status refusal (armd's egress
// re-read can find a bit the published mask does not show). The refusal rows stop applying once the published mask
// changes after the refusal or the on-site power cycle is done; armd re-checks on the next Enable.
const piMask = () => { const p = piInh(); return p ? Number(p.blocking_live_status_mask) || 0 : 0; };
function piRefusalBlocks() {
  const r = PIX.refusal;
  if (!r || r.kind !== 'blocking_live_status' || !piInh()) return false;
  if (piMask() !== r.maskAt) r.stale = true;
  return !r.stale && !PIX.steps[4];
}
function piBlocking() {
  const p = piInh(), mask = piMask();
  const rows = p ? p.entries.filter((e) => e.joint < 53 && (mask & (2 ** e.joint)) !== 0) : [];
  if (rows.length) return rows;
  return piRefusalBlocks() ? PIX.refusal.blocking : [];
}

// A FEETECH_POSITION_INHIBITED* refusal (WS command_reject, details flattened into the reply) or DRIVER_BUSY while a latch
// is active. Returns true when the banner owns the message (callers then skip their toast).
function piNoteRefusal(err) {
  const r = (err && err.reply) || {};
  const code = String(r.code || (err && err.code) || '');
  if (!PI_CODES.has(code) && !(piInh() && /^(DRIVER_BUSY|MOTION_BUSY|FAULT_ACTIVE|ESTOP_ACTIVE)$/.test(code))) return false;
  PIX.refusal = {
    code, kind: typeof r.refusal_kind === 'string' ? r.refusal_kind : PI_SUBKIND[code] || code.toLowerCase(),
    message: String(r.message || (err && err.message) || ''), at: new Date().toISOString(), epoch: S.obs ? S.obs.epoch_id : null,
    blocking: Array.isArray(r.blocking_live_joints) ? r.blocking_live_joints : [],
    prereq: r.prerequisites && typeof r.prerequisites === 'object' ? r.prerequisites : null, maskAt: piMask(), stale: false,
    raw: { refusal_kind: r.refusal_kind, joints: r.joints, inhibits: r.inhibits, blocking_live_joints: r.blocking_live_joints, prerequisites: r.prerequisites, recovery_action: r.recovery_action },
  };
  PIX.flashAt = Date.now();
  piFetchVersion();
  return true;
}
async function piFetchVersion() {
  if (PIX.version) return;
  try { const d = await (await fetch('/api/v1/safety/describe', { cache: 'no-store' })).json(); PIX.version = (d && (d.armd_version || (d.software && d.software.armd_version))) || null; } catch (_) {}
}

// Rest evidence from the profile's resting_pose tolerances (armd checks again at preseed egress).
function piRest() {
  if (!obsFresh() || !Array.isArray(S.rest) || !Array.isArray(S.restTol)) return 'unknown';
  let dev = 0;
  for (let i = 0; i < S.restTol.length; i++) {
    const q = S.obs.positions[i], d = Math.abs(q - S.rest[i]);
    if (!Number.isFinite(q) || !(d <= S.restTol[i])) return 'off_rest';
    dev += d;
  }
  return Number.isFinite(S.restMaxDev) && dev > S.restMaxDev ? 'off_rest' : 'at_rest';
}
// Gate (first applicable): pending, stopped, stale, lease, blocking, torque_on (at rest) / off_rest, pin, ready.
function piGate() {
  if (PIX.pending) return 'pending';
  if (isStopped()) return 'stopped';
  if (S.state === 'Moving' || (S.obs && (S.obs.disable_pending || (S.obs.action && S.obs.action.state === 'running')))) return 'busy';
  if (!obsFresh()) return 'stale';
  if (leaseOther() != null) return 'lease';
  if (piBlocking().length) return 'blocking';
  const rest = piRest();
  if (S.obs.is_torqued) return rest === 'at_rest' ? 'torque_on' : 'off_rest';
  if (rest !== 'at_rest') return 'off_rest';
  return opLocked() ? 'pin' : 'ready';
}

function piSafetyLine(p, iso) {
  const sh = S.obs && S.obs.safe_hold;
  if (!obsFresh() || (sh && sh.holding_unconfirmed)) return t('pi.safe.unconfirmed');
  if (!S.obs.is_torqued) return t('pi.safe.off');
  if (p) return t('pi.safe.holding', { joints: piList(p.entries) });
  return t('pi.safe.iso', { joints: piList(iso) });
}
function piCause(e) {
  const names = piBitNames(e.latched_status_bits | 0);
  if (e.reason === 'adverse_status' && names.length) return t('pi.cause.status', { j: piJ(e), what: names.join(t('pi.sep')) });
  return t(e.reason === 'torque_off' ? 'pi.cause.torque_off' : 'pi.cause.status_unknown', { j: piJ(e) });
}
const PI_WHY = { pending: 'pi.pending', stopped: 'pi.why.stopped', busy: 'pi.why.busy', stale: 'pi.why.stale', lease: 'pi.why.lease', blocking: 'pi.why.blocking', torque_on: 'pi.why.torque_on', off_rest: 'pi.why.off_rest', pin: 'pi.why.pin' };
function piRefusalText(r) {
  const blockers = r.blocking.length ? piList(r.blocking) : piList(piBlocking());
  switch (r.kind) {
    case 'blocking_live_status': {
      // The title already says which joint blocks; the refusal line gives armd's raw per-joint status.
      const raw = r.blocking.map((b) => t('pi.ref.blocking_row', { j: piJ(b), id: b.motor_id, bits: piHex(b.live_status_bits), what: piBitNames(b.live_status_bits | 0).join(t('pi.sep')) || '-' }));
      return raw.length ? raw.join(' ') : t('pi.l1.blocking', { joints: blockers || t('pi.the_arm') });
    }
    case 'disarm_and_rest_required': return t('pi.ref.disarm');
    case 'rest_required': return t('pi.ref.rest');
    case 'caller_not_authorized': return t('pi.ref.caller');
    case 'recovery_unconfirmed': return t('pi.ref.unconfirmed');
    case 'driver_busy': return t('pi.ref.driver_busy');
    case 'motion_busy': return t('pi.why.busy');
    case 'fault_active': case 'estop_active': return t('pi.why.stopped');
    default: return r.message || r.code;
  }
}

function piDetailsText() {
  const p = piInh(), iso = piIso(), m = S.obs && S.obs.rt_admission_metrics, r = PIX.refusal;
  const lines = ['code: FEETECH_POSITION_INHIBITED'];
  for (const e of p ? p.entries : []) {
    lines.push(`${piJ(e)} ${e.joint_name} id ${e.motor_id}: ${e.reason}, latched ${piHex(e.latched_status_bits)}, live ${piHex(e.live_status_bits)}, torque ${e.last_attributable_torque}`
      + `, sample ${e.sample_age_ms ?? '-'} ms (${e.sample_source}), release ${e.triggering_release}`);
  }
  if (p) lines.push(`recovery_ready: ${!!p.recovery_ready}, blocking_live_status_mask: ${piHex(p.blocking_live_status_mask)}`);
  for (const a of iso || []) lines.push(`isolated ${piJ(a)} ${a.joint_name} id ${a.motor_id}: ${a.consecutive_clean_misses} clean misses, last sample ${a.last_sample_age_ms ?? '-'} ms, bus_loss_latched ${!!a.bus_loss_latched}`);
  lines.push(m ? `goal-write overruns: ${m.overrun_count}${m.admission_limit != null ? ' / limit ' + m.admission_limit : ''}${m.max_observed_us != null ? ', max ' + m.max_observed_us + ' µs' : ''}` : 'goal-write overruns: not reported');
  if (r) lines.push(`recovery Enable refused (${r.at}): ${r.code} / ${r.kind}`, 'message: ' + (r.message || '-'), 'details: ' + JSON.stringify(r.raw));
  const sh = S.obs && S.obs.safe_hold;
  if (sh) lines.push(`safe_hold: held ${piHex(sh.held_axis_mask)}, unheld ${piHex(sh.unheld_axis_mask)}, holding_unconfirmed ${!!sh.holding_unconfirmed}`);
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

/* ---- recovery Enable (hold 600 ms, like #btn-enable) ---- */
function piEnable() {
  if (piGate() !== 'ready') return;
  PIX.pending = true; PIX.refusal = null;
  if (S.obs && S.obs.positions && S.obs.positions.length > GRIP && S.grip == null) S.grip = gripFrac(S.obs.positions[GRIP]);
  api(PI_PATH, { enable: true }, { quiet: true, directLease: true })
    .catch((err) => {
      if (isCancelledErr(err)) return;
      if (!piNoteRefusal(err)) { PIX.refusal = { code: String(err.code || ''), kind: '', message: String(err.message || ''), at: new Date().toISOString(), blocking: [], raw: {} }; PIX.flashAt = Date.now(); }
    })
    .finally(() => { PIX.pending = false; });
}
function piOnGate() {
  const g = piGate();
  if (g === 'lease') promptTakeControl();
  else if (g === 'torque_on') disableTorque({ fallback: false });
  else if (g === 'stopped') clearFault({ directLease: true });
  else if (g === 'pin') opRequire(PI_PATH, null, { retry: false });
  else if (g === 'off_rest' || g === 'blocking') piOpen();
}
const PI_GATE_LABEL = { lease: 'pi.act.lease', torque_on: 'pi.act.torque_off', stopped: 'pi.act.clear', pin: 'pi.act.unlock' };

/* ---- on-site drawer ---- */
function piOpen() { PIX.open = true; $('pid').hidden = false; renderPositionInhibit(); $('pid-close').focus(); }
function piClose() { PIX.open = false; $('pid').hidden = true; const b = $('pi-onsite'); if (b && !b.hidden) b.focus(); }
function piVerify() {
  const p = piInh(), fresh = obsFresh();
  const rest = piRest(), torqueOff = fresh && !S.obs.is_torqued, clear = fresh && p && !piBlocking().length;
  return { fresh, rest: rest === 'at_rest', torqueOff, clear, all: fresh && rest === 'at_rest' && torqueOff && !!clear };
}
function renderPiDrawer(p) {
  const ol = $('pid-steps');
  PIX.steps.forEach((on, i) => { const cb = ol.querySelector(`input[data-i="${i}"]`); if (cb) cb.checked = on; ol.children[i].classList.toggle('is-current', !on && PIX.steps.slice(0, i).every(Boolean)); });
  const v = piVerify();
  for (const [id, ok] of [['pid-v-fresh', v.fresh], ['pid-v-rest', v.rest], ['pid-v-torque', v.torqueOff], ['pid-v-clear', v.clear]]) $(id).className = 'pid-j ' + (ok ? 'ok' : 'bad');
  const powered = PIX.steps[4];
  const stuck = powered && v.fresh && p && piBlocking().length > 0;
  const fin = $('pid-final');
  fin.hidden = !powered;
  fin.classList.toggle('ok', v.all);
  setText(fin, !p ? t('pid.d.cleared') : v.all ? t('pid.d.ready') : stuck ? t('pid.d.stuck', { joints: piList(piBlocking()) }) : t('pid.d.wait'));
  $('pid-support').hidden = !stuck;
}

/* ---- render (render.js frame, ~16 Hz) ---- */
function piSetReq(id, ok, txt) { const el = $(id); setText(el, txt); el.classList.toggle('ok', ok); }
// Short line for the enable-area fault strip (#fault-msg).
function piShortText() {
  const p = piInh(), iso = piIso();
  if (p) return t('pi.short', { joints: piList(p.entries) });
  return iso ? t('pi.iso.short', { joints: piList(iso) }) : '';
}
function piTrackNotices(p, iso) {
  const now = Date.now();
  if (iso) PIX.isoSeen = piList(iso);
  else if (PIX.isoSeen) { PIX.notice = { key: 'pi.iso.back', joints: PIX.isoSeen, until: now + 10000 }; PIX.isoSeen = null; }
  if (p) PIX.inhSeen = piList(p.entries);
  else if (PIX.inhSeen) {
    PIX.notice = { key: 'pi.restored', joints: PIX.inhSeen, until: now + 10000 }; PIX.inhSeen = null;
    PIX.refusal = null; PIX.steps.fill(false); if (PIX.open) piClose();
  }
  if (PIX.notice && (now > PIX.notice.until || p || iso)) PIX.notice = null;
}
function renderPositionInhibit() {
  const box = $('pi-banner');
  if (!box) return;
  const live = isLive();
  const p = live ? piInh() : null, iso = live ? piIso() : null;
  if (live) piTrackNotices(p, iso);
  const notice = !p && !iso ? PIX.notice : null;
  box.hidden = !p && !iso && !notice;
  if (PIX.open && p) renderPiDrawer(p);
  if (box.hidden) return;
  box.classList.toggle('is-ok', !!notice);
  const blockers = p ? piBlocking() : [];
  setText($('pi-title'), notice ? t(notice.key, { joints: notice.joints })
    : p ? t(blockers.length ? 'pi.l1.blocking' : 'pi.l1', { joints: piList(blockers.length ? blockers : p.entries) }) : t('pi.iso.l1', { joints: piList(iso) }));
  const sec = !notice;
  $('pi-safety').hidden = !sec; $('pi-causes').hidden = !p; $('pi-iso').hidden = !iso || !sec;
  $('pi-reqs').hidden = !p; $('pi-acts').hidden = !p; $('pi-why').hidden = !p; $('pi-about').hidden = !p; $('pi-details').hidden = !sec;
  if (notice) { $('pi-refusal').hidden = true; $('pi-flash').hidden = true; return; }
  setText($('pi-safety'), piSafetyLine(p, iso));
  if (iso) {
    const a = iso[0];
    setText($('pi-iso'), (p ? t('pi.also') + ' ' : '') + t(p ? 'pi.iso.l1' : 'pi.iso.check', { joints: piList(iso), ids: iso.map((x) => x.motor_id).join(', ') })
      + (p ? ' ' + t('pi.iso.check', { joints: piList(iso), ids: iso.map((x) => x.motor_id).join(', ') }) : '') + (a && a.bus_loss_latched ? ' ' + t('pi.iso.bus') : ''));
  }
  const r = PIX.refusal, rb = $('pi-refusal');
  $('pi-flash').hidden = true; // the refusal box carries "Enable did not run."
  rb.hidden = !p || !r || (r.kind === 'blocking_live_status' && !piRefusalBlocks() && !piBlocking().length);
  if (p && r) {
    setText($('pi-refusal-h'), t('pi.not_run'));
    setText($('pi-refusal-txt'), piRefusalText(r));
  }
  if (!p) return;
  const causes = $('pi-causes');
  while (causes.children.length < p.entries.length) causes.appendChild(document.createElement('li'));
  [...causes.children].forEach((li, i) => { li.hidden = i >= p.entries.length; if (!li.hidden) setText(li, piCause(p.entries[i])); });
  const rest = piRest(), g = piGate();
  piSetReq('pi-req-rest', rest === 'at_rest', t(rest === 'at_rest' ? 'pi.req.rest_ok' : 'pi.req.rest'));
  piSetReq('pi-req-torque', obsFresh() && !S.obs.is_torqued, t(obsFresh() && !S.obs.is_torqued ? 'pi.req.torque_ok' : 'pi.req.torque'));
  piSetReq('pi-req-pin', !opLocked(), t(!S.auth.enforced ? 'pi.req.no_pin' : opLocked() ? 'pi.req.pin' : 'pi.req.pin_ok'));
  piSetReq('pi-req-lease', leaseOther() == null, t(leaseOther() == null ? (S.leaseGeneration != null ? 'pi.req.lease_ok' : 'pi.req.lease_take') : 'pi.req.lease'));
  piSetReq('pi-req-fresh', obsFresh(), t('pi.req.fresh'));
  $('pi-req-fresh').hidden = obsFresh();
  const en = $('pi-enable');
  en.disabled = g !== 'ready';
  setText($('pi-enable-txt'), t(g === 'pending' ? 'pi.enabling' : 'pi.act.enable'));
  const gl = PI_GATE_LABEL[g], ga = $('pi-gate-act');
  ga.hidden = !gl; if (gl) setText(ga, t(gl));
  const os = $('pi-onsite');
  os.classList.toggle('btn-primary', g === 'off_rest' || g === 'blocking');
  setText(os, t(PIX.steps.some(Boolean) ? 'pi.act.continue' : 'pi.act.onsite'));
  const why = $('pi-why');
  setText(why, g === 'ready' ? t('pi.ready') : g === 'pending' ? t('pi.pending') : t('pi.unavail', { why: t(PI_WHY[g]) }));
  why.classList.toggle('is-pending', g === 'pending');
  setText($('pi-copy'), t(Date.now() - PIX.copiedAt < 2500 ? 'pi.copied' : 'pi.copy'));
  if ($('pi-details').open) setText($('pi-details-pre'), piDetailsText());
}

(() => {
  const en = $('pi-enable');
  if (!en) return;
  let timer = null;
  const cancel = () => { clearTimeout(timer); timer = null; en.classList.remove('holding'); };
  holdCancels.push(cancel);
  en.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    if (piGate() !== 'ready') return;
    en.classList.add('holding');
    timer = setTimeout(() => { cancel(); buzz(20); piEnable(); }, 600);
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
