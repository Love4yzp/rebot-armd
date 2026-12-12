/* =================================================================
   Camera image orientation (capability camera_orientation, version 1).
   GET/POST /api/v1/vision/orientation, POST /api/v1/vision/orientation/restart, observation.camera_orientation
   {effective, applied, revision, state, code}. Settings › Camera image (#camo-set) is the only control; the grasp
   settings row, the calibration wizard cue, the first-run HUD chip, the mixed-state banner and the video placeholder
   link to it. No 0/180 conversion (CO-D3/CO-D4): a camera calibration is valid only at the image orientation it was
   made at (armd's one record, camera_orientation.calibration {present, orientation}). Turning the image here retires
   the calibration first (confirm, then the WS command /api/v1/calibration/retire, then the POST; a backup is kept,
   contract amendment 9). A change elsewhere leaves a mismatch: the
   page offers "Remove camera calibration and recalibrate" and, when the orientation is known, "Turn image back", and
   keeps grasp, measure and camera-view jog off meanwhile. Everything stays hidden without the capability.
   Pure parts (camoReduce, camoView, camoOlder, ...) are exercised by tests/test_cockpit_camera_orientation.js.
   ================================================================= */
const CAMO_PATH = '/api/v1/vision/orientation';
const CAMO_RETIRE = '/api/v1/calibration/retire'; // WS command, lease + operator (amendment 9)
const CAMO_GRACE_MS = 5000;      // after armd's deadline_ms before the page calls it failed (armd normally reports first)
const CAMO_SAFETY_MS = 120000;   // no deadline_ms from armd: the page gives up after this long
const CAMO_RACE_MS = 8000;       // a busy refusal stays in the section this long
const CAMO = {
  srv: null,       // last orientation view from armd (GET or observation), newest by revision / generation
  epoch: 0,        // telemetry socket generation: a new socket may restart the revision count (armd restarted)
  pending: null,   // 0 | 180 chosen, not applied yet
  apply: null,     // { target, from, rev, posting, at, prePlaying, restart, preInst, sawRestart, deadline }
  result: null,    // { kind: 'success' | 'failed' | 'write' | 'busy' | 'drop' | 'durability', ... }
  note: null,      // { d, at }: changed elsewhere
  out: [],         // events for the page (toasts)
  skew: 0,         // armd clock - page clock (ms), from the Date header of GET replies
  key: '', imgDeg: 0, prevState: '', videoDown: false, calibrated: null, pvTimer: null, pollAt: 0, getting: false, obsKey: '',
  wsSeq: 0, sock: null, cwDropped: '', stampKey: '', stamped: null,
  mountWait: null, // schema load seq whose camera mount is awaited after a calibration change (fix 13: 8)
  calKey: null,
  revSeen: null, revInstalled: null, revTimer: null, // calibration_revision: latest observed / of the installed schema (fix 14)
};

/* ---- pure helpers ---- */
function camoDeg(eff) { return eff === 'deg0' ? 0 : eff === 'deg180' ? 180 : null; }
function camoMixedOf(eff) { return eff === 'mirrored' || eff === 'flipped'; }
// mirror-only keeps top and bottom at 0°, flip-only at 180°
function camoFixKeep(eff) { return eff === 'flipped' ? 180 : 0; }
// what a running action blocks the change with (armd MOTION_BUSY names the same kinds)
function camoActionKind(a) {
  if (!a || (a.state !== 'running' && a.state !== 'starting')) return null;
  const k = String(a.kind || '');
  if (/^grasp/.test(k)) return 'grasp';
  if (/^measure/.test(k)) return 'measure';
  if (k === 'run_sequence' || k === 'sequence' || k === 'replay') return 'sequence';
  if (/^policy/.test(k)) return 'policy';
  return 'motion';
}

// is snapshot s older than prev? revision first, then frame_seq within one vision instance; a new telemetry socket
// (epoch) may start the revision count again
function camoOlder(s, prev, epoch, prevEpoch) {
  if (!prev || epoch > prevEpoch) return false;
  // armd's publication sequence (contract amendment 5) orders every published change; older armd: revision + frame_seq
  if (s.seq != null && prev.seq != null) return s.seq < prev.seq;
  if (prev.revision == null || s.revision == null) return false;
  if (s.revision !== prev.revision) return s.revision < prev.revision;
  const a = s.generation, b = prev.generation;
  return !!(a && b && a.instance_id != null && a.instance_id === b.instance_id && a.frame_seq != null && b.frame_seq != null && a.frame_seq < b.frame_seq);
}
// armd reports the new camera generation ready: the right revision, ready, the orientation latched by a vision instance
// that started after the request (instance_id changed, frame_seq advanced). An armd without `generation` (before
// contract amendment 2): the restarting state must have been seen.
function camoGenReady(s, a) {
  if (!s || s.revision !== a.rev || s.state !== 'ready' || camoDeg(s.applied) !== a.target) return false;
  if (!('generation' in s)) return !a.restart || a.sawRestart;
  const g = s.generation;
  return !!(g && g.instance_id != null && g.frame_seq != null && g.instance_id !== a.preInst);
}

/* ---- state machine: camoReduce(model, event) -> model; the page shows camoView(model, ctx) ---- */
function camoReduce(m, ev) {
  const now = ev.now || 0;
  switch (ev.type) {
    case 'snap': {
      const s = ev.snap || {}, prev = m.srv, epoch = ev.epoch || 0;
      if (camoOlder(s, prev, epoch, m.epoch || 0)) return m; // out of order: a newer view is shown already
      m.epoch = Math.max(m.epoch || 0, epoch);
      m.srv = Object.assign({}, prev || {}, s);
      const a = m.apply;
      if (a && s.deadline_ms != null && s.revision === a.rev) a.deadline = s.deadline_ms;
      if (!prev || prev.revision == null) return m; // first view: the baseline
      if (a && s.revision === a.rev && (s.state === 'restarting' || s.applied == null)) a.sawRestart = true;
      if (s.revision === prev.revision) return m;
      if (a && a.posting) return m; // our POST is in flight: its reply says which revision is ours
      if (a && a.rev != null && s.revision === a.rev) return m;
      // armd restarted (revision reset) or another writer: a newer revision supersedes ours. "Not applied" only when
      // the orientation now differs from what the user chose; the same value set elsewhere is no loss.
      const lost = (d) => d != null && camoDeg(s.effective) !== d;
      if (a && a.rev != null) {
        if (lost(a.target)) { m.result = { kind: 'drop', d: a.target, at: now }; m.out.push({ toast: 'drop', d: a.target }); }
        m.apply = null;
      }
      if (s.effective && s.effective !== prev.effective) {
        if (lost(m.pending)) { m.out.push({ toast: 'drop', d: m.pending }); m.result = { kind: 'drop', d: m.pending, at: now }; }
        m.pending = null;
        m.note = { d: s.effective, at: s.changed_at_ms || null };
        m.out.push({ toast: 'ext', eff: s.effective, checked: true });
      }
      return m;
    }
    case 'select': {
      const cur = m.srv ? camoDeg(m.srv.effective) : null;
      m.pending = ev.deg === cur ? null : ev.deg;
      m.result = null; m.note = null; m.retire = false; m.notice = null;
      return m;
    }
    case 'cancel': m.pending = null; m.retire = false; return m;
    case 'post': {
      const g = m.srv && m.srv.generation;
      m.apply = { target: ev.target, from: m.srv ? camoDeg(m.srv.effective) : null, rev: null, posting: true, at: now, prePlaying: !!ev.playing,
        restart: !!ev.restart, preInst: g ? g.instance_id : null, sawRestart: false, deadline: null, failCode: ev.failCode || null, retired: !!ev.retire };
      m.pending = null; m.result = null; m.note = null; m.retire = false;
      return m;
    }
    case 'postOk': {
      const a = m.apply;
      if (!a) return m;
      a.posting = false;
      a.rev = ev.revision != null ? ev.revision : a.restart && m.srv ? m.srv.revision : null; // the restart reply names its revision
      if (ev.deadline_ms != null) a.deadline = ev.deadline_ms;
      if (!a.restart && ev.state === 'ready') { m.apply = null; return m; } // already set: nothing restarts
      if (m.srv && m.srv.revision != null && a.rev != null && m.srv.revision > a.rev) {
        if (camoDeg(m.srv.effective) !== a.target) { m.result = { kind: 'drop', d: a.target, at: now }; m.out.push({ toast: 'drop', d: a.target }); }
        m.apply = null;
      }
      return m;
    }
    case 'postErr': {
      const a = m.apply;
      m.apply = null;
      const target = a ? a.target : ev.target, restart = !!(a && a.restart);
      if (ev.code === 'OPERATOR_REQUIRED') { if (restart) m.result = { kind: 'failed', code: a.failCode, d: target, from: null }; else m.pending = target; return m; }
      // the take-control dialog opened (no lease) or the operator dialog was cancelled: the confirm stays for a retry
      if (ev.retireFail && (ev.cancelled || ev.code === 'OPERATOR_REQUIRED')) { m.pending = target; m.retire = true; return m; }
      // the calibration was retired, then the turn was refused: say so and name the backup (fix 5 J)
      if (ev.retiredBackup && ev.code !== 'OPERATOR_REQUIRED' && ev.code !== 'CAMERA_CONFIG_DURABILITY_UNKNOWN') { m.result = { kind: 'write', e: ev.code || String(ev.status || 'error'), d: target, retiredBackup: ev.retiredBackup, at: now }; return m; }
      if (ev.retireFail) { m.result = { kind: 'write', e: ev.code, d: target, retire: true, at: now }; return m; }
      // a camera calibration exists: turning the image retires it; the confirm says so, the next apply retires first
      if (ev.code === 'CALIBRATION_WOULD_BE_RETIRED') { m.pending = target; m.retire = true; return m; }
      if (ev.code === 'MOTION_BUSY') { m.result = { kind: 'busy', a: ev.kind || 'motion', at: now }; m.out.push({ toast: 'busy', a: ev.kind || 'motion' }); return m; }
      if (ev.code === 'CAMERA_ORIENTATION_BUSY' || ev.code === 'VISION_BUSY' || ev.code === 'CALIBRATION_BUSY') {
        const why = ev.code === 'VISION_BUSY' ? 'vision' : ev.code === 'CALIBRATION_BUSY' ? 'calib' : 'other';
        m.result = { kind: 'busy', why, at: now }; m.out.push({ toast: 'busy', why }); return m;
      }
      if (ev.code === 'CAMERA_CONFIG_DURABILITY_UNKNOWN') { m.result = { kind: 'durability', d: target, at: now, backup: ev.retiredBackup || null }; m.notice = { ...(m.notice || {}), durability: true }; return m; }
      // Restart camera refused: the setting stays saved, the failure box stays with the reason
      if (restart) { m.result = { kind: 'failed', code: a.failCode, d: target, from: null, restartErr: ev.code || String(ev.status || 'error') }; return m; }
      m.result = { kind: 'write', e: ev.code || String(ev.status || 'error'), d: target, at: now };
      return m;
    }
    case 'tick': {
      const a = m.apply, s = m.srv;
      if (m.result && (m.result.kind === 'busy') && now - m.result.at > CAMO_RACE_MS) m.result = null;
      if (m.result && m.result.kind === 'failed' && s && s.state === 'ready' && camoDeg(s.applied) === m.result.d && ev.playing) m.result = null;
      if (!a) return m;
      // armd's deadline (its clock: skew = armd - page) plus a grace; without one, a long safety limit
      const end = a.deadline != null ? a.deadline - (ev.skew || 0) + CAMO_GRACE_MS : a.at + CAMO_SAFETY_MS;
      if (now > end) { m.result = { kind: 'failed', code: 'VISION_RESTART_TIMEOUT', d: a.target, from: a.from, backup: a.backup || null }; m.apply = null; return m; }
      if (a.posting || !s || s.revision !== a.rev) return m;
      if (s.state === 'failed') { m.result = { kind: 'failed', code: s.code || 'VISION_RESTART_TIMEOUT', d: a.target, from: a.from, backup: a.backup || null }; m.apply = null; return m; }
      if (camoGenReady(s, a) && (ev.playing || !a.prePlaying)) {
        m.result = a.restart ? null : { kind: 'success', d: a.target, from: a.from, retired: a.retired, backup: a.backup || null };
        m.apply = null;
        m.out.push({ checked: !a.restart });
      }
      return m;
    }
    case 'retired': if (m.apply) m.apply.backup = ev.backup; m.notice = { ...(m.notice || {}), backup: ev.backup }; return m;
    case 'dismiss': m.result = null; m.note = null; m.notice = null; return m;
    default: return m;
  }
}
function camoView(m, ctx) {
  const s = m.srv;
  if (!s || !s.effective) return { state: 'loading', cur: null, mixed: false };
  const cur = camoDeg(s.effective), mixed = camoMixedOf(s.effective);
  const base = { cur, eff: s.effective, mixed };
  const a = m.apply, r = m.result;
  if (a) {
    const phase = a.posting && !a.restart ? 'save' : camoGenReady(s, a) ? 'frame' : 'restart';
    return { ...base, state: 'applying', target: a.target, phase, secs: Math.max(0, Math.floor((ctx.now - a.at) / 1000)), restart: !!a.restart };
  }
  if (r && r.kind === 'failed') return { ...base, state: 'failed', code: r.code, target: r.d, from: r.from, restartErr: r.restartErr || null, backup: r.backup || null };
  if (s.state === 'failed') return { ...base, state: 'failed', code: s.code || 'VISION_UNAVAILABLE', target: cur, from: null };
  if (s.state === 'restarting') return { ...base, state: 'applying', target: cur, phase: 'restart', secs: null, external: true };
  if (r && r.kind === 'write') return { ...base, state: 'writeFailed', e: r.e, target: r.d, retire: !!r.retire, retiredBackup: r.retiredBackup || null };
  if (r && r.kind === 'durability') return { ...base, state: 'durability', target: r.d, backup: r.backup || null };
  if (r && r.kind === 'success') return { ...base, state: 'success', target: r.d, from: r.from, retired: !!r.retired, backup: r.backup || null };
  const live = camoActionKind(ctx.action);
  if (live) return { ...base, state: 'busy', a: live, live: true };
  if (r && r.kind === 'busy') return { ...base, state: 'busy', a: r.a, why: r.why || null, live: false };
  // turning retires the calibration only when one exists and it was made at another (or an unknown) orientation than
  // the target (fix 6, Fable M3); turning to the calibration's own orientation keeps it
  // the POST goes first; the retire confirm appears only after armd's 409 CALIBRATION_WOULD_BE_RETIRED (fix 7: 11)
  if (m.pending != null) return { ...base, state: 'pending', target: m.pending, retire: !!m.retire };
  if (mixed) return { ...base, state: 'mixed' };
  const cal = camoCal(s);
  if (cal.present && cur != null && s.state === 'ready' && cal.orientation !== cur) return { ...base, state: 'mismatch', cal: cal.orientation };
  if (r && r.kind === 'drop') return { ...base, state: 'ext', dropped: r.d };
  if (m.note) return { ...base, state: 'ext', at: m.note.at };
  return { ...base, state: 'idle', tooOld: s.code === 'VISION_TOO_OLD', durability: s.code === 'CAMERA_CONFIG_DURABILITY_UNKNOWN' };
}

/* ---- armd I/O ---- */
const camoAvail = () => !!(S.caps && S.caps.camera_orientation);
const camoNow = () => Date.now();
const camoDegText = (d) => (d == null ? '--' : d + '°');
function camoEffText(eff) { const d = camoDeg(eff); return d != null ? camoDegText(d) : camoMixedOf(eff) ? t('camo.state.' + eff) : '--'; }
function camoDispatch(ev) {
  camoReduce(CAMO, Object.assign({ now: camoNow(), skew: CAMO.skew }, ev));
  camoFlush();
}
// GET: dropped when an observation arrived while it was in flight (the observation is newer)
async function camoGet() {
  if (CAMO.getting) return;
  CAMO.getting = true; CAMO.pollAt = camoNow();
  const seq = CAMO.wsSeq, epoch = CAMO.epoch;
  try {
    const res = await fetch(CAMO_PATH, { cache: 'no-store' });
    const d = await res.json().catch(() => null);
    const date = Date.parse(res.headers.get('date') || '');
    if (Number.isFinite(date)) CAMO.skew = date - camoNow();
    if (res.ok && d && d.effective && seq === CAMO.wsSeq) camoDispatch({ type: 'snap', snap: d, epoch });
  } catch (_) {} finally { CAMO.getting = false; }
}
// POST {rotation} (or the restart); OPERATOR_REQUIRED opens the operator dialog and sends it again after the unlock.
async function camoPost(path, body) {
  let res, d = null;
  try {
    res = await fetch(path, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
    d = await res.json().catch(() => null);
  } catch (e) { return { ok: false, code: 'CONNECTION', status: 0, message: e && e.message }; }
  if (res.ok) return { ok: true, status: res.status, data: d || {} };
  return { ok: false, status: res.status, code: (d && d.code) || String(res.status), kind: d && (d.action_kind || d.kind || d.action), message: d && d.message };
}
// retire the camera calibration (armd archives it as a backup): WS command; commandRPC takes the lease, opens the
// operator dialog when needed and sends it again after the unlock
async function camoRetireWs() {
  let d;
  try { d = await commandRPC(CAMO_RETIRE, { confirm: true }, true, 15000); }
  catch (e) { return { ok: false, code: (e && e.code) || 'error', cancelled: typeof isCancelledErr === 'function' && isCancelledErr(e) }; }
  if (typeof camoMountReload === 'function') camoMountReload(); // the retired calibration's mount (fix 13: 8)
  return { ok: true, data: d || {} };
}
async function camoApply(deg, opts = {}) {
  const restart = !!opts.restart, path = restart ? CAMO_PATH + '/restart' : CAMO_PATH;
  const body = restart ? {} : { rotation: deg };
  camoDispatch({ type: 'post', target: deg, restart, playing: camoPlaying(), failCode: opts.failCode, retire: !!opts.retire });
  let backup = opts.backup || null;
  if (opts.retire && !restart) { // confirmed: the calibration goes first, then the image turns
    const rr = await camoRetireWs();
    if (!rr.ok) { camoDispatch({ type: 'postErr', code: rr.code, target: deg, retireFail: true, cancelled: rr.cancelled }); return rr; }
    backup = rr.data.backup_id || '?';
    camoDispatch({ type: 'retired', backup });
    toast(t('camo.mm.retired', { b: backup }), 'ok'); // the backup id, whatever the turn does next (fix 6)
  }
  const r = await camoPost(path, body);
  if (r.ok) {
    camoDispatch({ type: 'postOk', revision: r.data.revision, state: r.data.state, deadline_ms: r.data.deadline_ms });
    if (r.data.state !== 'ready') camoVideoDown();
    camoGet();
    return r;
  }
  camoDispatch({ type: 'postErr', code: r.code, status: r.status, kind: r.kind, target: deg, retiredBackup: backup });
  if (r.code === 'OPERATOR_REQUIRED' && !opts.retried) {
    const ok = await opRequire(path, body, { retry: true });
    if (ok) return camoApply(deg, { restart, retried: true, failCode: opts.failCode, backup });
  }
  return r;
}

/* ---- page glue ---- */
const camoPlaying = () => typeof V !== 'undefined' && !!V.playing;
const camoCtx = () => ({ now: camoNow(), action: S.obs && S.obs.action, playing: camoPlaying() });
function camoCur() { return CAMO.srv ? camoView(CAMO, camoCtx()) : { state: 'loading', cur: null, mixed: false }; }
function camoMixed() { return camoAvail() && !!(CAMO.srv && camoMixedOf(CAMO.srv.effective)); }
function camoApplying() { const v = camoAvail() ? camoCur() : null; return !!(v && v.state === 'applying'); }
function camoFailed() { const v = camoAvail() ? camoCur() : null; return !!(v && v.state === 'failed'); }
// why grasp and measure are off (null: they are not)
function camoGateWhy() {
  if (!camoAvail() || !CAMO.srv) return null;
  if (camoMixed()) return t(CAMO.srv.effective === 'flipped' ? 'camo.grasp.off.f' : 'camo.grasp.off');
  if (camoApplying() || camoFailed()) return t('camo.gate.restart');
  if (CAMO.srv.code === 'VISION_TOO_OLD' && CAMO.srv.effective !== 'deg0') return t('camo.e.VISION_TOO_OLD');
  if (camoMismatch()) return camoMismatchWhy();
  return null;
}
/* Camera geometry usable now for client-solved camera-frame jog (CO-D2/CO-D3): armd reports a ready generation that
   latched 0° or 180°, no orientation change is in progress here, and the camera calibration (if any) was made at this
   orientation. Without the capability (older armd, or the service off) camera-view jog works as before. When false,
   camMountNow leaves CFG.view.Rec null and both jog paths (browser IK, WASM frame-2) refuse with a reason. */
function camoViewReady() {
  if (!camoMountCurrent()) return false; // the camera mount of the latest calibration is not installed yet (feature on or off)
  if (!camoAvail()) return true;
  const s = CAMO.srv;
  if (!s || s.state !== 'ready' || camoDeg(s.applied) == null || CAMO.apply || camoMismatch() || CAMO.mountWait != null) return false;
  return !('generation' in s) || !!(s.generation && s.generation.instance_id != null);
}
// armd's calibration record (amendment 8): present, and the orientation it was made at (null: none, or a legacy
// calibration of unknown orientation at 180)
function camoCal(s) {
  const c = s && s.calibration;
  if (!c || typeof c !== 'object') return { present: false, orientation: null };
  return { present: !!c.present, orientation: c.orientation === 0 || c.orientation === 180 ? c.orientation : null };
}
// a calibration made at another (or an unknown) orientation than the image now: grasp, measure and camera-view jog off
function camoMismatch() {
  const s = CAMO.srv, cal = camoCal(s), cur = s ? camoDeg(s.effective) : null;
  return !!(camoAvail() && cal.present && cur != null && cal.orientation !== cur);
}
// armd's CALIBRATION_ORIENTATION_MISMATCH explained with both orientations (generic words when not known here)
function camoMismatchWhy() {
  const cal = camoCal(CAMO.srv).orientation, cur = CAMO.srv ? camoDeg(CAMO.srv.effective) : null;
  if (cur == null || cal === cur) return t('camo.mm.gate0');
  return cal == null ? t('camo.mm.gateu', { b: camoDegText(cur) }) : t('camo.mm.gate', { a: camoDegText(cal), b: camoDegText(cur) });
}
// why camera-view jog refuses (camo.jog.off while the camera restarts; the mismatch says what to do)
function camoJogWhy() { return camoMismatch() ? 'camo.mm.jog' : CAMO.mountWait != null || !camoMountCurrent() ? 'camo.mount.jog' : 'camo.jog.off'; }
// fix 14: armd publishes the committed calibration revision at the top level of the observation and of the schema (next
// to camera_mount). The installed mount is current iff the schema it came from carries the latest observed revision;
// until then camera-view jog stays fenced and the schema is reloaded. An armd without the field: no fence (as before).
// The same holds with the feature off (it also ends a stale mount after a calibration change there).
function camoMountCurrent() { return CAMO.revSeen == null || CAMO.revInstalled === CAMO.revSeen; }
function camoMountObs(o) {
  const r = o && Number.isSafeInteger(o.calibration_revision) ? o.calibration_revision : null;
  if (r == null || r === CAMO.revSeen) return;
  const was = camoMountCurrent();
  CAMO.revSeen = r;
  if (camoMountCurrent()) return;
  if (was) { if (typeof camMountNow === 'function') camMountNow(); camoViewChanged(); } // Rec null, goals of the old mount dropped
  camoMountFetch();
}
function camoMountFetch() {
  if (CAMO.revTimer) { clearTimeout(CAMO.revTimer); CAMO.revTimer = null; }
  if (typeof loadSchema === 'function') loadSchema();
}
// the calibration changed (retire, apply, restore, or elsewhere): the camera mount the jog uses is reloaded from armd's
// schema; camera-view jog (browser IK and WASM) stays fenced until a schema load started after the change has installed
// the mount of the current calibration (fix 13: 8). loadSchema retries on failure; any later load also counts.
function camoMountReload() {
  let seq; try { seq = schemaLoadSeq; } catch (_) { return; } // verify.js not loaded yet
  if (typeof loadSchema !== 'function') return;
  CAMO.mountWait = seq + 1; // the seq of the load started below (loadSchema increments first)
  if (typeof camMountNow === 'function') camMountNow(); // Rec null while waiting
  camoViewChanged(); // goals and gestures of the old mount
  loadSchema();
}
// loadSchema installed the camera mount of load `seq`, from a schema of calibration revision `rev` (verify.js)
function camoMountLoaded(seq, rev) {
  let lifted = false;
  if (Number.isSafeInteger(rev)) {
    const was = camoMountCurrent();
    CAMO.revInstalled = rev;
    if (!camoMountCurrent()) { if (!CAMO.revTimer) CAMO.revTimer = setTimeout(camoMountFetch, 1000); } // an older schema: again
    else if (!was) lifted = true;
  }
  if (CAMO.mountWait != null && seq >= CAMO.mountWait) { CAMO.mountWait = null; lifted = true; }
  if (!lifted) return;
  if (typeof camMountNow === 'function') camMountNow(); // Rec from the reloaded mount
  if (camoAvail()) camoFlush(true);
}
// armd's CAMERA_ORIENTATION_UNSUPPORTED explained for the image as it is now (mirrored or flipped)
function camoUnsupportedWhy() { return t(CAMO.srv && CAMO.srv.effective === 'flipped' ? 'camo.grasp.off.f' : 'camo.grasp.off'); }
// an error code of a refused write, in words (unknown codes are shown as they are)
// a refused retire: armd refuses it with CAMERA_ORIENTATION_UNSUPPORTED while the image is mirrored or flipped; the fix is
// in the reCamera console (fix 14, backlog 2)
function camoRetireErrText(code) { return code === 'CAMERA_ORIENTATION_UNSUPPORTED' ? t('camo.mm.err.unsup') : t('camo.mm.err', { e: camoErrText(code) }); }
function camoErrText(code) { const k = 'camo.e.' + code; return I18N.zh[k] !== undefined ? t(k) : t('camo.e.other', { c: code }); }
function camoRefuse() {
  const why = camoGateWhy();
  if (why) toast(why, 'warn', '', { act: { label: t('camo.open'), fn: () => camoOpen() } });
  return !!why;
}
function camoGateGrasp() {
  const why = camoGateWhy();
  for (const id of ['grasp-go', 'meas-go']) { const b = $(id); if (!b) continue; if (why) b.disabled = true; b.title = why || ''; }
}
// image rotation now (0 | 180) and the stamps of calibrated image-space values (missing = recorded at 0°)
function camoImageDeg() { const s = CAMO.srv; if (!camoAvail() || !s) return 0; const d = camoDeg(s.applied || s.effective); return d == null ? 0 : d; }
// E7: the video placeholder while the camera restarts or after it failed (null: video.js decides)
function camoHint() {
  if (!camoAvail() || camoPlaying()) return null;
  const v = camoCur();
  if (v.state === 'applying') return ['connecting', t('camo.v.restart'), t('camo.applying.v', { d: camoDegText(v.target) })];
  if (v.state === 'failed') {
    const un = v.code === 'VISION_UNAVAILABLE';
    return ['err', t(un ? 'camo.err.unavail.t' : 'camo.err.t'), t(un ? 'camo.err.unavail' : 'camo.err.timeout', { d: camoDegText(v.target) })];
  }
  return null;
}
// the camera view changed (orientation, restart, readiness): a pending browser-IK goal or look queue and a running
// WASM gesture or tap were computed for the old view; drop them (the arm holds where it is)
function camoViewChanged() {
  if (typeof C !== 'undefined' && C.T) { C.Tg = C.T; C.wq = [0, 0]; C.tailUntil = 0; }
  if (typeof WJ !== 'undefined') { if (WJ.state === 'Active') wjEnd('stopped'); else if (WJ.tap) wjClearTap(); }
  if (typeof CWV !== 'undefined' && CWV.plan) { CWV.plan = null; CWV.base = null; if (typeof CWZ !== 'undefined' && CWZ.open) cwRender(); } // hover plan of the old view
  if (typeof GP !== 'undefined' && (GP.state === 'shown' || GP.state === 'loading')) gpChanged(); // grip picture of the old view
  if (typeof GR !== 'undefined' && GR.tiltEdited && typeof gpEditStale === 'function') gpEditStale(); // tilt entered in the old view
}
// what the image on screen depends on: orientation, readiness, revision, camera instance
function camoViewKey() {
  const g = CAMO.srv && CAMO.srv.generation;
  return [camoImageDeg(), camoViewReady(), CAMO.srv && CAMO.srv.revision, g && g.instance_id].join();
}
// the progress in words for screen readers (one announcement per phase, not per second)
function camoProgressText(v) {
  return t('camo.applying', { d: camoDegText(v.target) }) + ' ' + t('camo.p.' + v.phase);
}
function camoChip() {
  const h = camoHint();
  return !h ? null : h[0] === 'err' ? [t('camo.v.err'), 'is-danger'] : [t('camo.v.restart'), 'is-warn'];
}
function camoVideoDown() {
  videoTeardown(); CAMO.videoDown = true;
  if (CFG.video.mjpeg) { mjpegEl.onload = null; mjpegEl.onerror = null; mjpegEl.removeAttribute('src'); }
  videoHint('connecting', () => t('v.connecting'), '');
}
function camoVideoUp() { CAMO.videoDown = false; if (!camoPlaying()) videoStart(); }
const camoChecked = () => store('rebot.camo.checked') === '1';
function camoMarkChecked() { store('rebot.camo.checked', '1'); }
function camoFirstRun() {
  if (!camoAvail() || !CAMO.srv || camoChecked() || CFG.view.qEndCam || CAMO.calibrated !== false) return false;
  const v = camoCur();
  return v.state === 'idle' || v.state === 'loading';
}

/* ---- E1: Settings › Camera image ---- */
function camoEl(tag, cls, txt) { const e = document.createElement(tag); if (cls) e.className = cls; if (txt != null) e.textContent = txt; return e; }
function camoBtn(txt, fn, cls = 'btn', id = '') { const b = camoEl('button', cls, txt); b.type = 'button'; if (id) b.id = id; b.addEventListener('click', fn); return b; }
function camoRenderSet(v) {
  const sec = $('camo-set');
  sec.hidden = !camoAvail();
  if (sec.hidden) return;
  setText($('camo-now'), v.state === 'loading' ? '--' : camoEffText(v.eff));
  const segOff = v.state === 'loading' || v.state === 'applying' || (v.state === 'busy' && v.live);
  const seg = $('camo-seg');
  seg.classList.toggle('off', segOff);
  seg.setAttribute('aria-disabled', String(segOff));
  const sel = v.state === 'pending' ? v.target : v.cur;
  for (const b of seg.querySelectorAll('button')) {
    const d = Number(b.dataset.v), pend = v.state === 'pending' && d === v.target;
    b.classList.toggle('on', d === v.cur); b.classList.toggle('pending', pend);
    b.dataset.pl = pend ? t('camo.pending') : '';
    b.setAttribute('aria-checked', String(d === sel));
    b.tabIndex = d === (sel ?? 0) ? 0 : -1;
    b.disabled = segOff;
  }
  const ex = $('camo-extra'), st = $('camo-status');
  ex.textContent = ''; st.className = 'calib-live'; st.hidden = false;
  let txt = ''; // set once at the end: an unchanged text is not announced again
  const acts = (...bs) => { const d = camoEl('div', 'camo-acts'); d.append(...bs); ex.appendChild(d); return d; };
  const d = camoDegText(v.target), other = (x) => (x === 180 ? 0 : 180);
  if (v.state === 'idle' || v.state === 'loading') txt = v.state === 'loading' ? '--' : t('camo.idle', { d: camoDegText(v.cur) }) + (v.tooOld ? ' ' + t('camo.e.VISION_TOO_OLD') : '') + (v.durability ? ' ' + t('camo.e.CAMERA_CONFIG_DURABILITY_UNKNOWN') : '');
  else if (v.state === 'pending') {
    st.hidden = true;
    const box = camoEl('div', 'camo-confirm'); box.setAttribute('role', 'group'); box.setAttribute('aria-labelledby', 'camo-cf-t');
    const p = camoEl('p'); const q = camoEl('b', '', t('camo.confirm.q', { d })); q.id = 'camo-cf-t'; p.append(q, ' ' + t('camo.confirm.d'));
    if (v.retire) box.append(p, camoEl('small', 'camo-retire', t('camo.retire'))); else box.append(p);
    const ap = camoBtn(t('camo.apply'), () => camoApply(v.target, { retire: v.retire }), 'btn btn-primary', 'camo-apply');
    ap.dataset.op = CAMO_PATH;
    const row = camoEl('div', 'camo-acts'); row.append(ap, camoBtn(t('camo.cancel'), () => camoDispatch({ type: 'cancel' }), 'btn', 'camo-cancel'));
    box.appendChild(row); ex.appendChild(box);
  } else if (v.state === 'applying') {
    st.className = 'calib-live vh'; txt = camoProgressText(v); // live region stays for the phases
    const pr = camoEl('div', 'camo-prog'), row = camoEl('div', 'row');
    row.append(camoEl('b', '', t('camo.applying', { d })), camoEl('span', 'mono', v.secs == null ? '' : v.secs + ' s'));
    const bar = camoEl('div', 'calib-bar'); bar.appendChild(camoEl('i'));
    const ol = camoEl('ol'), order = ['save', 'restart', 'frame'], at = order.indexOf(v.phase);
    order.forEach((k, i) => ol.appendChild(camoEl('li', i < at || (v.external && k === 'save') ? 'done' : i === at ? 'on' : '', t('camo.p.' + k))));
    pr.append(row, bar, ol); ex.appendChild(pr);
  } else if (v.state === 'success') {
    st.hidden = true;
    const ok = camoEl('div', 'calib-live ok', t('camo.ok', { d })); ok.setAttribute('role', 'status');
    ex.append(ok);
    if (v.retired) ex.append(camoEl('small', '', t('camo.retired.after', { b: v.backup || '?' })));
    acts(camoBtn(t('camo.looks'), () => { camoMarkChecked(); camoDispatch({ type: 'dismiss' }); }, 'btn btn-primary', 'camo-looks'),
      v.from != null ? camoBtn(t('camo.undo', { d: camoDegText(v.from) }), () => camoApply(v.from), 'btn', 'camo-undo') : camoEl('span'));
  } else if (v.state === 'failed') {
    st.hidden = true;
    const un = v.code === 'VISION_UNAVAILABLE';
    const w = camoEl('div', 'tools-warn err'); w.setAttribute('role', 'alert');
    w.append(camoEl('b', '', t(un ? 'camo.err.unavail.t' : 'camo.err.t')), t(un ? 'camo.err.unavail' : 'camo.err.timeout', { d }));
    if (v.restartErr) w.append(camoEl('span', 'camo-rs-err', ' ' + t('camo.err.restart', { e: camoErrText(v.restartErr), d })));
    ex.appendChild(w);
    const rs = camoBtn(t('camo.restart'), () => camoApply(v.target, { restart: true, failCode: v.code }), 'btn btn-primary', 'camo-restart');
    rs.dataset.op = CAMO_PATH + '/restart';
    const back = v.from != null && v.from !== v.target ? camoBtn(t('camo.undo', { d: camoDegText(v.from) }), () => camoApply(v.from), 'btn', 'camo-back') : null;
    const a = acts(rs); if (back) a.appendChild(back); else a.classList.add('one');
  } else if (v.state === 'writeFailed') {
    st.className = 'calib-live err';
    txt = v.retiredBackup ? t('camo.retire.postfail', { b: v.retiredBackup, e: camoErrText(v.e) }) : v.retire ? camoRetireErrText(v.e) : t('camo.err.write', { e: camoErrText(v.e) });
  } else if (v.state === 'durability') {
    st.className = 'calib-live err'; txt = t('camo.e.CAMERA_CONFIG_DURABILITY_UNKNOWN') + (v.backup ? ' ' + t('camo.retired.after', { b: v.backup }) : '');
  } else if (v.state === 'busy') {
    st.className = 'calib-live warn'; txt = camoBusyText(v);
  } else if (v.state === 'mixed') {
    st.hidden = true;
    const w = camoEl('div', 'tools-warn'); w.setAttribute('role', 'alert');
    w.append(camoEl('b', '', t(v.eff === 'flipped' ? 'camo.mixed.f' : 'camo.mixed.m')), t('camo.mixed.d'));
    ex.appendChild(w);
    const keep = camoFixKeep(v.eff);
    acts(camoBtn(t('camo.fix.keep', { d: camoDegText(keep) }), () => camoSelect(keep, true), 'btn btn-primary', 'camo-fix-keep'),
      camoBtn(t('camo.fix.other', { d: camoDegText(other(keep)) }), () => camoSelect(other(keep), true), 'btn', 'camo-fix-other')).classList.add('one');
  } else if (v.state === 'mismatch') {
    st.hidden = true;
    camoRenderMismatch(ex, v);
  } else if (v.state === 'ext') {
    st.className = 'calib-live warn';
    const when = CAMO.note && CAMO.note.at ? ' (' + new Date(CAMO.note.at).toLocaleTimeString(LANG === 'zh' ? 'zh-CN' : 'en-GB', { hour: '2-digit', minute: '2-digit' }) + ')' : '';
    txt = v.dropped != null ? t('camo.ext.drop', { d: camoDegText(v.dropped) }) : camoExtText(v.eff) + when;
  }
  if (v.state === 'writeFailed' || v.state === 'durability') { st.setAttribute('role', 'alert'); st.removeAttribute('aria-live'); }
  else { st.setAttribute('role', 'status'); st.setAttribute('aria-live', 'polite'); }
  // the backup id of a retire and an uncertain durability stay visible while the camera restarts or failed (fix 8: 12)
  const nt = CAMO.notice;
  if (nt && !['success', 'durability'].includes(v.state) && !(v.state === 'writeFailed' && v.retiredBackup)) {
    const line = [nt.durability ? t('camo.e.CAMERA_CONFIG_DURABILITY_UNKNOWN') : '', nt.backup ? t('camo.retired.after', { b: nt.backup }) : ''].filter(Boolean).join(' ');
    if (line) { const n = camoEl('div', 'calib-live warn camo-notice', line); n.setAttribute('role', 'status'); ex.appendChild(n); }
  }
  setText(st, txt);
  ex.hidden = !ex.childElementCount;
}
function camoBusyText(v) {
  if (v.why === 'vision') return t('camo.busy.vision');
  if (v.why === 'other') return t('camo.busy.other');
  if (v.why === 'calib') return t('camo.busy.calib'); // armd's camera-setup reservation (fix 8)
  return t('camo.busy', { a: t('camo.busy.' + v.a) });
}
// changed elsewhere: the value in words (a mirrored / flipped image has its own sentence, no enum tokens)
function camoExtText(eff) {
  if (camoMixedOf(eff)) return t('camo.ext.mixed', { m: t(eff === 'flipped' ? 'camo.mixed.f' : 'camo.mixed.m') });
  return t('camo.ext', { d: camoEffText(eff) });
}
function camoSelect(deg, focusConfirm) {
  if ($('camo-seg').classList.contains('off')) return;
  camoDispatch({ type: 'select', deg });
  if (focusConfirm && $('camo-apply')) $('camo-apply').focus({ preventScroll: true });
}
// open Settings at the section; pending: preselect that value (the confirm box shows)
function camoOpen(opts = {}) {
  if (!camoAvail()) return;
  if ($('sset').hidden) ssetOpen(true);
  if (opts.pending != null) camoSelect(opts.pending, false);
  camoFlush(true);
  $('camo-set').scrollIntoView({ block: 'nearest' });
  const f = $('camo-apply') || $('camo-seg').querySelector('button[tabindex="0"]');
  if (f && !f.disabled) f.focus({ preventScroll: true });
}

/* ---- E1 preview: the video frame copied into the drawer every 500 ms ---- */
function camoPreview() {
  const cv = $('camo-pv-cv'), ph = $('camo-pv-ph'), guide = $('camo-guide');
  const playing = camoPlaying(), src = V.mode === 'mjpeg' ? mjpegEl : videoEl;
  const w = cv.clientWidth, h = cv.clientHeight;
  let drawn = false;
  if (playing && w && h) {
    const sw = src.videoWidth || src.naturalWidth, sh = src.videoHeight || src.naturalHeight;
    if (sw && sh) {
      const dpr = Math.min(2, window.devicePixelRatio || 1);
      if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
      const g = cv.getContext('2d'), k = Math.min(cv.width / sw, cv.height / sh), dw = sw * k, dh = sh * k;
      g.fillStyle = '#1f2937'; g.fillRect(0, 0, cv.width, cv.height);
      try { g.drawImage(src, (cv.width - dw) / 2, (cv.height - dh) / 2, dw, dh); drawn = true; } catch (_) {}
    }
  }
  ph.hidden = drawn; guide.hidden = !drawn;
  if (!drawn) setText(ph, camoApplying() ? t('camo.v.restart') + '…' : t('camo.pv.none'));
}
function camoOnSset(open) {
  clearInterval(CAMO.pvTimer); CAMO.pvTimer = null;
  if (!open || !camoAvail()) return;
  camoGet(); camoFlush(true); camoPreview();
  CAMO.pvTimer = setInterval(camoPreview, 500);
}

/* ---- calibration made at the other image orientation (CO-D3): no conversion; the two ways out ---- */
function camoRenderMismatch(ex, v) {
  const known = v.cal === 0 || v.cal === 180, a = camoDegText(v.cal), b = camoDegText(v.cur);
  const w = camoEl('div', 'tools-warn'); w.setAttribute('role', 'alert');
  w.append(camoEl('b', '', t('camo.mm.t')), known ? t('camo.mm.d', { a, b }) : t('camo.mm.du', { b }));
  ex.appendChild(w);
  const acts = camoEl('div', 'camo-acts stack');
  const recal = camoBtn(t('camo.mm.recal'), () => camoRetire(), 'btn btn-primary', 'camo-mm-recal');
  recal.dataset.op = CAMO_RETIRE;
  acts.append(recal);
  if (known) { // a legacy calibration of unknown orientation: never offer turning back (CO-D4 R2)
    const back = camoBtn(t('camo.mm.back', { a }), () => camoApply(v.cal), 'btn', 'camo-mm-back');
    back.dataset.op = CAMO_PATH;
    acts.append(back);
  }
  ex.appendChild(acts);
  if (CAMO.retireErr) ex.appendChild(camoEl('div', 'calib-live err', camoRetireErrText(CAMO.retireErr)));
}
// "Remove camera calibration and recalibrate": armd archives the calibration (backup kept), then the wizard opens
async function camoRetire() {
  CAMO.retireErr = null;
  const r = await camoRetireWs();
  if (r.ok) {
    toast(t('camo.mm.retired', { b: r.data.backup_id || '?' }), 'ok'); camoGet();
    ssetOpen(false); if (typeof cwOpen === 'function') cwOpen(true);
    return r;
  }
  CAMO.retireErr = r.cancelled ? null : r.code; camoFlush(true); // cancelled: the take-control dialog says why
  return r;
}

// armd's calibration intrinsics carry the capture stamp (written together with rebot-vision's stamped intrinsics): then
// rebot-vision keeps ArUco poses off at the other orientation. null until read; re-read when the record changes.
function camoCalStamped() {
  const k = CAMO.srv ? CAMO.srv.revision + ':' + JSON.stringify(camoCal(CAMO.srv)) : '';
  if (CAMO.stampKey !== k) {
    CAMO.stampKey = k; CAMO.stamped = null;
    fetch('/api/v1/calibration', { cache: 'no-store' }).then((r) => r.json()).then((c) => {
      const i = c && c.calibration && c.calibration.intrinsics;
      if (CAMO.stampKey !== k) return;
      CAMO.stamped = !!(i && i.capture_rotation_deg != null);
      if (typeof CWZ !== 'undefined' && CWZ.open) cwRender();
    }).catch(() => {});
  }
  return CAMO.stamped === true;
}
// calibration apply / restore replies name the image-space task overrides they dropped ("task.field", made at another
// or an unknown orientation, fix 10): the success text lists them so the user picks them again
function camoDroppedText(r) {
  const d = r && Array.isArray(r.dropped_task_overrides) ? r.dropped_task_overrides.filter((x) => typeof x === 'string') : [];
  return d.length ? ' ' + t('camo.dropped', { l: d.join(', ') }) : '';
}
/* ---- E4: calibration wizard cue (board / place steps, before the first capture) ---- */
function camoWizardCue(body) {
  // the old calibration was made at the other (or an unknown) orientation: recalibration starts with "Remove camera
  // calibration and recalibrate". ArUco poses are off only when the record comes from stamped intrinsics (fix 9: 9);
  // a record from the grasp setup alone leaves them on.
  if (camoMismatch()) {
    const box = camoEl('div', 'tools-warn camo-cw'); box.id = 'camo-cw-mm'; box.setAttribute('role', 'alert');
    const b = camoBtn(t('camo.mm.recal'), () => camoRetire(), 'btn btn-primary', 'camo-cw-mm-btn');
    b.dataset.op = CAMO_RETIRE;
    const known = camoCal(CAMO.srv).orientation != null, d = !known ? 'camo.cw.mm.du' : camoCalStamped() ? 'camo.cw.mm.d' : 'camo.cw.mm.dg';
    box.append(camoEl('b', '', t('camo.cw.mm.t')), camoEl('span', '', t(d)), b);
    body.appendChild(box);
    return;
  }
  if (!camoAvail() || !CAMO.srv || camoMixed() || (typeof CWZ !== 'undefined' && CWZ.views && CWZ.views.length)) return;
  const cur = camoDeg(CAMO.srv.effective), to = cur === 180 ? 0 : 180;
  const box = camoEl('div', 'tools-warn camo-cw'); box.id = 'camo-cw';
  box.append(camoEl('b', '', t('camo.cw.t')), camoEl('span', '', t('camo.cw.d')),
    camoBtn(t('camo.cw.btn', { d: camoDegText(to) }), () => camoOpen({ pending: to }), 'btn', 'camo-cw-btn'));
  body.appendChild(box);
}

/* ---- camera generation (contract amendment 2): geometry is valid only for the vision instance and orientation
   that produced the frame. Box submissions and calibration samples carry it; armd refuses a stale one. ---- */
// the generation of a detection frame / trigger reply (its own fields) or of a JPEG snapshot (armd's X-Vision-*
// headers only). No fallback to the generation armd reports now: a frame without provenance has none (review 3).
function camoFrameGen(raw, headers) {
  const r = raw && typeof raw === 'object' && !Array.isArray(raw) ? raw : null;
  const h = (k) => (headers && typeof headers.get === 'function' ? headers.get(k) : null);
  const inst = headers ? h('x-camera-instance-id') ?? h('x-vision-instance-id') : r && (r.instance_id ?? (r.result && r.result.instance_id)); // armd snapshot headers
  const epoch = headers ? h('x-camera-epoch') : null; // armd sets it only when the camera epoch held across the fetch
  const seq = headers ? h('x-vision-frame-seq') : r && r.frame_seq; // never frame_id (fix 7: 10)
  return {
    instance_id: inst != null && inst !== '' ? String(inst) : null,
    frame_seq: inst != null && seq != null && Number.isFinite(Number(seq)) ? Number(seq) : null,
    rotation_deg: camoImageDeg(), revision: CAMO.srv ? CAMO.srv.revision : null,
    // armd's camera epoch is an unsigned integer on the wire (camera_epoch); a non-numeric header counts as absent
    ...(headers ? { epoch: epoch != null && /^\d+$/.test(String(epoch)) ? Number(epoch) : null } : {}),
  };
}
// fingertip frames of one measurement (every contributing frame, amendment 9): each carries armd's X-Camera-Epoch and
// all carry the same one (frames without it have no provenance); else the measurement is not used
function camoTipFramesOk(gens) {
  if (!camoAvail()) return true;
  if (!gens.length || gens.some((g) => !g || g.epoch == null || g.instance_id == null)) return false; // instance + epoch (fix 5 F)
  return gens.every((g) => g.epoch === gens[0].epoch && g.instance_id === gens[0].instance_id && g.rotation_deg === camoImageDeg());
}
// stamp a parsed detection list with its frame's generation (the selection keeps it)
function camoStampGen(list, raw) { if (Array.isArray(list) && camoAvail()) list.gen = camoFrameGen(raw); return list; }
// body field of a grasp / measure submission: the generation of the frame the box was picked in
function camoGenBody(gen) {
  if (!camoAvail() || !gen || gen.instance_id == null) return {}; // no provenance: untagged (armd's rule decides)
  return { generation: { instance_id: gen.instance_id, frame_seq: gen.frame_seq } };
}
// the generation of the view an image-space grasp-setup edit (camera tilt) is entered in, captured when the edit starts
// (fix 11: 7, gpEditBegin): the detection frame on screen when it is fresh, else a camera snapshot's armd headers; none
// without provenance (armd refuses). Never called at save time. The grip point is bound to the picture it was tapped in
// (grip_pick.js, fix 9: 8), never stamped here.
const CAMO_SETUP_KEYS = ['grip_pixel_norm', 'cx_px', 'cy_px', 'camera_tilt_deg'];
async function camoSetupGen(patch) {
  if (!camoAvail() || !patch || !CAMO_SETUP_KEYS.some((k) => k in patch) || 'grip_pixel_norm' in patch) return null;
  const d = S.detections && S.detections.gen, fresh = S.detLastReceivedAt && performance.now() - S.detLastReceivedAt < 1500;
  if (d && fresh && d.instance_id != null && d.frame_seq != null) return { instance_id: d.instance_id, frame_seq: d.frame_seq };
  try {
    const r = await fetch('/api/v1/camera/snapshot', { cache: 'no-store' });
    const g = camoFrameGen(null, r.headers);
    if (r.ok && g.instance_id != null && g.epoch != null) return { instance_id: g.instance_id, camera_epoch: g.epoch, kind: 'snapshot' };
  } catch (_) {}
  return null;
}
// armd refused a box because the camera restarted since that frame: drop the selection, the user detects again
function camoGenChanged() {
  GR.sel = null;
  if (MS.state && MS.state !== 'running') msClose();
  renderGrasp();
}
// calibration samples: every hand-eye view and fingertip snapshot carries its generation. A sample of another generation
// (orientation changed, camera restarted) drops the captured views; a loaded device session is checked by orientation
// (its instance is gone anyway, armd checks the stored stamps at apply).
function camoSampleStale(g, cur, loaded) {
  if (!g) return false;
  if ((Number(g.rotation_deg) || 0) !== cur.rotation_deg) return true;
  if (loaded) return false;
  return cur.state !== 'ready' || (g.revision != null && cur.revision != null && g.revision !== cur.revision)
    || (g.instance_id != null && cur.instance_id != null && g.instance_id !== cur.instance_id);
}
function camoCalibSamples() {
  if (typeof CWZ === 'undefined') return [];
  const out = CWZ.views.map((v) => [v.generation, !!v.loaded]);
  if (typeof CWV !== 'undefined' && CWV.tip && Array.isArray(CWV.tipGens)) for (const g of CWV.tipGens) out.push([g, false]);
  return out;
}
function camoCalibGuard() {
  const samples = camoCalibSamples();
  if (!samples.length || !CAMO.srv) return;
  const g = CAMO.srv.generation || {};
  const cur = { rotation_deg: camoImageDeg(), state: CAMO.srv.state, revision: CAMO.srv.revision, instance_id: g.instance_id ?? null };
  if (!samples.some(([sg, loaded]) => camoSampleStale(sg, cur, loaded))) return;
  if (CWZ.running && typeof cwStop === 'function') cwStop();
  Object.assign(CWZ, { views: [], plan: [], idx: 0, est: null, refined: false, solve: null, dry: null, applied: null, ownAction: null, place: 0, saved: [],
    sessionId: null, sessionAt: null, sessionWarn: '', loaded: null, verify: null, X0: null });
  cwvReset(); CWV.tipGens = null;
  if (!['board', 'place'].includes(CWZ.step)) CWZ.step = 'place';
  cwSetStatus(t('camo.cw.dropped'), 'warn');
  toast(t('camo.cw.dropped'), 'warn');
  if (CWZ.open) cwRender();
}
// a session from the device captured in another orientation (no stamp = 0°): not loaded
function camoSessionStale(s) {
  if (!camoAvail() || !s || !Array.isArray(s.views)) return false;
  for (const v of s.views) v.loaded = true;
  // the orientation armd persisted in the session file (CO-D4 R6); a session from before it: 0 (legacy rule R2)
  const rot = () => (s.orientation === 180 ? 180 : 0);
  return s.views.some((v) => rot(v) !== camoImageDeg());
}
// calibration apply: capture {orientation, generations} of every contributing sample (views, loaded views, fingertip
// frames), all at one orientation (CO-D4 R6). Samples without provenance are listed as such: armd refuses them.
function camoCaptureBody(body) {
  if (!camoAvail() || !body || typeof CWZ === 'undefined') return body;
  const samples = camoCalibSamples();
  if (!samples.length) return body;
  // never filtered (fix 6, codex C2): a sample without provenance is sent as {instance_id: null, frame_seq: null}
  const gens = samples.map(([g]) => g || { instance_id: null, frame_seq: null, rotation_deg: null });
  // amendment 10: detection frames {instance_id, frame_seq}; JPEG snapshots (fingertip) {instance_id, camera_epoch, kind}
  const entry = (g) => ('epoch' in g ? { instance_id: g.instance_id ?? null, camera_epoch: g.epoch ?? null, kind: 'snapshot' } : { instance_id: g.instance_id ?? null, frame_seq: g.frame_seq ?? null });
  const key = (g, i) => (g.instance_id == null ? 'none:' + i : 'epoch' in g ? 's:' + g.instance_id + ':' + g.epoch : g.instance_id + ':' + g.frame_seq);
  const uniq = [...new Map(gens.map((g, i) => [key(g, i), entry(g)])).values()];
  const withRot = gens.find((g) => g.rotation_deg === 0 || g.rotation_deg === 180);
  return { ...body, capture: { orientation: withRot ? withRot.rotation_deg : camoImageDeg(), generations: uniq } };
}

/* ---- everything outside the section: banner, chip, grasp row, Settings dot, video, jog frame, toasts ---- */
function camoRenderOutside(v) {
  const av = camoAvail();
  const mixed = av && v.mixed, mm = av && camoMismatch(), show = mixed || mm;
  const bn = $('camo-banner');
  bn.hidden = !show;
  const calO = camoCal(CAMO.srv).orientation;
  if (show) setText($('camo-banner-open'), mm ? (calO == null ? t('camo.mm.banneru') : t('camo.mm.banner', { a: camoDegText(calO) })) : t(v.eff === 'flipped' ? 'camo.banner.f' : 'camo.banner'));
  bn.classList.toggle('low', show && !$('cal-stale').hidden);
  const first = camoFirstRun();
  $('camo-chip').hidden = !first;
  if (av) $('btn-sset').classList.toggle('attn', show || first);
  $('gset-camo').hidden = !av;
  if (av) setText($('gset-camo-v'), v.state === 'loading' ? '--' : camoEffText(v.eff));
}
function camoFlush(force) {
  if (!camoAvail()) return;
  const v = camoCur();
  for (const e of CAMO.out.splice(0)) {
    if (e.checked) camoMarkChecked();
    if (e.toast === 'ext') toast(camoExtText(e.eff), 'warn');
    else if (e.toast === 'drop') toast(t('camo.ext.drop', { d: camoDegText(e.d) }), 'warn');
    else if (e.toast === 'busy') toast(camoBusyText(e), 'warn', e.why === 'vision' ? '' : e.why === 'other' ? 'CAMERA_ORIENTATION_BUSY' : e.why === 'calib' ? 'CALIBRATION_BUSY' : 'MOTION_BUSY'); // VISION_BUSY: its generic hint is about grasps
  }
  const ck = JSON.stringify(camoCal(CAMO.srv)); // a calibration change elsewhere (another client, the console): reload the mount
  if (CAMO.srv && ck !== CAMO.calKey) { const first = CAMO.calKey == null; CAMO.calKey = ck; if (!first) camoMountReload(); }
  const key = JSON.stringify(v) + LANG + (CAMO.note && CAMO.note.at) + $('cal-stale').hidden + camoChecked() + CAMO.calibrated + !!CFG.view.qEndCam + camoPlaying();
  if (!force && key === CAMO.key) return;
  CAMO.key = key;
  const was = CAMO.prevState, sig = v.state + ':' + (v.phase || '') + ':' + camoPlaying(); CAMO.prevState = sig;
  camoRenderSet(v);
  camoRenderOutside(v);
  if (was !== sig) {
    if (v.state === 'success' && !$('sset').hidden && $('camo-looks')) $('camo-looks').focus({ preventScroll: true });
    renderDetToggle();
    if (!$('sset').hidden) camoPreview();
    if (lastHint) videoHint(...lastHint); // the placeholder follows (camoHint)
  }
  const img = camoViewKey();
  if (img !== CAMO.imgDeg) { const first = CAMO.imgDeg === 0; CAMO.imgDeg = img; camMountNow(); if (!first) camoViewChanged(); }
}
// frame loop (~16 Hz): observation field, apply progress, GET fallback when the observation lacks the field
function renderCamo() {
  camoMountObs(S.obs); // calibration_revision (fix 14), feature on or off
  if (!camoAvail()) return;
  if (S.ws !== CAMO.sock) { CAMO.sock = S.ws; CAMO.epoch++; } // a new telemetry socket: armd may have restarted
  const o = S.obs && S.obs.camera_orientation;
  if (o && o.effective) {
    const k = JSON.stringify(o);
    if (k !== CAMO.obsKey) {
      const rev = CAMO.srv && CAMO.srv.revision;
      CAMO.obsKey = k; CAMO.wsSeq++; camoReduce(CAMO, { type: 'snap', snap: o, now: camoNow(), epoch: CAMO.epoch });
      if (rev != null && o.revision !== rev) camoGet(); // changed_at_ms / source / configured come with GET
    }
  } else if ((CAMO.apply || (CAMO.srv && CAMO.srv.state === 'restarting')) && camoNow() - CAMO.pollAt > 1500) camoGet();
  // the stream of the old camera process is stale: drop it while vision restarts (also a restart started elsewhere)
  if (!CAMO.videoDown && CAMO.srv && CAMO.srv.state === 'restarting') camoVideoDown();
  if (CAMO.videoDown && CAMO.srv && CAMO.srv.state === 'ready' && CAMO.srv.applied) camoVideoUp();
  camoReduce(CAMO, { type: 'tick', now: camoNow(), playing: camoPlaying(), skew: CAMO.skew });
  camoCalibGuard();
  camoFlush();
}
function camoOnCaps() {
  if (!camoAvail()) {
    for (const id of ['camo-set', 'gset-camo', 'camo-chip', 'camo-banner']) $(id).hidden = true;
    return;
  }
  camoGet();
  if (CAMO.calibrated == null) {
    fetch('/api/v1/calibration', { cache: 'no-store' }).then((r) => r.json()).then((c) => { CAMO.calibrated = !!(c && c.calibrated); camoFlush(true); }).catch(() => {});
  }
}

$('camo-seg').addEventListener('click', (e) => {
  const b = e.target.closest('button');
  if (b && !b.disabled) camoSelect(Number(b.dataset.v), true);
});
$('camo-seg').addEventListener('keydown', (e) => {
  if (!['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown'].includes(e.key)) return;
  e.preventDefault();
  const bs = [...$('camo-seg').querySelectorAll('button')], i = bs.indexOf(document.activeElement);
  const n = bs[(Math.max(0, i) + 1) % bs.length];
  if (n.disabled) return;
  camoSelect(Number(n.dataset.v), false); // selection does not apply
  n.focus({ preventScroll: true });
});
// Escape cancels a pending choice before it closes the drawer
document.addEventListener('keydown', (e) => {
  if (e.key !== 'Escape' || $('sset').hidden || CAMO.pending == null) return;
  e.stopImmediatePropagation(); e.preventDefault();
  camoDispatch({ type: 'cancel' });
  const f = $('camo-seg').querySelector('button[tabindex="0"]'); if (f) f.focus({ preventScroll: true });
}, true);
$('gset-camo-btn').addEventListener('click', () => { gsetOpen(false); camoOpen(); });
$('camo-chip').addEventListener('click', () => camoOpen());
$('camo-banner-open').addEventListener('click', () => camoOpen());
$('vhint-camo').addEventListener('click', () => { const v = camoCur(); if (v.state === 'failed') camoApply(v.target, { restart: true, failCode: v.code }); });
i18nHooks.push(() => camoFlush(true));
