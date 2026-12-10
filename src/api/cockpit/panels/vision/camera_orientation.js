/* =================================================================
   Camera image orientation (capability camera_orientation, version 1).
   GET/POST /api/v1/vision/orientation, POST /api/v1/vision/orientation/restart, observation.camera_orientation
   {effective, applied, revision, state, code}. Settings › Camera image (#camo-set) is the only control; the grasp
   settings row, the calibration wizard cue, the first-run HUD chip, the mixed-state banner and the video placeholder
   link to it. Image-space values (grip_pixel_norm) and the camera-view jog frame follow the image's 180° turn.
   Everything stays hidden on an armd without the capability.
   Pure parts (camoReduce, camoView, camoGripMap, camoRec, ...) are exercised by tests/test_cockpit_camera_orientation.js.
   ================================================================= */
const CAMO_PATH = '/api/v1/vision/orientation';
const CAMO_TIMEOUT_MS = 30000;   // no image after this long = failure (placeholder until measured on the device)
const CAMO_RACE_MS = 8000;       // a MOTION_BUSY refusal stays in the section this long
const CAMO = {
  srv: null,       // last orientation view from armd (GET or observation)
  pending: null,   // 0 | 180 chosen, not applied yet
  apply: null,     // { target, from, rev, posting, at, prePlaying, restart, sawRestart }
  result: null,    // { kind: 'success' | 'failed' | 'write' | 'busy' | 'drop', ... }
  note: null,      // { d, at }: changed elsewhere
  out: [],         // events for the page (toasts)
  key: '', imgDeg: 0, prevState: '', videoDown: false, calibrated: null, pvTimer: null, pollAt: 0, getting: false, obsKey: '',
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
// a normalized image point recorded at rotation `from` seen at rotation `to` (0 <-> 180: x' = 1 - x, y' = 1 - y)
function camoGripMap(p, from, to) {
  if (!Array.isArray(p) || p.length < 2) return p;
  return ((((Number(to) || 0) - (Number(from) || 0)) % 360) + 360) % 360 === 180 ? [1 - p[0], 1 - p[1]] : [p[0], p[1]];
}
// R_end_cam of the image turned by `deg` about the optical axis: R * Rz(180) negates the camera x and y columns
function camoRec(R, deg) {
  if (!R || ((((Number(deg) || 0) % 360) + 360) % 360) !== 180) return R;
  return R.map((row) => [-row[0], -row[1], row[2], ...row.slice(3)]);
}

/* ---- state machine: camoReduce(model, event) -> model; the page shows camoView(model, ctx) ---- */
function camoReduce(m, ev) {
  const now = ev.now || 0;
  switch (ev.type) {
    case 'snap': {
      const s = ev.snap || {}, prev = m.srv;
      m.srv = Object.assign({}, prev || {}, s);
      if (!prev || prev.revision == null) return m; // first view: the baseline
      const a = m.apply;
      if (a && s.revision === a.rev && (s.state === 'restarting' || s.applied == null)) a.sawRestart = true;
      if (s.revision === prev.revision) return m;
      if (a && a.posting) return m; // our POST is in flight: its reply says which revision is ours
      if (a && a.rev != null && s.revision === a.rev) return m;
      // armd restarted (revision reset) or another writer: a newer revision supersedes ours
      if (a && a.rev != null) { m.result = { kind: 'drop', d: a.target, at: now }; m.apply = null; m.out.push({ toast: 'drop', d: a.target }); }
      if (s.effective && s.effective !== prev.effective) {
        if (m.pending != null) { m.out.push({ toast: 'drop', d: m.pending }); m.result = { kind: 'drop', d: m.pending, at: now }; m.pending = null; }
        m.note = { d: s.effective, at: s.changed_at_ms || null };
        m.out.push({ toast: 'ext', eff: s.effective, checked: true });
      }
      return m;
    }
    case 'select': {
      const cur = m.srv ? camoDeg(m.srv.effective) : null;
      m.pending = ev.deg === cur ? null : ev.deg;
      m.result = null; m.note = null;
      return m;
    }
    case 'cancel': m.pending = null; return m;
    case 'post':
      m.apply = { target: ev.target, from: m.srv ? camoDeg(m.srv.effective) : null, rev: null, posting: true, at: now, prePlaying: !!ev.playing, restart: !!ev.restart, sawRestart: false };
      m.pending = null; m.result = null; m.note = null;
      return m;
    case 'postOk': {
      const a = m.apply;
      if (!a) return m;
      a.posting = false;
      if (a.restart) { a.rev = m.srv ? m.srv.revision : null; a.at = now; return m; }
      a.rev = ev.revision;
      if (ev.state === 'ready') { m.apply = null; return m; } // already set: nothing restarts
      if (m.srv && m.srv.revision != null && ev.revision != null && m.srv.revision > ev.revision) { m.result = { kind: 'drop', d: a.target, at: now }; m.apply = null; m.out.push({ toast: 'drop', d: a.target }); }
      return m;
    }
    case 'postErr': {
      const a = m.apply;
      m.apply = null;
      const target = a ? a.target : ev.target;
      if (ev.code === 'OPERATOR_REQUIRED') { if (!(a && a.restart)) m.pending = target; return m; }
      if (ev.code === 'MOTION_BUSY') { m.result = { kind: 'busy', a: ev.kind || 'motion', at: now }; m.out.push({ toast: 'busy', a: ev.kind || 'motion' }); return m; }
      if (ev.code === 'CAMERA_ORIENTATION_BUSY') { m.result = { kind: 'busy', other: true, at: now }; m.out.push({ toast: 'busyOther' }); return m; }
      m.result = { kind: 'write', e: ev.code || String(ev.status || 'error'), d: target, restart: !!(a && a.restart), at: now };
      return m;
    }
    case 'tick': {
      const a = m.apply, s = m.srv;
      if (m.result && (m.result.kind === 'busy') && now - m.result.at > CAMO_RACE_MS) m.result = null;
      if (m.result && m.result.kind === 'failed' && s && s.state === 'ready' && camoDeg(s.applied) === m.result.d && ev.playing) m.result = null;
      if (!a) return m;
      if (now - a.at > CAMO_TIMEOUT_MS) { m.result = { kind: 'failed', code: 'VISION_RESTART_TIMEOUT', d: a.target, from: a.from }; m.apply = null; return m; }
      if (a.posting || !s || s.revision !== a.rev) return m;
      if (s.state === 'failed') { m.result = { kind: 'failed', code: s.code || 'VISION_RESTART_TIMEOUT', d: a.target, from: a.from }; m.apply = null; return m; }
      const settled = s.state === 'ready' && camoDeg(s.applied) === a.target && (!a.restart || a.sawRestart);
      if (settled && (ev.playing || !a.prePlaying)) {
        m.result = a.restart ? null : { kind: 'success', d: a.target, from: a.from };
        m.apply = null;
        m.out.push({ checked: !a.restart });
      }
      return m;
    }
    case 'dismiss': m.result = null; m.note = null; return m;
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
    const settled = !a.posting && s.revision === a.rev && s.state === 'ready' && camoDeg(s.applied) === a.target && (!a.restart || a.sawRestart);
    const phase = a.posting && !a.restart ? 'save' : settled ? 'frame' : 'restart';
    return { ...base, state: 'applying', target: a.target, phase, secs: Math.max(0, Math.floor((ctx.now - a.at) / 1000)), restart: !!a.restart };
  }
  if (r && r.kind === 'failed') return { ...base, state: 'failed', code: r.code, target: r.d, from: r.from };
  if (s.state === 'failed') return { ...base, state: 'failed', code: s.code || 'VISION_UNAVAILABLE', target: cur, from: null };
  if (s.state === 'restarting') return { ...base, state: 'applying', target: cur, phase: 'restart', secs: null, external: true };
  if (r && r.kind === 'write') return { ...base, state: 'writeFailed', e: r.e, target: r.d };
  if (r && r.kind === 'success') return { ...base, state: 'success', target: r.d, from: r.from };
  const live = camoActionKind(ctx.action);
  if (live) return { ...base, state: 'busy', a: live, live: true };
  if (r && r.kind === 'busy') return { ...base, state: 'busy', a: r.a, other: !!r.other, live: false };
  if (m.pending != null) return { ...base, state: 'pending', target: m.pending };
  if (mixed) return { ...base, state: 'mixed' };
  if (r && r.kind === 'drop') return { ...base, state: 'ext', dropped: r.d };
  if (m.note) return { ...base, state: 'ext', at: m.note.at };
  return { ...base, state: 'idle' };
}

/* ---- armd I/O ---- */
const camoAvail = () => !!(S.caps && S.caps.camera_orientation);
const camoNow = () => Date.now();
const camoDegText = (d) => (d == null ? '--' : d + '°');
function camoEffText(eff) { const d = camoDeg(eff); return d != null ? camoDegText(d) : eff ? t('camo.state.' + eff) : '--'; }
function camoDispatch(ev) {
  camoReduce(CAMO, Object.assign({ now: camoNow() }, ev));
  camoFlush();
}
async function camoGet() {
  if (CAMO.getting) return;
  CAMO.getting = true; CAMO.pollAt = camoNow();
  try {
    const res = await fetch(CAMO_PATH, { cache: 'no-store' });
    const d = await res.json().catch(() => null);
    if (res.ok && d && d.effective) camoDispatch({ type: 'snap', snap: d });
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
async function camoApply(deg, opts = {}) {
  const restart = !!opts.restart, path = restart ? CAMO_PATH + '/restart' : CAMO_PATH, body = restart ? {} : { rotation: deg };
  camoDispatch({ type: 'post', target: deg, restart, playing: camoPlaying() });
  const r = await camoPost(path, body);
  if (r.ok) {
    camoDispatch({ type: 'postOk', revision: r.data.revision, state: r.data.state });
    if (r.data.state !== 'ready') camoVideoDown();
    camoGet();
    return r;
  }
  camoDispatch({ type: 'postErr', code: r.code, status: r.status, kind: r.kind, target: deg });
  if (r.code === 'OPERATOR_REQUIRED' && !opts.retried) {
    const ok = await opRequire(path, body, { retry: true });
    if (ok) return camoApply(deg, { restart, retried: true });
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
  return null;
}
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
function camoViewDeg() { return camoImageDeg() - (CFG.view.qEndCam ? Number(CFG.view.qEndCamRot) || 0 : 0); }
const camoGripStamp = () => Number(GR.setup && GR.setup.capture_rotation_deg) || 0;
function camoGripView(gp) { return Array.isArray(gp) ? camoGripMap(gp, camoGripStamp(), camoImageDeg()) : gp; }
function camoGripStore(pt) { return camoGripMap(pt, camoImageDeg(), camoGripStamp()); }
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
  ex.textContent = ''; st.className = 'calib-live'; st.hidden = false; st.textContent = '';
  const acts = (...bs) => { const d = camoEl('div', 'camo-acts'); d.append(...bs); ex.appendChild(d); return d; };
  const d = camoDegText(v.target), other = (x) => (x === 180 ? 0 : 180);
  if (v.state === 'idle' || v.state === 'loading') st.textContent = v.state === 'loading' ? '--' : t('camo.idle', { d: camoDegText(v.cur) });
  else if (v.state === 'pending') {
    st.hidden = true;
    const box = camoEl('div', 'camo-confirm'); box.setAttribute('role', 'group'); box.setAttribute('aria-labelledby', 'camo-cf-t');
    const p = camoEl('p'); const q = camoEl('b', '', t('camo.confirm.q', { d })); q.id = 'camo-cf-t'; p.append(q, ' ' + t('camo.confirm.d'));
    box.append(p, camoEl('small', '', t('camo.calib')));
    const ap = camoBtn(t('camo.apply'), () => camoApply(v.target), 'btn btn-primary', 'camo-apply');
    ap.dataset.op = CAMO_PATH;
    const row = camoEl('div', 'camo-acts'); row.append(ap, camoBtn(t('camo.cancel'), () => camoDispatch({ type: 'cancel' }), 'btn', 'camo-cancel'));
    box.appendChild(row); ex.appendChild(box);
  } else if (v.state === 'applying') {
    st.hidden = true;
    const pr = camoEl('div', 'camo-prog'), row = camoEl('div', 'row');
    row.append(camoEl('b', '', t('camo.applying', { d })), camoEl('span', 'mono', v.secs == null ? '' : v.secs + ' s'));
    const bar = camoEl('div', 'calib-bar'); bar.appendChild(camoEl('i'));
    const ol = camoEl('ol'), order = ['save', 'restart', 'frame'], at = order.indexOf(v.phase);
    order.forEach((k, i) => ol.appendChild(camoEl('li', i < at || (v.external && k === 'save') ? 'done' : i === at ? 'on' : '', t('camo.p.' + k))));
    pr.append(row, bar, ol); ex.appendChild(pr);
  } else if (v.state === 'success') {
    st.hidden = true;
    const ok = camoEl('div', 'calib-live ok', t('camo.ok', { d })); ok.setAttribute('role', 'status');
    ex.append(ok, camoEl('small', '', t('camo.calib')));
    acts(camoBtn(t('camo.looks'), () => { camoMarkChecked(); camoDispatch({ type: 'dismiss' }); }, 'btn btn-primary', 'camo-looks'),
      v.from != null ? camoBtn(t('camo.undo', { d: camoDegText(v.from) }), () => camoApply(v.from), 'btn', 'camo-undo') : camoEl('span'));
  } else if (v.state === 'failed') {
    st.hidden = true;
    const un = v.code === 'VISION_UNAVAILABLE';
    const w = camoEl('div', 'tools-warn err'); w.setAttribute('role', 'alert');
    w.append(camoEl('b', '', t(un ? 'camo.err.unavail.t' : 'camo.err.t')), t(un ? 'camo.err.unavail' : 'camo.err.timeout', { d }));
    ex.appendChild(w);
    const rs = camoBtn(t('camo.restart'), () => camoApply(v.target, { restart: true }), 'btn btn-primary', 'camo-restart');
    rs.dataset.op = CAMO_PATH + '/restart';
    const back = v.from != null && v.from !== v.target ? camoBtn(t('camo.undo', { d: camoDegText(v.from) }), () => camoApply(v.from), 'btn', 'camo-back') : null;
    const a = acts(rs); if (back) a.appendChild(back); else a.classList.add('one');
  } else if (v.state === 'writeFailed') {
    st.className = 'calib-live err'; st.textContent = t('camo.err.write', { e: v.e });
  } else if (v.state === 'busy') {
    st.className = 'calib-live warn'; st.textContent = v.other ? t('camo.busy.other') : t('camo.busy', { a: t('camo.busy.' + v.a) });
  } else if (v.state === 'mixed') {
    st.hidden = true;
    const w = camoEl('div', 'tools-warn'); w.setAttribute('role', 'alert');
    w.append(camoEl('b', '', t(v.eff === 'flipped' ? 'camo.mixed.f' : 'camo.mixed.m')), t('camo.mixed.d'));
    ex.appendChild(w);
    const keep = camoFixKeep(v.eff);
    acts(camoBtn(t('camo.fix.keep', { d: camoDegText(keep) }), () => camoSelect(keep, true), 'btn btn-primary', 'camo-fix-keep'),
      camoBtn(t('camo.fix.other', { d: camoDegText(other(keep)) }), () => camoSelect(other(keep), true), 'btn', 'camo-fix-other')).classList.add('one');
  } else if (v.state === 'ext') {
    st.className = 'calib-live warn';
    const when = CAMO.note && CAMO.note.at ? ' (' + new Date(CAMO.note.at).toLocaleTimeString(LANG === 'zh' ? 'zh-CN' : 'en-GB', { hour: '2-digit', minute: '2-digit' }) + ')' : '';
    st.textContent = v.dropped != null ? t('camo.ext.drop', { d: camoDegText(v.dropped) }) : t('camo.ext', { d: camoEffText(v.eff) }) + when;
  }
  if (v.state === 'writeFailed') { st.setAttribute('role', 'alert'); st.removeAttribute('aria-live'); }
  else { st.setAttribute('role', 'status'); st.setAttribute('aria-live', 'polite'); }
  ex.hidden = !ex.childElementCount;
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

/* ---- E4: calibration wizard cue (board / place steps, before the first capture) ---- */
function camoWizardCue(body) {
  if (!camoAvail() || !CAMO.srv || camoMixed() || (typeof CWZ !== 'undefined' && CWZ.views && CWZ.views.length)) return;
  const cur = camoDeg(CAMO.srv.effective), to = cur === 180 ? 0 : 180;
  const box = camoEl('div', 'tools-warn camo-cw'); box.id = 'camo-cw';
  box.append(camoEl('b', '', t('camo.cw.t')), camoEl('span', '', t('camo.cw.d')),
    camoBtn(t('camo.cw.btn', { d: camoDegText(to) }), () => camoOpen({ pending: to }), 'btn', 'camo-cw-btn'));
  body.appendChild(box);
}

/* ---- everything outside the section: banner, chip, grasp row, Settings dot, video, jog frame, toasts ---- */
function camoRenderOutside(v) {
  const av = camoAvail();
  const mixed = av && v.mixed;
  const bn = $('camo-banner');
  bn.hidden = !mixed;
  if (mixed) setText($('camo-banner-open'), t(v.eff === 'flipped' ? 'camo.banner.f' : 'camo.banner'));
  bn.classList.toggle('low', mixed && !$('cal-stale').hidden);
  const first = camoFirstRun();
  $('camo-chip').hidden = !first;
  if (av) $('btn-sset').classList.toggle('attn', mixed || first);
  $('gset-camo').hidden = !av;
  if (av) setText($('gset-camo-v'), v.state === 'loading' ? '--' : camoEffText(v.eff));
}
function camoFlush(force) {
  if (!camoAvail()) return;
  const v = camoCur();
  for (const e of CAMO.out.splice(0)) {
    if (e.checked) camoMarkChecked();
    if (e.toast === 'ext') toast(t('camo.ext', { d: camoEffText(e.eff) }), 'warn');
    else if (e.toast === 'drop') toast(t('camo.ext.drop', { d: camoDegText(e.d) }), 'warn');
    else if (e.toast === 'busy') toast(t('camo.busy', { a: t('camo.busy.' + e.a) }), 'warn', 'MOTION_BUSY');
    else if (e.toast === 'busyOther') toast(t('camo.busy.other'), 'warn', 'CAMERA_ORIENTATION_BUSY');
  }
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
  const img = camoImageDeg();
  if (img !== CAMO.imgDeg) { CAMO.imgDeg = img; camMountNow(); }
}
// frame loop (~16 Hz): observation field, apply progress, GET fallback when the observation lacks the field
function renderCamo() {
  if (!camoAvail()) return;
  const o = S.obs && S.obs.camera_orientation;
  if (o && o.effective) {
    const k = JSON.stringify(o);
    if (k !== CAMO.obsKey) {
      const rev = CAMO.srv && CAMO.srv.revision;
      CAMO.obsKey = k; camoReduce(CAMO, { type: 'snap', snap: o, now: camoNow() });
      if (rev != null && o.revision !== rev) camoGet(); // changed_at_ms / source / configured come with GET
    }
  } else if ((CAMO.apply || (CAMO.srv && CAMO.srv.state === 'restarting')) && camoNow() - CAMO.pollAt > 1500) camoGet();
  // the stream of the old camera process is stale: drop it while vision restarts (also a restart started elsewhere)
  if (!CAMO.videoDown && CAMO.srv && CAMO.srv.state === 'restarting') camoVideoDown();
  if (CAMO.videoDown && CAMO.srv && CAMO.srv.state === 'ready' && CAMO.srv.applied) camoVideoUp();
  camoReduce(CAMO, { type: 'tick', now: camoNow(), playing: camoPlaying() });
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
$('vhint-camo').addEventListener('click', () => { const v = camoCur(); if (v.state === 'failed') camoApply(v.target, { restart: true }); });
i18nHooks.push(() => camoFlush(true));
