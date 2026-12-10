/* =================================================================
   Opt-in WASM Cartesian jog (`?cart=wasm`, wasm-jog-spec r10 §3).
   Held Cartesian inputs drive armd's jog module (/assets/jog_wasm.js + /api/v1/kinematics/jog.wasm) on the
   owner-committed model (/api/v1/kinematics/model) and stream full-DOF servo frames tagged with
   `model_rev` and `jog {armed, stop_generation, seq}`. Without the flag nothing here runs and the legacy
   families are untouched (WJ.owns stays false). `?cart=legacy` wins over `?cart=wasm`.
   Parts: input gate (§3.3, raw device events), gesture state machine (Idle / Active / Stopping), loop and
   echo (§3.2), fallback switch (A7). Legacy send sites ask wjLegacyMayMove() (cartStep, cartTick, the joint
   interval), only while WJ.owns.
   ================================================================= */
// `?cart=legacy` wins over `?cart=wasm` in any order (QS.get would read only the first value)
const WJ_CART = QS.getAll('cart');
const WJ = {
  flag: WJ_CART.includes('wasm'),
  owns: WJ_CART.includes('wasm'), // the WASM path owns Cartesian held input; false after the fallback switch
  load: 'off',                     // off | loading | ready | failed
  reason: '', reasonVars: null,    // why the WASM path is not used (fallback) or a guard refused
  lib: null, mod: null, body: null, modelRev: null, period: 0, caps: null, armDof: 0, timer: null, loadAt: -Infinity,
  state: 'Idle',                   // Idle | Active | Stopping
  gate: 'Open', focusAt: -Infinity, inputs: new Map(), tap: null,
  g: null, endedAt: null, endedBoot: null, endedWs: null, lastEnd: null, restart: null, stop: null, stopResends: 0, lastStopAt: -Infinity,
  otherStopPending: 0, unknownStopScope: null,
  fallbackPending: false, reclaim: false, needReseed: true, obsSeen: null, obsIntervalMs: 20, lastObsAt: 0,
  stepNote: '', stepNoteVars: null, log: [], // recent gesture events (tests, diagnostics)
  trace: QS.has('wj_trace') ? [] : null, // ?wj_trace: per-frame {t, seq, st, limited, scale} (Playwright A4)
};
if (WJ_CART.includes('legacy')) { WJ.flag = false; WJ.owns = false; }
const WJ_CART_KEYS = new Set(['KeyW', 'KeyS', 'KeyA', 'KeyD', 'ArrowUp', 'ArrowDown', 'KeyQ', 'KeyE', 'ArrowLeft', 'ArrowRight', 'KeyZ', 'KeyX']);
const WJ_PADS = ['pad-cxy', 'pad-cz', 'pad-cp', 'pad-sxy', 'pad-sz', 'pad-srot', 'pad-sgrip'];
const WJ_RING = 64;
const WJ_MAX_RESTARTS = 3;
const WJ_LIM = { LINEAR_CAP: 1 << 8, ANGULAR_CAP: 1 << 9, VELOCITY: 1 << 10, LAG_CAP: 1 << 11, ECHO_HOLD: 1 << 12, POSITION_LIMIT: 1 << 13, LAG_HOLD: 1 << 14, FLOOR: 1 << 15 };
function wjWasmBound(lim) {
  if (lim & WJ_LIM.LAG_HOLD) return 'lag_hold';
  if (lim & WJ_LIM.ECHO_HOLD) return 'echo_hold';
  if (lim & WJ_LIM.FLOOR) return 'floor';
  if (lim & WJ_LIM.POSITION_LIMIT) return 'position_limit';
  if (lim & WJ_LIM.LAG_CAP) return 'lag_cap';
  if (lim & WJ_LIM.VELOCITY) return 'velocity';
  if (lim & WJ_LIM.LINEAR_CAP) return 'linear_cap';
  if (lim & WJ_LIM.ANGULAR_CAP) return 'angular_cap';
  return '';
}
function wjLimitBound(lim, obs) {
  const wb = wjWasmBound(lim);
  if (wb) return wb;
  if (obs && obs.motion_limit && obs.motion_limit.reason === 'lead') return 'armd_lead';
  return '';
}
const wjNow = () => performance.now();
function wjNote(ev, extra) { WJ.log.push({ t: wjNow(), ev, ...(extra || {}) }); if (WJ.log.length > 200) WJ.log.shift(); }
function wjReason(key, vars = null) { WJ.reason = key; WJ.reasonVars = vars; }

// Legacy send sites (cartStep, cartTick, joint interval) move only while the WASM state is Idle and the gate Open.
function wjLegacyMayMove() { return !WJ.owns || (WJ.state === 'Idle' && WJ.gate === 'Open'); }

/* ---------- input gate (§3.3) ---------- */
function wjAnyDown() { return WJ.inputs.size > 0; }
const wjIoMode = () => (WJ.lib && WJ.lib.IO ? WJ.lib.IO.MODE : 34);
const wjStepModes = () => (WJ.lib && WJ.lib.STEP_MODE) || { CARTESIAN: 0, JOINT_RATE: 1 };
function wjClearTap() { WJ.tap = null; }
function wjTapHasRem() { return !!(WJ.tap && Math.abs(WJ.tap.rem) > 1e-6); }
function wjTapActive() { return !!(WJ.tap && (Math.abs(WJ.tap.rem) > 1e-6 || WJ.tap.waitSeq > 0)); }
function wjTapSrcDown() { const r = WJ.tap && WJ.tap.src ? WJ.inputs.get(WJ.tap.src) : null; return !!(r && !r.dead); }
function wjSimpleLr() {
  if (typeof CFG === 'object' && CFG && CFG.simple && typeof CFG.simple.lr === 'string') {
    return CFG.simple.lr === 'strafe' ? 'strafe' : 'turn';
  }
  if (typeof QS === 'object' && QS && typeof QS.get === 'function' && QS.get('simple_lr') === 'strafe') return 'strafe';
  return 'turn';
}
function wjSimpleTurn() { return S.ui === 'simple' && wjSimpleLr() === 'turn'; }
function wjTapEchoConfirmed(g) {
  const t = WJ.tap;
  if (!t || !(t.waitSeq > 0) || !g || g.echoSeq < t.waitSeq || !Array.isArray(g.echoPos)) return false;
  if (t.ax === 'y') return Math.abs(g.echoPos[0] - t.waitTarget[0]) <= 1e-3;
  return Math.abs(g.echoPos[3] - t.waitTarget[0]) <= 1e-3 && Math.abs(g.echoPos[4] - t.waitTarget[1]) <= 1e-3;
}
function wjLookTapRad() {
  const steps = CFG && CFG.cart && Array.isArray(CFG.cart.steps) ? CFG.cart.steps : [1, 5, 10];
  const idx = (typeof C === 'object' && C && Number.isInteger(C.stepIdx) && C.stepIdx >= 0 && C.stepIdx < steps.length) ? C.stepIdx : 1;
  const deg = (typeof DEG === 'number' && Number.isFinite(DEG) && DEG > 0) ? DEG : (180 / Math.PI);
  return steps[idx] / deg;
}
function wjViewWmax() {
  const w = WJ.caps && WJ.caps.view_wmax_rps;
  return Number.isFinite(w) && w > 0 ? w : (CFG.view && CFG.view.wmax) || 0.8;
}
function wjBaseLookWmax() {
  const w = WJ.caps && WJ.caps.look_wmax_base_rps;
  return Number.isFinite(w) && w > 0 ? w : (CFG.cart && CFG.cart.wmax) || 1.5;
}
function wjViewJointSign(j) {
  const map = WJ.body && WJ.body.snapshot && WJ.body.snapshot.model_joint_map;
  const s = map && map[j] && map[j].sign;
  return Number.isFinite(s) && s !== 0 ? s : 1;
}
function wjCancelTap() {
  if (!WJ.tap) return;
  if (WJ.state === 'Active') wjEnd('release');
  else wjFence('release');
}
// Single-flight tap (< 350 ms): view-frame J4/J5 look taps (MODE_JOINT_RATE) and Simple left/right J1
// turn taps (FRAME_BASE rigid turn). Starts only in Idle with no other live gated input held and no
// tap running; otherwise ignored (no queue).
function wjQueueTap(ax, s, rad, srcId = null) {
  if (!WJ.owns || WJ.load !== 'ready' || WJ.gate !== 'Open' || S.mode !== 'cart') return false;
  if (WJ.state !== 'Idle' || WJ.tap) return false;
  const isLook = viewActive() && (ax === 'p' || ax === 'r');
  const isTurn = wjSimpleTurn() && ax === 'y';
  if ((!isLook && !isTurn) || !Number.isFinite(s) || s === 0 || !Number.isFinite(rad) || rad <= 0) return false;
  for (const [id, r] of WJ.inputs) {
    if (id === srcId) { if (r.dead) return false; }
    else if (!r.dead) return false;
  }
  const j = isTurn ? 0 : (ax === 'p' ? 3 : 4);
  const ls = isLook && typeof camoViewSign === 'function' ? camoViewSign() : 1; // look taps in the image frame
  WJ.tap = { ax, j, k: ax === 'p' ? 0 : ax === 'r' ? 1 : -1, rem: s * rad * ls, src: srcId, stallSince: 0, waitSeq: 0, waitTarget: null, waitSince: 0 };
  return true;
}
function wjQueueLookTap(ax, s, rad, srcId = null) { return wjQueueTap(ax, s, rad, srcId); }
function wjPress(id, rec) {
  if (WJ.inputs.has(id)) return; // a repeat never creates an edge
  // a press outside Cartesian mode (a joint jog key) never becomes a Cartesian command after a mode switch
  rec.at = wjNow(); rec.dead = WJ.gate !== 'Open' || S.mode !== 'cart'; rec.restarts = 0;
  if (!rec.dead) for (const x of WJ.inputs.values()) if (x.sxyTap) x.sxyTap.mixed = true;
  WJ.inputs.set(id, rec);
  if (WJ.owns && WJ.tap && !rec.dead) wjCancelTap();
}
// A release event that leaves no gated input held (and no active look/turn tap) ends the gesture at once. A stick
// still held at its centre keeps the gesture (zero twist), so it can cross the centre without a new press.
function wjReleased() {
  if (WJ.restart) {
    WJ.restart.entries = WJ.restart.entries.filter(([id, rec]) => WJ.inputs.get(id) === rec);
    if (!WJ.restart.entries.length) WJ.restart = null;
  }
  if (WJ.owns && WJ.state === 'Active' && !wjInput().held && !wjTapActive()) wjEnd('release');
  wjTryOpen();
}
function wjRelease(id) { if (WJ.inputs.delete(id)) wjReleased(); }
function wjReleasePointer(pid, cancel = false) {
  let hit = false, cancelTap = false, sxyPromote = null;
  for (const [id, r] of WJ.inputs) {
    if (r.pid === pid) {
      if (cancel && WJ.tap && WJ.tap.src === id) cancelTap = true;
      if (!cancel && WJ.owns && WJ.load === 'ready' && WJ.gate === 'Open' && S.mode === 'cart'
          && wjSimpleTurn() && !S.poseMode && !WJ.tap && !r.dead && r.sxyTap && !r.sxyTap.mixed && r.sxyTap.dir
          && (wjNow() - r.at < CFG.cart.holdDelay) && !leaseModalOrPending() && S.leaseGeneration != null) {
        const onlyLive = [...WJ.inputs.values()].every((x) => x === r || x.dead);
        const rem = wjLookTapRad() - Math.max(0, r.sxyTap.moved);
        if (onlyLive && rem > 1e-6) sxyPromote = { dir: r.sxyTap.dir, rem };
      }
      WJ.inputs.delete(id);
      hit = true;
    }
  }
  if (sxyPromote) {
    if (WJ.state === 'Idle') wjQueueTap('y', sxyPromote.dir, sxyPromote.rem, null);
    else if (WJ.state === 'Active' && WJ.g) {
      WJ.tap = { ax: 'y', j: 0, k: -1, rem: sxyPromote.dir * sxyPromote.rem, src: null, stallSince: 0, waitSeq: 0, waitTarget: null, waitSince: 0 };
    }
  }
  if (cancelTap) {
    if (WJ.state === 'Active') wjEnd('release');
    else wjClearTap();
  }
  if (hit) wjReleased();
}
function wjTryOpen() {
  if (WJ.gate === 'Closed' && !wjAnyDown() && wjNow() - WJ.focusAt >= 300) { WJ.gate = 'Open'; wjNote('gate_open'); }
}
// Re-arm tap: opens the gate; inputs still held stay dead until their release. Produces no motion.
function wjRearm() { if (WJ.gate === 'Closed') { WJ.gate = 'Open'; WJ.restart = null; wjNote('gate_rearm'); } }
// fence(): gate Closed, held inputs dead, local targets reset explicitly (no cartSync).
function wjFence(cause) {
  WJ.gate = 'Closed';
  WJ.restart = null;
  for (const r of WJ.inputs.values()) r.dead = true;
  wjClearTap();
  C.wq = [0, 0];
  if (C.cmd) C.goal = { ...C.cmd };
  if (C.T) C.Tg = C.T;
  if (WJ.g) WJ.g.ring = null;
  WJ.needReseed = true; // the next gesture reseeds q_ref (q_cand = q_ref)
  wjNote('fence', { cause });
}
const wjTyping = (e) => e.target && (e.target.tagName === 'TEXTAREA' || (e.target.tagName === 'INPUT' && ['text', 'password', 'number'].includes(e.target.type)));
function wjInstallGate() {
  window.addEventListener('keydown', (e) => {
    if (e.key === 'Escape') { wjEnd('stop'); return; }
    if (e.repeat || !WJ_CART_KEYS.has(e.code) || wjTyping(e) || e.ctrlKey || e.metaKey || e.altKey) return;
    const m = CART_CODES[e.code];
    const isTap = !!(m && ((viewActive() && (m[0] === 'p' || m[0] === 'r')) || (wjSimpleTurn() && m[0] === 'y')));
    const id = 'key:' + e.code;
    const rec = { kind: 'key', code: e.code, ...(isTap ? { ax: m[0], s: m[1], lookTap: true } : {}) };
    wjPress(id, rec);
    if (isTap && WJ.owns && !rec.dead && !leaseModalOrPending()) {
      if (S.leaseGeneration == null) promptTakeControl();
      else wjQueueTap(m[0], m[1], wjLookTapRad(), id);
    }
  }, true);
  window.addEventListener('keyup', (e) => wjRelease('key:' + e.code), true);
  document.addEventListener('pointerdown', (e) => {
    const el = e.target && e.target.closest ? e.target : null;
    if (!el) return;
    if (isDeliberateStopTarget(el)) { wjEnd('stop'); return; }
    const b = el.closest('.cbtn');
    if (b) {
      const isTap = (viewActive() && (b.dataset.ax === 'p' || b.dataset.ax === 'r')) || (wjSimpleTurn() && b.dataset.ax === 'y');
      wjPress(`btn:${b.dataset.ax}:${b.dataset.s}:${e.pointerId}`, { kind: 'btn', ax: b.dataset.ax, s: Number(b.dataset.s), pid: e.pointerId, lookTap: isTap });
      return;
    }
    const pad = el.closest(WJ_PADS.map((p) => '#' + p).join(','));
    if (pad) {
      const rec = { kind: 'pad', pad: pad.id, pid: e.pointerId };
      if (pad.id === 'pad-sxy' && wjSimpleTurn() && !S.poseMode) {
        const tap = { dir: 0, mixed: false, moved: 0 };
        const axEl = el.closest('#s-dir-l, #s-dir-r');
        if (axEl && axEl.dataset && (axEl.id === 's-dir-l' || axEl.id === 's-dir-r')) tap.dir = Number(axEl.dataset.s) || 0;
        else if (typeof pad.getBoundingClientRect === 'function' && Number.isFinite(e.clientX) && Number.isFinite(e.clientY)) {
          const br = pad.getBoundingClientRect();
          if (br && br.width > 0 && br.height > 0) {
            const nx = (e.clientX - (br.left + br.width / 2)) / (br.width / 2);
            const ny = -((e.clientY - (br.top + br.height / 2)) / (br.height / 2));
            if (Math.abs(nx) >= CFG.deadzone && Math.abs(ny) < CFG.deadzone) tap.dir = nx > 0 ? -1 : 1;
            else if (Math.abs(ny) >= CFG.deadzone) tap.mixed = true;
          }
        }
        if (!tap.dir && !tap.mixed && C.axes && Array.isArray(C.axes.sxy)) {
          const vx = shape(C.axes.sxy[1]), vy = -shape(C.axes.sxy[0]);
          if (vy && !vx) tap.dir = Math.sign(vy);
          else if (vx) tap.mixed = true;
        }
        if (WJ.state !== 'Idle' || WJ.tap || [...WJ.inputs.values()].some((r) => !r.dead)) tap.mixed = true;
        rec.sxyTap = tap;
      }
      wjPress(`pad:${pad.id}:${e.pointerId}`, rec);
    }
  }, true);
  // Normal pointerup preserves queued look-tap playback; pointercancel / premature lostpointercapture
  // cancel any tap still owned by that pointer (lostpointercapture after pointerup is a no-op because
  // pointerup already removed the input and detached the tap).
  window.addEventListener('pointerup', (e) => wjReleasePointer(e.pointerId, false), true);
  for (const ev of ['pointercancel', 'lostpointercapture']) window.addEventListener(ev, (e) => wjReleasePointer(e.pointerId, true), true);
  // focus loss: fence synchronously and send Stop (wjEnd); the gate stays Closed until release + 300 ms after return.
  // Pointer inputs are released as the buttons' holds are (releaseAll on blur / hide), so a pointerup lost while the
  // page was away cannot keep the gate Closed; the still-pressed pointer moves nothing until a new pointerdown.
  // Keys stay down and dead until their keyup.
  const dropPointers = () => { for (const [id, r] of WJ.inputs) if (r.kind !== 'key') WJ.inputs.delete(id); };
  const lose = (cause) => { WJ.focusAt = Infinity; if (WJ.state === 'Active') wjEnd(cause); else wjFence(cause); dropPointers(); };
  const back = () => { if (WJ.focusAt === Infinity) WJ.focusAt = wjNow(); };
  window.addEventListener('blur', (e) => { if (e.target === window) lose('blur'); });
  window.addEventListener('pagehide', () => lose('pagehide'));
  window.addEventListener('focus', (e) => { if (e.target === window) back(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden) lose('hide'); else back(); }, true);
}

// The gated command: only inputs whose press edge happened with the gate Open contribute.
function wjInput() {
  const v = { x: 0, y: 0, z: 0, p: 0, r: 0 };
  let gv = 0, held = false, lookHeld = false, transHeld = false;
  if (S.mode !== 'cart') return { v, gv, any: false, held, lookHeld, transHeld };
  const now = wjNow();
  for (const r of WJ.inputs.values()) {
    if (r.dead) continue;
    // a live gated input is physically held; buttons and view look keys wait until holdDelay (a running
    // look tap owns the gesture via WJ.tap and promotes seamlessly into hold at holdDelay)
    if ((r.kind !== 'btn' && !r.lookTap) || now - r.at >= CFG.cart.holdDelay) held = true;
    if (r.kind === 'key') {
      if (r.code === 'KeyZ') gv += 1; else if (r.code === 'KeyX') gv -= 1;
      else if (r.lookTap) {
        if (now - r.at >= CFG.cart.holdDelay) { v[r.ax] += r.s; if (r.ax === 'p' || r.ax === 'r') lookHeld = true; else transHeld = true; }
      } else {
        const m = CART_CODES[r.code];
        if (m) { v[m[0]] += m[1]; if (m[0] === 'p' || m[0] === 'r') lookHeld = true; else transHeld = true; }
      }
    } else if (r.kind === 'btn') {
      if (now - r.at >= CFG.cart.holdDelay) { v[r.ax] += r.s; if (r.ax === 'p' || r.ax === 'r') lookHeld = true; else transHeld = true; } // a non-look tap stays the legacy step (cartStep)
    } else if (r.pad === 'pad-cxy') { v.x += shape(C.axes.xy[1]); v.y -= shape(C.axes.xy[0]); transHeld = true; }
    else if (r.pad === 'pad-cz') { v.z += shape(C.axes.z); transHeld = true; }
    else if (r.pad === 'pad-cp') { v.p -= shape(C.axes.p); v.r += shape(C.axes.r); lookHeld = true; }
    else if (r.pad === 'pad-sxy') { if (S.poseMode) { v.p -= shape(C.axes.sp); v.r += shape(C.axes.sr); lookHeld = true; } else { v.x += shape(C.axes.sxy[1]); v.y -= shape(C.axes.sxy[0]); transHeld = true; } }
    else if (r.pad === 'pad-sz') { v.z += shape(C.axes.sz); transHeld = true; }
    else if (r.pad === 'pad-srot') { v.p -= shape(C.axes.sp); v.r += shape(C.axes.sr); lookHeld = true; }
    else if (r.pad === 'pad-sgrip') gv += C.gripJog || 0;
  }
  for (const a in v) v[a] = clamp(v[a], -1, 1);
  const n = Math.hypot(v.x, v.y, v.z);
  if (n > 1) { v.x /= n; v.y /= n; v.z /= n; }
  gv = ARM.jaw ? clamp(gv, -1, 1) : 0;
  return { v, gv, any: !!(v.x || v.y || v.z || v.p || v.r || gv), held, lookHeld, transHeld };
}

/* ---------- twist ---------- */
// UI command -> [vx, vy, vz, wx, wy, wz] (m/s, rad/s, before speed_scale) and the io frame (0 base, 2 camera).
// Base frame: x forward, y left, z up; pitch down (+) about the horizontal axis across the arm plane; r = yaw
// about base -z on 6-DOF arms (right turns right), roll about the tool x axis on 5-DOF arms (yaw is coupled there).
// View frame (B601): forward = +z_cam, left = -x_cam, look down = -x_cam rotation, look right = +y_cam; lift = base +z
// (world up, as the legacy view jog), projected into the camera frame via R_cam^T so view frame stays on FRAME_CAMERA
// (full 6-DOF orientation hold) while Expert base frame (FRAME_BASE) frees tool yaw. Without r_end_cam in the snapshot,
// lift falls back to image up (-y_cam).
function wjRpyR(r, p, y) { // URDF fixed-axis rpy: Rz(y) Ry(p) Rx(r), as kinematics::rpy_to_r
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]];
}
function wjCamR(tcp) {
  const rec = WJ.body && WJ.body.snapshot && WJ.body.snapshot.r_end_cam;
  if (!Array.isArray(rec) || rec.length !== 3 || !rec.every((row) => Array.isArray(row) && row.length === 3 && row.every(Number.isFinite))) return null;
  if (!tcp || !tcp.slice(3, 6).every(Number.isFinite)) return null;
  const R = wjRpyR(tcp[3], tcp[4], tcp[5]), ri = typeof camoRec === 'function' ? camoRec(rec, camoViewDeg()) : rec; // image frame (camera_orientation.js)
  return R.map((row) => [0, 1, 2].map((j) => row[0] * ri[0][j] + row[1] * ri[1][j] + row[2] * ri[2][j]));
}
// J1 vertical axis horizontal pivot [x, y] and base-Z axis sign (+1/-1 per armd rad).
// Builtin B601-DM J1 is at base origin (+z); URDF chain arms (e.g. SO-ARM101) may offset J1 in base_link.
function wjBaseAxis() {
  const sn = WJ.body && WJ.body.snapshot;
  const j0 = sn && sn.model && sn.model.kind === 'chain' && sn.model.geometry && Array.isArray(sn.model.geometry.joints) && sn.model.geometry.joints[0];
  if (j0 && Array.isArray(j0.pre_p) && j0.pre_p.length >= 2 && j0.pre_p.slice(0, 2).every(Number.isFinite)) {
    let zSign = 1;
    if (Array.isArray(j0.pre_r) && j0.pre_r.length === 3 && Array.isArray(j0.axis) && j0.axis.length === 3) {
      const az = (j0.pre_r[2][0] * j0.axis[0] + j0.pre_r[2][1] * j0.axis[1] + j0.pre_r[2][2] * j0.axis[2]) * (Number.isFinite(j0.sign) && j0.sign !== 0 ? j0.sign : 1);
      if (Math.abs(az) > 0.5) zSign = az > 0 ? 1 : -1;
    }
    return { x: j0.pre_p[0], y: j0.pre_p[1], zSign };
  }
  return { x: 0, y: 0, zSign: wjViewJointSign(0) };
}
function wjTurnGeom(tcp) {
  const L = WJ.caps.linear_mps, A = WJ.caps.angular_rps;
  const ax = wjBaseAxis();
  const px = (tcp && Number.isFinite(tcp[0]) ? tcp[0] : 0) - ax.x;
  const py = (tcp && Number.isFinite(tcp[1]) ? tcp[1] : 0) - ax.y;
  const rxy = Math.max(0.05, Math.hypot(px, py));
  return { px, py, rxy, wzMax: Math.min(A, L / rxy), zSign: ax.zSign };
}
function wjHorizFwd(tcp, Rc) {
  // View-frame arms (6-DOF): horizontal projection of camera forward (+z_cam); fallback to image up (-y_cam) when vertical.
  if (viewActive() && Rc) {
    let fx = Rc[0][2], fy = Rc[1][2], fn = Math.hypot(fx, fy);
    if (fn < 1e-6) { fx = -Rc[0][1]; fy = -Rc[1][1]; fn = Math.hypot(fx, fy); }
    if (fn >= 1e-6) return [fx / fn, fy / fn];
  }
  // 5-DOF / base-frame arms: horizontal radial arm heading from J1 axis to TCP, fallback to tool yaw.
  const ax = wjBaseAxis();
  const px = (tcp && Number.isFinite(tcp[0]) ? tcp[0] : 0) - ax.x;
  const py = (tcp && Number.isFinite(tcp[1]) ? tcp[1] : 0) - ax.y;
  const rn = Math.hypot(px, py);
  if (rn >= 0.01) return [px / rn, py / rn];
  const yaw = tcp && Number.isFinite(tcp[5]) ? tcp[5] : 0;
  return [Math.cos(yaw), Math.sin(yaw)];
}
function wjTwist(v, tcp) {
  const L = WJ.caps.linear_mps, A = WJ.caps.angular_rps;
  if (wjSimpleTurn()) {
    const Rc = viewActive() ? wjCamR(tcp) : null;
    const { px, py, wzMax } = wjTurnGeom(tcp);
    const wz = v.y * wzMax; // right (v.y < 0) = CW seen from above (wz < 0)
    const [fx, fy] = wjHorizFwd(tcp, Rc);
    const vx = v.x * L * fx - wz * py;
    const vy = v.x * L * fy + wz * px;
    const vz = v.z * L;
    // With wz != 0, FRAME_BASE holds full 6-DOF orientation (YawRule sets z_weight=1 for w_b_z != 0).
    // With wz == 0 on a view-frame arm, project into FRAME_CAMERA via R_cam^T so tool yaw stays held.
    if (wz === 0 && Rc) {
      return {
        frame: 2,
        tw: [
          Rc[0][0] * vx + Rc[1][0] * vy + Rc[2][0] * vz,
          Rc[0][1] * vx + Rc[1][1] * vy + Rc[2][1] * vz,
          Rc[0][2] * vx + Rc[1][2] * vy + Rc[2][2] * vz,
          0, 0, 0,
        ],
      };
    }
    return { frame: 0, tw: [vx, vy, vz, 0, 0, wz] };
  }
  if (viewActive()) {
    const Rc = wjCamR(tcp);
    if (!Rc) return { frame: 2, tw: [-v.y * L, -v.z * L, v.x * L, -v.p * A, v.r * A, 0] };
    const vz = v.z * L;
    return { frame: 2, tw: [-v.y * L + Rc[2][0] * vz, Rc[2][1] * vz, v.x * L + Rc[2][2] * vz, -v.p * A, v.r * A, 0] };
  }
  const pitch = tcp[4], yaw = tcp[5];
  const w = [-Math.sin(yaw) * v.p * A, Math.cos(yaw) * v.p * A, 0];
  if (WJ.armDof >= 6) w[2] -= v.r * A; // r right (+) turns the tool to -y, as the legacy J5+ swing
  else {
    const tx = [Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), -Math.sin(pitch)];
    for (let i = 0; i < 3; i++) w[i] += tx[i] * v.r * A;
  }
  return { frame: 0, tw: [v.x * L, v.y * L, v.z * L, w[0], w[1], w[2]] };
}

/* ---------- load and activation (§3.1, A7) ---------- */
function wjFail(key, vars) {
  wjReason(key, vars); WJ.load = 'failed';
  // a retry after the operator unlock runs beside the legacy family: it stays in charge, nothing is fenced
  if (!WJ.owns) { WJ.reclaim = false; wjNote('reclaim_failed', { key }); return; }
  if (WJ.state === 'Active') wjEnd('trap'); else wjFence('load_failed');
  WJ.fallbackPending = true; wjNote('fallback_pending', { key });
}
async function wjLoadLib() {
  if (WJ.lib) return WJ.lib;
  if (!globalThis.ArmdJogWasm) {
    await new Promise((res, rej) => {
      const s = document.createElement('script'); s.src = '/assets/jog_wasm.js';
      s.onload = res; s.onerror = () => rej(Object.assign(new Error('jog_wasm.js'), { code: 'LOADER' }));
      document.head.appendChild(s);
    });
  }
  WJ.lib = globalThis.ArmdJogWasm;
  if (!WJ.lib) throw Object.assign(new Error('ArmdJogWasm missing'), { code: 'LOADER' });
  return WJ.lib;
}
async function wjLoad() {
  if ((!WJ.owns && !WJ.reclaim) || WJ.load === 'loading') return;
  WJ.load = 'loading'; WJ.loadAt = wjNow(); wjReason('wj.r.loading');
  try {
    const res = await fetch('/api/v1/kinematics/model', { cache: 'no-store' });
    let body = null; try { body = await res.json(); } catch (_) {}
    if (!res.ok) {
      if (body && (body.code === 'OPERATOR_REQUIRED' || res.status === 401 || res.status === 403)) return wjFail('wj.r.operator');
      return wjFail('wj.r.unavailable', { why: (body && body.wasm_jog && body.wasm_jog.reason) || (body && body.code) || res.status });
    }
    const cap = body.wasm_jog || {};
    if (!cap.available) return wjFail('wj.r.unavailable', { why: cap.reason || '-' });
    const lib = await wjLoadLib();
    if (body.kin_abi !== lib.KIN_ABI || cap.kin_abi !== lib.KIN_ABI) return wjFail('wj.r.build', { a: 'kin_abi ' + body.kin_abi, b: lib.KIN_ABI });
    if (!WJ.mod) {
      const wr = await fetch('/api/v1/kinematics/jog.wasm', { cache: 'no-store' });
      if (!wr.ok) return wjFail('wj.r.wasm404', { status: wr.status });
      WJ.mod = await lib.JogWasm.load(await wr.arrayBuffer());
    }
    const init = WJ.mod.init(body);
    if (!init.ok) return wjFail('wj.r.init', { msg: init.message || init.code });
    if (init.build_id !== body.build_id || cap.build_id !== body.build_id) return wjFail('wj.r.build', { a: init.build_id, b: body.build_id });
    const sn = body.snapshot;
    WJ.body = body; WJ.modelRev = body.model_rev; WJ.caps = sn.caps; WJ.armDof = sn.arm_dof;
    const period = Math.round(sn.served_period_s * 1000);
    if (!(period >= 5 && period <= 200)) return wjFail('wj.r.init', { msg: 'served_period_s ' + sn.served_period_s });
    if (period !== WJ.period || !WJ.timer) { WJ.period = period; clearInterval(WJ.timer); WJ.timer = setInterval(wjTick, period); }
    WJ.needReseed = true; WJ.load = 'ready'; WJ.fallbackPending = false;
    wjReason(WJ.owns ? '' : 'wj.r.reclaim'); wjNote('ready', { rev: WJ.modelRev, period, owns: WJ.owns });
  } catch (e) {
    wjFail(e && e.code === 'LOADER' ? 'wj.r.wasm404' : 'wj.r.init', { msg: (e && e.message) || String(e), status: '-' });
  }
}
// Fallback switch: only Idle, gate Open, nothing held; the legacy model starts empty.
function wjMaybeSwitch() {
  if (!WJ.fallbackPending || WJ.state !== 'Idle' || WJ.gate !== 'Open' || wjAnyDown()) return;
  WJ.fallbackPending = false;
  wjOrigReleaseAll({ sendStop: false });
  WJ.owns = false; clearInterval(WJ.timer); WJ.timer = null;
  wjNote('fallback');
}

/* ---------- operator unlock: load again without a page reload ---------- */
// /api/v1/kinematics/model is operator-only. A load refused with wj.r.operator is retried once per operator session
// start (unlock, or an auth status that reports the operator role; auth.js). The retry loads beside the legacy family;
// the WASM path takes ownership back only in Idle with the gate Open and nothing held (wjMaybeReclaim), so a key or
// stick held across the unlock never becomes a WASM gesture: the first WASM frame needs a fresh press.
function wjOnOperator() {
  if (!WJ.flag || WJ.reclaim || S.auth.role !== 'operator') return;
  if (WJ.load !== 'failed' || WJ.reason !== 'wj.r.operator') return;
  WJ.reclaim = true; wjNote('operator_retry', { owns: WJ.owns });
  wjLoad();
}
function wjMaybeReclaim() {
  if (!WJ.reclaim || WJ.load === 'loading') return;
  // locked or expired before the switch: fail closed, the legacy family stays
  if (S.auth.enforced && S.auth.role !== 'operator') { WJ.reclaim = false; WJ.load = 'failed'; wjReason('wj.r.operator'); wjNote('reclaim_locked'); return; }
  if (WJ.load !== 'ready') { WJ.reclaim = false; return; }
  wjTryOpen();
  if (WJ.gate !== 'Open' || wjAnyDown()) return;
  WJ.reclaim = false; WJ.owns = true; WJ.state = 'Idle'; WJ.needReseed = true;
  wjReason(''); wjNote('reclaim');
}

/* ---------- Stop ---------- */
let wjSendingStop = false;
function wjInUnknownStopScope() {
  const sc = WJ.unknownStopScope;
  if (!sc) return false;
  if (S.ws !== sc.ws || S.leaseGeneration !== sc.leaseGen || S.epoch !== sc.epoch) { WJ.unknownStopScope = null; return false; }
  return true;
}
function wjMarkUnknownStop(ws, leaseGen, epoch) {
  WJ.restart = null;
  if (WJ.g) WJ.g.otherStop = true;
  if (ws && leaseGen != null && epoch != null) WJ.unknownStopScope = { ws, leaseGen, epoch };
}
function wjSendStop(g) {
  const rec = { ws: g.ws, leaseGen: g.leaseGen, epoch: g.epoch ?? S.epoch, at: wjNow(), done: false, acked: false };
  WJ.stop = rec; WJ.lastStopAt = rec.at;
  wjNote('stop_sent');
  wjSendingStop = true;
  let req;
  try { req = api('/api/v1/motion/stop', {}, { quiet: true }); }
  finally { wjSendingStop = false; }
  req
    .then((ack) => {
      rec.acked = S.ws === rec.ws && S.leaseGeneration === rec.leaseGen;
      rec.ack = ack;
      if (WJ.restart && WJ.stop === rec) {
        const sg = ack && ack.stop_generation;
        if (!rec.acked || !Number.isSafeInteger(sg) || sg !== WJ.restart.expectedStopGen + 1) {
          WJ.restart = null;
        } else {
          WJ.restart.expectedStopGen = sg;
          WJ.restart.acked = true;
        }
      }
      wjNote('stop_ack', { stop_generation: ack && ack.stop_generation });
    })
    .catch((e) => {
      if (WJ.stop === rec) wjMarkUnknownStop(rec.ws, rec.leaseGen, rec.epoch);
      wjNote('stop_err', { code: e && e.code });
    })
    .finally(() => { rec.done = true; });
}
const wjStopOutstanding = () => !!(WJ.stop && !WJ.stop.done);
const wjBootId = (o) => (o && typeof o.boot_id === 'string' && /^[0-9a-f]{16}$/.test(o.boot_id) ? o.boot_id : null);
// `jog_gen` is monotonic only within one armd boot (spec 2.1). The watermark `endedAt` belongs to the session it was
// recorded in: another boot_id, or a lower jog_gen seen on another socket (only possible after a restart), starts a
// new session in which the old watermark means nothing.
function wjNewSession(o) {
  if (WJ.endedAt == null || !o) return false;
  const boot = wjBootId(o);
  if (boot && WJ.endedBoot && boot !== WJ.endedBoot) return true;
  return S.ws !== WJ.endedWs && Number.isSafeInteger(o.jog_gen) && o.jog_gen < WJ.endedAt;
}

/* ---------- gesture ---------- */
function wjIsStallCause(cause, vars) {
  return cause === 'no_obs' || cause === 'no_echo' || (cause === 'jog_gen' && !!(vars && vars.code === 'MOTION_TIMEOUT'));
}
function wjObsIsProtective(o) {
  if (!o) return false;
  if (!canMove() || gcOn() || S.presetRunning) return true;
  if (o.fault || (o.collision && o.collision.active)) return true;
  if (o.motion_limit != null) {
    const mr = o.motion_limit.reason;
    if (mr !== 'speed' && mr !== 'lead' && !(mr === 'power' && !!(o.power && o.power.hold === false))) return true;
  }
  return false;
}
function wjRestartUnsafeObs(o, rs) {
  if (!o) return false;
  if (wjObsIsProtective(o)) return true;
  if (WJ.endedAt != null && Number.isSafeInteger(o.jog_gen) && o.jog_gen > WJ.endedAt
      && o.jog_cause && o.jog_cause.code && o.jog_cause.code !== 'STOPPED' && o.jog_cause.code !== 'MOTION_TIMEOUT') return true;
  if (Number.isSafeInteger(o.stop_generation)
      && o.stop_generation > rs.expectedStopGen + (wjStopOutstanding() ? 1 : 0)) return true;
  return false;
}
function wjObserveAcceptedObs(o) {
  if (!o) return;
  if (WJ.g && wjObsIsProtective(o)) WJ.g.unsafeObs = true;
  if (WJ.restart && wjRestartUnsafeObs(o, WJ.restart)) WJ.restart = null;
}
function wjWouldMove(entries) {
  for (const [, r] of entries) r.dead = false;
  const any = wjInput().any;
  for (const [, r] of entries) r.dead = true;
  return any;
}
function wjMaybeRestart(o, now) {
  const rs = WJ.restart;
  if (!rs) return false;
  const live = rs.entries.filter(([id, rec]) => WJ.inputs.get(id) === rec && (rec.restarts || 0) < WJ_MAX_RESTARTS);
  if (!live.length) { WJ.restart = null; return false; }
  rs.entries = live;
  if (WJ.fallbackPending || WJ.load !== 'ready' || WJ.focusAt === Infinity
      || WJ.otherStopPending > 0 || wjInUnknownStopScope()
      || S.ws !== rs.ws || S.leaseGeneration !== rs.leaseGen || S.epoch !== rs.epoch
      || S.mode !== 'cart' || !armUi.allows('cart_mode') || (typeof CWZ !== 'undefined' && CWZ.running)
      || !canMove() || gcOn() || S.presetRunning || WJ.reason === 'wj.e.stop_unconfirmed'
      || wjRestartUnsafeObs(o, rs)) {
    WJ.restart = null;
    return false;
  }
  if (wjStopOutstanding() || now - WJ.focusAt < 300) return false;
  if (!rs.acked || !WJ.stop || !WJ.stop.acked) return false;
  if (!o || o === rs.endObs || !isLive() || !obsFresh() || now - WJ.lastObsAt > 250) return false;
  if (!Number.isSafeInteger(o.stop_generation) || o.stop_generation < rs.expectedStopGen) return false;
  if (o.stop_generation > rs.expectedStopGen) { WJ.restart = null; return false; }
  const why = wjGuard(o);
  if (why === 'wj.g.gen' || why === 'wj.g.stop' || why === 'wj.g.epoch') return false;
  if (why) { WJ.restart = null; return false; }
  if (!wjWouldMove(live)) return false;
  WJ.restart = null;
  WJ.gate = 'Open';
  let n = 0;
  for (const [, rec] of live) {
    rec.dead = false;
    rec.restarts = (rec.restarts || 0) + 1;
    if (rec.restarts > n) n = rec.restarts;
  }
  wjNote('restart', { cause: rs.cause, n, jog_gen: o.jog_gen });
  return true;
}
function wjEnd(cause, vars = null) {
  if (!WJ.owns) return;
  const g = WJ.g;
  if (WJ.state !== 'Active' || !g) { if (cause !== 'release') wjFence(cause); return; }
  const now = wjNow();
  const wasTap = !!WJ.tap;
  let restartEntries = null;
  if (!wasTap && !g.otherStop && !g.unsafeObs && WJ.otherStopPending === 0 && !wjInUnknownStopScope()
      && !(g.limited & (WJ_LIM.LAG_HOLD | WJ_LIM.POSITION_LIMIT)) && wjIsStallCause(cause, vars)) {
    const entries = [];
    for (const [id, r] of WJ.inputs) {
      if (r.dead) continue;
      if ((r.kind !== 'btn' && !r.lookTap) || now - r.at >= CFG.cart.holdDelay) {
        if ((r.restarts || 0) < WJ_MAX_RESTARTS) entries.push([id, r]);
      }
    }
    if (entries.length) restartEntries = entries;
  }
  wjFence(cause);
  WJ.endedAt = g.armed; WJ.g = null; WJ.stopResends = 0;
  WJ.endedWs = g.ws; WJ.endedBoot = wjBootId(S.obs) || S.bootId || null;
  // the jaw target of this gesture ends with it (as clearLocalMotionTargets): the next gesture starts from the
  // measured jaw, so a translation-only gesture never carries an old jaw target
  const o = S.obs;
  S.grip = o && Array.isArray(o.positions) && o.positions.length > GRIP && Number.isFinite(o.positions[GRIP]) ? gripFrac(o.positions[GRIP]) : null;
  WJ.lastEnd = { cause, vars, at: now, frames: g.seq, firstEchoMs: g.firstEchoMs };
  wjNote('end', { cause, armed: g.armed, frames: g.seq, firstEchoMs: g.firstEchoMs });
  if (restartEntries && S.ws === g.ws && S.leaseGeneration === g.leaseGen && S.epoch === g.epoch
      && g.ws && g.ws.readyState === 1 && S.mode === 'cart' && armUi.allows('cart_mode')
      && !(typeof CWZ !== 'undefined' && CWZ.running) && canMove() && !gcOn() && !S.presetRunning) {
    const cand = {
      cause: cause === 'jog_gen' && vars && vars.code ? vars.code : cause,
      entries: restartEntries, ws: g.ws, leaseGen: g.leaseGen, epoch: g.epoch,
      expectedStopGen: g.stopGen, acked: false, endObs: o,
    };
    if (!wjRestartUnsafeObs(o, cand)) WJ.restart = cand;
  }
  if (S.ws === g.ws && S.leaseGeneration === g.leaseGen && g.ws && g.ws.readyState === 1) { wjSendStop(g); WJ.state = 'Stopping'; WJ.stoppingAt = now; }
  else WJ.state = 'Idle';
}
function wjGuard(o) {
  if (WJ.load !== 'ready') return WJ.load === 'loading' ? 'wj.g.model' : (WJ.reason || 'wj.r.init');
  if (typeof CWZ !== 'undefined' && CWZ.running) return 'wj.g.wizard';
  if (S.leaseGeneration == null || leaseModalOrPending()) return 'wj.g.lease';
  if (S.epoch == null || !o || !isLive() || !obsFresh()) return 'wj.g.epoch';
  if (!canMove() || gcOn() || S.presetRunning) return 'wj.g.arm';
  if (o.model_rev !== WJ.modelRev) return 'wj.g.model';
  if (wjStopOutstanding()) return 'wj.g.stop';
  if (!Number.isSafeInteger(o.jog_gen) || !Number.isSafeInteger(o.stop_generation)) return 'wj.r.fields';
  if (WJ.endedAt != null && !(o.jog_gen > WJ.endedAt)) return 'wj.g.gen';
  if (!S.ws || S.ws.readyState !== 1) return 'wj.g.epoch';
  if (viewActive() && typeof camoViewReady === 'function' && !camoViewReady()) return 'camo.jog.off'; // camera geometry not usable
  return '';
}
function wjArm(o) {
  const cmd = Array.isArray(o.commanded_positions) && o.commanded_positions.length >= S.dof && o.commanded_positions.slice(0, S.dof).every(Number.isFinite)
    ? o.commanded_positions : o.positions;
  const seed = cmd.slice(0, S.dof);
  WJ.g = { ws: S.ws, leaseGen: S.leaseGeneration, epoch: S.epoch, armed: o.jog_gen, stopGen: o.stop_generation, modelRev: WJ.modelRev,
    seq: 0, ring: new Array(WJ_RING), seed, q: seed.slice(), echo: seed.slice(), echoSeq: 0, echoPos: null, staleEchoSince: 0,
    firstSentAt: 0, firstEchoAt: 0, firstEchoMs: null, lastTickAt: wjNow() - WJ.period, limitBound: '',
    otherStop: WJ.otherStopPending > 0 || wjInUnknownStopScope(), unsafeObs: wjObsIsProtective(o),
    backlogSince: 0, divSince10: 0, divSince03: 0, tcp: o.tcp && Array.isArray(o.tcp.xyz_m) ? [...o.tcp.xyz_m, ...(o.tcp.rpy_rad || [0, 0, 0])] : [0, 0, 0, 0, 0, 0] };
  const io = WJ.mod.io();
  for (let i = 0; i < 8; i++) io[i] = i < seed.length ? seed[i] : 0;
  io[33] = 1; io[wjIoMode()] = wjStepModes().CARTESIAN; WJ.needReseed = false;
  WJ.state = 'Active'; WJ.stepNote = ''; WJ.stepNoteVars = null;
  wjReason('');
  if (S.grip == null && o.positions.length > GRIP) S.grip = gripFrac(o.positions[GRIP]);
  wjNote('arm', { armed: o.jog_gen, stop_generation: o.stop_generation });
}
// A new observation during a gesture: authority fields, echo (§3.2).
function wjOnObs(o, now) {
  const g = WJ.g;
  if (o.jog_gen !== g.armed) return wjEnd('jog_gen', { code: (o.jog_cause && o.jog_cause.code) || '-' });
  if (o.stop_generation !== g.stopGen) return wjEnd('stopped');
  if (o.model_rev !== g.modelRev) return wjEnd('model');
  const e = o.jog_echo;
  if (!e || e.lease_generation !== g.leaseGen || e.armed !== g.armed || !(e.driven_seq >= 1)) return;
  if (!Array.isArray(e.positions) || e.positions.length !== S.dof || !e.positions.every(Number.isFinite)) return;
  if (e.driven_seq < g.echoSeq) return wjEnd('echo_ring');
  const r = g.ring && g.ring[e.driven_seq % WJ_RING];
  if (!r || r.seq !== e.driven_seq || e.driven_seq > g.seq) return wjEnd('echo_ring');
  const pos = e.positions.slice();
  const advanced = e.driven_seq > g.echoSeq || (g.echoPos !== null && pos.some((x, i) => x !== g.echoPos[i]));
  if (!g.firstEchoAt) { g.firstEchoAt = now; g.firstEchoMs = now - g.firstSentAt; wjNote('first_echo', { ms: Math.round(g.firstEchoMs) }); }
  if (advanced) { g.echoSeq = e.driven_seq; g.echoPos = pos; g.staleEchoSince = g.seq > g.echoSeq ? now : 0; }
  g.echo = pos;
  if (wjTapEchoConfirmed(g)) { WJ.tap.waitSeq = 0; WJ.tap.waitTarget = null; WJ.tap.waitSince = 0; }
  let d = 0;
  for (let i = 0; i < WJ.armDof; i++) d = Math.max(d, Math.abs(pos[i] - r.q[i]));
  g.divSince10 = d > 0.10 ? (g.divSince10 || now) : 0;
  g.divSince03 = d > 0.03 ? (g.divSince03 || now) : 0;
  if ((g.divSince10 && now - g.divSince10 >= 300) || (g.divSince03 && now - g.divSince03 >= 1500)) return wjEnd('diverge');
}
function wjLimitJoints(lim) {
  const n = Math.max(0, Math.min(8, WJ.armDof || 8));
  const out = [];
  for (let i = 0; i < n; i++) {
    if (lim & (1 << i)) out.push((typeof ARM === 'object' && ARM && ARM.joints && ARM.joints[i] && ARM.joints[i].key) || ('J' + (i + 1)));
  }
  return out;
}
function wjStepNote(st, lim = 0) {
  if (st === 2) return { key: 'wj.st.refused', vars: null };
  if (st === 3) return { key: 'wj.st.branch', vars: null };
  if (lim & WJ_LIM.POSITION_LIMIT) {
    const js = wjLimitJoints(lim);
    return js.length ? { key: 'wj.st.limit', vars: { j: js.join(', ') } } : { key: 'wj.st.refused', vars: null };
  }
  if (lim & WJ_LIM.FLOOR) return { key: 'wj.st.floor', vars: null };
  return st === 1 ? { key: 'wj.st.singular', vars: null } : { key: '', vars: null };
}
function wjActiveTick(inp, now) {
  const g = WJ.g, o = S.obs;
  if (S.ws !== g.ws || S.leaseGeneration !== g.leaseGen) return wjEnd(S.ws !== g.ws ? 'socket' : 'lease');
  if (S.epoch !== g.epoch) return wjEnd('epoch');
  if (S.mode !== 'cart' || !armUi.allows('cart_mode') || (typeof CWZ !== 'undefined' && CWZ.running)) return wjEnd('mode');
  if (!canMove() || gcOn()) return wjEnd('stopped');
  if (viewActive() && typeof camoViewReady === 'function' && !camoViewReady()) { wjEnd('stopped'); wjReason('camo.jog.off'); return; }
  if (WJ.tap) {
    const isTurnTap = WJ.tap.ax === 'y';
    if (isTurnTap) {
      if (!wjSimpleTurn() || inp.v.x || inp.v.z || inp.v.p || inp.v.r || inp.gv) return wjEnd('release');
      if (inp.v.y) {
        wjClearTap();
      } else if (!wjTapHasRem() && !wjTapSrcDown()) {
        const waitMax = Math.min(500, Math.max(250, 3 * WJ.obsIntervalMs));
        if (!WJ.tap.waitSeq || wjTapEchoConfirmed(g)) return wjEnd('release');
        if (now - WJ.tap.waitSince >= waitMax) return wjEnd('no_echo');
      }
    } else {
      const otherAxis = WJ.tap.k === 0 ? inp.v.r : inp.v.p;
      if (!viewActive() || inp.v.x || inp.v.y || inp.v.z || inp.gv || otherAxis) return wjEnd('release');
      const ownAxis = WJ.tap.k === 0 ? inp.v.p : inp.v.r;
      if (ownAxis) {
        wjClearTap();
      } else if (!wjTapHasRem() && !wjTapSrcDown()) {
        const waitMax = Math.min(500, Math.max(250, 3 * WJ.obsIntervalMs));
        if (!WJ.tap.waitSeq || wjTapEchoConfirmed(g)) return wjEnd('release');
        if (now - WJ.tap.waitSince >= waitMax) return wjEnd('no_echo');
      }
    }
  }
  if (!inp.held && !WJ.tap) return wjEnd('release'); // held at zero (stick through centre): zero twist, echoes keep flowing
  if (now - WJ.lastObsAt > 250) return wjEnd('no_obs');
  const echoWait = Math.max(500, 3 * WJ.obsIntervalMs);
  if (g.firstSentAt && !g.firstEchoAt && now - g.firstSentAt > echoWait) return wjEnd('no_echo');
  if (g.staleEchoSince && now - g.staleEchoSince > echoWait) return wjEnd('no_echo');
  if (g.ws.bufferedAmount > 0) {
    g.backlogSince = g.backlogSince || now;
    if (now - g.backlogSince > 200) return wjEnd('backlog');
    g.lastTickAt = now; return; // skip without integrating
  }
  g.backlogSince = 0;
  const dt = Math.max(0, (now - g.lastTickAt) / 1000); g.lastTickAt = now;
  const scale = speedScale();
  const pos = o.positions;
  if (pos.length > GRIP && inp.gv) {
    const cur = S.grip ?? gripFrac(pos[GRIP]);
    S.grip = gripNoWindup(clamp(cur + inp.gv * CFG.gripRate * scale * dt, 0, 1), pos[GRIP]);
    S.gripCmdAt = Date.now();
  }
  const MODES = wjStepModes();
  const hasTrans = S.ui === 'expert'
    ? !!(inp.v.x || inp.v.y || inp.v.z || inp.transHeld)
    : !!(inp.v.x || inp.v.y || inp.v.z);
  const hasLook = !!(inp.v.p || inp.v.r);
  const isTurnTap = !!(WJ.tap && WJ.tap.ax === 'y');
  const isLookTap = !!(WJ.tap && WJ.tap.ax !== 'y');
  const useLookJointRate = WJ.armDof >= 5 && !isTurnTap && (S.ui !== 'expert' && viewActive()
    ? (isLookTap || hasLook || (!hasTrans && !!inp.lookHeld))
    : (isLookTap || (!hasTrans && (hasLook || !!inp.lookHeld))));
  if (!WJ.tap) {
    for (const r of WJ.inputs.values()) {
      if (r.dead || !r.sxyTap || r.sxyTap.mixed) continue;
      if (S.poseMode || inp.v.x || inp.v.z || inp.v.p || inp.v.r || inp.gv) { r.sxyTap.mixed = true; continue; }
      if (inp.v.y) {
        const dir = Math.sign(inp.v.y);
        if (!r.sxyTap.dir) r.sxyTap.dir = dir;
        else if (r.sxyTap.dir !== dir) r.sxyTap.mixed = true;
      }
    }
  }
  let mode = MODES.CARTESIAN, frame = 0, tw;
  let tapDriven = false;
  const periodS = (WJ.body && WJ.body.snapshot && Number.isFinite(WJ.body.snapshot.served_period_s))
    ? WJ.body.snapshot.served_period_s : (WJ.period / 1000);
  const dtEff = Math.min(dt, 1.5 * periodS);
  if (useLookJointRate) {
    mode = MODES.JOINT_RATE;
    const isView = viewActive();
    frame = isView ? 2 : 0;
    const W = isView ? wjViewWmax() : wjBaseLookWmax();
    const rates = [0, 0, 0, 0, 0, 0];
    if (isLookTap) {
      if (wjTapHasRem()) {
        tapDriven = true;
        const rModel = (scale > 0 && dtEff > 0) ? clamp(WJ.tap.rem / (scale * dtEff), -W, W) : 0;
        rates[3 + WJ.tap.k] = rModel / wjViewJointSign(3 + WJ.tap.k);
      }
    } else {
      const ls = isView && typeof camoViewSign === 'function' ? camoViewSign() : 1; // look in the image frame
      let wp = inp.v.p * ls, wr = inp.v.r * ls;
      const wn = Math.hypot(wp, wr);
      if (wn > 1) { wp /= wn; wr /= wn; }
      rates[3] = (wp * W) / wjViewJointSign(3);
      rates[4] = (wr * W) / wjViewJointSign(4);
      const rn = Math.hypot(rates[3], rates[4]);
      if (rn > W) { rates[3] *= W / rn; rates[4] *= W / rn; }
    }
    tw = rates;
  }
  let st, out;
  try {
    const io = WJ.mod.io();
    if (GRIP < 8 && ARM.jaw) io[GRIP] = gripRad();
    for (let i = 0; i < 8; i++) {
      io[8 + i] = i < pos.length ? pos[i] : 0;
      io[16 + i] = i < g.echo.length ? g.echo[i] : 0;
    }
    if (!useLookJointRate) {
      // Frame 1: when commanded seed differs from observed positions, obtain the seed TCP pose
      // via a zero-twist reseed step so browser twist projection matches Rust's seed orientation.
      const needTcp = (wjSimpleTurn() && (inp.v.x !== 0 || inp.v.y !== 0 || inp.v.z !== 0 || isTurnTap))
        || (viewActive() && inp.v.z !== 0)
        || (!viewActive() && (inp.v.p !== 0 || inp.v.r !== 0));
      if (g.seq === 0 && needTcp
          && (!o.tcp || !Array.isArray(o.tcp.xyz_m) || !Array.isArray(o.tcp.rpy_rad) || g.seed.slice(0, WJ.armDof).some((x, i) => x !== pos[i]))) {
        for (let i = 0; i < 6; i++) io[24 + i] = 0;
        io[30] = 0; io[31] = periodS > 0 ? periodS : 0.02; io[32] = 1; io[wjIoMode()] = MODES.CARTESIAN;
        const pst = WJ.mod.step();
        if (pst >= 4) throw new Error(WJ.lib.STATUS[pst] || 'status ' + pst);
        if (pst === 0) g.tcp = Array.from(io.subarray(48, 54));
      }
      if (isTurnTap) {
        frame = 0;
        if (wjTapHasRem()) {
          tapDriven = true;
          const { px, py, wzMax } = wjTurnGeom(g.tcp);
          const wz = (scale > 0 && dtEff > 0) ? clamp(WJ.tap.rem / (scale * dtEff), -wzMax, wzMax) : 0;
          tw = [-wz * py, wz * px, 0, 0, 0, wz];
        } else {
          tw = [0, 0, 0, 0, 0, 0];
        }
      } else {
        ({ frame, tw } = wjTwist(inp.v, g.tcp));
        if (frame === 2 && typeof camoTwistToMount === 'function') tw = camoTwistToMount(tw); // image -> mount frame, once
      }
    }
    for (let i = 0; i < 6; i++) io[24 + i] = tw[i];
    io[30] = frame; io[31] = dt; io[32] = scale; io[wjIoMode()] = mode;
    st = WJ.mod.step();
    if (st >= 4) throw new Error(WJ.lib.STATUS[st] || 'status ' + st);
    out = Array.from(io.subarray(40, 40 + S.dof));
    if (ARM.jaw) out[GRIP] = gripRad();
    g.tcpNext = Array.from(io.subarray(48, 54)); g.limited = io[55]; g.scale = io[56];
    if (g.limited & (WJ_LIM.LAG_HOLD | WJ_LIM.POSITION_LIMIT)) g.unsafeObs = true;
    g.wasmBound = wjWasmBound(g.limited);
    g.armdLead = !!(o && o.motion_limit && o.motion_limit.reason === 'lead');
    g.armdLeadEchoSeq = g.armdLead && o.jog_echo && Number.isFinite(o.jog_echo.driven_seq) ? o.jog_echo.driven_seq : null;
    g.limitBound = wjLimitBound(g.limited, o);
  } catch (e) {
    wjNote('trap', { msg: String(e && e.message) });
    return wjFail('wj.r.trap', { msg: String(e && e.message) });
  }
  const note = wjStepNote(st, g.limited);
  WJ.stepNote = note.key; WJ.stepNoteVars = note.vars;
  const seq = g.seq + 1;
  let sent = false;
  try {
    sent = armSendFrame({ type: 'servo', client_id: CLIENT_ID, generation: g.leaseGen, epoch_id: g.epoch, positions: out,
      model_rev: g.modelRev, jog: { armed: g.armed, stop_generation: g.stopGen, seq } }, { via: ARM.family });
  } catch (_) { sent = false; }
  if (!sent) { if (!g.ws || g.ws.readyState !== 1) return wjEnd('socket'); return wjEnd('refused'); }
  WJ.mod.commit();
  const prevQ = g.q;
  g.q = out.slice();
  let tapStalled = false;
  if (tapDriven && WJ.tap) {
    const isTurn = WJ.tap.ax === 'y';
    const j = WJ.tap.j;
    const dqJ = out[j] - prevQ[j];
    const moved = Math.abs(dqJ) > 1e-6;
    if (moved) {
      WJ.tap.waitSeq = seq;
      WJ.tap.waitTarget = isTurn ? [out[0]] : [out[3], out[4]];
      WJ.tap.waitSince = now;
    }
    const hitPosLimit = (g.limited & WJ_LIM.POSITION_LIMIT) !== 0 && ((g.limited & (1 << j)) !== 0 || !moved);
    const hitFloor = (g.limited & WJ_LIM.FLOOR) !== 0 && !moved;
    if (st >= 2 || hitPosLimit || hitFloor) {
      WJ.tap.rem = 0;
      WJ.tap.stallSince = 0;
    } else {
      const sign = isTurn ? wjBaseAxis().zSign : wjViewJointSign(j);
      const rem = WJ.tap.rem - dqJ * sign;
      WJ.tap.rem = (Math.abs(rem) < 1e-6 || rem * WJ.tap.rem <= 0) ? 0 : rem;
      if (!wjTapHasRem() || moved || wjTapSrcDown()) {
        WJ.tap.stallSince = 0;
      } else {
        const hardHold = (g.limited & (WJ_LIM.LAG_HOLD | WJ_LIM.ECHO_HOLD)) !== 0;
        WJ.tap.stallSince = WJ.tap.stallSince || now;
        if (hardHold || now - WJ.tap.stallSince >= 250) {
          wjClearTap();
          wjNote('tap_stalled', { limited: g.limited });
          tapStalled = true;
        }
      }
    }
  } else if (!WJ.tap) {
    for (const r of WJ.inputs.values()) {
      if (r.dead || !r.sxyTap || r.sxyTap.mixed || !r.sxyTap.dir) continue;
      const dq0 = out[0] - prevQ[0];
      const moved0 = Math.abs(dq0) > 1e-6;
      if (st >= 2 || ((g.limited & (WJ_LIM.POSITION_LIMIT | WJ_LIM.FLOOR)) !== 0 && !moved0)) r.sxyTap.mixed = true;
      else r.sxyTap.moved += dq0 * wjBaseAxis().zSign * r.sxyTap.dir;
    }
  }
  g.seq = seq; g.ring[seq % WJ_RING] = { seq, q: out }; g.tcp = g.tcpNext;
  if (!g.firstSentAt) g.firstSentAt = now;
  if (g.firstEchoAt && g.seq > g.echoSeq && !g.staleEchoSince) g.staleEchoSince = now;
  S.lastIntentAt = Date.now();
  if (WJ.trace && WJ.trace.length < 5000) WJ.trace.push({ t: now, seq, armed: g.armed, mode, st, limited: g.limited, limit_bound: g.limitBound, wasm_bound: g.wasmBound, obs_armd_lead: g.armdLead, obs_echo_seq: g.armdLeadEchoSeq, scale: g.scale, tcp: g.tcp });
  if (tapStalled) return wjEnd('release');
}
function wjTick() {
  if (!WJ.owns) { wjMaybeReclaim(); return; }
  const now = wjNow(), o = S.obs;
  if (o && o !== WJ.obsSeen) {
    if (WJ.lastObsAt) WJ.obsIntervalMs = 0.8 * WJ.obsIntervalMs + 0.2 * Math.min(1000, now - WJ.lastObsAt);
    WJ.obsSeen = o; WJ.lastObsAt = now;
    wjObserveAcceptedObs(o);
    if (WJ.state === 'Active') { wjOnObs(o, now); if (WJ.state !== 'Active') return; }
    // a published model change reloads the module in Idle (the gesture guard refuses until then)
    if (WJ.state === 'Idle' && WJ.load === 'ready' && typeof o.model_rev === 'string' && o.model_rev !== WJ.modelRev && now - WJ.loadAt >= 1000) wjLoad();
  }
  if (WJ.state === 'Stopping') {
    const st = WJ.stop;
    if (!st || st.acked || now - WJ.stoppingAt >= 500 || S.ws !== st.ws || S.leaseGeneration !== st.leaseGen) WJ.state = 'Idle';
    else return;
  }
  wjTryOpen();
  let inp = wjInput();
  if (WJ.state === 'Active') return wjActiveTick(inp, now);
  // Idle
  wjMaybeSwitch();
  if (WJ.owns) WJ.reclaim = false;
  if (!WJ.owns) return;
  if (wjNewSession(o)) {
    wjNote('new_session', { endedAt: WJ.endedAt, jog_gen: o.jog_gen, boot: wjBootId(o) });
    WJ.endedAt = null; WJ.endedBoot = null; WJ.endedWs = null; WJ.stopResends = 0; WJ.restart = null;
    if (WJ.reason === 'wj.e.stop_unconfirmed') wjReason('');
  }
  // jog_gen above the ended gesture: armd ended it (Stop, lease / epoch / owner change, confirmed torque-off
  // TORQUE_OFF, or frame timeout). The Stop is confirmed, so its 'not confirmed' reason no longer applies and the
  // status shows the current guard. Idle or a torque-off without that advance confirms nothing: the old gesture's
  // frames would still be valid (R15).
  if (WJ.endedAt != null && o && Number.isSafeInteger(o.jog_gen) && o.jog_gen > WJ.endedAt && (WJ.stopResends || WJ.reason === 'wj.e.stop_unconfirmed')) {
    WJ.stopResends = 0; if (WJ.reason === 'wj.e.stop_unconfirmed') wjReason('');
    wjNote('stop_confirmed', { jog_gen: o.jog_gen });
  }
  if (WJ.endedAt != null && o && o.jog_gen === WJ.endedAt && !wjStopOutstanding() && now - WJ.lastStopAt >= 500 && canSendStop()) {
    if (WJ.stopResends < 3) {
      WJ.stopResends++;
      if (WJ.restart) WJ.restart.acked = false;
      wjSendStop({ ws: S.ws, leaseGen: S.leaseGeneration, epoch: S.epoch });
      if (WJ.stopResends === 3) { WJ.restart = null; wjReason('wj.e.stop_unconfirmed'); }
    }
  }
  if (wjMaybeRestart(o, now)) inp = wjInput();
  if (!inp.any && !wjTapHasRem()) return;
  const why = wjGuard(o);
  if (why === 'wj.r.fields') return wjFail('wj.r.fields');
  if (why) { wjFence('guard'); wjReason(why, why === 'wj.g.arm' ? { why: lockReason() } : null); wjNote('guard', { why }); if (why === 'wj.g.lease' && S.leaseGeneration == null && !leaseModalOrPending()) promptTakeControl(); return; }
  try { wjArm(o); } catch (e) { return wjFail('wj.r.trap', { msg: String(e && e.message) }); }
  wjActiveTick(inp, now);
}
// A servo reply tagged with this gesture's `armed` ends it; another `armed` or no tag changes nothing (R13).
function wjOnReply(o, ws) {
  if (!WJ.owns || !o || !o.jog || typeof o.jog !== 'object') return false;
  const g = WJ.g;
  if (WJ.state === 'Active' && g && ws === g.ws && o.jog.armed === g.armed) {
    if (o.code === 'JOG_ENDED' && S.obs && S.obs.jog_gen !== g.armed && S.obs.jog_cause && S.obs.jog_cause.code === 'MOTION_TIMEOUT') {
      wjEnd('jog_gen', { code: 'MOTION_TIMEOUT' });
    } else {
      wjEnd('reply', { msg: o.message || o.reason || o.code || '-', code: o.code || o.reason || '' });
    }
  }
  wjNote('reply', { armed: o.jog.armed, code: o.code || o.reason });
  return o.type === 'servo_reject' && o.code === 'STOPPED'; // an in-flight frame refused after a stop is expected
}

/* ---------- status line (EN / ZH) ---------- */
const WJ_END_KEYS = { no_echo: 'wj.e.no_echo', diverge: 'wj.e.diverge', jog_gen: 'wj.e.jog_gen', stopped: 'wj.e.stopped', no_obs: 'wj.e.no_obs',
  backlog: 'wj.e.backlog', reply: 'wj.e.reply', blur: 'wj.e.focus', hide: 'wj.e.focus', pagehide: 'wj.e.focus', lease: 'wj.e.lease', epoch: 'wj.e.epoch',
  model: 'wj.e.model', socket: 'wj.e.socket', refused: 'wj.e.refused', echo_ring: 'wj.e.no_echo', mode: '', release: '', stop: 'wj.e.stopped', trap: 'wj.r.trap' };
function wjStatusText() {
  if (!WJ.flag) return null;
  if (!WJ.owns) return { cls: 'is-warn', badge: t('wj.badge.legacy'), msg: t(WJ.reason || 'wj.r.init', WJ.reasonVars || {}), rearm: false };
  const sp = LANG === 'zh' ? '' : ' ';
  if (WJ.fallbackPending) return { cls: 'is-warn', badge: t('wj.badge.wasm'), msg: t(WJ.reason, WJ.reasonVars || {}) + sp + t('wj.r.switch'), rearm: false };
  const closed = WJ.gate === 'Closed';
  let msg = '';
  if (WJ.state === 'Active') msg = WJ.stepNote ? t(WJ.stepNote, WJ.stepNoteVars || {}) : t('wj.st.active');
  else if (WJ.state === 'Stopping') msg = t('wj.st.stopping');
  else if (WJ.reason) msg = t(WJ.reason, WJ.reasonVars || {});
  else if (WJ.lastEnd && WJ_END_KEYS[WJ.lastEnd.cause] && wjNow() - WJ.lastEnd.at < 8000) msg = t(WJ_END_KEYS[WJ.lastEnd.cause], WJ.lastEnd.vars || {});
  if (closed && WJ.state !== 'Active') msg = (msg ? msg + sp : '') + t(wjAnyDown() ? 'wj.gate.closed' : 'wj.gate.wait');
  const badge = WJ.state === 'Active' ? t('wj.badge.active') : WJ.load === 'ready' ? t('wj.badge.ready') : t('wj.badge.wasm');
  const warnNote = WJ.stepNote === 'wj.st.floor' || WJ.stepNote === 'wj.st.limit';
  return { cls: WJ.state === 'Active' ? (warnNote ? 'is-warn' : 'is-info') : (WJ.reason || closed) ? 'is-warn' : 'is-ok', badge, msg, rearm: closed && wjAnyDown() };
}
function wjRender() {
  const s = wjStatusText();
  // the client-IK status line describes the legacy family; hidden while the WASM path owns Cartesian input
  const ik = $('ik-badge') && $('ik-badge').parentElement;
  if (ik) ik.hidden = !!(s && WJ.owns);
  for (const line of document.querySelectorAll('.wj-line')) {
    line.hidden = !s;
    if (!s) continue;
    const b = line.querySelector('.wj-badge'), m = line.querySelector('.wj-msg'), r = line.querySelector('.wj-rearm');
    setText(b, s.badge); setCls(b, 'sc-status-badge wj-badge ' + s.cls); setText(m, s.msg);
    r.hidden = !s.rearm; setText(r, t('wj.rearm'));
  }
}

/* ---------- install (flag only) ---------- */
let wjOrigReleaseAll = null;
function wjInstall() {
  if (!WJ.flag) return;
  wjInstallGate();
  // every legacy release / intent invalidation (Stop, E-stop, epoch change, lease loss, socket retire, descriptor
  // change, mode switch) ends a WASM gesture, and in Idle / Stopping fences: gate Closed, held inputs dead, so a
  // key or button held before it never starts motion (wjEnd fences in every state); the originals run afterwards
  wjOrigReleaseAll = releaseAll;
  const origInvalidate = invalidateControlIntents;
  const origApi = api;
  releaseAll = function (opts) { if (WJ.owns) wjEnd('release_all'); return wjOrigReleaseAll(opts); }; // eslint-disable-line no-func-assign
  invalidateControlIntents = function (opts) { if (WJ.owns) wjEnd('epoch'); return origInvalidate(opts); }; // eslint-disable-line no-func-assign
  api = function (path, body, opts) { // eslint-disable-line no-func-assign
    if (path === '/api/v1/motion/stop' && !wjSendingStop) {
      const ws = S.ws, leaseGen = S.leaseGeneration, epoch = S.epoch;
      WJ.otherStopPending++;
      WJ.restart = null;
      if (WJ.g) WJ.g.otherStop = true;
      return Promise.resolve(origApi(path, body, opts)).then(
        (v) => { WJ.otherStopPending = Math.max(0, WJ.otherStopPending - 1); return v; },
        (e) => { WJ.otherStopPending = Math.max(0, WJ.otherStopPending - 1); wjMarkUnknownStop(ws, leaseGen, epoch); throw e; }
      );
    }
    return origApi(path, body, opts);
  };
  for (const r of document.querySelectorAll('.wj-rearm')) r.addEventListener('click', (e) => { e.preventDefault(); wjRearm(); });
  setInterval(wjRender, 100);
  i18nHooks.push(wjRender);
  // first load once the schema and the socket are up; a failure before any gesture switches at once (Idle, nothing held)
  const start = setInterval(() => { if (S.schemaLoaded && obsFresh()) { clearInterval(start); wjLoad(); } }, 100);
  // the tick also runs before the model is ready, at 20 ms, so guards and the fallback switch are served
  WJ.period = 0; WJ.timer = setInterval(wjTick, 20);
}
wjInstall();
