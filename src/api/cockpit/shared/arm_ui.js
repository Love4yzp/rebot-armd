/* =================================================================
   Arm UI descriptor: one frozen object per /api/v1/observation/schema. Jog rows, keys, labels
   and jaw controls read only this; a replacement first drops held inputs and pending targets.
   ================================================================= */
const NO_JAW = Infinity; // GRIP without a jaw: every `length > GRIP` / `i === GRIP` test is false
const ARM_KEYS = [['A', 'D', 'KeyA', 'KeyD'], ['S', 'W', 'KeyS', 'KeyW'], ['↓', '↑', 'ArrowDown', 'ArrowUp'],
  ['Q', 'E', 'KeyQ', 'KeyE'], ['←', '→', 'ArrowLeft', 'ArrowRight'], ['R', 'F', 'KeyR', 'KeyF']];
const JAW_KEYS = ['Z', 'X', 'KeyZ', 'KeyX'];
const armUiInvalid = (reason) => Object.freeze({ valid: false, reason, profileId: null, dof: 0, jointNames: [], joints: [], jaw: null, cartesian: 'joint_only', declared: false, presets: Object.freeze({}) });
let ARM = armUiInvalid('loading');

function armUiFromSchema(sc) {
  if (!sc || typeof sc !== 'object') return armUiInvalid('schema');
  const dof = sc.dof, names = sc.joint_names, lim = sc.limits;
  if (!Number.isInteger(dof) || dof < 1 || dof > 16) return armUiInvalid('dof');
  if (!Array.isArray(names) || names.length !== dof || !names.every((n) => typeof n === 'string' && n.length > 0 && n.length <= 64)) return armUiInvalid('joint_names');
  if (!Array.isArray(lim) || lim.length !== dof || !lim.every((l) => l && Number.isFinite(l.min_position) && Number.isFinite(l.max_position) && l.min_position < l.max_position)) return armUiInvalid('limits');
  // Jaw only with an explicit in-range index, the gripper capability and a travel inside that joint's limits.
  const g = sc.gripper_joint, gp = sc.gripper_policy;
  const travel = gp && Number.isFinite(gp.closed_rad) && Number.isFinite(gp.open_rad) && gp.closed_rad !== gp.open_rad;
  const jaw = Number.isInteger(g) && g >= 0 && g < dof && sc.capabilities?.gripper === true && travel
    && [gp.closed_rad, gp.open_rad].every((x) => x >= lim[g].min_position - 1e-6 && x <= lim[g].max_position + 1e-6)
    ? Object.freeze({ index: g, closed: gp.closed_rad, open: gp.open_rad }) : null;
  const ui = sc.ui && typeof sc.ui === 'object' ? sc.ui : {};
  let k = 0;
  const joints = names.map((name, i) => {
    const isJaw = !!jaw && i === jaw.index, keys = isJaw ? JAW_KEYS : (ARM_KEYS[k++] || ['', '', null, null]);
    return Object.freeze({ index: i, key: 'J' + (i + 1), name, jaw: isJaw, kn: keys[0], kp: keys[1], codes: keys[2] ? [keys[2], keys[3]] : null });
  });
  // Declared motor-space presets: one finite value per joint inside its limits (armd validated them too).
  const presets = {};
  if (ui.presets && typeof ui.presets === 'object') {
    for (const [n, q] of Object.entries(ui.presets)) {
      if (Array.isArray(q) && q.length === dof && q.every((x, i) => Number.isFinite(x) && x >= lim[i].min_position - 1e-6 && x <= lim[i].max_position + 1e-6)) presets[n] = Object.freeze(q.slice());
    }
  }
  return Object.freeze({
    valid: true, reason: '', profileId: sc.profile_id || null, dof, jointNames: Object.freeze(names.slice()), joints: Object.freeze(joints), jaw,
    cartesian: ['client_ik_b601', 'move_relative'].includes(ui.cartesian) ? ui.cartesian : 'joint_only', declared: ui.declared === true,
    presets: Object.freeze(presets),
  });
}
const armUiKey = (d) => JSON.stringify([d.valid, d.reason, d.profileId, d.jointNames, d.jaw, d.cartesian, d.presets]);

// The Cartesian implementation the cockpit may run for a descriptor: 'b601' (client IK on the declared
// B601 family), 'so' (armd move_relative on SO-ARM) or null (joint control only). Mode setter,
// dispatcher and the mode button all read this, so an undeclared arm never reaches B601 geometry.
function armCartPath(d = ARM) {
  if (!d.valid) return null;
  const so = !!(d.profileId && d.profileId.startsWith('so_arm'));
  if (d.cartesian === 'client_ik_b601' && !so) return 'b601';
  if (d.cartesian === 'move_relative' && so) return 'so';
  return null;
}
// A client-computed preset (inspect) exists only when the profile declares it in ui.presets or its declared
// Cartesian family carries the built-in target (B601 client IK, SO-ARM). home / park are armd-side motions.
function armPresetAvailable(name, d = ARM) {
  if (name === 'home' || name === 'park') return d.valid;
  if (d.presets[name]) return true;
  return name === 'inspect' && armCartPath(d) !== null;
}

// Install a descriptor. A different one first releases every held input (stopping a running stream) and
// clears pending targets and jaw travel, so nothing built for the old arm reaches the new one.
function armUiInstall(next) {
  if (armUiKey(next) === armUiKey(ARM)) return false;
  if (typeof releaseAll === 'function') releaseAll({ sendStop: canSendStop() });
  ARM = next;
  GRIP = next.jaw ? next.jaw.index : NO_JAW;
  CFG.gripClosed = next.jaw ? next.jaw.closed : NaN;
  CFG.gripOpen = next.jaw ? next.jaw.open : NaN;
  S.grip = null; S.gripCmdAt = 0; S.servoTarget = null; S.streamActive = false; S.keys.clear();
  S.hold = Array.from({ length: next.dof }, () => [0, 0]);
  if (typeof PCARD !== 'undefined') PCARD.key = '';
  const cartBtn = document.querySelector('#mode-seg [data-mode="cart"]');
  const cart = armCartPath(next);
  if (cartBtn) cartBtn.hidden = cart === null;
  // Re-apply the wanted mode (Simple drives the TCP, Expert its stored choice); setMode forces joint without a family.
  // Also refreshes the joint heading.
  if (typeof setMode === 'function') setMode(S.ui === 'simple' ? 'cart' : (store('rebot.ctl') || S.ctl), S.input);
  const note = $('armui-note');
  if (note) note.hidden = !next.valid || cart !== null;
  for (const b of document.querySelectorAll('[data-preset], [data-ex-preset]')) b.hidden = !armPresetAvailable(b.dataset.preset || b.dataset.exPreset, next);
  for (const el of document.querySelectorAll('.armui-jaw')) el.hidden = !next.jaw;
  for (const el of document.querySelectorAll('.armui-jaw-key')) el.textContent = next.jaw ? 'J' + (next.jaw.index + 1) : '';
  for (const el of document.querySelectorAll('.kb-cart')) el.hidden = cart === null;
  if (typeof renderKbHelp === 'function') renderKbHelp();
  return true;
}

// Final check before a servo frame leaves the page: a valid descriptor, one finite value per joint
// and a jaw target inside the declared travel.
function armUiTargetOk(t) {
  if (!ARM.valid || !Array.isArray(t) || t.length !== ARM.dof || !t.every(Number.isFinite)) return false;
  const j = ARM.jaw;
  return !j || (t[j.index] >= Math.min(j.closed, j.open) - 1e-6 && t[j.index] <= Math.max(j.closed, j.open) + 1e-6);
}
