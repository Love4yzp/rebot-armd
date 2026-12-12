// Persist only unresolved claims and the last proven release. A dispatch without an
// ACK has no action ID, so neither telemetry alone nor a reloaded page can bind it.
// Each pending entry is matched by object identity inside this page's own RPC closure.
const TIDY_HOLD_KEY = 'rebot.tidy.hold.v1';
function tidyHoldRecord() {
  if (TIDY.hold) return TIDY.hold;
  const hold = TIDY.hold = { claims: [], released: null, opening: null, batches: new WeakMap() };
  try {
    const stored = sessionStorage.getItem(TIDY_HOLD_KEY);
    if (stored != null) {
      const data = JSON.parse(stored);
      if (!Array.isArray(data.claims) || data.claims.some(c => !c || typeof c.scope !== 'string'
          || (c.id !== null && (!Number.isSafeInteger(c.id) || c.id <= 0 || typeof c.kind !== 'string')))
          || (data.released != null && (!data.released.scope || typeof data.released.scope !== 'string'
          || !Number.isSafeInteger(data.released.id) || data.released.id <= 0))) throw new Error();
      hold.claims = data.claims;
      hold.released = data.released ?? null;
    }
    // A read-only store also cannot protect a future reload.
    sessionStorage.setItem(TIDY_HOLD_KEY, JSON.stringify({ claims: hold.claims, released: hold.released }));
  } catch (_) { hold.claims = [{ scope: '', id: null }]; }
  return hold;
}

function tidyStoreHold(hold, claims, released = hold.released) {
  hold.claims = claims;
  hold.released = released;
  try { sessionStorage.setItem(TIDY_HOLD_KEY, JSON.stringify({ claims, released })); }
  catch (_) {
    hold.claims = [{ scope: '', id: null }];
    hold.opening = null;
    // Replace a stale empty snapshot with a small fail-closed marker if quota is exhausted.
    try { sessionStorage.setItem(TIDY_HOLD_KEY, '!'); } catch (_) {}
  }
}

function tidyScope() {
  const o = S.obs;
  return o && o.epoch_id === S.epoch && Number.isSafeInteger(o.epoch_id) && o.boot_id && o.boot_id === S.bootId
    ? o.boot_id + '/' + o.epoch_id : '';
}

function tidyRememberHold() {
  // Telemetry can arrive before schema and capability discovery, including on reconnect.
  if (!TIDY.hold && ![S.obs?.action, S.obs?.previous_action].some(a => a?.kind === 'grasp' || a?.holding === true)
      && !tidyAvailable()) return;
  const hold = tidyHoldRecord(), scope = tidyScope();
  for (const a of [S.obs?.previous_action, S.obs?.action]) {
    if (!a || (a.kind !== 'grasp' && a.holding !== true)) continue;
    const id = Number.isSafeInteger(a.id) && a.id > 0 ? a.id : null;
    if (scope && id && hold.released?.scope === scope && id < hold.released.id && a !== S.obs.action) continue;
    const match = hold.claims.find(c => c.scope === scope && c.id === id && c.kind === a.kind);
    const empty = a.kind === 'grasp' && a.holding === false && ['done', 'failed', 'cancelled'].includes(a.state);
    if (empty) {
      if (scope && id && match) tidyStoreHold(hold, hold.claims.filter(c => c !== match));
    } else if (!match) tidyStoreHold(hold, [...hold.claims, { scope, id, kind: a.kind }]);
  }
  if (hold.opening?.source === 'guide') tidyConfirmRelease('guide');
}

// Overlapping requests share their bindings until the last WS reply or timeout.
// An empty terminal can remove a hold claim before the other ACKs arrive. Keep the
// used IDs on the live requests only; reloaded claims cannot receive an ACK.
function tidyGraspBatch(hold, scope, requestId) {
  let ids;
  for (const pending of pendingCommands.values()) {
    const batch = hold.batches.get(pending);
    if (batch?.scope === scope) { ids = batch.ids; break; }
  }
  if (!ids) ids = new Set(hold.claims.filter(c => c.scope === scope && c.local).map(c => c.id));
  const pending = pendingCommands.get(requestId);
  if (pending) hold.batches.set(pending, { scope, ids });
  return ids;
}

function tidyDispatched(path, body, source, requestId) {
  if (path !== '/api/v1/action/grasp' && !tidyAvailable()) return;
  const hold = tidyHoldRecord(), scope = tidyScope(), snap = captureControlSnap();
  const prior = S.obs?.action?.id ?? 0;
  const grasp = path === '/api/v1/action/grasp';
  const assigned = grasp && tidyGraspBatch(hold, scope, requestId);
  const claim = { scope, id: null, kind: 'grasp' };
  const ticket = { source, snap, scope, prior, intent: motionIntentSeq, stop: S.obs?.stop_generation, claims: hold.claims };
  if (grasp) {
    hold.opening = null;
    tidyStoreHold(hold, [...hold.claims, claim]);
  } else if (path === '/api/v1/action/gripper' && body?.command === 'open' && TIDY.unreleased
      && (source === 'guide' ? gcOn() : source && source === TIDY.running)) hold.opening = ticket;
  else return;
  return ack => {
    if (!scope || tidyScope() !== scope || !isControlSnapValid(snap) || ack?.type !== 'command_ack'
        || ack.status !== 'accepted' || ack.request_id !== requestId || ack.epoch_id !== snap.epoch
        || !Number.isSafeInteger(ack.action_id) || ack.action_id <= prior) return;
    const id = ack.action_id;
    if (grasp) {
      if (!hold.claims.includes(claim) || assigned.has(id)) return;
      // Telemetry may already have introduced this action. One ACK must not bind
      // two different local requests to the same terminal observation.
      const observed = hold.claims.find(c => c.scope === scope && c.id === id);
      if (observed && (observed.local || observed.kind !== 'grasp')) return;
      assigned.add(id);
      const rest = hold.claims.filter(c => c !== claim && c !== observed);
      tidyStoreHold(hold, [...rest, { scope, id, kind: 'grasp', local: true }]);
    } else if (hold.opening === ticket) ticket.id = id;
    else return;
    tidyRememberHold();
  };
}

// A terminal gripper action has no command field. Only the correlated hand-guiding
// or placement open proves release, with fresh feedback agreeing at UI precision.
function tidyConfirmRelease(source) {
  const hold = TIDY.hold, op = hold?.opening, a = S.obs?.action;
  if (!op || op.source !== source || op.id == null) return false;
  if (hold.claims.some(c => c.scope === op.scope && c.id >= op.id)
      || (hold.released?.scope === op.scope && hold.released.id >= op.id)
      || !Number.isSafeInteger(op.stop) || op.claims !== hold.claims || !tidyAvailable() || op.scope !== tidyScope() || !isControlSnapValid(op.snap)
      || op.intent !== motionIntentSeq || op.stop !== S.obs?.stop_generation || S.obs?.lease_holder !== CLIENT_ID
      || (source === 'guide' ? !gcOn() : source !== TIDY.running)) {
    hold.opening = null;
    return false;
  }
  if ((a?.id ?? 0) === op.prior || (a?.id === op.id && a.kind === 'gripper' && a.state === 'running')) return false;
  hold.opening = null;
  if (a?.id !== op.id || a.kind !== 'gripper' || a.state !== 'done' || (a.holding !== false && a.holding !== null)
      || (a.settled !== null && a.settled !== true)
      || !Number.isFinite(a.gripper_gap_rad) || a.gripper_gap_rad <= 0 || jointFeedbackState(S.obs, true) !== 'ok') return false;
  const measured = gripFrac(S.obs.positions[GRIP]);
  // The same open state and percentage precision as renderSimple, using measured J7.
  const travel = Math.abs(CFG.gripOpen - CFG.gripClosed);
  const gap = a.gripper_gap_rad / travel, actual = Math.abs(S.obs.positions[GRIP] - CFG.gripClosed) / travel;
  if (!(measured > 0.9) || !Number.isFinite(gap) || Math.round(measured * 100) !== Math.round(gap * 100)
      || Math.round(actual * 100) !== Math.round(gap * 100)) return false;
  tidyStoreHold(hold, [], { scope: op.scope, id: op.id });
  if (!TIDY.unreleased && source === 'guide') { TIDY.status = 'tidy.idle'; TIDY.vars = {}; }
  return !TIDY.unreleased;
}

function tidyRequireEmpty() {
  tidyRememberHold();
  if (TIDY.unreleased) throw new Error(t('tidy.releaseUnknown'));
}

function tidyMessage(message) {
  if (!TIDY.unreleased || TIDY.running || message === t('tidy.releaseUnknown')) return message;
  return message === t('tidy.idle') ? t('tidy.releaseUnknown') : message + ' ' + t('tidy.releaseUnknown');
}
