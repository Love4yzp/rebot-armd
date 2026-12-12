/* Grip point picker (fix 9: 8). With camera orientation on, the user taps a camera snapshot that armd stamped
   (X-Camera-Instance-Id / X-Camera-Epoch), shown over the video, not the live video. The tap is bound to that picture's
   generation {instance_id, camera_epoch, kind: "snapshot"}. A camera view change (orientation, restart, readiness)
   discards the picture and asks for a new one; the save never takes a generation from a detection or a later JPEG.
   Without the capability the live video is tapped as before (no generation). */
const GP = {
  seq: 0,      // bumped by every new picture, discard and end: a late snapshot reply of an older one is ignored
  state: '',   // '' (live video, no capability) | 'loading' | 'shown' | 'changed' | 'failed'
  gen: null,   // { instance_id, camera_epoch, kind: 'snapshot' } of the picture shown
  view: null,  // camoViewKey() when the picture was taken
  url: null,   // object URL of the picture
  err: '',
};
function gpDrop() {
  const img = $('grip-snap');
  if (img) { img.hidden = true; img.removeAttribute('src'); }
  if (GP.url) URL.revokeObjectURL(GP.url);
  GP.url = null; GP.gen = null; GP.view = null;
}
function gpStart() {
  gsetOpen(false);
  GR.pickGrip = true;
  if (camoAvail()) gpSnap(); else { GP.state = ''; renderGrasp(); }
}
function gpEnd() { GP.seq++; gpDrop(); GP.state = ''; GR.pickGrip = false; }
// the camera view changed since the picture was taken (or while it loaded): drop it, ask for a new one
function gpChanged() { GP.seq++; gpDrop(); GP.state = 'changed'; renderGrasp(); }
async function gpSnap() {
  const seq = ++GP.seq;
  gpDrop(); GP.state = 'loading'; GP.err = ''; renderGrasp();
  const view = camoViewKey();
  try {
    if (!camoViewReady()) throw new Error(t('gset.grip.snap.view'));
    const r = await fetch('/api/v1/camera/snapshot', { cache: 'no-store' });
    if (!r.ok) throw new Error('HTTP ' + r.status);
    const g = camoFrameGen(null, r.headers), cur = CAMO.srv && CAMO.srv.generation;
    if (g.instance_id == null || g.epoch == null) throw new Error(t('gset.grip.snap.nogen'));
    const blob = await r.blob();
    if (seq !== GP.seq || !GR.pickGrip) return;
    if (view !== camoViewKey() || (cur && cur.instance_id != null && String(cur.instance_id) !== g.instance_id)) { gpChanged(); return; }
    GP.url = URL.createObjectURL(blob);
    GP.gen = { instance_id: g.instance_id, camera_epoch: g.epoch, kind: 'snapshot' };
    GP.view = view;
    const img = $('grip-snap');
    img.src = GP.url; img.hidden = false;
    GP.state = 'shown';
  } catch (e) {
    if (seq !== GP.seq || !GR.pickGrip) return;
    GP.state = 'failed'; GP.err = (e && e.message) || String(e);
  }
  renderGrasp();
}
// tap position in the picture (object-fit: contain), normalised; null outside it or before it decoded
function gpPoint(e) {
  const img = $('grip-snap'), r = img.getBoundingClientRect(), w = img.naturalWidth, h = img.naturalHeight;
  if (!w || !h || !r.width || !r.height) return null;
  const k = Math.min(r.width / w, r.height / h), x0 = (r.width - w * k) / 2, y0 = (r.height - h * k) / 2;
  const u = (e.clientX - r.left - x0) / (w * k), v = (e.clientY - r.top - y0) / (h * k);
  return u >= 0 && u <= 1 && v >= 0 && v <= 1 ? [u, v] : null;
}
function gpTap(e) {
  if (GP.state === '') {
    if (camoAvail()) { gpSnap(); return; } // picker opened before the capability was known: take the picture, no live-video pick
    const pt = graspVideoPoint(e); if (pt) gpSave(pt, null); return;
  }
  if (GP.state !== 'shown') return;
  const pt = gpPoint(e);
  if (pt) gpSave(pt, GP);
}
// pick: the picture the point was tapped in ({ gen, view }), null for a live-video tap without the capability. A pick
// whose view is no longer current is not sent: the picture is dropped and a new one is asked for.
function gpSave(pt, pick) {
  if (pick && (!pick.gen || pick.view !== camoViewKey() || !camoViewReady())) { gpChanged(); return false; }
  const gen = pick ? pick.gen : undefined;
  gpEnd(); renderGrasp();
  gsetWrite({ grip_pixel_norm: pt.map((v) => Math.round(v * 10000) / 10000) }, gen).finally(() => gsetOpen(true));
  return true;
}
function gpBar() {
  const k = { loading: 'gset.grip.snap.loading', shown: 'gset.grip.snap.tap', changed: 'gset.grip.snap.changed', failed: 'gset.grip.snap.fail' }[GP.state] || 'gset.grip.tap';
  setText($('grasp-pick-t'), t(k, { e: GP.err }));
  $('grasp-pick-new').hidden = !(GP.state === 'changed' || GP.state === 'failed');
}
/* Image-space grasp-setup edits other than the grip point (the camera tilt; fix 11: 7): the edit is bound to the view it
   is entered in. Its generation is captured when the edit starts (the detection frame on screen, else an armd-stamped
   snapshot taken then); a view change before the save drops the pending edit and asks to enter it again. The save never
   takes a later detection or JPEG. Without the capability the setup is written as before. */
function gpEditBegin() {
  if (!camoAvail()) { GR.tiltBind = null; return; }
  const view = camoViewKey();
  GR.tiltBind = !camoViewReady() ? Promise.resolve(null)
    : camoSetupGen({ camera_tilt_deg: 0 }).then((gen) => (gen && view === camoViewKey() ? { gen, view } : null), () => null);
}
function gpEditStale() {
  GR.tiltEdited = false; GR.tiltBind = null;
  if ($('gset').hidden) return;
  const el = $('gset-tilt');
  if (document.activeElement === el) el.blur();
  gsetRender(t('gset.tilt.stale')); // shows the stored tilt again
}
async function gpEditSave(patch) {
  const simulation = Object.keys(patch).some((key) => key.startsWith('ibvs_'));
  const snap = simulation ? requireLeaseSyncOrPrompt() : null;
  if (simulation && !snap) return false;
  if (!('camera_tilt_deg' in patch) || !camoAvail()) return gsetWrite(patch, null, snap);
  const b = await GR.tiltBind;
  if (!b || !b.gen || b.view !== camoViewKey() || !camoViewReady()) { gpEditStale(); return false; }
  return gsetWrite(patch, b.gen, snap);
}
$('gset-grip-pick').addEventListener('click', gpStart);
$('grasp-pick-new').addEventListener('click', gpSnap);
$('grasp-pick-x').addEventListener('click', () => { gpEnd(); renderGrasp(); gsetOpen(true); });
