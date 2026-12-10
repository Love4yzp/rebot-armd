//! [`BoundSource`]: a [`DetectionSource`] bound to one camera view. Every frame it returns comes
//! from the view's rebot-vision instance; a frame of another instance (or one without an
//! instance while the view names one) is refused and closes the gate at once. Bound actions
//! ([`bind_action`]) are checked by `MacroCtx` on every phase and child poll.

use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use serde_json::Value;

use super::CamView;
use crate::grasp::{
    BoxFuture, CameraHoldTicket, DetectionFrame, DetectionSource, FrameRead, GrayFrame, GrayFrameError, GrayTriggerResult,
    MaskFocus, ModeInfo, VisionMode,
};

/// Views of running bound actions, by action id.
static BOUND: Mutex<Option<HashMap<u64, CamView>>> = Mutex::new(None);

/// Bind action `id` to `view` and wrap its detection source: the only constructor of a
/// [`BoundSource`]. The binding ends when the source is dropped.
pub fn bind_action(id: u64, view: CamView, source: Arc<dyn DetectionSource>) -> Arc<BoundSource> {
    Arc::new(BoundSource { binding: bind_view(id, view.clone()), view, inner: source })
}

/// Bind action `id` to `view` for an action that reads rebot-vision itself (`calib_hover`): its
/// frames go through [`check_frame`]. The binding ends when the guard is dropped.
pub fn bind_view(id: u64, view: CamView) -> ViewBinding {
    BOUND.lock().unwrap_or_else(|e| e.into_inner()).get_or_insert_with(HashMap::new).insert(id, view.clone());
    ViewBinding { id, view }
}

pub struct ViewBinding {
    id: u64,
    view: CamView,
}

impl Drop for ViewBinding {
    fn drop(&mut self) {
        if let Some(m) = BOUND.lock().unwrap_or_else(|e| e.into_inner()).as_mut() {
            if m.get(&self.id) == Some(&self.view) { m.remove(&self.id); }
        }
    }
}

/// A frame of `instance` combined with `view`: Err (`CAMERA_GENERATION_CHANGED: ...`) and the
/// gate closes when it is another instance's.
pub fn check_frame(view: &CamView, instance: Option<&str>) -> Result<(), String> {
    if view.accepts(instance) { Ok(()) } else { Err(foreign(view, instance)) }
}

/// `MacroCtx` check of action `id`: Err `(code, message)` when its view is no longer current.
pub fn action_check(id: u64) -> Result<(), (&'static str, String)> {
    let bound = BOUND.lock().unwrap_or_else(|e| e.into_inner()).as_ref().and_then(|m| m.get(&id).cloned());
    let Some(v) = bound else { return Ok(()) };
    match super::current_view() {
        Ok(now) if now.epoch == v.epoch => Ok(()),
        _ => Err((super::CODE_GENERATION_CHANGED, "The camera restarted or changed its image orientation during the action. Detect again, then retry.".into())),
    }
}

pub struct BoundSource {
    #[allow(dead_code)] // held for its Drop
    binding: ViewBinding,
    view: CamView,
    inner: Arc<dyn DetectionSource>,
}

/// A frame of `instance` reached a model bound to `view`: the gate closes only while `view` is
/// still the ready one (late evidence from an older view never blocks its replacement).
fn foreign(view: &CamView, instance: Option<&str>) -> String {
    super::service::foreign_instance(view, instance);
    format!("{}: a frame of another camera start ({}) reached a camera model of this one", super::CODE_GENERATION_CHANGED, instance.unwrap_or("unknown"))
}

impl BoundSource {
    pub fn view(&self) -> &CamView { &self.view }

    fn frame(&self, f: Option<DetectionFrame>) -> Result<Option<DetectionFrame>, String> {
        match f {
            Some(fr) if !self.view.accepts(fr.instance_id.as_deref()) => Err(foreign(&self.view, fr.instance_id.as_deref())),
            other => Ok(other),
        }
    }
}

impl DetectionSource for BoundSource {
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> { self.inner.per_request_pipelines() }
    fn depth_available(&self) -> BoxFuture<'_, Result<bool, String>> { self.inner.depth_available() }
    fn trigger(&self, pipelines: &'static [&'static str], wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move { self.frame(self.inner.trigger(pipelines, wait_ms).await?) })
    }
    fn aruco_available(&self) -> BoxFuture<'_, Result<bool, String>> { self.inner.aruco_available() }
    fn gray_available(&self) -> BoxFuture<'_, Result<bool, String>> { self.inner.gray_available() }
    fn trigger_markers(&self, pipelines: &'static [&'static str], wait_ms: u64) -> BoxFuture<'_, Result<Option<(DetectionFrame, Vec<crate::mview_stereo::Marker>)>, String>> {
        Box::pin(async move {
            match self.inner.trigger_markers(pipelines, wait_ms).await? {
                Some((f, _)) if !self.view.accepts(f.instance_id.as_deref()) => Err(foreign(&self.view, f.instance_id.as_deref())),
                other => Ok(other),
            }
        })
    }
    fn trigger_gray(&self, pipelines: &'static [&'static str], wait_ms: u64) -> BoxFuture<'_, Result<Option<GrayTriggerResult>, String>> {
        Box::pin(async move {
            match self.inner.trigger_gray(pipelines, wait_ms).await? {
                Some(r) if !self.view.accepts(r.frame.instance_id.as_deref().or(r.instance_id.as_deref())) =>
                    Err(foreign(&self.view, r.frame.instance_id.as_deref().or(r.instance_id.as_deref()))),
                other => Ok(other),
            }
        })
    }
    fn gray_frame(&self, instance_id: &str, frame_id: u64) -> BoxFuture<'_, Result<GrayFrame, GrayFrameError>> {
        if !self.view.accepts(Some(instance_id)) {
            let msg = foreign(&self.view, Some(instance_id));
            return Box::pin(async move { Err(GrayFrameError::Protocol(msg)) });
        }
        self.inner.gray_frame(instance_id, frame_id)
    }
    fn trigger_with_focus(&self, pipelines: &'static [&'static str], wait_ms: u64, focus: Option<&MaskFocus>) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        let fut = self.inner.trigger_with_focus(pipelines, wait_ms, focus);
        Box::pin(async move { self.frame(fut.await?) })
    }
    fn tracking_trigger(&self, pipelines: &'static [&'static str], wait_ms: u64, focus: Option<&MaskFocus>) -> BoxFuture<'_, Result<FrameRead, String>> {
        let fut = self.inner.tracking_trigger(pipelines, wait_ms, focus);
        Box::pin(async move { let (f, t) = fut.await?; Ok((self.frame(f)?, t)) })
    }
    fn set_mask_focus(&self, label: Option<String>, box_norm: [f64; 4], ttl_ms: u64) -> BoxFuture<'_, Result<(), String>> {
        self.inner.set_mask_focus(label, box_norm, ttl_ms)
    }
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> { self.inner.inference_enabled() }
    fn set_inference(&self, enabled: bool) -> BoxFuture<'_, Result<(), String>> { self.inner.set_inference(enabled) }
    fn vision_mode(&self) -> BoxFuture<'_, Result<Option<VisionMode>, String>> { self.inner.vision_mode() }
    fn set_vision_mode(&self, mode: &VisionMode) -> BoxFuture<'_, Result<(), String>> { self.inner.set_vision_mode(mode) }
    fn set_models(&self, body: &Value) -> BoxFuture<'_, Result<(u16, Value), String>> { self.inner.set_models(body) }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> { self.inner.mode_info() }
    fn next_frame(&self, after: Option<u64>, wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move { self.frame(self.inner.next_frame(after, wait_ms).await?) })
    }
    fn next_frame_strict(&self, after: Option<u64>, wait_ms: u64) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move { self.frame(self.inner.next_frame_strict(after, wait_ms).await?) })
    }
    fn tracking_next_frame<'a>(&'a self, after: Option<u64>, wait_ms: u64, identity: Option<(&'a str, u64)>, not_before: Instant) -> BoxFuture<'a, Result<FrameRead, String>> {
        Box::pin(async move {
            let (f, t) = self.inner.tracking_next_frame(after, wait_ms, identity, not_before).await?;
            Ok((self.frame(f)?, t))
        })
    }
    /// A JPEG carries no instance: accepted only when the gate did not move during the fetch and,
    /// for a view of one instance, rebot-vision's own status names that instance before and after
    /// it (fix5 F: an external restart can serve a JPEG before the monitor notices).
    fn snapshot_jpeg(&self) -> BoxFuture<'_, Result<Vec<u8>, String>> {
        Box::pin(async move {
            let current = || super::current_view().is_ok_and(|v| v.epoch == self.view.epoch);
            let producer_ok = |p: Option<String>| self.view.instance_id.is_none() || p.as_deref() == self.view.instance_id.as_deref();
            if !current() || !producer_ok(super::producer_instance().await) {
                return Err(format!("{}: the camera changed before the snapshot", super::CODE_GENERATION_CHANGED));
            }
            let jpeg = self.inner.snapshot_jpeg().await?;
            if !producer_ok(super::producer_instance().await) || !current() {
                return Err(format!("{}: the camera changed during the snapshot", super::CODE_GENERATION_CHANGED));
            }
            Ok(jpeg)
        })
    }
    fn camera_hold(&self, client: &str, ttl_ms: u64) -> BoxFuture<'_, Result<Option<CameraHoldTicket>, String>> {
        self.inner.camera_hold(client, ttl_ms)
    }
    fn camera_release(&self, ticket: &CameraHoldTicket, client: &str) -> BoxFuture<'_, Result<(), String>> {
        self.inner.camera_release(ticket, client)
    }
}
