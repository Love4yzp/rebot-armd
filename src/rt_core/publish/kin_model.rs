//! Published kinematic model of the WASM jog (design `wasm-jog-spec` §2 "Revision").
//!
//! The model is derived from the owner-published [`PublishedConfig`] (committed after the
//! driver-range intersection and every calibration, tool, workspace or hand-eye commit): the
//! first off-RT reader after a publication ([`KinModelHub::ensure`]: the model endpoint, the
//! schema, servo ingress and the WebSocket observation sender) builds the [`KinSnapshot`] from
//! the latest config under the build lock, runs the parity self-test and, when the content or
//! the result changed, issues a new generation (monotonic within a boot). A publication that
//! leaves the snapshot unchanged keeps `model_rev`. The joint zero offsets are part of it.
//!
//! The RT tick reads only [`KinModelHub::observation_rev`]: one atomic load and a fixed-size
//! format into a [`HolderLabel`], no allocation and no lock.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock, Weak};

use crate::jog::{live_served_period_s, self_test, served_period_s, KinSnapshot, LiveState, SelfTestFailure, WasmJogCapability, KIN_ABI};
use crate::model::HolderLabel;
use crate::rt_core::requests::config::{PublishedConfig, PublishedConfigHub};

/// The jog WASM artifact embedded at build time (`ARMD_JOG_WASM`, build.rs); None without it.
pub mod artifact {
    include!(concat!(env!("OUT_DIR"), "/jog_wasm.rs"));
}

/// One published model.
#[derive(Debug)]
pub struct PublishedKinModel {
    pub snapshot: KinSnapshot,
    /// Serialized `snapshot`, the bytes the revision hashes.
    pub snapshot_json: String,
    pub sha256: String,
    pub generation: u64,
    /// `"<boot_id>-<generation>-<sha256[0..8]>"`.
    pub model_rev: String,
    pub self_test: Result<(), SelfTestFailure>,
}

#[derive(Default)]
struct Built {
    source: Weak<PublishedConfig>,
    rt_executor_owned: bool,
    model: Option<Arc<PublishedKinModel>>,
    error: Option<String>,
}

/// Owner of the published model (one per arm, on `StateHub`).
pub struct KinModelHub {
    boot: u64,
    /// `generation << 32 | sha256[0..8]` of the current model; 0 = no model.
    packed: AtomicU64,
    /// Last generation issued; never reset, so a revision is never reissued within a boot.
    issued: AtomicU64,
    current: RwLock<Built>,
    build: Mutex<()>,
}

impl Default for KinModelHub {
    fn default() -> Self { Self::new(crate::rt_core::broker::BootId::process().0) }
}

fn format_rev(boot: u64, generation: u64, sha8: u32) -> HolderLabel {
    use std::fmt::Write;
    struct Buf { b: [u8; 64], n: usize }
    impl Write for Buf {
        fn write_str(&mut self, s: &str) -> std::fmt::Result {
            let end = self.n + s.len();
            if end > self.b.len() { return Err(std::fmt::Error); }
            self.b[self.n..end].copy_from_slice(s.as_bytes());
            self.n = end;
            Ok(())
        }
    }
    let mut buf = Buf { b: [0; 64], n: 0 };
    let _ = write!(buf, "{boot:016x}-{generation}-{sha8:08x}");
    HolderLabel::new(std::str::from_utf8(&buf.b[..buf.n]).unwrap_or(""))
}

/// Parses `"<boot hex16>-<generation>-<sha8 hex>"`; None when malformed.
pub fn parse_rev(rev: &str) -> Option<(u64, u64, u32)> {
    let mut it = rev.split('-');
    let (b, g, h) = (it.next()?, it.next()?, it.next()?);
    if it.next().is_some() || b.len() != 16 || h.len() != 8 || g.is_empty() || !g.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let generation: u64 = g.parse().ok().filter(|v| *v > 0)?;
    Some((u64::from_str_radix(b, 16).ok()?, generation, u32::from_str_radix(h, 16).ok()?))
}

impl KinModelHub {
    pub fn new(boot: u64) -> Self {
        Self { boot, packed: AtomicU64::new(0), issued: AtomicU64::new(0), current: RwLock::new(Built::default()), build: Mutex::new(()) }
    }

    /// `model_rev` for the observation (RT-safe: no allocation, no lock).
    pub fn observation_rev(&self) -> Option<HolderLabel> {
        let p = self.packed.load(Ordering::Acquire);
        (p != 0).then(|| format_rev(self.boot, p >> 32, p as u32))
    }

    /// Test hook: install a model generation without building one.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn set_generation_for_test(&self, generation: u64, sha8: u32) {
        self.packed.store((generation << 32) | u64::from(sha8), Ordering::Release);
    }

    /// Generation of the current model, 0 without one (RT-safe).
    pub fn generation(&self) -> u64 { self.packed.load(Ordering::Acquire) >> 32 }

    /// Whether `rev` names the current model; `Err(())` when it is malformed.
    pub fn check_rev(&self, rev: &str) -> Result<Option<u64>, ()> {
        let (boot, generation, sha8) = parse_rev(rev).ok_or(())?;
        let p = self.packed.load(Ordering::Acquire);
        Ok((p != 0 && boot == self.boot && generation == p >> 32 && sha8 == p as u32).then_some(generation))
    }

    /// The model generation a servo frame's optional `model_rev` names: 0 without one;
    /// `invalid_model_rev` when it is not a string, longer than 64 bytes or unparsable;
    /// `model_stale` when it is not the published revision.
    pub fn servo_model_generation(&self, rev: Option<&serde_json::Value>) -> Result<u64, &'static str> {
        let Some(rev) = rev else { return Ok(0) };
        let rev = rev.as_str().filter(|r| r.len() <= 64).ok_or("invalid_model_rev")?;
        match self.check_rev(rev) {
            Err(()) => Err("invalid_model_rev"),
            Ok(None) => Err("model_stale"),
            Ok(Some(generation)) => Ok(generation),
        }
    }

    /// The current model, without building.
    pub fn current(&self) -> Option<Arc<PublishedKinModel>> {
        self.current.read().unwrap_or_else(|e| e.into_inner()).model.clone()
    }

    fn is_current_for(&self, cfg: &Arc<PublishedConfig>, rt_executor_owned: bool) -> bool {
        let g = self.current.read().unwrap_or_else(|e| e.into_inner());
        g.rt_executor_owned == rt_executor_owned && g.source.upgrade().is_some_and(|s| Arc::ptr_eq(&s, cfg))
    }

    /// Bring the model up to date with the latest config of `hub` (off-RT). The build reads the
    /// latest config under the build lock and stamps its result only if that config is still
    /// the latest afterwards, so an older config never publishes under a newer revision. With
    /// `wait = false` a concurrent build is not awaited (the previous model stays).
    pub fn ensure(&self, hub: &PublishedConfigHub, rt_executor_owned: bool, wait: bool) -> Option<Arc<PublishedKinModel>> {
        let cfg = hub.latest()?;
        if self.is_current_for(&cfg, rt_executor_owned) {
            return self.current();
        }
        let _guard = if wait {
            self.build.lock().unwrap_or_else(|e| e.into_inner())
        } else {
            match self.build.try_lock() {
                Ok(g) => g,
                Err(_) => return self.current(),
            }
        };
        for _ in 0..4 {
            let cfg = hub.latest()?;
            if self.is_current_for(&cfg, rt_executor_owned) {
                return self.current();
            }
            let next = self.build_for(&cfg, rt_executor_owned);
            // stamp only what was built from the config that is still the latest
            if !hub.latest().is_some_and(|now| Arc::ptr_eq(&now, &cfg)) {
                continue;
            }
            self.install(next);
            return self.current();
        }
        self.current()
    }

    fn build_for(&self, cfg: &Arc<PublishedConfig>, rt_executor_owned: bool) -> Built {
        let prev = self.current();
        let mut next = Built { source: Arc::downgrade(cfg), rt_executor_owned, model: None, error: None };
        let (snapshot, snapshot_json) = match Self::build_snapshot(cfg) {
            Ok(v) => v,
            Err(e) => {
                next.error = Some(e);
                return next;
            }
        };
        let sha256 = crate::gravity::compute_sha256(snapshot_json.as_bytes());
        let live = LiveState {
            served_period_s: live_served_period_s(&cfg.config, rt_executor_owned),
            joint_zero_offsets: &cfg.joint_zero_offsets,
        };
        let st = self_test(&cfg.config, &snapshot, &live);
        if let Some(m) = prev.filter(|m| m.sha256 == sha256 && m.self_test == st) {
            next.model = Some(m);
            return next;
        }
        if let Err(f) = &st {
            tracing::warn!("wasm_jog unavailable: kinematic snapshot self-test failed at {}: {}", f.check, f.detail);
        }
        let generation = self.issued.fetch_add(1, Ordering::AcqRel) + 1;
        let sha8 = u32::from_str_radix(&sha256[..8], 16).unwrap_or(0);
        let model_rev = format_rev(self.boot, generation, sha8).as_str().to_string();
        next.model = Some(Arc::new(PublishedKinModel { snapshot, snapshot_json, sha256, generation, model_rev, self_test: st }));
        next
    }

    fn install(&self, next: Built) {
        let packed = next.model.as_ref().map_or(0, |m| {
            (m.generation << 32) | u64::from(u32::from_str_radix(&m.sha256[..8], 16).unwrap_or(0))
        });
        let displaced = {
            let mut g = self.current.write().unwrap_or_else(|e| e.into_inner());
            self.packed.store(packed, Ordering::Release);
            std::mem::replace(&mut *g, next)
        };
        drop(displaced);
    }

    fn build_snapshot(cfg: &PublishedConfig) -> Result<(KinSnapshot, String), String> {
        let mut keepout = cfg.profile_keepout();
        keepout.extend(cfg.keepout.runtime_boxes.iter().cloned());
        let snap = KinSnapshot::from_config(&cfg.config, keepout, served_period_s(&cfg.config), cfg.joint_zero_offsets.clone())?;
        let json = serde_json::to_string(&snap).map_err(|e| e.to_string())?;
        Ok((snap, json))
    }

    /// The current model and its `ui.wasm_jog`, from one read of the published state.
    pub fn model_and_capability(&self, rt_executor_owned: bool) -> (Option<Arc<PublishedKinModel>>, WasmJogCapability) {
        let (model, error) = {
            let g = self.current.read().unwrap_or_else(|e| e.into_inner());
            (g.model.clone(), g.error.clone())
        };
        let reason = if artifact::JOG_WASM.is_none() {
            Some("no_artifact".to_string())
        } else if let Some(e) = error {
            Some(format!("no_model:{e}"))
        } else if let Some(m) = &model {
            match &m.self_test {
                Err(f) => Some(format!("self_test:{}", f.check)),
                Ok(()) if !rt_executor_owned => Some("not_rt_executor".to_string()),
                Ok(()) => None,
            }
        } else {
            Some("no_model".to_string())
        };
        let cap = WasmJogCapability {
            available: reason.is_none(),
            kin_abi: KIN_ABI,
            build_id: crate::wasm_api::jog::BUILD_ID.to_string(),
            model_rev: model.as_ref().map(|m| m.model_rev.clone()),
            reason,
        };
        (model, cap)
    }

    /// `ui.wasm_jog` for the current model.
    pub fn capability(&self, rt_executor_owned: bool) -> WasmJogCapability { self.model_and_capability(rt_executor_owned).1 }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hub_with(self_test: Result<(), SelfTestFailure>) -> KinModelHub {
        let hub = KinModelHub::new(0xabc);
        let cfg = crate::model::ArmConfig::rebot_dm();
        let snapshot = KinSnapshot::from_config(&cfg, Vec::new(), served_period_s(&cfg), Vec::new()).unwrap();
        let model = PublishedKinModel {
            snapshot,
            snapshot_json: String::new(),
            sha256: "0123abcd".repeat(8),
            generation: 7,
            model_rev: format_rev(0xabc, 7, 0x0123_abcd).as_str().to_string(),
            self_test,
        };
        hub.current.write().unwrap().model = Some(Arc::new(model));
        hub.packed.store((7 << 32) | 0x0123_abcd, Ordering::Release);
        hub
    }

    #[test]
    fn revision_format_is_boot_generation_sha8() {
        let hub = hub_with(Ok(()));
        assert_eq!(hub.observation_rev().unwrap().as_str(), "0000000000000abc-7-0123abcd");
        assert!(KinModelHub::new(1).observation_rev().is_none());
    }

    #[test]
    fn failed_self_test_withdraws_the_capability() {
        let hub = hub_with(Err(SelfTestFailure { check: "tcp_position", detail: "probe 3".into() }));
        let cap = hub.capability(true);
        assert!(!cap.available);
        let want = if artifact::JOG_WASM.is_some() { "self_test:tcp_position" } else { "no_artifact" };
        assert_eq!(cap.reason.as_deref(), Some(want));
        let ok = hub_with(Ok(()));
        if artifact::JOG_WASM.is_some() {
            assert!(ok.capability(true).available);
            assert_eq!(ok.capability(false).reason.as_deref(), Some("not_rt_executor"));
        }
        assert_eq!(ok.capability(true).model_rev.as_deref(), Some("0000000000000abc-7-0123abcd"));
    }

    #[test]
    fn observation_rev_is_alloc_free_shape() {
        // HolderLabel is Copy and fixed-size: formatting uses a stack buffer only
        let hub = hub_with(Ok(()));
        let a = hub.observation_rev();
        let b = hub.observation_rev();
        assert_eq!(a, b);
    }

    #[test]
    fn servo_model_rev_token_rules() {
        use serde_json::json;
        let hub = hub_with(Ok(()));
        let cur = hub.observation_rev().unwrap();
        assert_eq!(hub.servo_model_generation(None), Ok(0));
        assert_eq!(hub.servo_model_generation(Some(&json!(cur.as_str()))), Ok(7));
        assert_eq!(hub.servo_model_generation(Some(&json!(12))), Err("invalid_model_rev"));
        assert_eq!(hub.servo_model_generation(Some(&json!("x".repeat(65)))), Err("invalid_model_rev"));
        assert_eq!(hub.servo_model_generation(Some(&json!("0000000000000abc-7"))), Err("invalid_model_rev"));
        assert_eq!(hub.servo_model_generation(Some(&json!("0000000000000abc-0-0123abcd"))), Err("invalid_model_rev"));
        assert_eq!(hub.servo_model_generation(Some(&json!("0000000000000abc-6-0123abcd"))), Err("model_stale"));
        assert_eq!(hub.servo_model_generation(Some(&json!("0000000000000abd-7-0123abcd"))), Err("model_stale"));
        assert_eq!(KinModelHub::new(0xabc).servo_model_generation(Some(&json!(cur.as_str()))), Err("model_stale"));
    }
}
