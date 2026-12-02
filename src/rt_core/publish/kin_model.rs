//! Published kinematic model of the WASM jog (design `wasm-jog-spec` §2 "Revision").
//!
//! The model is derived from the owner-published [`PublishedConfig`] (committed after the
//! driver-range intersection and every calibration, tool, workspace or hand-eye commit): the
//! first off-RT reader after a publication ([`KinModelHub::ensure`]: the model endpoint, the
//! schema and the WebSocket observation sender) builds the [`KinSnapshot`], hashes it and, when
//! the content changed, runs the parity self-test and advances the generation. A publication
//! that leaves the snapshot unchanged keeps `model_rev`.
//!
//! The RT tick reads only [`KinModelHub::observation_rev`]: one atomic load and a fixed-size
//! format into a [`HolderLabel`], no allocation and no lock.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock, Weak};

use crate::jog::{self_test, served_period_s, KinSnapshot, SelfTestFailure, WasmJogCapability, KIN_ABI};
use crate::model::HolderLabel;
use crate::rt_core::requests::config::PublishedConfig;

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
    model: Option<Arc<PublishedKinModel>>,
    error: Option<String>,
}

/// Owner of the published model (one per arm, on `StateHub`).
pub struct KinModelHub {
    boot: u64,
    /// `generation << 32 | sha256[0..8]`; 0 = no model.
    packed: AtomicU64,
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

impl KinModelHub {
    pub fn new(boot: u64) -> Self {
        Self { boot, packed: AtomicU64::new(0), current: RwLock::new(Built::default()), build: Mutex::new(()) }
    }

    /// `model_rev` for the observation (RT-safe: no allocation, no lock).
    pub fn observation_rev(&self) -> Option<HolderLabel> {
        let p = self.packed.load(Ordering::Acquire);
        (p != 0).then(|| format_rev(self.boot, p >> 32, p as u32))
    }

    /// The current model, without building.
    pub fn current(&self) -> Option<Arc<PublishedKinModel>> {
        self.current.read().unwrap_or_else(|e| e.into_inner()).model.clone()
    }

    /// The build error of the latest publication, if its snapshot could not be built.
    pub fn build_error(&self) -> Option<String> {
        self.current.read().unwrap_or_else(|e| e.into_inner()).error.clone()
    }

    fn is_current_for(&self, cfg: &Arc<PublishedConfig>) -> bool {
        let g = self.current.read().unwrap_or_else(|e| e.into_inner());
        g.source.upgrade().is_some_and(|s| Arc::ptr_eq(&s, cfg))
    }

    /// Bring the model up to date with `cfg` (off-RT). With `wait = false` a concurrent build
    /// is not awaited (the caller keeps the previous model).
    pub fn ensure(&self, cfg: &Arc<PublishedConfig>, wait: bool) -> Option<Arc<PublishedKinModel>> {
        if self.is_current_for(cfg) {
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
        if self.is_current_for(cfg) {
            return self.current();
        }
        let built = Self::build_snapshot(cfg);
        let mut next = Built { source: Arc::downgrade(cfg), model: self.current(), error: None };
        match built {
            Err(e) => {
                next.model = None;
                next.error = Some(e);
                self.packed.store(0, Ordering::Release);
            }
            Ok((snapshot, snapshot_json)) => {
                let sha256 = crate::gravity::compute_sha256(snapshot_json.as_bytes());
                let unchanged = next.model.as_ref().is_some_and(|m| m.sha256 == sha256);
                if !unchanged {
                    let generation = next.model.as_ref().map_or(1, |m| m.generation + 1);
                    let sha8 = u32::from_str_radix(&sha256[..8], 16).unwrap_or(0);
                    let model_rev = format_rev(self.boot, generation, sha8).as_str().to_string();
                    let st = self_test(&cfg.config, &snapshot, served_period_s(&cfg.config));
                    if let Err(f) = &st {
                        tracing::warn!("wasm_jog unavailable: kinematic snapshot self-test failed at {}: {}", f.check, f.detail);
                    }
                    next.model = Some(Arc::new(PublishedKinModel { snapshot, snapshot_json, sha256, generation, model_rev, self_test: st }));
                    self.packed.store((generation << 32) | u64::from(sha8), Ordering::Release);
                }
            }
        }
        let displaced = std::mem::replace(&mut *self.current.write().unwrap_or_else(|e| e.into_inner()), next);
        drop(displaced);
        self.current()
    }

    fn build_snapshot(cfg: &PublishedConfig) -> Result<(KinSnapshot, String), String> {
        let mut keepout = cfg.profile_keepout();
        keepout.extend(cfg.keepout.runtime_boxes.iter().cloned());
        let snap = KinSnapshot::from_config(&cfg.config, keepout, served_period_s(&cfg.config))?;
        let json = serde_json::to_string(&snap).map_err(|e| e.to_string())?;
        Ok((snap, json))
    }

    /// `capabilities.wasm_jog` for the current model.
    pub fn capability(&self, rt_executor_owned: bool) -> WasmJogCapability {
        let model = self.current();
        let reason = if artifact::JOG_WASM.is_none() {
            Some("no_artifact".to_string())
        } else if let Some(e) = self.build_error() {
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
        WasmJogCapability {
            available: reason.is_none(),
            kin_abi: KIN_ABI,
            build_id: crate::wasm_api::jog::BUILD_ID.to_string(),
            model_rev: model.map(|m| m.model_rev.clone()),
            reason,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hub_with(self_test: Result<(), SelfTestFailure>) -> KinModelHub {
        let hub = KinModelHub::new(0xabc);
        let cfg = crate::model::ArmConfig::rebot_dm();
        let snapshot = KinSnapshot::from_config(&cfg, Vec::new(), served_period_s(&cfg)).unwrap();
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
}
