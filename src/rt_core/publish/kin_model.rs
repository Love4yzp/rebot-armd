//! The off-RT WASM jog snapshot, validated against the owner's active content hash.
//!
//! Only the owner publishes active content. The worker builds an immutable snapshot
//! from one published config and runs the parity self-test. It publishes a ready hash
//! for observations after installing the model. Every exposure checks for equality
//! with the active hash. The RT consumer uses its own hash and ownership state.

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering};
use std::sync::{Arc, Mutex, RwLock, Weak};
use std::time::Duration;

use crate::jog::content_hash::{keepout_lists, kin_content_hash};
use crate::jog::{
    self_test, KinSnapshot, LiveState, SelfTestFailure, WasmJogCapability, KIN_ABI,
};
use crate::model::HolderLabel;
use crate::rt_core::ids::MAX_DOF;
use crate::rt_core::requests::config::{PublishedConfig, PublishedConfigHub};
use crate::supervisor::OWNER_EXECUTOR;

/// The jog WASM artifact embedded at build time (`ARMD_JOG_WASM`, build.rs); None without it.
pub mod artifact {
    include!(concat!(env!("OUT_DIR"), "/jog_wasm.rs"));
}

/// A model and its revision, built together from one immutable publication.
#[derive(Debug)]
pub struct PublishedKinModel {
    pub snapshot: KinSnapshot,
    pub snapshot_json: String,
    /// SHA-256 of the serialized snapshot, independent of the model token.
    pub sha256: String,
    pub kin_hash: u64,
    /// Exactly 16 lowercase hexadecimal digits.
    pub model_rev: String,
    pub self_test: Result<(), SelfTestFailure>,
}

#[derive(Default)]
struct Built {
    source: Weak<PublishedConfig>,
    live_period_bits: u64,
    kin_hash: u64,
    model: Option<Arc<PublishedKinModel>>,
    error: Option<String>,
}

/// Owner of the published jog model (one per arm, on `StateHub`).
pub struct KinModelHub {
    boot: u64,
    /// Owner's committed content, zero while unavailable to jog.
    active_kin_hash: AtomicU64,
    /// Worker cache for RT observation fill. Equal to the installed model hash only
    /// after self-test passes, zero otherwise.
    ready_kin_hash: AtomicU64,
    /// `f64` bits of the live served period (zero before the first release).
    live_period_bits: AtomicU64,
    /// Latched once `jog_gen` reaches `u64::MAX` exhaustion; permanently disables WASM jog exposure.
    jog_gen_exhausted: AtomicBool,
    /// Latched for Feetech profiles (`config.feetech.is_some()`); disables WASM jog exposure.
    feetech_unsupported: AtomicBool,
    /// Effective [min, max, velocity] bits from a Clear, with bit 32 marking a written word.
    /// A read can tear. The worker only promotes it when the entire content hash matches.
    limits_pub: [AtomicU64; 3 * MAX_DOF],
    current: RwLock<Built>,
    build: Mutex<()>,
    worker: Mutex<Option<(Arc<AtomicBool>, std::thread::JoinHandle<()>)>>,
    worker_checks: AtomicU64,
    #[cfg(test)]
    after_first_limit_word: Mutex<Option<Box<dyn FnOnce() + Send>>>,
    #[cfg(test)]
    before_clear_promotion: Mutex<Option<Box<dyn FnOnce() + Send>>>,
    #[cfg(test)]
    before_model_install: Mutex<Option<Box<dyn FnOnce() + Send>>>,
}

impl Default for KinModelHub {
    fn default() -> Self {
        Self::new(crate::rt_core::broker::BootId::process().0)
    }
}

fn label(hash: u64) -> HolderLabel {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let bytes = std::array::from_fn::<_, 16, _>(|i| HEX[((hash >> ((15 - i) * 4)) & 0xf) as usize]);
    HolderLabel::new(std::str::from_utf8(&bytes).expect("hexadecimal ASCII"))
}

impl KinModelHub {
    pub fn new(boot: u64) -> Self {
        Self {
            boot,
            active_kin_hash: AtomicU64::new(0),
            ready_kin_hash: AtomicU64::new(0),
            live_period_bits: AtomicU64::new(0),
            jog_gen_exhausted: AtomicBool::new(false),
            feetech_unsupported: AtomicBool::new(false),
            limits_pub: std::array::from_fn(|_| AtomicU64::new(0)),
            current: RwLock::new(Built::default()),
            build: Mutex::new(()),
            worker: Mutex::new(None),
            worker_checks: AtomicU64::new(0),
            #[cfg(test)]
            after_first_limit_word: Mutex::new(None),
            #[cfg(test)]
            before_clear_promotion: Mutex::new(None),
            #[cfg(test)]
            before_model_install: Mutex::new(None),
        }
    }

    pub(crate) fn boot(&self) -> u64 {
        self.boot
    }

    /// RT-safe. The owner calls this after all content mutations for the commit.
    pub fn publish_active_kin_hash(&self, hash: u64) {
        self.active_kin_hash.store(hash, Ordering::Release);
    }

    pub fn active_kin_hash(&self) -> u64 {
        self.active_kin_hash.load(Ordering::Acquire)
    }

    /// RT-safe. Permanently disables WASM jog exposure once `jog_gen` exhausts `u64::MAX`.
    pub fn set_jog_gen_exhausted(&self) {
        self.jog_gen_exhausted.store(true, Ordering::Release);
    }

    /// RT-safe. Permanently disables WASM jog exposure on Feetech profiles.
    pub fn set_feetech_unsupported(&self) {
        self.feetech_unsupported.store(true, Ordering::Release);
    }

    pub fn is_feetech_unsupported(&self) -> bool {
        self.feetech_unsupported.load(Ordering::Acquire)
    }

    /// RT-safe. Record effective limits committed outside a config publication.
    pub fn request_limits_publication(&self, limits: &[[f32; 3]]) {
        for (target, limit) in self.limits_pub.chunks_exact(3).zip(limits) {
            for (word, value) in target.iter().zip(limit) {
                word.store(u64::from(value.to_bits()) | (1 << 32), Ordering::Relaxed);
            }
        }
    }

    /// RT-safe. Record the period goals reach the bus at for the worker's parity self-test.
    pub fn set_live_served_period(&self, period_s: f64) {
        self.live_period_bits
            .store(period_s.to_bits(), Ordering::Release);
    }

    /// The served period last reported by the reference path, None before the first release.
    pub fn live_served_period(&self) -> Option<f64> {
        let bits = self.live_period_bits.load(Ordering::Acquire);
        (bits != 0).then(|| f64::from_bits(bits))
    }

    /// RT-safe readiness predicate: the worker has installed a self-tested model for `active_hash`.
    pub fn is_ready_hash(&self, active_hash: u64) -> bool {
        !self.feetech_unsupported.load(Ordering::Acquire)
            && !self.jog_gen_exhausted.load(Ordering::Acquire)
            && active_hash != 0
            && self.ready_kin_hash.load(Ordering::Acquire) == active_hash
    }

    /// RT-safe observation fill. The caller supplies the live owner-local hash.
    pub fn rev_for(&self, active_hash: u64) -> Option<HolderLabel> {
        self.is_ready_hash(active_hash).then(|| label(active_hash))
    }

    /// The hash currently matching the owner and a self-tested worker model.
    fn exposed_hash(&self) -> Option<u64> {
        if self.feetech_unsupported.load(Ordering::Acquire)
            || self.jog_gen_exhausted.load(Ordering::Acquire)
        {
            return None;
        }
        let ready = self.ready_kin_hash.load(Ordering::Acquire);
        (ready != 0 && ready == self.active_kin_hash()).then_some(ready)
    }

    /// The matching token. Off-RT callers separately require committed executor ownership.
    pub fn observation_rev(&self) -> Option<HolderLabel> {
        self.exposed_hash().map(label)
    }

    /// Cached observation samples retain their token only while it is still exposed.
    pub fn filter_sampled(&self, sampled: &mut Option<HolderLabel>, rt_executor_owned: bool) {
        if sampled.is_some() && (!rt_executor_owned || *sampled != self.observation_rev()) {
            *sampled = None;
        }
    }

    /// Validate wire token syntax without comparing against live model state.
    /// Missing means untagged (`Ok(0)`).
    pub fn parse_servo_kin_hash(rev: Option<&serde_json::Value>) -> Result<u64, &'static str> {
        let Some(rev) = rev else { return Ok(0) };
        let rev = rev.as_str().ok_or("invalid_model_rev")?;
        if rev.len() != 16
            || !rev
                .bytes()
                .all(|byte| byte.is_ascii_digit() || (b'a'..=b'f').contains(&byte))
        {
            return Err("invalid_model_rev");
        }
        let parsed = u64::from_str_radix(rev, 16).map_err(|_| "invalid_model_rev")?;
        if parsed == 0 {
            return Err("invalid_model_rev");
        }
        Ok(parsed)
    }

    /// Validate the exact spelling of the current wire token. Missing means untagged.
    pub fn servo_kin_hash(&self, rev: Option<&serde_json::Value>) -> Result<u64, &'static str> {
        let parsed = Self::parse_servo_kin_hash(rev)?;
        if parsed == 0 {
            return Ok(0);
        }
        self.exposed_hash()
            .filter(|&hash| hash == parsed)
            .ok_or("model_stale")
    }

    /// Test fixture for allocation and lock measurements of the RT paths.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn set_hash_for_test(&self, hash: u64) {
        self.publish_active_kin_hash(hash);
        self.ready_kin_hash.store(hash, Ordering::Release);
    }

    #[cfg(test)]
    pub fn current(&self) -> Option<Arc<PublishedKinModel>> {
        self.current
            .read()
            .unwrap_or_else(|e| e.into_inner())
            .model
            .clone()
    }

    #[cfg(test)]
    pub fn ensure(
        &self,
        cfgs: &PublishedConfigHub,
        owner_is_executor: bool,
    ) -> Option<Arc<PublishedKinModel>> {
        self.worker_check(cfgs, || owner_is_executor);
        self.current()
    }

    fn is_current_for(&self, cfg: &Arc<PublishedConfig>, live_bits: u64, hash: u64) -> bool {
        let g = self.current.read().unwrap_or_else(|e| e.into_inner());
        g.live_period_bits == live_bits
            && g.kin_hash == hash
            && g.source.ptr_eq(&Arc::downgrade(cfg))
    }

    fn content_hash(&self, cfg: &PublishedConfig, period_bits: u64) -> u64 {
        kin_content_hash(
            &cfg.config,
            &cfg.keepout,
            &cfg.joint_zero_offsets,
            period_bits,
            self.boot(),
        )
    }

    /// Retryable Clear overlay, built privately. No partial overlay reaches planners or the model.
    fn config_with_clear_limits(&self, cfg: &Arc<PublishedConfig>) -> Option<Arc<PublishedConfig>> {
        let n = cfg.config.limits.len();
        if n > MAX_DOF || self.limits_pub[0].load(Ordering::Relaxed) == 0 {
            return None;
        }
        let mut limits = [[0.0; 3]; MAX_DOF];
        for (index, value) in limits[..n].iter_mut().flatten().enumerate() {
            let bits = self.limits_pub[index].load(Ordering::Relaxed);
            #[cfg(test)]
            if index == 0 {
                if let Some(hook) = self.after_first_limit_word.lock().unwrap().take() {
                    hook();
                }
            }
            if bits == 0 {
                return None;
            }
            *value = f32::from_bits(bits as u32);
        }
        let mut patched = (**cfg).clone();
        for (limit, [min, max, velocity]) in patched
            .config
            .limits
            .iter_mut()
            .zip(limits[..n].iter().copied())
        {
            (limit.min_position, limit.max_position, limit.max_velocity) = (min, max, velocity);
        }
        Some(Arc::new(patched))
    }

    /// One check by the background worker (also used in its idle cost measurement).
    pub fn worker_check(&self, cfgs: &PublishedConfigHub, owner_is_executor: impl Fn() -> bool) {
        self.worker_checks.fetch_add(1, Ordering::Relaxed);
        if !owner_is_executor() {
            return;
        }
        let _build = self.build.lock().unwrap_or_else(|e| e.into_inner());
        let hash = self.active_kin_hash();
        let live_bits = self.live_period_bits.load(Ordering::Acquire);
        let Some(base) = cfgs.latest() else { return };
        if hash == 0 || live_bits == 0 || self.is_current_for(&base, live_bits, hash) {
            return;
        }

        let is_active = || owner_is_executor() && self.active_kin_hash() == hash;
        let cfg = if self.content_hash(&base, live_bits) == hash {
            base
        } else {
            let Some(patched) = self.config_with_clear_limits(&base) else {
                return;
            };
            if self.content_hash(&patched, live_bits) != hash {
                return;
            }
            #[cfg(test)]
            if let Some(hook) = self.before_clear_promotion.lock().unwrap().take() {
                hook();
            }
            if !cfgs.replace_if_current(&base, Arc::clone(&patched), is_active) {
                return;
            }
            patched
        };

        let next = self.build_for(&cfg, live_bits, hash);
        #[cfg(test)]
        if let Some(hook) = self.before_model_install.lock().unwrap().take() {
            hook();
        }
        if !cfgs
            .latest()
            .is_some_and(|latest| Arc::ptr_eq(&latest, &cfg))
            || !is_active()
        {
            return;
        }
        let ready = next
            .model
            .as_ref()
            .filter(|m| m.self_test.is_ok())
            .map_or(0, |m| m.kin_hash);
        let mut current = self.current.write().unwrap_or_else(|e| e.into_inner());
        let displaced = std::mem::replace(&mut *current, next);
        self.ready_kin_hash.store(ready, Ordering::Release);
        drop(current);
        drop(displaced);
    }

    /// Start the background builder. The current routing mode controls off-RT publication.
    pub fn spawn_worker(
        self: &Arc<Self>,
        configs: &Arc<PublishedConfigHub>,
        owner_mode: Arc<AtomicU8>,
        period: Duration,
    ) {
        let (kin, cfgs) = (Arc::downgrade(self), Arc::downgrade(configs));
        let stop = Arc::new(AtomicBool::new(false));
        let stop_worker = Arc::clone(&stop);
        let spawned = std::thread::Builder::new()
            .name("armd-kin-model".into())
            .spawn(move || {
                #[cfg(target_os = "linux")]
                // SAFETY: sched_param is plain data (zeroed is valid; musl has extra fields);
                // sched_setscheduler on the calling thread (pid 0).
                unsafe {
                    let mut p: libc::sched_param = std::mem::zeroed();
                    p.sched_priority = 0;
                    let _ = libc::sched_setscheduler(0, libc::SCHED_OTHER, &p);
                }
                while !stop_worker.load(Ordering::Acquire) {
                    std::thread::park_timeout(period);
                    if stop_worker.load(Ordering::Acquire) {
                        return;
                    }
                    let (Some(kin), Some(cfgs)) = (kin.upgrade(), cfgs.upgrade()) else {
                        return;
                    };
                    kin.worker_check(&cfgs, || {
                        owner_mode.load(Ordering::Acquire) == OWNER_EXECUTOR
                    });
                }
            });
        match spawned {
            Ok(handle) => {
                *self.worker.lock().unwrap_or_else(|e| e.into_inner()) = Some((stop, handle))
            }
            Err(e) => tracing::warn!("armd-kin-model worker not started: {e}"),
        }
    }

    /// Worker checks run so far.
    pub fn worker_checks(&self) -> u64 {
        self.worker_checks.load(Ordering::Relaxed)
    }

    /// Stops the worker and joins it (supervisor stop). Idempotent.
    pub fn stop_worker(&self) {
        let w = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some((stop, handle)) = w {
            stop.store(true, Ordering::Release);
            handle.thread().unpark();
            if handle.thread().id() != std::thread::current().id() {
                let _ = handle.join();
            }
        }
    }

    fn build_for(&self, cfg: &Arc<PublishedConfig>, live_bits: u64, hash: u64) -> Built {
        let mut next = Built {
            source: Arc::downgrade(cfg),
            live_period_bits: live_bits,
            kin_hash: hash,
            model: None,
            error: None,
        };
        let live_period = f64::from_bits(live_bits);
        let (snapshot, snapshot_json) = match Self::build_snapshot(cfg, live_period) {
            Ok(v) => v,
            Err(e) => {
                next.error = Some(e);
                return next;
            }
        };
        let sha256 = crate::gravity::compute_sha256(snapshot_json.as_bytes());
        let live = LiveState {
            served_period_s: live_period,
            joint_zero_offsets: &cfg.joint_zero_offsets,
        };
        let st = self_test(&cfg.config, &snapshot, &live);
        if let Err(f) = &st {
            tracing::warn!(
                "wasm_jog unavailable: kinematic snapshot self-test failed at {}: {}",
                f.check,
                f.detail
            );
        }
        next.model = Some(Arc::new(PublishedKinModel {
            snapshot,
            snapshot_json,
            sha256,
            kin_hash: hash,
            model_rev: label(hash).as_str().to_string(),
            self_test: st,
        }));
        next
    }

    fn build_snapshot(
        cfg: &PublishedConfig,
        served_period: f64,
    ) -> Result<(KinSnapshot, String), String> {
        let (profile, runtime) = keepout_lists(&cfg.config, &cfg.keepout);
        let keepout = profile.iter().chain(runtime).cloned().collect();
        let snap = KinSnapshot::from_config(
            &cfg.config,
            keepout,
            served_period,
            cfg.joint_zero_offsets.clone(),
        )?;
        let json = serde_json::to_string(&snap).map_err(|e| e.to_string())?;
        Ok((snap, json))
    }

    /// The endpoint snapshot and capability carry the same verified content token.
    pub fn model_and_capability(
        &self,
        owner_is_executor: impl FnOnce() -> bool,
    ) -> (Option<Arc<PublishedKinModel>>, WasmJogCapability) {
        if self.feetech_unsupported.load(Ordering::Acquire) {
            return (
                None,
                WasmJogCapability {
                    available: false,
                    kin_abi: KIN_ABI,
                    build_id: crate::wasm_api::jog::BUILD_ID.to_string(),
                    model_rev: None,
                    reason: Some("feetech_unsupported".to_string()),
                },
            );
        }
        if self.jog_gen_exhausted.load(Ordering::Acquire) {
            return (
                None,
                WasmJogCapability {
                    available: false,
                    kin_abi: KIN_ABI,
                    build_id: crate::wasm_api::jog::BUILD_ID.to_string(),
                    model_rev: None,
                    reason: Some("jog_gen_exhausted".to_string()),
                },
            );
        }
        let g = self.current.read().unwrap_or_else(|e| e.into_inner());
        let active = self.active_kin_hash();
        let rt_executor_owned = owner_is_executor();
        let matches = rt_executor_owned
            && active != 0
            && active == g.kin_hash
            && active == self.active_kin_hash();
        let model = g
            .model
            .as_ref()
            .filter(|m| matches && m.self_test.is_ok())
            .cloned();
        let reason = if artifact::JOG_WASM.is_none() {
            Some("no_artifact".to_string())
        } else if !rt_executor_owned {
            Some("not_rt_executor".to_string())
        } else if !matches {
            Some("model_pending".to_string())
        } else if let Some(e) = g.error.as_deref() {
            Some(format!("no_model:{e}"))
        } else if let Some(f) = g.model.as_ref().and_then(|m| m.self_test.as_ref().err()) {
            Some(format!("self_test:{}", f.check))
        } else if model.is_some() {
            None
        } else {
            Some("model_pending".to_string())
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
    pub fn capability(&self, rt_executor_owned: bool) -> WasmJogCapability {
        self.model_and_capability(|| rt_executor_owned).1
    }
}

#[cfg(test)]
#[path = "kin_model_tests.rs"]
mod tests;
