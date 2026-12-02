//! Published kinematic model of the WASM jog (design `wasm-jog-spec` §2 "Revision").
//!
//! The model is derived from the owner-published [`PublishedConfig`] (committed after the
//! driver-range intersection and every calibration, tool, workspace or hand-eye commit): the
//! first off-RT reader after a publication ([`KinModelHub::ensure`]: the model endpoint, the
//! schema and servo ingress of a frame with `model_rev`) builds the [`KinSnapshot`] from
//! the latest config under the build lock, runs the parity self-test and, when the content or
//! the result changed, issues a new generation (monotonic within a boot). A publication that
//! leaves the snapshot unchanged keeps `model_rev`. The joint zero offsets are part of it.
//!
//! The RT tick reads only [`KinModelHub::observation_rev`]: one atomic load and a fixed-size
//! format into a [`HolderLabel`], no allocation and no lock.

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, RwLock, Weak};

use crate::jog::{self_test, served_period_s, KinSnapshot, LiveState, SelfTestFailure, WasmJogCapability, KIN_ABI};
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
    live_period_bits: u64,
    model: Option<Arc<PublishedKinModel>>,
    error: Option<String>,
}

/// Owner of the published model (one per arm, on `StateHub`).
///
/// # Token validity: one atomic
///
/// [`Self::exposed`] is the only source of a valid `model_rev` and of the owner mode it is
/// valid under: `generation (24 bits) << 40 | owner epoch (8 bits) << 32 | sha256[0..8]`. The
/// owner epoch is odd while the RT executor owns the arm; the low half 0 means "pending, no
/// token". The RT executor's servo ingress
/// ([`Self::check_rev`]), the model endpoint and schema ([`Self::model_and_capability`]), the
/// observation fill and serialization ([`Self::rev_for`], [`Self::filter_sampled`]) and the
/// worker's install all read or write that value.
///
/// - (a) Every kinematics-relevant change goes through `SupervisorInner::advance_model_generation`,
///   which in the same operation advances the owner generation and stores it with low half 0
///   ([`Self::advance`]). No other code changes the generation.
/// - (b) Only the build worker's install ([`Self::spawn_worker`]) makes the value valid again, by
///   a compare-exchange from `(generation, 0)`, and only for a model whose generation is that
///   generation (it was built from the config published with it) while the RT executor owns
///   the arm.
/// - (c) Every owner change (handback, take-back) advances the owner epoch and clears the low
///   half in the ownership commit itself ([`Self::owner_transition`]), so an exposure prepared
///   under the old epoch always fails its compare-exchange; cached observation samples are
///   filtered against the value at serialization.
/// - Every advance of (a) is followed by a publication of the active config carrying the new
///   generation: by the change's own commit path, or, for the owner-local driver-limit commit
///   of a Clear, by the worker from [`Self::request_limits_publication`].
///
/// The published config carries the generation it was activated with (`PublishedConfig::
/// model_generation`) so the worker never installs geometry of an older config under a newer
/// generation; that is the input of (b), not a second validity source.
pub struct KinModelHub {
    boot: u64,
    exposed: AtomicU64,
    active_kin_hash: AtomicU64,
    /// `f64` bits of the period the live reference path served targets at (0: not seen yet).
    live_period_bits: AtomicU64,
    /// Driver limits the owner committed outside a config commit (a Clear), for the worker to
    /// publish with their generation: `[min, max, vel]` bits per joint, the generation last.
    limits_pub: [AtomicU64; 3 * crate::rt_core::ids::MAX_DOF + 1],
    #[cfg(any(test, feature = "testing"))]
    before_expose_hook: Mutex<Option<Box<dyn Fn() + Send + Sync>>>,
    current: RwLock<Built>,
    build: Mutex<()>,
    worker: Mutex<Option<(Arc<std::sync::atomic::AtomicBool>, std::thread::JoinHandle<()>)>>,
    worker_checks: AtomicU64,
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
    let lower_hex = |x: &str| x.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c));
    if it.next().is_some() || b.len() != 16 || h.len() != 8 || g.is_empty() || !g.bytes().all(|c| c.is_ascii_digit())
        || !lower_hex(b) || !lower_hex(h)
    {
        return None;
    }
    // canonical decimal only: no leading zero, no sign
    if g.len() > 1 && g.starts_with('0') {
        return None;
    }
    let generation: u64 = g.parse::<u64>().ok().filter(|v| *v > 0)?;
    Some((u64::from_str_radix(b, 16).ok()?, generation, u32::from_str_radix(h, 16).ok()?))
}

const LOW: u64 = 0xffff_ffff;
const EPOCH: u64 = 0xff << 32;
const GEN_BITS: u64 = 0x00ff_ffff;

fn gen_of(v: u64) -> u64 { v >> 40 }
fn epoch_rt(v: u64) -> bool { (v >> 32) & 1 == 1 }

impl KinModelHub {
    pub fn new(boot: u64) -> Self {
        Self {
            boot,
            exposed: AtomicU64::new(1 << 40),
            active_kin_hash: AtomicU64::new(0),
            live_period_bits: AtomicU64::new(0),
            limits_pub: std::array::from_fn(|_| AtomicU64::new(0)),
            #[cfg(any(test, feature = "testing"))]
            before_expose_hook: Mutex::new(None),
            current: RwLock::new(Built::default()),
            build: Mutex::new(()),
            worker: Mutex::new(None),
            worker_checks: AtomicU64::new(0),
        }
    }

    pub(crate) fn boot(&self) -> u64 { self.boot }

    pub fn publish_active_kin_hash(&self, hash: u64) {
        self.active_kin_hash.store(hash, Ordering::Release);
    }

    pub fn active_kin_hash(&self) -> u64 {
        self.active_kin_hash.load(Ordering::Acquire)
    }

    /// (a) Owner side, RT-safe: generation `generation` (24 bits) is in force, no token until
    /// the worker installs its model; the owner epoch is kept.
    pub fn advance(&self, generation: u64) {
        let g = generation & GEN_BITS;
        let _ = self.exposed.fetch_update(Ordering::AcqRel, Ordering::Acquire, |v| Some((g << 40) | (v & EPOCH)));
    }

    /// (c) Owner side: an owner change committed. Advances the epoch to the parity of the new
    /// owner (odd: RT executor) and clears the token, in one atomic operation.
    pub fn owner_transition(&self, rt_executor: bool) {
        let _ = self.exposed.fetch_update(Ordering::AcqRel, Ordering::Acquire, |v| {
            let mut e = ((v >> 32) & 0xff) + 1;
            if (e & 1 == 1) != rt_executor {
                e += 1;
            }
            Some((v & !LOW & !EPOCH) | ((e & 0xff) << 32))
        });
    }

    /// Handback to Legacy: [`Self::owner_transition`] to Legacy.
    pub fn withdraw_for_legacy(&self) { self.owner_transition(false); }

    pub fn set_rt_executor_owned(&self, owned: bool) {
        if owned != self.rt_executor_owned() {
            self.owner_transition(owned);
        }
    }

    pub fn rt_executor_owned(&self) -> bool { epoch_rt(self.exposed.load(Ordering::Acquire)) }

    /// The owner's model generation (24 bits).
    pub fn owner_generation(&self) -> u64 { gen_of(self.exposed.load(Ordering::Acquire)) }

    /// Owner side, RT-safe: driver limits committed outside a config commit (a Clear) under
    /// `generation`; the worker publishes them with it (`limits`: `[min, max, vel]` per joint).
    pub fn request_limits_publication(&self, generation: u64, limits: &[[f32; 3]]) {
        for (i, l) in limits.iter().take(crate::rt_core::ids::MAX_DOF).enumerate() {
            for k in 0..3 {
                self.limits_pub[3 * i + k].store(u64::from(l[k].to_bits()) | (1 << 32), Ordering::Relaxed);
            }
        }
        self.limits_pub[3 * crate::rt_core::ids::MAX_DOF].store(generation & GEN_BITS, Ordering::Release);
    }

    /// Owner side (RT-safe): the period the reference path just served targets at.
    pub fn set_live_served_period(&self, period_s: f64) {
        let bits = period_s.to_bits();
        if self.live_period_bits.load(Ordering::Relaxed) != bits {
            self.live_period_bits.store(bits, Ordering::Release);
        }
    }

    /// The served period last reported by the reference path, None before the first tick.
    pub fn live_served_period(&self) -> Option<f64> {
        let b = self.live_period_bits.load(Ordering::Acquire);
        (b != 0).then(|| f64::from_bits(b))
    }

    fn label(&self, v: u64) -> Option<HolderLabel> {
        (v & LOW != 0 && epoch_rt(v)).then(|| format_rev(self.boot, gen_of(v), v as u32))
    }

    /// The exposed token, None while pending or not RT-owned. RT-safe (no allocation, no lock).
    pub fn observation_rev(&self) -> Option<HolderLabel> { self.label(self.exposed.load(Ordering::Acquire)) }

    /// The exposed token when it names `owner_generation` (the RT fill passes its own).
    pub fn rev_for(&self, owner_generation: u64) -> Option<HolderLabel> {
        let v = self.exposed.load(Ordering::Acquire);
        if gen_of(v) == owner_generation & GEN_BITS { self.label(v) } else { None }
    }

    /// Serialization of a cached observation sample: its token survives only while it is still
    /// the exposed one (a sample never gains a token it was not sampled with).
    pub fn filter_sampled(&self, sampled: &mut Option<HolderLabel>) {
        if sampled.as_ref().is_some_and(|s| self.observation_rev().is_none_or(|e| e.as_str() != s.as_str())) {
            *sampled = None;
        }
    }

    /// Test hook: expose a token for `generation` without building a model.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn set_generation_for_test(&self, generation: u64, sha8: u32) {
        self.exposed.store(((generation & GEN_BITS) << 40) | (1 << 32) | u64::from(sha8.max(1)), Ordering::Release);
    }

    /// Test hook: runs in the worker's exposure between its read and its compare-exchange.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn set_before_expose_hook(&self, hook: Option<Box<dyn Fn() + Send + Sync>>) {
        *self.before_expose_hook.lock().unwrap_or_else(|e| e.into_inner()) = hook;
    }

    /// Generation of the installed model, 0 without one.
    pub fn generation(&self) -> u64 { self.current().map_or(0, |m| m.generation) }

    /// The generation `rev` names when it is the exposed token (compared as the exact wire
    /// string), None for any other well-formed revision; `Err("invalid_model_rev")` when it is
    /// not the canonical spelling.
    pub fn check_rev(&self, rev: &str) -> Result<Option<u64>, &'static str> {
        let (_, generation, _) = parse_rev(rev).ok_or("invalid_model_rev")?;
        Ok(self.observation_rev().filter(|e| e.as_str() == rev).map(|_| generation))
    }

    /// The model generation a servo frame's optional `model_rev` names: 0 without one;
    /// `invalid_model_rev` when it is not a string, longer than 64 bytes or not canonical;
    /// `model_stale` when it is not the exposed token.
    pub fn servo_model_generation(&self, rev: Option<&serde_json::Value>) -> Result<u64, &'static str> {
        let Some(rev) = rev else { return Ok(0) };
        let rev = rev.as_str().filter(|r| r.len() <= 64).ok_or("invalid_model_rev")?;
        self.check_rev(rev)?.ok_or("model_stale")
    }

    /// The installed model, exposed or not.
    pub fn current(&self) -> Option<Arc<PublishedKinModel>> {
        self.current.read().unwrap_or_else(|e| e.into_inner()).model.clone()
    }

    fn is_current_for(&self, cfg: &Arc<PublishedConfig>, live_bits: u64) -> bool {
        let g = self.current.read().unwrap_or_else(|e| e.into_inner());
        g.live_period_bits == live_bits && g.source.upgrade().is_some_and(|s| Arc::ptr_eq(&s, cfg))
    }

    /// The worker's install (off-RT): bring the model up to date with the latest config of
    /// `hub` and expose it (b). A model takes the generation its config was activated with; it
    /// is installed only while that config is still the latest (checked under the install
    /// lock) and exposed only by a compare-exchange from `(its generation, pending)`.
    /// Accepted race (phase A decision): the owner can advance between the install and the
    /// exposure; the compare-exchange then fails and the model stays installed, unexposed.
    pub fn ensure(&self, hub: &PublishedConfigHub, wait: bool) -> Option<Arc<PublishedKinModel>> {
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
            let live_bits = self.live_period_bits.load(Ordering::Acquire);
            if !self.is_current_for(&cfg, live_bits) {
                let next = self.build_for(&cfg, live_bits);
                let mut g = self.current.write().unwrap_or_else(|e| e.into_inner());
                if !hub.latest().is_some_and(|now| Arc::ptr_eq(&now, &cfg)) {
                    continue;
                }
                let displaced = std::mem::replace(&mut *g, next);
                drop(g);
                drop(displaced);
            }
            self.expose_current();
            return self.current();
        }
        self.current()
    }

    /// (b) `(generation, pending)` -> `(generation, sha8)` for the installed model, while the RT
    /// executor owns the arm and the model passed its self-test.
    fn expose_current(&self) {
        let Some(m) = self.current() else { return };
        if m.self_test.is_err() {
            return;
        }
        let v = self.exposed.load(Ordering::Acquire);
        // (b): pending, RT-owned epoch, the model's generation; the CAS fails after any advance
        // or owner change since this read
        if v & LOW != 0 || !epoch_rt(v) || gen_of(v) != m.generation & GEN_BITS {
            return;
        }
        #[cfg(any(test, feature = "testing"))]
        if let Some(h) = self.before_expose_hook.lock().unwrap_or_else(|e| e.into_inner()).as_ref() {
            h();
        }
        let sha8 = u64::from(u32::from_str_radix(&m.sha256[..8], 16).unwrap_or(1).max(1));
        let _ = self.exposed.compare_exchange(v, v | sha8, Ordering::AcqRel, Ordering::Acquire);
    }

    /// Starts the build worker: a named `SCHED_OTHER` thread that every `period` installs and
    /// exposes the model when the exposed value is pending or the latest publication is not
    /// the installed one (every path: commit, FinishReconcile, Clear, motor zero, calibration;
    /// never on the RT thread or the WS writer). [`Self::stop_worker`] stops and joins it; it
    /// also ends when the supervisor drops its hubs.
    pub fn spawn_worker(self: &Arc<Self>, configs: &Arc<PublishedConfigHub>, period: std::time::Duration) {
        let (kin, cfgs) = (Arc::downgrade(self), Arc::downgrade(configs));
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let stop_w = Arc::clone(&stop);
        let spawned = std::thread::Builder::new().name("armd-kin-model".into()).spawn(move || {
            #[cfg(target_os = "linux")]
            // SAFETY: sched_param is plain data (zeroed is valid; musl has extra fields);
            // sched_setscheduler on the calling thread (pid 0).
            unsafe {
                let mut p: libc::sched_param = std::mem::zeroed();
                p.sched_priority = 0;
                let _ = libc::sched_setscheduler(0, libc::SCHED_OTHER, &p);
            }
            while !stop_w.load(Ordering::Acquire) {
                std::thread::park_timeout(period);
                if stop_w.load(Ordering::Acquire) {
                    return;
                }
                let (Some(kin), Some(cfgs)) = (kin.upgrade(), cfgs.upgrade()) else { return };
                kin.worker_check(&cfgs);
            }
        });
        match spawned {
            Ok(h) => *self.worker.lock().unwrap_or_else(|e| e.into_inner()) = Some((stop, h)),
            Err(e) => tracing::warn!("armd-kin-model worker not started: {e}"),
        }
    }

    /// One idle check of the worker (also the unit of its CPU cost measurement).
    pub fn worker_check(&self, cfgs: &PublishedConfigHub) {
        self.worker_checks.fetch_add(1, Ordering::Relaxed);
        if !self.rt_executor_owned() {
            return;
        }
        self.publish_requested_limits(cfgs);
        let pending = self.exposed.load(Ordering::Acquire) & LOW == 0;
        let stale = cfgs.latest().is_some_and(|c| !self.is_current_for(&c, self.live_period_bits.load(Ordering::Acquire)));
        if pending || stale {
            let _ = self.ensure(cfgs, true);
        }
    }

    /// Publishes owner-local driver limits (a Clear) with their generation when that is the
    /// owner's and the published config lags it.
    fn publish_requested_limits(&self, cfgs: &PublishedConfigHub) {
        let g = self.limits_pub[3 * crate::rt_core::ids::MAX_DOF].load(Ordering::Acquire);
        if g == 0 || g != self.owner_generation() || cfgs.latest().is_none_or(|c| c.model_generation & GEN_BITS == g) {
            return;
        }
        cfgs.update(|c| {
            for (i, l) in c.config.limits.iter_mut().take(crate::rt_core::ids::MAX_DOF).enumerate() {
                let rd = |k: usize| {
                    let w = self.limits_pub[3 * i + k].load(Ordering::Relaxed);
                    (w >> 32 == 1).then(|| f32::from_bits(w as u32))
                };
                if let (Some(a), Some(b), Some(v)) = (rd(0), rd(1), rd(2)) {
                    (l.min_position, l.max_position, l.max_velocity) = (a, b, v);
                }
            }
            c.model_generation = g;
        });
    }

    /// Worker checks run so far.
    pub fn worker_checks(&self) -> u64 { self.worker_checks.load(Ordering::Relaxed) }

    /// Stops the worker and joins it (supervisor stop). Idempotent.
    pub fn stop_worker(&self) {
        let w = self.worker.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some((stop, h)) = w {
            stop.store(true, Ordering::Release);
            h.thread().unpark();
            if h.thread().id() != std::thread::current().id() {
                let _ = h.join();
            }
        }
    }

    fn build_for(&self, cfg: &Arc<PublishedConfig>, live_bits: u64) -> Built {
        let mut next = Built { source: Arc::downgrade(cfg), live_period_bits: live_bits, model: None, error: None };
        let (snapshot, snapshot_json) = match Self::build_snapshot(cfg) {
            Ok(v) => v,
            Err(e) => {
                next.error = Some(e);
                return next;
            }
        };
        let sha256 = crate::gravity::compute_sha256(snapshot_json.as_bytes());
        let live = LiveState {
            // NaN before the reference path reported a period: the served_period row fails
            served_period_s: if live_bits == 0 { f64::NAN } else { f64::from_bits(live_bits) },
            joint_zero_offsets: &cfg.joint_zero_offsets,
        };
        let st = self_test(&cfg.config, &snapshot, &live);
        if let Err(f) = &st {
            tracing::warn!("wasm_jog unavailable: kinematic snapshot self-test failed at {}: {}", f.check, f.detail);
        }
        let generation = cfg.model_generation;
        let sha8 = u32::from_str_radix(&sha256[..8], 16).unwrap_or(0);
        let model_rev = format_rev(self.boot, generation, sha8).as_str().to_string();
        next.model = Some(Arc::new(PublishedKinModel { snapshot, snapshot_json, sha256, generation, model_rev, self_test: st }));
        next
    }

    fn build_snapshot(cfg: &PublishedConfig) -> Result<(KinSnapshot, String), String> {
        let mut keepout = cfg.profile_keepout();
        keepout.extend(cfg.keepout.runtime_boxes.iter().cloned());
        let snap = KinSnapshot::from_config(&cfg.config, keepout, served_period_s(&cfg.config), cfg.joint_zero_offsets.clone())?;
        let json = serde_json::to_string(&snap).map_err(|e| e.to_string())?;
        Ok((snap, json))
    }

    /// The exposed model and its `ui.wasm_jog`, from one read of the exposed value.
    pub fn model_and_capability(&self, rt_executor_owned: bool) -> (Option<Arc<PublishedKinModel>>, WasmJogCapability) {
        let v = self.exposed.load(Ordering::Acquire);
        let (installed, error) = {
            let g = self.current.read().unwrap_or_else(|e| e.into_inner());
            (g.model.clone(), g.error.clone())
        };
        let rt = rt_executor_owned && epoch_rt(v);
        let exposed = v & LOW != 0 && rt;
        let model = installed.clone().filter(|m| {
            exposed && m.generation & GEN_BITS == gen_of(v) && u32::from_str_radix(&m.sha256[..8], 16).unwrap_or(0) == v as u32
        });
        let reason = if artifact::JOG_WASM.is_none() {
            Some("no_artifact".to_string())
        } else if !rt {
            Some("not_rt_executor".to_string())
        } else if let Some(e) = error {
            Some(format!("no_model:{e}"))
        } else if let Some(f) = installed.as_ref().filter(|m| m.generation & GEN_BITS == gen_of(v)).and_then(|m| m.self_test.as_ref().err()) {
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
        hub.set_generation_for_test(7, 0x0123_abcd);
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
        // the owner activated generation 8 before its config was published: no token is valid
        hub.advance(8);
        assert_eq!(hub.servo_model_generation(Some(&json!(cur.as_str()))), Err("model_stale"));
        assert!(hub.observation_rev().is_none());
        assert!(hub.rev_for(7).is_none() && hub.rev_for(8).is_none(), "pending after the advance");
        // exact wire string: an uppercase spelling of a valid token is not canonical
        hub.set_generation_for_test(9, 0x0123_abcd);
        let cur9 = hub.observation_rev().unwrap();
        assert_eq!(hub.servo_model_generation(Some(&json!(cur9.as_str()))), Ok(9));
        assert_eq!(hub.servo_model_generation(Some(&json!(cur9.as_str().to_uppercase()))), Err("invalid_model_rev"));
        assert_eq!(hub.model_and_capability(true).0.map(|m| m.generation), None);
        if artifact::JOG_WASM.is_some() {
            assert_eq!(hub.capability(true).reason.as_deref(), Some("model_pending"));
        }
    }

    /// A hub over a real published-config hub, owned by the RT executor, period seen.
    fn rig() -> (Arc<KinModelHub>, Arc<PublishedConfigHub>) {
        let inner = crate::supervisor::SupervisorInner::new(crate::model::ArmConfig::rebot_dm());
        let cfgs = Arc::new(PublishedConfigHub::new(PublishedConfig::from_inner(&inner), 0));
        let kin = Arc::new(KinModelHub::new(0x5eed));
        kin.set_rt_executor_owned(true);
        kin.set_live_served_period(0.02);
        (kin, cfgs)
    }

    /// The owner activates (generation + 1), then the config is published with it.
    fn commit(kin: &KinModelHub, cfgs: &PublishedConfigHub, f: impl FnOnce(&mut PublishedConfig)) -> u64 {
        let g = kin.owner_generation() + 1;
        kin.advance(g);
        cfgs.update(|c| {
            f(c);
            c.model_generation = g;
        });
        g
    }

    #[test]
    fn canonical_generation_spelling_only() {
        assert!(parse_rev("0000000000000abc-7-0123abcd").is_some());
        for bad in ["0000000000000ABC-7-0123abcd", "0000000000000abc-7-0123ABCD", "0000000000000abc-07-0123abcd", "0000000000000abc-+7-0123abcd", "0000000000000abc-0-0123abcd", "0000000000000abc--7-0123abcd"] {
            assert!(parse_rev(bad).is_none(), "{bad}");
        }
    }

    #[test]
    fn no_token_unless_the_rt_executor_owns_the_arm() {
        let (kin, cfgs) = rig();
        let m = kin.ensure(&cfgs, true).unwrap();
        assert_eq!(m.self_test, Ok(()));
        let rev = kin.observation_rev().unwrap();
        // handback to Legacy: the tick reports rt_executor_owned = false
        kin.set_rt_executor_owned(false);
        assert!(kin.observation_rev().is_none());
        assert!(kin.rev_for(m.generation).is_none());
        assert_eq!(kin.servo_model_generation(Some(&serde_json::json!(rev.as_str()))), Err("model_stale"));
        let (model, cap) = kin.model_and_capability(true);
        assert!(model.is_none());
        if artifact::JOG_WASM.is_some() {
            assert_eq!(cap.reason.as_deref(), Some("not_rt_executor"));
        }
        // back to the RT executor: only the worker's install exposes again
        kin.set_rt_executor_owned(true);
        assert!(kin.observation_rev().is_none());
        kin.ensure(&cfgs, true);
        assert!(kin.model_and_capability(false).0.is_none(), "the supervisor's owner mode is checked as well");
        assert!(kin.model_and_capability(true).0.is_some());
    }

    #[test]
    fn joint_zero_change_is_a_model_change() {
        let (kin, cfgs) = rig();
        let m1 = kin.ensure(&cfgs, true).unwrap();
        let dof = cfgs.latest().unwrap().config.dof;
        let g = commit(&kin, &cfgs, |c| c.joint_zero_offsets = vec![0.01; dof]);
        let m2 = kin.ensure(&cfgs, true).unwrap();
        assert_eq!(m2.generation, g);
        assert_ne!(m1.sha256, m2.sha256);
        assert_eq!(m2.snapshot.joint_zero_offsets, vec![0.01; dof]);
        assert_eq!(m2.self_test, Ok(()));
    }

    #[test]
    fn a_failed_build_never_reissues_a_revision() {
        let (kin, cfgs) = rig();
        let rev1 = kin.ensure(&cfgs, true).unwrap().model_rev.clone();
        let saved = cfgs.latest().unwrap().joint_zero_offsets.clone();
        commit(&kin, &cfgs, |c| c.joint_zero_offsets = vec![f32::NAN; 7]);
        assert!(kin.ensure(&cfgs, true).is_none());
        assert!(kin.observation_rev().is_none());
        commit(&kin, &cfgs, |c| c.joint_zero_offsets = saved);
        let rev2 = kin.ensure(&cfgs, true).unwrap().model_rev.clone();
        assert_ne!(rev1, rev2);
        assert!(parse_rev(&rev2).unwrap().1 > parse_rev(&rev1).unwrap().1);
    }

    #[test]
    fn activation_ahead_of_publication_exposes_no_token() {
        let (kin, cfgs) = rig();
        let rev1 = kin.ensure(&cfgs, true).unwrap().model_rev.clone();
        kin.advance(kin.owner_generation() + 1); // activated, not yet published
        assert!(kin.ensure(&cfgs, true).is_some(), "the old model stays installed");
        assert!(kin.observation_rev().is_none());
        assert_eq!(kin.servo_model_generation(Some(&serde_json::json!(rev1))), Err("model_stale"));
        assert!(kin.model_and_capability(true).0.is_none());
        let g = kin.owner_generation();
        cfgs.update(|c| c.model_generation = g);
        let m = kin.ensure(&cfgs, true).unwrap();
        assert_eq!(m.generation, g);
        assert_eq!(kin.observation_rev().unwrap().as_str(), m.model_rev);
    }

    #[test]
    fn concurrent_readers_never_stamp_an_older_config() {
        let (kin, cfgs) = rig();
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let readers: Vec<_> = (0..3).map(|_| {
            let (kin, cfgs, stop) = (kin.clone(), cfgs.clone(), stop.clone());
            std::thread::spawn(move || {
                let mut last = 0;
                while !stop.load(Ordering::Relaxed) {
                    let _ = kin.ensure(&cfgs, true);
                    if let Some(rev) = kin.observation_rev() {
                        let g = parse_rev(rev.as_str()).unwrap().1;
                        assert!(g >= last, "generation went back {last} -> {g}");
                        last = g;
                    }
                }
            })
        }).collect();
        for i in 0..200 {
            let z = 0.001 * f64::from(i % 50 + 1);
            commit(&kin, &cfgs, |c| c.config.tcp_offset = [0.0, 0.0, z]);
        }
        stop.store(true, Ordering::Relaxed);
        for r in readers {
            r.join().unwrap();
        }
        let m = kin.ensure(&cfgs, true).unwrap();
        assert_eq!(m.generation, kin.owner_generation());
        assert_eq!(m.snapshot.tcp_offset, cfgs.latest().unwrap().config.tcp_offset);
    }

    #[test]
    fn the_worker_restores_the_token_after_a_commit_without_a_client_fetch() {
        let (kin, cfgs) = rig();
        kin.spawn_worker(&cfgs, std::time::Duration::from_millis(5));
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(500);
        while kin.observation_rev().is_none() {
            assert!(std::time::Instant::now() < deadline, "first token not built by the worker");
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        let g = commit(&kin, &cfgs, |c| c.config.tcp_offset = [0.0, 0.0, 0.02]);
        let t0 = std::time::Instant::now();
        // no ensure / endpoint / schema call here
        loop {
            if kin.observation_rev().is_some_and(|r| parse_rev(r.as_str()).unwrap().1 == g) {
                break;
            }
            assert!(t0.elapsed() < std::time::Duration::from_millis(500), "token did not return within 500 ms");
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        eprintln!("token returned {} ms after the commit", t0.elapsed().as_millis());
    }

    /// The worker's thread: name, SCHED_OTHER, explicit stop + join; and its idle cost.
    #[cfg(target_os = "linux")]
    #[test]
    fn worker_thread_is_named_sched_other_stoppable_and_cheap() {
        fn workers() -> Vec<i32> {
            std::fs::read_dir("/proc/self/task").unwrap().filter_map(|e| {
                let e = e.ok()?;
                let comm = std::fs::read_to_string(e.path().join("comm")).ok()?;
                (comm.trim() == "armd-kin-model").then(|| e.file_name().to_string_lossy().parse().ok()).flatten()
            }).collect()
        }
        let before = workers().len();
        let (kin, cfgs) = rig();
        kin.spawn_worker(&cfgs, std::time::Duration::from_millis(20));
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(500);
        while kin.observation_rev().is_none() {
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        let tids = workers();
        assert_eq!(tids.len(), before + 1, "one named worker thread");
        for tid in &tids {
            // SAFETY: querying the policy of a thread of this process
            let policy = unsafe { libc::sched_getscheduler(*tid) };
            assert_eq!(policy, libc::SCHED_OTHER, "worker policy");
        }
        // wakeups: one per period
        let c0 = kin.worker_checks();
        std::thread::sleep(std::time::Duration::from_millis(500));
        let per_s = (kin.worker_checks() - c0) as f64 / 0.5;
        // idle check cost (model current and exposed)
        let n = 20_000u32;
        let t = std::time::Instant::now();
        for _ in 0..n {
            kin.worker_check(&cfgs);
        }
        let ns = t.elapsed().as_nanos() as f64 / f64::from(n);
        eprintln!("armd-kin-model: {per_s:.1} wakeups/s, {ns:.0} ns per idle check");
        assert!((30.0..=60.0).contains(&per_s), "{per_s} wakeups/s");
        kin.stop_worker();
        assert_eq!(workers().len(), before, "worker joined on stop");
        kin.stop_worker(); // idempotent
    }

    /// Deterministic interleaving: the handback lands between the worker's read and its CAS.
    #[test]
    fn a_handback_between_read_and_cas_leaves_no_token() {
        let (kin, cfgs) = rig();
        let g = commit(&kin, &cfgs, |c| c.config.tcp_offset = [0.0, 0.0, 0.01]);
        let k2 = Arc::clone(&kin);
        kin.set_before_expose_hook(Some(Box::new(move || k2.withdraw_for_legacy())));
        let m = kin.ensure(&cfgs, true).unwrap();
        assert_eq!(m.generation, g);
        assert!(!kin.rt_executor_owned());
        assert!(kin.observation_rev().is_none(), "the exposure prepared under the RT epoch succeeded after the handback");
        kin.set_before_expose_hook(None);
        // a later take-back does not resurrect it without the worker's exposure under the new epoch
        kin.owner_transition(true);
        assert!(kin.observation_rev().is_none());
        kin.ensure(&cfgs, true);
        assert!(kin.observation_rev().is_some());
    }

    /// Take-back: nothing is exposed until the ownership commit (owner_transition) runs.
    #[test]
    fn take_back_exposes_nothing_before_the_ownership_commit() {
        let (kin, cfgs) = rig();
        kin.ensure(&cfgs, true);
        kin.withdraw_for_legacy(); // handback
        kin.spawn_worker(&cfgs, std::time::Duration::from_millis(2));
        std::thread::sleep(std::time::Duration::from_millis(50));
        assert!(kin.observation_rev().is_none(), "exposed while Legacy owns the arm");
        kin.owner_transition(true); // the take-back commit
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(500);
        while kin.observation_rev().is_none() {
            assert!(std::time::Instant::now() < deadline, "no token after the take-back commit");
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        kin.stop_worker();
    }
}
