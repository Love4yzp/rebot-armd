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
/// The generation is the owner's (`SupervisorInner::model_generation`), advanced in the RT
/// operation that activates a model-affecting change and carried with the committed config
/// into the build. A model is exposed (endpoint, observation, servo ingress) only while its
/// generation equals the owner's, so between activation and publication no token is valid.
pub struct KinModelHub {
    boot: u64,
    /// `generation << 32 | sha256[0..8]` of the installed model; 0 = none.
    packed: AtomicU64,
    /// Mirror of the owner's model generation.
    owner_generation: AtomicU64,
    /// `f64` bits of the period the live reference path served targets at (0: not seen yet).
    live_period_bits: AtomicU64,
    /// The RT executor owns the arm (reported by the tick): tokens are exposed only then.
    rt_executor_owned: std::sync::atomic::AtomicBool,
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
    // canonical decimal only: no leading zero, no sign
    let generation: u64 = g.parse::<u64>().ok().filter(|v| *v > 0 && g.len() == v.to_string().len())?;
    Some((u64::from_str_radix(b, 16).ok()?, generation, u32::from_str_radix(h, 16).ok()?))
}

impl KinModelHub {
    pub fn new(boot: u64) -> Self {
        Self {
            boot,
            packed: AtomicU64::new(0),
            owner_generation: AtomicU64::new(1),
            live_period_bits: AtomicU64::new(0),
            rt_executor_owned: std::sync::atomic::AtomicBool::new(false),
            current: RwLock::new(Built::default()),
            build: Mutex::new(()),
        }
    }

    /// Owner side (RT-safe): the model generation now in force.
    pub fn set_owner_generation(&self, generation: u64) { self.owner_generation.store(generation, Ordering::Release); }

    pub fn owner_generation(&self) -> u64 { self.owner_generation.load(Ordering::Acquire) }

    /// Owner side (RT-safe): whether the RT executor owns the arm.
    pub fn set_rt_executor_owned(&self, owned: bool) {
        if self.rt_executor_owned.load(Ordering::Relaxed) != owned {
            self.rt_executor_owned.store(owned, Ordering::Release);
        }
    }

    pub fn rt_executor_owned(&self) -> bool { self.rt_executor_owned.load(Ordering::Acquire) }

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

    /// `model_rev` of the installed model when its generation is `owner_generation` (the RT
    /// passes its own generation, sampled with the positions); no allocation, no lock.
    pub fn rev_for(&self, owner_generation: u64) -> Option<HolderLabel> {
        let p = self.packed.load(Ordering::Acquire);
        (p != 0 && p >> 32 == owner_generation && self.rt_executor_owned())
            .then(|| format_rev(self.boot, p >> 32, p as u32))
    }

    /// `model_rev` exposed off-RT: the installed model while it is the owner's generation.
    pub fn observation_rev(&self) -> Option<HolderLabel> { self.rev_for(self.owner_generation()) }

    /// Test hook: install a model generation (and make it the owner's) without building one.
    #[cfg(any(test, feature = "testing"))]
    #[doc(hidden)]
    pub fn set_generation_for_test(&self, generation: u64, sha8: u32) {
        self.packed.store((generation << 32) | u64::from(sha8), Ordering::Release);
        self.set_owner_generation(generation);
        self.set_rt_executor_owned(true);
    }

    /// Generation of the installed model, 0 without one.
    pub fn generation(&self) -> u64 { self.packed.load(Ordering::Acquire) >> 32 }

    /// The generation `rev` names when it is the exposed model, None for another model;
    /// `Err("invalid_model_rev")` when it is malformed.
    pub fn check_rev(&self, rev: &str) -> Result<Option<u64>, &'static str> {
        let (boot, generation, sha8) = parse_rev(rev).ok_or("invalid_model_rev")?;
        let p = self.packed.load(Ordering::Acquire);
        let exposed = p != 0 && p >> 32 == self.owner_generation() && self.rt_executor_owned();
        Ok((exposed && boot == self.boot && generation == p >> 32 && sha8 == p as u32).then_some(generation))
    }

    /// The model generation a servo frame's optional `model_rev` names: 0 without one;
    /// `invalid_model_rev` when it is not a string, longer than 64 bytes or unparsable;
    /// `model_stale` when it is not the exposed revision.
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

    /// Bring the model up to date with the latest config of `hub` (off-RT). The model takes the
    /// owner generation the config was activated with and is installed only while that is still
    /// the owner's generation and the config still the latest (checked under the install lock).
    /// With `wait = false` a concurrent build is not awaited.
    pub fn ensure(&self, hub: &PublishedConfigHub, wait: bool) -> Option<Arc<PublishedKinModel>> {
        let live_bits = self.live_period_bits.load(Ordering::Acquire);
        let cfg = hub.latest()?;
        if self.is_current_for(&cfg, live_bits) {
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
            let live_bits = self.live_period_bits.load(Ordering::Acquire);
            if self.is_current_for(&cfg, live_bits) {
                return self.current();
            }
            let next = self.build_for(&cfg, live_bits);
            let built_gen = cfg.model_generation;
            let mut g = self.current.write().unwrap_or_else(|e| e.into_inner());
            // recheck at install: the config is still the latest and its generation the owner's
            if !hub.latest().is_some_and(|now| Arc::ptr_eq(&now, &cfg)) {
                continue;
            }
            // Accepted race (phase A decision): the owner can advance between this check and the
            // store below; the model then sits installed with an older generation, and every
            // exposure (rev_for, check_rev, model_and_capability) compares with the owner's
            // generation, so it is never served. The next publication rebuilds.
            if built_gen != self.owner_generation() {
                // activation ran ahead of publication: install nothing; the newer config's
                // publication triggers the next build
                drop(g);
                return self.current();
            }
            let packed = next.model.as_ref().map_or(0, |m| {
                (m.generation << 32) | u64::from(u32::from_str_radix(&m.sha256[..8], 16).unwrap_or(0))
            });
            self.packed.store(packed, Ordering::Release);
            let displaced = std::mem::replace(&mut *g, next);
            drop(g);
            drop(displaced);
            return self.current();
        }
        self.current()
    }

    /// Starts the off-RT build worker: every `period` it brings the model up to date with the
    /// latest publication (any path: commit, FinishReconcile, motor zero, calibration), so a
    /// token returns after an owner generation change without a client fetch. Never runs on the
    /// RT thread or the WS writer. Ends when the supervisor drops its hubs.
    pub fn spawn_worker(self: &Arc<Self>, configs: &Arc<PublishedConfigHub>, period: std::time::Duration) {
        let (kin, cfgs) = (Arc::downgrade(self), Arc::downgrade(configs));
        let spawned = std::thread::Builder::new().name("armd-kin-model".into()).spawn(move || loop {
            std::thread::sleep(period);
            let (Some(kin), Some(cfgs)) = (kin.upgrade(), cfgs.upgrade()) else { return };
            let owner = kin.owner_generation();
            let stale = kin.generation() != owner
                || cfgs.latest().is_some_and(|c| !kin.is_current_for(&c, kin.live_period_bits.load(Ordering::Acquire)));
            if stale && kin.rt_executor_owned() {
                let _ = kin.ensure(&cfgs, true);
            }
        });
        if let Err(e) = spawned {
            tracing::warn!("armd-kin-model worker not started: {e}");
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

    /// The current model and its `ui.wasm_jog`, from one read of the published state.
    pub fn model_and_capability(&self, rt_executor_owned: bool) -> (Option<Arc<PublishedKinModel>>, WasmJogCapability) {
        let (installed, error) = {
            let g = self.current.read().unwrap_or_else(|e| e.into_inner());
            (g.model.clone(), g.error.clone())
        };
        let owner = self.owner_generation();
        let rt = rt_executor_owned && self.rt_executor_owned();
        let pending = installed.as_ref().is_some_and(|m| m.generation != owner);
        let model = installed.filter(|m| m.generation == owner && rt);
        let reason = if artifact::JOG_WASM.is_none() {
            Some("no_artifact".to_string())
        } else if let Some(e) = error {
            Some(format!("no_model:{e}"))
        } else if !rt {
            Some("not_rt_executor".to_string())
        } else if pending {
            Some("model_pending".to_string())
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
        hub.set_owner_generation(8);
        assert_eq!(hub.servo_model_generation(Some(&json!(cur.as_str()))), Err("model_stale"));
        assert!(hub.observation_rev().is_none());
        assert_eq!(hub.rev_for(7).unwrap().as_str(), cur.as_str());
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
        kin.set_owner_generation(g);
        cfgs.update(|c| {
            f(c);
            c.model_generation = g;
        });
        g
    }

    #[test]
    fn canonical_generation_spelling_only() {
        assert!(parse_rev("0000000000000abc-7-0123abcd").is_some());
        for bad in ["0000000000000abc-07-0123abcd", "0000000000000abc-+7-0123abcd", "0000000000000abc-0-0123abcd", "0000000000000abc--7-0123abcd"] {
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
        // the supervisor's owner mode is checked as well
        kin.set_rt_executor_owned(true);
        assert!(kin.model_and_capability(false).0.is_none());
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
        kin.set_owner_generation(kin.owner_generation() + 1); // activated, not yet published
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
}
