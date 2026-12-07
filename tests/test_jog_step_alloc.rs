//! `JogState::step` / `commit` / `reseed` make no heap allocation (wasm-jog-spec A1), on the
//! built-in B601-DM model and the SO-ARM101 URDF chain, across OK, singular, limited, refused,
//! branch and invalid-input steps.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::Ordering;

use armd::jog::snapshot::{served_period_s, JogModel, KinSnapshot};
use armd::jog::step::{MODE_CARTESIAN, MODE_JOINT_RATE};
use armd::jog::{JogInput, JogState};
use armd::model::ArmConfig;

struct Counting;
// per thread: only the measured thread's allocations count (the test harness and any other
// thread of the process may allocate meanwhile)
thread_local! {
    static COUNTING_HERE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    // per thread, so a concurrent test cannot reset or add to this test's count
    static ALLOCS_HERE: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}
struct AllocCount;
impl AllocCount {
    fn store(&self, v: usize, _o: Ordering) { ALLOCS_HERE.with(|c| c.set(v)); }
    fn load(&self, _o: Ordering) -> usize { ALLOCS_HERE.with(|c| c.get()) }
}
static ALLOCS: AllocCount = AllocCount;
fn add_alloc() { let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1)); }

struct CountingFlag;
impl CountingFlag {
    fn store(&self, on: bool, _o: Ordering) { COUNTING_HERE.with(|c| c.set(on)); }
}
static COUNTING: CountingFlag = CountingFlag;

fn counting() -> bool { COUNTING_HERE.try_with(|c| c.get()).unwrap_or(false) }

// SAFETY: delegates to System with the original arguments; the counters never allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if counting() { add_alloc(); }
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        if counting() { add_alloc(); }
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if counting() { add_alloc(); }
        unsafe { System.realloc(p, l, n) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

#[test]
fn jog_step_is_alloc_free_on_both_profiles() {
    let so101 = ArmConfig::from_profile_file(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json")).unwrap();
    for cfg in [ArmConfig::rebot_dm(), so101] {
        let snap = KinSnapshot::from_config(&cfg, Vec::new(), served_period_s(&cfg), Vec::new()).unwrap();
        let m = JogModel::from_snapshot(&snap).unwrap();
        let mut q = [0.0f64; 8];
        q[1] = -0.6;
        q[2] = 0.9;
        let twists: [[f64; 6]; 6] = [
            [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.3, 0.2, 0.0],
            [10.0, -10.0, 10.0, 5.0, 5.0, 5.0],
            [0.0; 6],
            [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.1, -0.05, 0.0, 0.4, 0.0],
        ];
        let mut st = JogState::default();
        st.reseed(&m, &q);
        let mut statuses = 0u32;
        ALLOCS.store(0, Ordering::Relaxed);
        COUNTING.store(true, Ordering::Relaxed);
        for i in 0..300 {
            let tw = twists[i % twists.len()];
            let mut meas = *st.q_ref();
            meas[i % 5] += if i % 7 == 0 { 0.5 } else { 0.0 };
            let mode = if i % 5 == 0 { MODE_JOINT_RATE } else { MODE_CARTESIAN };
            let tw_in = if mode == MODE_JOINT_RATE { [0.0, 0.0, 0.0, -0.8, 0.8, 0.0] } else { tw };
            let out = st.step(&m, &JogInput { q_meas: meas, echo: *st.q_ref(), twist: tw_in, frame: (i % 3) as u8, mode, dt_s: 0.02, speed_scale: 1.0 });
            statuses |= 1 << out.status;
            if out.status <= 1 { st.commit(); }
            if i % 50 == 49 { st.reseed(&m, &q); }
        }
        // unseeded state
        st.fence();
        let _ = st.step(&m, &JogInput { q_meas: q, echo: q, twist: twists[0], frame: 0, mode: MODE_CARTESIAN, dt_s: 0.02, speed_scale: 1.0 });
        COUNTING.store(false, Ordering::Relaxed);
        assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "arm_dof {}", cfg.arm_dof());
        assert!(statuses & 1 != 0 && statuses & (1 << 4) != 0, "statuses {statuses:#b}");
    }
}

#[test]
fn observation_model_rev_is_alloc_free() {
    // the production observation fill (SupervisorInner::fill_observation) of an RT-owned
    // supervisor with an exposed token
    let mut inner = armd::SupervisorInner::new(ArmConfig::rebot_dm());
    inner.rt_executor_owned = true;
    inner.tick(0.02);
    let hub = inner.core.hub().kin_model().clone();
    let hash = hub.active_kin_hash();
    assert_ne!(hash, 0);
    hub.set_hash_for_test(hash);
    let keepout = armd::keepout::Keepout::default();
    let zero = [0.0; 7];
    let boot = armd::rt_core::broker::BootId::process().0;
    let mut obs = armd::ArmObservation::blank_rt();
    inner.prewarm_observation_slots();
    inner.fill_observation(0.0, &mut obs); // warm the vectors
    let want = inner.core.hub().kin_model().observation_rev().unwrap();
    let wire = serde_json::Value::String(want.as_str().to_string());
    let bad = serde_json::Value::String("0000000000000abc-07-0123abcd".into());
    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    for i in 0..100 {
        inner.fill_observation(f64::from(i) * 0.02, &mut obs);
        assert_eq!(hub.servo_kin_hash(Some(&wire)), Ok(hash));
        assert_eq!(hub.servo_kin_hash(Some(&bad)), Err("invalid_model_rev"));
        assert_eq!(
            armd::jog::content_hash::kin_content_hash(&inner.config, &keepout, &zero, 0.02f64.to_bits(), boot),
            hash,
        );
    }
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "the observation fill allocated");
    assert_eq!(obs.model_rev.as_ref().map(|r| r.as_str().to_string()), Some(want.as_str().to_string()));
}

#[test]
fn kin_content_hash_is_alloc_free_on_valid_and_error_paths() {
    let keepout = armd::keepout::Keepout::default();
    let zero = [0.0f32; 7];
    let boot = armd::rt_core::broker::BootId::process().0;
    let valid_cfg = ArmConfig::rebot_dm();
    let mut uncapped_cfg = ArmConfig::rebot_dm();
    uncapped_cfg.jog_lag = Some(Box::new(armd::jog::JogLagPolicy {
        tau_s: vec![0.0; 6],
        dead_band_rad: None,
        feedback_age_s: None,
    }));
    let mut overflow_cfg = ArmConfig::rebot_dm();
    overflow_cfg.jog_lag = Some(Box::new(armd::jog::JogLagPolicy {
        tau_s: vec![1e308; 6],
        dead_band_rad: None,
        feedback_age_s: Some(1e308),
    }));

    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    let h_valid = armd::jog::content_hash::kin_content_hash(&valid_cfg, &keepout, &zero, 0.02f64.to_bits(), boot);
    let h_zero_period = armd::jog::content_hash::kin_content_hash(&valid_cfg, &keepout, &zero, 0.0f64.to_bits(), boot);
    let h_uncapped = armd::jog::content_hash::kin_content_hash(&uncapped_cfg, &keepout, &zero, 0.02f64.to_bits(), boot);
    let h_overflow = armd::jog::content_hash::kin_content_hash(&overflow_cfg, &keepout, &zero, 0.02f64.to_bits(), boot);
    COUNTING.store(false, Ordering::Relaxed);

    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "kin_content_hash must not allocate on valid or error paths");
    assert_ne!(h_valid, h_zero_period);
    assert_ne!(h_overflow, h_uncapped, "overflow error must hash distinctly from uncapped");
}

/// Zero-alloc test driver for exercising lead-capped / blocked-hold RT paths.
struct ZeroAllocDriver {
    q: [f32; 7],
    torqued: bool,
}

impl armd::driver::ArmDriver for ZeroAllocDriver {
    fn capabilities(&self) -> armd::driver::DriverCapabilities {
        armd::driver::DriverCapabilities {
            temperature_feedback: true,
            load_feedback: false,
            torque_feedback: false,
            velocity_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
        }
    }
    fn enable_state(&self) -> armd::driver::EnableState {
        if self.torqued {
            armd::driver::EnableState::Enabled
        } else {
            armd::driver::EnableState::Disabled
        }
    }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { self.torqued }
    fn feedback_all_within(&self, _dof: usize, _max_age: std::time::Duration) -> bool { true }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        for _ in 0..7 {
            out.push(Some(0));
        }
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<std::time::Duration>>) {
        out.clear();
        for _ in 0..7 {
            out.push(Some(std::time::Duration::ZERO));
        }
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<std::time::Instant>>) {
        let now = std::time::Instant::now();
        out.clear();
        for _ in 0..7 {
            out.push(Some(now));
        }
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<std::time::Instant>>) {
        let now = std::time::Instant::now();
        out.clear();
        for _ in 0..7 {
            out.push(Some(now));
        }
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        for _ in 0..7 {
            out.push(1);
        }
    }
    fn feedback_ages(&self) -> Vec<Option<std::time::Duration>> {
        vec![Some(std::time::Duration::ZERO); 7]
    }
    fn read_joint_states_into(
        &mut self,
        out: &mut Vec<armd::model::JointState>,
    ) -> Result<(), armd::driver::ArmDriverError> {
        out.clear();
        for &p in &self.q {
            out.push(armd::model::JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Ok(())
    }
    fn read_joint_states(&mut self) -> Result<Vec<armd::model::JointState>, armd::driver::ArmDriverError> {
        Ok(self.q.iter().map(|&p| armd::model::JointState {
            position: p, velocity: 0.0, torque: 0.0, temperature: 30.0,
        }).collect())
    }
    fn write_joint_targets(&mut self, _targets: &[armd::driver::JointTarget]) -> Result<(), armd::driver::ArmDriverError> {
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), armd::driver::ArmDriverError> {
        self.torqued = enabled;
        Ok(())
    }
}

#[test]
fn jog_fence_rt_consume_step_release_and_observation_are_alloc_free() {
    use std::time::{Duration, Instant};

    use armd::model::{ArmObservation, KeepoutBox, MotionLimitReason};
    use armd::power::predict_static_holding_current_a;
    use armd::rt_core::broker::{Authority, BootId};
    use armd::rt_core::ids::ArmId;
    use armd::rt_core::jog_fence::OffRtAbortClass;
    use armd::rt_core::mailbox::{PolicyValidityBounds, TargetAuthority, TargetFrame, MAX_DOF};
    use armd::rt_core::ops::{CommitCtx, CoreOps, ServiceBudget};
    use armd::supervisor::targets::servo_stream;
    use armd::{SupervisorInner, TorqueIntent};

    const BOOT: BootId = BootId(0xA10C);
    const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

    let build_rt_inner = |cfg: ArmConfig, drv: Option<Box<dyn armd::driver::ArmDriver>>, pose: &[f32; 7]| {
        let mut inner = SupervisorInner::new(cfg);
        if let Some(d) = drv {
            inner = inner.with_driver(d);
            inner.driver = Some(inner.driver.take().unwrap().into_exclusive().ok().unwrap());
        }
        inner.rt_executor_owned = true;
        inner.tick(0.02);
        {
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::enable_torque(a).unwrap();
        }
        let gen = inner.acquire_lease("conn-alloc-jog").unwrap();
        {
            let s = inner.current_admission_stamp();
            let a = inner.check_admission(s).unwrap();
            SupervisorInner::authorize_servo_stream(a, gen).unwrap();
        }
        inner.commanded_positions = pose.to_vec();
        inner.measured_positions = pose.to_vec();
        inner.target_positions = pose.to_vec();
        inner.commanded_velocities = vec![0.0; 7];
        inner.commanded_accelerations = vec![0.0; 7];
        let kin_hash = inner.core.hub().kin_model().active_kin_hash();
        if kin_hash != 0 {
            inner.core.hub().kin_model().set_hash_for_test(kin_hash);
        }
        inner.prewarm_rt_buffers();
        inner.prewarm_observation_slots();
        (inner, gen)
    };

    let make_frame = |gen: u64, ep: u64, sg: u64, rev: u64, seq: u64, hash: u64, armed: u64, jog_seq: u32, q_in: &[f32; 7], now: Instant, dl: Instant| {
        let mut q = [0.0f32; MAX_DOF];
        q[..7].copy_from_slice(q_in);
        TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(gen),
            seq,
            authority: Authority {
                lease_generation: gen,
                epoch: ep,
                stop_generation: sg,
                config_revision: rev,
                parent_generation: 0,
            },
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: dl,
            dof: 7,
            q,
            replaceable: true,
            kin_hash: hash,
            jog_armed: armed,
            jog_seq,
        }
    };

    // 1. Standalone JogFence ops + core consume/step/release/observation fill (no driver).
    let mut cfg = ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() };
    let mut q_mid = INSPECT;
    q_mid[0] += 0.15;
    let mut q_far = INSPECT;
    q_far[0] += 0.30;
    let p_mid = cfg.arm_model.fk_f32(&q_mid).unwrap().p;
    cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
        name: "alloc_kb".into(),
        min_m: [(p_mid[0] - 0.02) as f32, (p_mid[1] - 0.02) as f32, (p_mid[2] - 0.02) as f32],
        max_m: [(p_mid[0] + 0.02) as f32, (p_mid[1] + 0.02) as f32, (p_mid[2] + 0.02) as f32],
    });
    let (mut inner, gen) = build_rt_inner(cfg, None, &INSPECT);
    let mut obs = ArmObservation::blank_rt();
    inner.fill_observation(0.0, &mut obs); // warm observation buffers (jog_echo == None)
    assert!(obs.jog_echo.is_none());

    let hash = inner.core.hub().kin_model().active_kin_hash();
    let ep = inner.safety.epoch_id();
    let rev = inner.workspace_revision;
    let now = Instant::now();
    let dl = now + Duration::from_secs(5);
    let mut q_ok = INSPECT;
    q_ok[0] += 0.02;

    // Warm servo buffers with a non-jog frame, then clear target (leaving jog_echo = None).
    let warm = make_frame(gen, ep, 0, rev, 1, 0, 0, 0, &q_ok, now, dl);
    let ctx0 = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now, stop_generation: 0 };
    inner.consume_target_frame_with_validity(&warm, PolicyValidityBounds::default(), &ctx0).unwrap();
    inner.stop_motion();

    // Publish once before counting so JogFence has `(armed_abort, gen)` published, then exercise
    // `publish_rt(gen, lease)`, lock-free `request_abort(lease, armed, class)`, `applied_stop_gen()`,
    // and RT consumption/stepping/release with strictly 0 allocs.
    let _ = inner.publish_at(0.0, 1, false);
    let fence = inner.core.hub().jog_fence().clone();
    let armed_abort = fence.current();
    assert!(fence.request_abort(gen, armed_abort, OffRtAbortClass::BacklogFull));

    let armed0 = armed_abort + 1;
    let f_ok = make_frame(gen, ep, 0, rev, 2, hash, armed0, 2, &q_ok, now, dl);
    let f_older_seq = make_frame(gen, ep, 0, rev, 3, hash, armed0, 1, &q_ok, now, dl);
    let f_stale_armed = make_frame(gen, ep, 0, rev, 4, hash, armed0 + 99, 3, &q_ok, now, dl);
    let f_stale_model = make_frame(gen, ep, 0, rev, 5, hash ^ 1, armed0 + 1, 4, &q_ok, now, dl);
    let f_stopped = make_frame(gen, ep, 0, rev, 6, hash, armed0 + 2, 5, &q_ok, now, dl);
    let ctx_stopped = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now, stop_generation: 1 };
    let f_non_jog = make_frame(gen, ep, 0, rev, 7, 0, 0, 0, &q_ok, now, dl);
    let ctx_past = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now: now - Duration::from_millis(215), stop_generation: 0 };
    let dl_past = ctx_past.now + Duration::from_millis(5);

    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);

    // (a) `publish_at` observes off-RT `request_abort` via `jog_gen_now_with_lease` ->
    //     `matching_abort_class_rt` -> `bump_jog_gen_rt` -> `publish_rt` and publishes
    //     the aborted jog snapshot with 0 heap allocs.
    let _ = inner.publish_at(0.01, 2, false);
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "publish_at off-RT abort transition allocated");
    {
        let snap = inner.core.hub().latest().expect("published off-RT abort snapshot");
        assert_eq!(snap.obs.jog_gen, armed0);
        assert_eq!(snap.obs.jog_cause.code.as_str(), "BACKLOG_FULL");
        assert!(snap.obs.jog_echo.is_none());
    }
    COUNTING.store(true, Ordering::Relaxed);
    inner.tick_control(0.02);
    inner.fill_observation(0.015, &mut obs);
    assert_eq!(obs.jog_gen, armed0);
    assert_eq!(obs.jog_cause.code.as_str(), "BACKLOG_FULL");
    assert!(obs.jog_echo.is_none());

    // (b) `jog_admit` accept + `INVALID_JOG` seq regression (advancing armed0 -> armed0 + 1)
    assert!(inner.consume_target_frame_with_validity(&f_ok, PolicyValidityBounds::default(), &ctx0).is_ok());
    assert_eq!(inner.consume_target_frame_with_validity(&f_older_seq, PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "INVALID_JOG");

    // (c) `jog_admit` stale armed (`JOG_ENDED`), `MODEL_STALE` (armed0 + 1 -> armed0 + 2), `STOPPED` (armed0 + 2 -> armed0 + 3)
    assert_eq!(inner.consume_target_frame_with_validity(&f_stale_armed, PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "JOG_ENDED");
    assert_eq!(inner.consume_target_frame_with_validity(&f_stale_model, PolicyValidityBounds::default(), &ctx0).unwrap_err().code, "MODEL_STALE");
    assert_eq!(inner.consume_target_frame_with_validity(&f_stopped, PolicyValidityBounds::default(), &ctx_stopped).unwrap_err().code, "STOPPED");

    // (d) tick: jog_ended release
    inner.tick_control(0.02);
    assert!(inner.servo_target.is_none());

    // (e) accept jog at current gen, step -> updates jog_echo, `publish_at` publishes active jog_echo
    let armed_step = fence.current();
    let f_step = make_frame(gen, ep, 0, rev, 8, hash, armed_step, 10, &q_ok, now, dl);
    assert!(inner.consume_target_frame_with_validity(&f_step, PolicyValidityBounds::default(), &ctx0).is_ok());
    inner.tick_control(0.02);
    let _ = inner.publish_at(0.04, 3, false);
    inner.fill_observation(0.04, &mut obs);
    assert_eq!(obs.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((armed_step, 10)));
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "publish_at active jog_echo transition allocated");
    {
        let snap = inner.core.hub().latest().expect("published active jog_echo snapshot");
        assert_eq!(snap.obs.jog_gen, armed_step);
        assert_eq!(
            snap.obs.jog_echo.map(|e| (e.lease_generation, e.armed, e.driven_seq)),
            Some((gen, armed_step, 10))
        );
    }
    COUNTING.store(true, Ordering::Relaxed);

    // (f) non-jog superseding retained jog target -> advances jog_gen (SUPERSEDED)
    assert!(inner.consume_target_frame_with_validity(&f_non_jog, PolicyValidityBounds::default(), &ctx0).is_ok());
    inner.fill_observation(0.045, &mut obs);
    assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (armed_step + 1, "SUPERSEDED"));

    // (g) timeout release (MOTION_TIMEOUT)
    let armed_to = fence.current();
    let f_to = make_frame(gen, ep, 0, rev, 9, hash, armed_to, 11, &q_ok, ctx_past.now, dl_past);
    assert!(inner.consume_target_frame_with_validity(&f_to, PolicyValidityBounds::default(), &ctx_past).is_ok());
    inner.tick_control(0.02);
    assert!(inner.servo_target.is_none());
    inner.fill_observation(0.05, &mut obs);
    assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (armed_to + 1, "MOTION_TIMEOUT"));

    // (h) dirty-jump release (DIRTY_JUMP)
    let armed_dj = fence.current();
    let f_dj = make_frame(gen, ep, 0, rev, 10, hash, armed_dj, 12, &q_ok, now, dl);
    assert!(inner.consume_target_frame_with_validity(&f_dj, PolicyValidityBounds::default(), &ctx0).is_ok());
    inner.servo_target.as_mut().unwrap()[0] = inner.commanded_positions[0] + 0.45;
    inner.tick_control(0.02);
    assert!(inner.servo_target.is_none());
    inner.fill_observation(0.055, &mut obs);
    assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (armed_dj + 1, "DIRTY_JUMP"));

    // (i) keepout hold release (KEEPOUT_HOLD)
    let armed_ko = fence.current();
    let f_ko = make_frame(gen, ep, 0, rev, 11, hash, armed_ko, 13, &q_far, now, dl);
    assert!(inner.consume_target_frame_with_validity(&f_ko, PolicyValidityBounds::default(), &ctx0).is_ok());
    for _ in 0..80 {
        inner.tick_control(0.02);
        if inner.workspace_violation.is_some() {
            break;
        }
    }
    assert!(inner.workspace_violation.is_some());
    inner.fill_observation(0.06, &mut obs);
    assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (armed_ko + 1, "KEEPOUT_HOLD"));

    // (j) Direct r4 lock-free `publish_rt(gen, lease)` (via `set_jog_gen_for_test`) +
    //     `request_abort(lease, armed, class)` + applied Stop (`authorized_stop`) +
    //     `publish_at` — 0 allocs.
    let a_direct = fence.current();
    inner.set_jog_gen_for_test(a_direct);
    assert!(!fence.request_abort(gen + 1, a_direct, OffRtAbortClass::IngressRefused));
    assert!(!fence.request_abort(gen, a_direct + 1, OffRtAbortClass::IngressRefused));
    assert!(fence.request_abort(gen, a_direct, OffRtAbortClass::SubmitRefused));
    inner.tick_control(0.02);
    inner.fill_observation(0.065, &mut obs);
    assert_eq!((obs.jog_gen, obs.jog_cause.code.as_str()), (a_direct + 1, "SUBMIT_REFUSED"));

    let armed_before_stop = fence.current();
    let f_pre_stop = make_frame(gen, ep, 0, rev, 12, hash, armed_before_stop, 14, &q_ok, now, dl);
    assert!(inner.consume_target_frame_with_validity(&f_pre_stop, PolicyValidityBounds::default(), &ctx0).is_ok());
    inner.tick_control(0.02);
    assert!(inner.authorized_stop());
    let _ = inner.publish_at(0.07, 4, false);
    inner.fill_observation(0.07, &mut obs);
    assert_eq!(obs.stop_generation, 1);
    assert!(obs.jog_gen > armed_before_stop);
    assert_eq!(obs.jog_cause.code.as_str(), "STOPPED");
    assert!(inner.servo_target.is_none());
    assert!(obs.jog_echo.is_none(), "Stop gen bump must clear jog_echo");

    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "jog fence RT core paths allocated");
    {
        let snap = inner.core.hub().latest().expect("published Stop snapshot");
        assert_eq!(snap.obs.stop_generation, 1);
        assert!(snap.obs.jog_gen > armed_step);
        assert!(snap.obs.jog_gen > armed_before_stop);
        assert_eq!(snap.obs.jog_cause.code.as_str(), "STOPPED");
        assert!(snap.obs.jog_echo.is_none(), "Stop gen bump must clear published jog_echo");
    }

    // 2. Blocked hold release (BLOCKED_HOLD) with ZeroAllocDriver.
    let (mut blk_inner, blk_gen) = build_rt_inner(
        ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() },
        Some(Box::new(ZeroAllocDriver { q: INSPECT, torqued: false })),
        &INSPECT,
    );
    let mut blk_obs = ArmObservation::blank_rt();
    blk_inner.fill_observation(0.0, &mut blk_obs);
    let blk_hash = blk_inner.core.hub().kin_model().active_kin_hash();
    let blk_ep = blk_inner.safety.epoch_id();
    let blk_rev = blk_inner.workspace_revision;
    let blk_fence = blk_inner.core.hub().jog_fence().clone();
    let lead = blk_inner.config.servo_max_lead_rad;
    let mut q_blk = INSPECT;
    q_blk[0] += lead + 0.06;
    let f_blk_warm = make_frame(blk_gen, blk_ep, 0, blk_rev, 1, 0, 0, 0, &INSPECT, now, dl);
    blk_inner.consume_target_frame_with_validity(&f_blk_warm, PolicyValidityBounds::default(), &ctx0).unwrap();
    blk_inner.stop_motion();
    let armed_blk = blk_fence.current();
    let f_blk = make_frame(blk_gen, blk_ep, 0, blk_rev, 2, blk_hash, armed_blk, 1, &q_blk, now, dl);
    blk_inner.servo_lead_stall[0] = Some((now - Duration::from_secs(5), INSPECT[0]));

    let budget = ServiceBudget::for_release(now, now + Duration::from_millis(20));
    let _ = blk_inner.poll_hardware(&budget); // warm Step 2 buffers + cache rt_j7_pf_gate
    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    let _ = blk_inner.poll_hardware(&budget);
    assert!(blk_inner.consume_target_frame_with_validity(&f_blk, PolicyValidityBounds::default(), &ctx0).is_ok());
    blk_inner.tick_control(0.02);
    blk_inner.fill_observation(0.02, &mut blk_obs);
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "BLOCKED_HOLD path allocated");
    assert!(blk_inner.servo_blocked_hold);
    assert_eq!(blk_inner.motion_limit.as_ref().map(|m| m.reason), Some(MotionLimitReason::Blocked));
    assert_eq!((blk_obs.jog_gen, blk_obs.jog_cause.code.as_str()), (armed_blk + 1, "BLOCKED_HOLD"));

    // 3. Static-load hold release (STATIC_LOAD_HOLD).
    let mut sl_cfg = ArmConfig { lease_timeout_ms: 600_000, ..ArmConfig::rebot_dm() };
    sl_cfg.power_budget.as_mut().unwrap().planning.enabled = false;
    sl_cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
    sl_cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
    let arm = sl_cfg.arm_model.clone();
    let raw_cap = sl_cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
    let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
    let q_worse = [0.0f32, -0.45, 1.4, 0.0, 0.0, 0.0, 0.0];
    let i_low = predict_static_holding_current_a(sl_cfg.power_budget.as_ref().unwrap(), &arm, &q_low).unwrap();
    let (mut sl_inner, sl_gen) = build_rt_inner(sl_cfg, None, &q_low);
    let mut sl_obs = ArmObservation::blank_rt();
    sl_inner.fill_observation(0.0, &mut sl_obs);
    let sl_hash = sl_inner.core.hub().kin_model().active_kin_hash();
    let sl_ep = sl_inner.safety.epoch_id();
    let sl_rev = sl_inner.workspace_revision;
    let sl_fence = sl_inner.core.hub().jog_fence().clone();
    let f_sl_warm = make_frame(sl_gen, sl_ep, 0, sl_rev, 1, 0, 0, 0, &q_low, now, dl);
    sl_inner.consume_target_frame_with_validity(&f_sl_warm, PolicyValidityBounds::default(), &ctx0).unwrap();
    sl_inner.stop_motion();
    let armed_sl = sl_fence.current();
    let f_sl = make_frame(sl_gen, sl_ep, 0, sl_rev, 2, sl_hash, armed_sl, 1, &q_worse, now, dl);
    sl_inner.consume_target_frame_with_validity(&f_sl, PolicyValidityBounds::default(), &ctx0).unwrap();
    sl_inner.config.power_budget.as_mut().unwrap().static_reserve_a = raw_cap - i_low - 0.0005;

    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    for _ in 0..30 {
        sl_inner.tick_control(0.02);
        if sl_inner.servo_target.is_none() {
            break;
        }
    }
    sl_inner.fill_observation(0.02, &mut sl_obs);
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "STATIC_LOAD_HOLD path allocated");
    assert!(sl_inner.servo_target.is_none());
    assert_eq!(sl_inner.motion_limit.as_ref().map(|m| m.reason), Some(MotionLimitReason::Power));
    assert_eq!((sl_obs.jog_gen, sl_obs.jog_cause.code.as_str()), (armed_sl + 1, "STATIC_LOAD_HOLD"));

    // 4. Feetech profile (`so_arm101.json`) RT jog consume, step, self-describing `JogEcho`
    //    publication (`publish_at`), and gen-bump clearing — 0 heap allocs.
    let ft_cfg = ArmConfig::from_profile_file(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json")).unwrap();
    let ft_dof = ft_cfg.dof;
    assert_eq!(ft_dof, 6);
    let mut ft_core = SupervisorInner::new(ft_cfg);
    ft_core.rt_executor_owned = true;
    ft_core.lease_enabled = false;
    ft_core.tick(0.02);
    ft_core.is_torqued = true;
    ft_core.torque_intent = TorqueIntent::On;
    ft_core.safety.set_torque(true).unwrap();
    ft_core.commanded_positions.fill(0.0);
    ft_core.measured_positions.fill(0.0);
    ft_core.target_positions.fill(0.0);
    ft_core.prewarm_rt_buffers();
    ft_core.prewarm_observation_slots();
    ft_core.bump_motion_config_revision();
    let ft_hash = ft_core.core.hub().kin_model().active_kin_hash();
    assert_ne!(ft_hash, 0);
    ft_core.core.hub().kin_model().set_hash_for_test(ft_hash);
    ft_core.core.authorize_stream(TargetAuthority {
        stream: Some(servo_stream(0)),
        ..TargetAuthority::default()
    });
    let mut ft_obs = ArmObservation::blank_rt();
    let _ = ft_core.publish_at(0.0, 1, false);
    ft_core.fill_observation(0.0, &mut ft_obs);
    let ft_armed = ft_obs.jog_gen;
    let ft_now = Instant::now();
    let mut q_ft = [0.0f32; MAX_DOF];
    q_ft[0] = 0.05;
    let ft_frame = TargetFrame {
        arm: ArmId::LOCAL,
        boot: BOOT,
        stream: servo_stream(0),
        seq: 1,
        authority: Authority {
            lease_generation: 0,
            epoch: ft_core.safety.epoch_id(),
            stop_generation: 0,
            config_revision: ft_core.workspace_revision,
            parent_generation: 0,
        },
        policy_generation: 0,
        input_at: ft_now,
        vision_at: None,
        vision_frame_id: None,
        deadline: ft_now + Duration::from_secs(5),
        dof: ft_dof as u8,
        q: q_ft,
        replaceable: true,
        kin_hash: ft_hash,
        jog_armed: ft_armed,
        jog_seq: 1,
    };
    let ft_ctx = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now: ft_now, stop_generation: 0 };

    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    ft_core
        .consume_target_frame(&ft_frame, &ft_ctx)
        .expect("Feetech profile must accept jog frame");
    ft_core.tick_control(0.02);
    let _ = ft_core.publish_at(0.02, 2, false);
    ft_core.fill_observation(0.02, &mut ft_obs);
    let ft_echo = ft_obs.jog_echo.expect("Feetech jog step must publish self-describing echo");
    assert_eq!((ft_echo.armed, ft_echo.driven_seq), (ft_armed, 1));
    assert_eq!(ft_echo.positions().len(), ft_dof);
    assert_eq!(ft_echo.positions(), ft_obs.commanded_positions.as_slice());
    assert!(ft_core.authorized_stop());
    let _ = ft_core.publish_at(0.04, 3, false);
    ft_core.fill_observation(0.04, &mut ft_obs);
    assert!(ft_obs.jog_echo.is_none(), "Feetech gen bump must clear jog_echo");
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "Feetech self-describing jog echo RT path allocated");
}
