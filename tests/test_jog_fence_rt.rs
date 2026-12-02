//! RT / mailbox / property / observation tests for the `jog_gen` gesture fence
//! (wasm-jog-spec §2.1, §3.3, §5 A6: T4, T5, T6, T10, T14, T15).

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::ext::BoundedTxExt;
use armd::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, ReleaseSchedule, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence,
};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, ArmObservation, JointState, KeepoutBox, MotionLimitReason};
use armd::motion::CapRamp;
use armd::power::predict_static_holding_current_a;
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::config_iface::ConfigDomain;
use armd::rt_core::ids::ArmId;
use armd::rt_core::jog_fence::{JogFence, OffRtAbortClass};
use armd::rt_core::mailbox::{PolicyValidityBounds, Submitted, TargetAuthority, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{CommitCtx, PlanSlot, ReleaseFixture};
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::{
    policy_stream, servo_stream, PolicyStamp, PolicyTarget, ServoMessage, ServoStream, TargetPort,
};
use armd::supervisor_lock::DriverSlot;
use armd::{SupervisorInner, TorqueIntent};

const CONN: &str = "connection:1";
const BOOT: BootId = BootId(0xB101);
const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

/// Minimal deterministic test driver reporting fixed measured positions with fresh feedback.
#[derive(Clone)]
struct FixedFeedbackDriver {
    state: Arc<Mutex<FixedFeedbackState>>,
}

struct FixedFeedbackState {
    q: Vec<f32>,
    torqued: bool,
    follow: bool,
}

impl FixedFeedbackDriver {
    fn new(q: Vec<f32>, follow: bool) -> (Self, Arc<Mutex<FixedFeedbackState>>) {
        let st = Arc::new(Mutex::new(FixedFeedbackState {
            q,
            torqued: false,
            follow,
        }));
        (Self { state: Arc::clone(&st) }, st)
    }
}

impl ArmDriver for FixedFeedbackDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            temperature_feedback: true,
            load_feedback: false,
            torque_feedback: false,
            velocity_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.state.lock().unwrap().torqued {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn is_enabled(&self) -> bool {
        self.state.lock().unwrap().torqued
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let n = self.state.lock().unwrap().q.len();
        vec![Some(Duration::ZERO); n]
    }

    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        let n = self.state.lock().unwrap().q.len();
        vec![Some(Instant::now()); n]
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let st = self.state.lock().unwrap();
        Ok(st
            .q
            .iter()
            .map(|&p| JointState {
                position: p,
                velocity: 0.0,
                torque: 0.0,
                temperature: 30.0,
            })
            .collect())
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut st = self.state.lock().unwrap();
        if st.follow {
            for (slot, t) in st.q.iter_mut().zip(targets.iter()) {
                *slot = t.position;
            }
        }
        Ok(())
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.state.lock().unwrap().torqued = enabled;
        Ok(())
    }
}

struct RtJogRig {
    fx: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    port: TargetPort,
    stop: StopRequests,
    _stream: ServoStream,
    gen: u64,
    next_seq: u64,
}

impl RtJogRig {
    fn new(cfg: ArmConfig, driver: Option<Box<dyn ArmDriver>>, pose: Option<&[f32]>) -> Self {
        let mut inner = SupervisorInner::new(cfg);
        if let Some(drv) = driver {
            inner = inner.with_driver(drv);
        }
        inner.rt_executor_owned = true;
        inner.register_live_connection(1).expect("register live conn");
        inner.tick(0.02);
        {
            let st = inner.current_admission_stamp();
            let adm = inner.check_admission(st).expect("enable torque admission");
            SupervisorInner::enable_torque(adm).expect("enable torque");
        }
        let gen = inner.acquire_lease(CONN).expect("acquire lease");
        {
            let st = inner.current_admission_stamp();
            let adm = inner.check_admission(st).expect("authorize servo admission");
            SupervisorInner::authorize_servo_stream(adm, gen).expect("authorize servo stream");
        }
        if let Some(q) = pose {
            inner.commanded_positions = q.to_vec();
            inner.measured_positions = q.to_vec();
            inner.target_positions = q.to_vec();
            inner.commanded_velocities = vec![0.0; q.len()];
            inner.commanded_accelerations = vec![0.0; q.len()];
        }
        inner.prewarm_rt_buffers();
        inner.prewarm_observation_slots();

        let (mut fx, broker, mut tw, stop) =
            ReleaseFixture::new(inner, BOOT, Capacities::default());
        fx.core.attach_stop_requests(stop.clone());
        tw.set_jog_gen(fx.core.core.hub().jog_fence().gen_atomic());
        let mut stream = ServoStream::new();
        stream.lease_granted(gen);
        Self {
            fx,
            _broker: broker,
            port: TargetPort::new(tw, ArmId::LOCAL, BOOT),
            stop,
            _stream: stream,
            gen,
            next_seq: 1,
        }
    }

    fn default_dm() -> Self {
        Self::new(
            ArmConfig {
                lease_timeout_ms: 600_000,
                ..ArmConfig::rebot_dm()
            },
            None,
            Some(&INSPECT),
        )
    }

    fn fence(&self) -> JogFence {
        self.fx.core.core.hub().jog_fence().clone()
    }

    fn jog_snapshot(&mut self) -> (u64, String) {
        let obs = self.fill_obs(0.0);
        (obs.jog_gen, obs.jog_cause.code.as_str().to_string())
    }

    fn request_abort_current(&mut self, armed: u64, class: OffRtAbortClass) -> bool {
        let _ = self.fx.core.publish_at(0.0, 1, false);
        let snap = self.fx.core.core.hub().latest().expect("published snapshot");
        self.fence().request_abort(&snap, self.gen, armed, class)
    }

    fn advance_via_abort(&mut self, class: OffRtAbortClass) -> u64 {
        let cur = self.jog_snapshot().0;
        assert!(self.request_abort_current(cur, class));
        let _ = self.fx.core.publish_at(0.0, 2, false);
        self.jog_snapshot().0
    }

    fn kin_hash(&self) -> u64 {
        let h = self.fx.core.core.hub().kin_model().active_kin_hash();
        assert_ne!(h, 0, "active_kin_hash must be initialized");
        h
    }

    fn epoch(&self) -> u64 {
        self.fx.core.safety.epoch_id()
    }

    fn authority(&self) -> Authority {
        Authority {
            lease_generation: self.gen,
            epoch: self.epoch(),
            stop_generation: self.stop.current(),
            config_revision: self.fx.core.workspace_revision,
            parent_generation: 0,
        }
    }

    fn pose_offset(&self, j0_dq: f32) -> Vec<f32> {
        let mut q = self.fx.core.commanded_positions.clone();
        q[0] += j0_dq;
        q
    }

    fn build_jog_frame(
        &mut self,
        q_slice: &[f32],
        jog_armed: u64,
        jog_seq: u32,
        now: Instant,
        deadline: Instant,
    ) -> TargetFrame {
        let mut q = [0.0f32; MAX_DOF];
        q[..q_slice.len()].copy_from_slice(q_slice);
        let seq = self.next_seq;
        self.next_seq += 1;
        TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(self.gen),
            seq,
            authority: self.authority(),
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline,
            dof: q_slice.len() as u8,
            q,
            replaceable: true,
            kin_hash: self.kin_hash(),
            jog_armed,
            jog_seq,
        }
    }

    fn consume_at(&mut self, frame: &TargetFrame, now: Instant) -> Result<(), &'static str> {
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: self.stop.current(),
        };
        self.fx
            .core
            .consume_target_frame_with_validity(frame, PolicyValidityBounds::default(), &ctx)
            .map_err(|r| r.code)
    }

    fn fill_obs(&mut self, t: f64) -> ArmObservation {
        let mut obs = ArmObservation::blank_rt();
        self.fx.core.fill_observation(t, &mut obs);
        obs
    }
}

/// T4:
/// - Every RT consumption refusal of a jog frame (`MODEL_STALE`, `DEADLINE_EXPIRED`,
///   `CONFIG_BUSY`, `MOTION_BUSY`, `CALIBRATION_BUSY`, `SOFT_LIMIT_EXCEEDED`,
///   `WORKSPACE_VIOLATION`) advances `jog_gen` ONLY (`stop_generation` unchanged!) and does
///   NOT cancel an active action.
/// - Every RT servo target release (`MOTION_TIMEOUT`, `DIRTY_JUMP`, `BLOCKED_HOLD` keeping
///   `servo_blocked_hold` + `MotionLimitReason::Blocked`, `KEEPOUT_HOLD` keeping
///   `MotionLimitReason::Workspace`, `STATIC_LOAD_HOLD` keeping `MotionLimitReason::Power`)
///   advances `jog_gen` ONLY (`stop_generation` unchanged!).
#[test]
fn t4_rt_refusals_and_releases_advance_jog_gen_only_and_keep_hold_and_actions() {
    // --- Part A: RT consumption refusals (with active action preserved) ---
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let mut q_mid = INSPECT.to_vec();
        q_mid[0] += 0.15;
        let p_mid = cfg.arm_model.fk_f32(&q_mid).expect("fk q_mid").p;
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "t4_keepout".into(),
            min_m: [
                (p_mid[0] - 0.03) as f32,
                (p_mid[1] - 0.03) as f32,
                (p_mid[2] - 0.03) as f32,
            ],
            max_m: [
                (p_mid[0] + 0.03) as f32,
                (p_mid[1] + 0.03) as f32,
                (p_mid[2] + 0.03) as f32,
            ],
        });
        let mut r = RtJogRig::new(cfg, None, Some(&INSPECT));

        // Start a real quintic action so `active_trajectory` is Running.
        let mut goal = INSPECT.to_vec();
        goal[0] -= 0.04;
        let ep = r.epoch();
        let st = r.fx.core.current_admission_stamp();
        let adm = r.fx.core.check_admission(st).expect("jog admission");
        let action_id = SupervisorInner::jog(adm, goal, Some(0.4), Some(ep)).expect("start jog action");
        assert!(r.fx.core.active_trajectory.is_some());
        assert_eq!(r.fx.core.last_action.as_ref().expect("running action").id, action_id);
        assert_eq!(
            r.fx.core.last_action.as_ref().unwrap().state.as_str(),
            "running"
        );

        let now = r.fx.now();
        let valid_q = r.pose_offset(0.01);

        // Helper: verify refusal advances `jog_gen` by 1 with exact cause, leaves
        // `stop_generation == 0`, and keeps the active action running.
        let check_refusal_keeps_action =
            |r: &mut RtJogRig,
             frame: &TargetFrame,
             want_code: &'static str,
             want_cause: &'static str,
             expect_action_running: bool| {
                let (gen_before, _) = r.jog_snapshot();
                let sg_before = r.stop.current();
                let applied_before = r.stop.applied();
                let err = r.consume_at(frame, now).unwrap_err();
                assert_eq!(err, want_code, "expected RT refusal {want_code}");
                assert_eq!(
                    r.jog_snapshot(),
                    (gen_before + 1, want_cause.to_string()),
                    "refusal {want_code} must advance jog_gen by 1 with {want_cause}"
                );
                assert_eq!(r.stop.current(), sg_before, "{want_code} must not touch stop_gen");
                assert_eq!(
                    r.stop.applied(),
                    applied_before,
                    "{want_code} must not apply stop"
                );
                if expect_action_running {
                    assert!(
                        r.fx.core.active_trajectory.is_some(),
                        "{want_code} must not cancel active trajectory"
                    );
                    let act = r.fx.core.last_action.as_ref().expect("action present");
                    assert_eq!(act.id, action_id);
                    assert_eq!(act.state.as_str(), "running");
                }
            };

        // 1. DEADLINE_EXPIRED
        let armed = r.jog_snapshot().0;
        let expired = r.build_jog_frame(&valid_q, armed, 1, now, now - Duration::from_millis(1));
        check_refusal_keeps_action(&mut r, &expired, "DEADLINE_EXPIRED", "DEADLINE_EXPIRED", true);

        // 2. CONFIG_BUSY
        assert!(r.fx.core.core.config_mut().begin_reconcile(ConfigDomain::Workspace, 0));
        let armed = r.jog_snapshot().0;
        let cfg_busy = r.build_jog_frame(&valid_q, armed, 2, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(&mut r, &cfg_busy, "CONFIG_BUSY", "CONFIG_BUSY", true);
        assert!(r.fx.core.core.config_mut().finish_reconcile(ConfigDomain::Workspace));

        // 3. MODEL_STALE
        let armed = r.jog_snapshot().0;
        let mut stale = r.build_jog_frame(&valid_q, armed, 3, now, now + Duration::from_secs(1));
        stale.kin_hash ^= 1;
        check_refusal_keeps_action(&mut r, &stale, "MODEL_STALE", "MODEL_STALE", true);

        // 4. CALIBRATION_BUSY
        r.fx.core.calibration_busy = true;
        let armed = r.jog_snapshot().0;
        let cal_busy = r.build_jog_frame(&valid_q, armed, 4, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(&mut r, &cal_busy, "CALIBRATION_BUSY", "CALIBRATION_BUSY", true);
        r.fx.core.calibration_busy = false;

        // 5. MOTION_BUSY (while quintic trajectory is running)
        let armed = r.jog_snapshot().0;
        let motion_busy = r.build_jog_frame(&valid_q, armed, 5, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(&mut r, &motion_busy, "MOTION_BUSY", "MOTION_BUSY", true);

        // Let the active action run to completion cleanly (proving none of the aborts harmed it).
        for _ in 0..40 {
            r.fx.step();
            if r.fx.core.active_trajectory.is_none()
                && r.fx
                    .core
                    .last_action
                    .as_ref()
                    .is_some_and(|a| a.state.as_str() == "done")
            {
                break;
            }
        }
        assert_eq!(
            r.fx.core.last_action.as_ref().unwrap().state.as_str(),
            "done",
            "action must complete after jog refusals"
        );
        assert_eq!(r.stop.current(), 0);

        // 6. SOFT_LIMIT_EXCEEDED
        let armed = r.jog_snapshot().0;
        let oob_q = r.pose_offset(50.0);
        let oob = r.build_jog_frame(&oob_q, armed, 6, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(&mut r, &oob, "SOFT_LIMIT_EXCEEDED", "SOFT_LIMIT_EXCEEDED", false);

        // 7. WORKSPACE_VIOLATION
        let armed = r.jog_snapshot().0;
        let ws_frame = r.build_jog_frame(&q_mid, armed, 7, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(&mut r, &ws_frame, "WORKSPACE_VIOLATION", "WORKSPACE_VIOLATION", false);
    }

    // --- Part B1: MOTION_TIMEOUT and DIRTY_JUMP releases ---
    {
        let mut r = RtJogRig::default_dm();

        // MOTION_TIMEOUT: craft deadline so `frame.deadline + 200ms` is already past `Instant::now()`
        // while `ctx.now < frame.deadline`, triggering deterministic timeout on the next tick.
        let armed = r.jog_snapshot().0;
        let real_now = Instant::now();
        let ctx_now = real_now - Duration::from_millis(215);
        let dl = ctx_now + Duration::from_millis(5);
        let q = r.pose_offset(0.05);
        let frame = r.build_jog_frame(&q, armed, 1, ctx_now, dl);
        assert_eq!(r.consume_at(&frame, ctx_now), Ok(()));
        assert!(r.fx.core.servo_target.is_some());
        r.fx.core.tick_control(0.02);
        assert!(r.fx.core.servo_target.is_none());
        assert_eq!(r.jog_snapshot(), (armed + 1, "MOTION_TIMEOUT".to_string()));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);

        // DIRTY_JUMP (> 0.35 rad)
        let armed = r.jog_snapshot().0;
        let now = Instant::now();
        let q = r.pose_offset(0.05);
        let frame = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
        assert_eq!(r.consume_at(&frame, now), Ok(()));
        // Mutate retained servo_target so jump vs commanded exceeds 0.35 rad.
        r.fx.core.servo_target.as_mut().unwrap()[0] = r.fx.core.commanded_positions[0] + 0.45;
        r.fx.core.tick_control(0.02);
        assert!(r.fx.core.servo_target.is_none());
        assert_eq!(r.jog_snapshot(), (armed + 1, "DIRTY_JUMP".to_string()));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);
    }

    // --- Part B2: BLOCKED_HOLD release (keeps servo_blocked_hold + MotionLimitReason::Blocked) ---
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let (drv, _st) = FixedFeedbackDriver::new(INSPECT.to_vec(), false);
        let mut r = RtJogRig::new(cfg, Some(Box::new(drv)), Some(&INSPECT));
        let lead = r.fx.core.config.servo_max_lead_rad;
        assert!(lead > 0.0 && lead + 0.06 < 0.35, "lead={lead}");

        let armed = r.jog_snapshot().0;
        let now = Instant::now();
        let q = r.pose_offset(lead + 0.06);
        let frame = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
        assert_eq!(r.consume_at(&frame, now), Ok(()));
        // Pre-seed lead stall past persistence so the very next lead-capped tick triggers blocked hold.
        let meas0 = r.fx.core.measured_positions[0];
        r.fx.core.servo_lead_stall[0] =
            Some((Instant::now() - Duration::from_secs(5), meas0));
        r.fx.core.tick_control(0.02);

        assert!(r.fx.core.servo_target.is_none());
        assert!(r.fx.core.servo_blocked_hold, "must keep servo_blocked_hold");
        assert_eq!(
            r.fx.core.motion_limit.as_ref().map(|m| m.reason),
            Some(MotionLimitReason::Blocked)
        );
        assert_eq!(r.jog_snapshot(), (armed + 1, "BLOCKED_HOLD".to_string()));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);
    }

    // --- Part B3: KEEPOUT_HOLD release (keeps MotionLimitReason::Workspace) ---
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        let mut q_mid = INSPECT.to_vec();
        q_mid[0] += 0.15;
        let mut q_far = INSPECT.to_vec();
        q_far[0] += 0.30;
        let p_mid = cfg.arm_model.fk_f32(&q_mid).expect("fk q_mid").p;
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
            name: "t4_sweep_box".into(),
            min_m: [
                (p_mid[0] - 0.02) as f32,
                (p_mid[1] - 0.02) as f32,
                (p_mid[2] - 0.02) as f32,
            ],
            max_m: [
                (p_mid[0] + 0.02) as f32,
                (p_mid[1] + 0.02) as f32,
                (p_mid[2] + 0.02) as f32,
            ],
        });
        let mut r = RtJogRig::new(cfg, None, Some(&INSPECT));
        let armed = r.jog_snapshot().0;
        let mut hit = false;
        for step in 1..=80u32 {
            let now = Instant::now();
            if r.jog_snapshot().0 == armed {
                let frame = r.build_jog_frame(&q_far, armed, step, now, now + Duration::from_secs(1));
                let _ = r.consume_at(&frame, now);
            }
            r.fx.core.tick_control(0.02);
            if r.fx.core.workspace_violation.is_some() {
                hit = true;
                break;
            }
        }
        assert!(hit, "sweep across t4_sweep_box must trigger KEEPOUT_HOLD");
        assert!(r.fx.core.servo_target.is_none());
        assert!(r.fx.core.servo_blocked_hold);
        assert_eq!(
            r.fx.core.motion_limit.as_ref().map(|m| m.reason),
            Some(MotionLimitReason::Workspace)
        );
        assert_eq!(r.jog_snapshot(), (armed + 1, "KEEPOUT_HOLD".to_string()));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);
    }

    // --- Part B4: STATIC_LOAD_HOLD release (keeps MotionLimitReason::Power) ---
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            ..ArmConfig::rebot_dm()
        };
        cfg.power_budget.as_mut().unwrap().planning.enabled = false;
        cfg.power_budget.as_mut().unwrap().static_admission_fraction = Some(0.85);
        cfg.power_budget.as_mut().unwrap().static_reserve_a = 0.0;
        let arm = cfg.arm_model.clone();
        let raw_cap = cfg.power_budget.as_ref().unwrap().static_admission_cap_a().unwrap();
        let q_low = [0.0f32, -0.35, 1.4, 0.0, 0.0, 0.0, 0.0];
        let q_worse = [0.0f32, -0.45, 1.4, 0.0, 0.0, 0.0, 0.0];
        let i_low =
            predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_low)
                .unwrap();
        let i_worse =
            predict_static_holding_current_a(cfg.power_budget.as_ref().unwrap(), &arm, &q_worse)
                .unwrap();
        assert!(i_worse > i_low + 0.02, "expected higher static load: {i_low} -> {i_worse}");

        let mut r = RtJogRig::new(cfg, None, Some(&q_low));
        let armed = r.jog_snapshot().0;
        let now = Instant::now();
        // Install jog target toward `q_worse` while cap is still permissive (passes intake).
        let frame = r.build_jog_frame(&q_worse, armed, 1, now, now + Duration::from_secs(1));
        assert_eq!(r.consume_at(&frame, now), Ok(()));
        // Tighten static reserve so the stepped `next_positions` fails `check_static_load_admission_commit`.
        r.fx.core.config.power_budget.as_mut().unwrap().static_reserve_a =
            raw_cap - i_low - 0.0005;
        for _ in 0..30 {
            r.fx.core.tick_control(0.02);
            if r.fx.core.servo_target.is_none() {
                break;
            }
        }

        assert!(r.fx.core.servo_target.is_none());
        assert_eq!(
            r.fx.core.motion_limit.as_ref().map(|m| m.reason),
            Some(MotionLimitReason::Power)
        );
        assert_eq!(r.jog_snapshot(), (armed + 1, "STATIC_LOAD_HOLD".to_string()));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);
    }
}

/// T5:
/// - Property test (>= 500 deterministic seeded steps): off-RT `request_abort` with mismatched
///   `armed` or mismatched `lease` NEVER changes `jog_gen` or `jog_cause` across RT reads.
/// - Interleaved with Stop + re-arm at `new_armed`: late `request_abort(old_armed, ...)` does NOT
///   disturb `jog_gen == new_armed`, and the re-armed gesture's frames continue to be consumed
///   and stepped.
#[test]
fn t5_jog_abort_property_and_interleaved_stop_rearm() {
    // Part A: 600-step deterministic seeded property test on RT owner + `JogFence::request_abort`.
    let mut prop = RtJogRig::default_dm();
    let _ = prop.fx.core.publish_at(0.0, 1, false);
    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_rand = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };

    let mut non_matching_aborts = 0usize;
    let mut matching_aborts = 0usize;
    let mut advances = 0usize;

    for step in 0..600usize {
        let before = prop.jog_snapshot();
        let cur = before.0;
        let r = next_rand();
        let class = OffRtAbortClass::ALL[(r as usize) % OffRtAbortClass::ALL.len()];
        let snap = prop.fx.core.core.hub().latest().unwrap();
        assert_eq!(snap.obs.jog_gen, cur);
        match step % 5 {
            0..=2 => {
                let bad_a = match (r >> 8) % 5 {
                    0 => 0,
                    1 => cur.saturating_sub(1),
                    2 => cur + 1 + ((r >> 16) % 7),
                    3 => (1u64 << 32) | cur,
                    _ => u64::MAX,
                };
                assert_ne!(bad_a, cur);
                assert!(!prop.fence().request_abort(&snap, prop.gen, bad_a, class));
                // Also mismatched / aliased lease with matching `cur` must be a no-op.
                let bad_lease = if (r & 1) == 0 { 0 } else { prop.gen ^ (1u64 << 26) };
                assert!(!prop.fence().request_abort(&snap, bad_lease, cur, class));
                let _ = prop.fx.core.publish_at(step as f64 * 0.02, step as u64 + 2, false);
                assert_eq!(
                    prop.jog_snapshot(),
                    before,
                    "step {step}: non-matching request_abort mutated jog state from {before:?}"
                );
                non_matching_aborts += 1;
            }
            3 => {
                assert!(prop.fence().request_abort(&snap, prop.gen, cur, class));
                let _ = prop.fx.core.publish_at(step as f64 * 0.02, step as u64 + 2, false);
                assert_eq!(prop.jog_snapshot(), (cur + 1, class.as_str().to_string()));
                matching_aborts += 1;
            }
            _ => {
                // RT owner-side advance via urgent Stop.
                let next_sg = prop.stop.request();
                let rep = prop.fx.step();
                assert!(rep.stopped);
                assert_eq!(prop.stop.applied(), next_sg);
                assert_eq!(prop.jog_snapshot(), (cur + 1, "STOPPED".to_string()));
                advances += 1;
            }
        }
    }
    assert!(non_matching_aborts >= 350 && matching_aborts >= 100 && advances >= 100);

    // Part B: Interleaved with Stop + re-arm on full RT rig.
    let mut r = RtJogRig::default_dm();
    let old_armed = r.jog_snapshot().0;
    let _ = r.fx.core.publish_at(0.0, 1, false);
    let snap_old = r.fx.core.core.hub().latest().unwrap();
    let now = r.fx.now();
    let q1 = r.pose_offset(0.03);
    let f1 = r.build_jog_frame(&q1, old_armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f1, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs1 = r.fill_obs(0.02);
    assert_eq!(obs1.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((old_armed, 1)));

    // Stop applied via RT release engine -> advances stop_generation and jog_gen.
    assert_eq!(r.stop.request(), 1);
    let rep = r.fx.step();
    assert!(rep.stopped);
    assert_eq!(r.stop.applied(), 1);
    let (new_armed, new_cause) = r.jog_snapshot();
    assert!(new_armed > old_armed);
    assert_eq!(new_cause.as_str(), "STOPPED");

    // Re-arm gesture 2 at `new_armed` with `stop_generation == 1`.
    let now = r.fx.now();
    let q2 = r.pose_offset(0.06);
    let f2 = r.build_jog_frame(&q2, new_armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f2, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs2 = r.fill_obs(0.04);
    assert_eq!(obs2.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((new_armed, 1)));

    // Late aborts from `old_armed` (both against stale snapshot, current snapshot, and stale RT
    // consumption refusal) MUST NOT disturb `jog_gen == new_armed` or `jog_cause`.
    let _ = r.fence().request_abort(&snap_old, r.gen, old_armed, OffRtAbortClass::BacklogFull);
    assert!(!r.request_abort_current(old_armed, OffRtAbortClass::IngressRefused));
    let stale_frame = r.build_jog_frame(&q1, old_armed, 99, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&stale_frame, now), Err("JOG_ENDED"));
    assert_eq!(r.jog_snapshot(), (new_armed, "STOPPED".to_string()));

    // Re-armed gesture's next frame continues to be consumed and stepped cleanly.
    let q3 = r.pose_offset(0.09);
    let cmd_before = r.fx.core.commanded_positions[0];
    let f3 = r.build_jog_frame(&q3, new_armed, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f3, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs3 = r.fill_obs(0.06);
    assert_eq!(obs3.jog_gen, new_armed);
    assert_eq!(obs3.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((new_armed, 2)));
    assert!(
        r.fx.core.commanded_positions[0] > cmd_before,
        "re-armed gesture must keep stepping after late old_armed aborts"
    );
}

/// T6 (Spec F §6.4): Off-RT `stops.request()` pending BEFORE vs AFTER `BeforeTarget` checkpoint:
/// - Before checkpoint: `checkpoint` applies the pending stop and refuses the queued frame `STOPPED`.
/// - After checkpoint: `consume_target_frame` uses `ctx.stop_generation` (not live `current()`),
///   leaving the unapplied stop to the output gate until the next checkpoint applies it.
#[test]
fn t6_pending_off_rt_stop_request_refuses_frames_before_rt_applies() {
    let mut r = RtJogRig::default_dm();
    let armed = r.jog_snapshot().0;
    let now = r.fx.now();
    let q = r.pose_offset(0.04);

    // Part A: Stop arrives AFTER `BeforeTarget` (`ctx.stop_generation == 0`, `current() == 1`).
    let ctx = r.fx.ctx(now);
    let post_cp = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.stop.request(), 1);
    assert_eq!((r.stop.current(), r.stop.applied(), r.fill_obs(0.01).stop_generation), (1, 0, 0));
    assert_eq!(r.fx.core.consume_target_frame_with_validity(&post_cp, Default::default(), &ctx), Ok(()));
    assert!(r.stop.pending() && r.fx.core.estop_gate().pending() && r.fx.core.servo_target.is_some());
    assert_eq!(r.jog_snapshot().0, armed);

    // Next release checkpoint applies Stop 1, releasing the target and bumping `jog_gen`.
    let rep1 = r.fx.step();
    assert!(rep1.stopped && r.stop.applied() == 1 && r.fx.core.servo_target.is_none());
    let (armed1, cause1) = r.jog_snapshot();
    assert!(armed1 > armed && cause1 == "STOPPED");

    // Part B: Stop 2 arrives BEFORE checkpoint while a frame for `stop_generation == 1` is queued.
    let now2 = r.fx.now();
    let pre_cp = r.build_jog_frame(&q, armed1, 2, now2, now2 + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(pre_cp), Submitted::Accepted);
    assert_eq!(r.stop.request(), 2);
    assert_eq!((r.stop.current(), r.stop.applied(), r.fill_obs(0.02).stop_generation), (2, 1, 1));
    let rep2 = r.fx.step();
    assert!(rep2.stopped);
    assert_eq!(rep2.target, Some((pre_cp.seq, Err("STOPPED"))));
    assert_eq!(r.stop.applied(), 2);
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.jog_snapshot(), (armed1 + 1, "STOPPED".to_string()));
}

/// T10: Serialized `ArmObservation` wire format & `jog_echo` semantics:
/// - Before any jog target is stepped: top-level `stop_generation`, `jog_gen`, `jog_cause.{gen,code}`
///   exist and `jog_echo` key is ABSENT.
/// - Zero-change step: `jog_echo` present with `driven_reached: true`; stepping 3 ticks (causing
///   2-tick normal settle via `finish_servo_reference`) MUST NOT advance `jog_gen`.
/// - Lead-capped step (`lead_capped == true`) and velocity-limited step -> `driven_reached: false`
///   with updated `driven_seq`.
/// - First frame dropped (`seq 1` never delivered), then `seq 2` consumed & stepped -> `driven_seq == 2`.
/// - None echoed (frames dropped before RT) -> `jog_echo` never appears for the new `armed`.
#[test]
fn t10_serialized_observation_jog_echo_lead_cap_zero_change_drop_and_no_echo() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let (drv, drv_st) = FixedFeedbackDriver::new(INSPECT.to_vec(), false);
    let mut r = RtJogRig::new(cfg, Some(Box::new(drv)), Some(&INSPECT));

    // (a) Before any jog step: check exact top-level serialized fields and absence of `jog_echo`.
    let (armed0, cause0) = r.jog_snapshot();
    let obs0 = r.fill_obs(0.0);
    let v0 = serde_json::to_value(&obs0).expect("serialize observation");
    let obj0 = v0.as_object().expect("observation JSON object");
    assert_eq!(obj0.get("stop_generation").and_then(|v| v.as_u64()), Some(0));
    assert_eq!(obj0.get("jog_gen").and_then(|v| v.as_u64()), Some(armed0));
    assert_eq!(obj0["jog_cause"]["gen"].as_u64(), Some(armed0));
    assert_eq!(obj0["jog_cause"]["code"].as_str(), Some(cause0.as_str()));
    assert!(
        !obj0.contains_key("jog_echo"),
        "jog_echo key must be omitted before any jog target is stepped: {v0}"
    );

    // (b) Zero-change step (target == commanded_positions) + 3 ticks settle without advancing jog_gen.
    let now = Instant::now();
    let q_same = r.fx.core.commanded_positions.clone();
    let f_zero = r.build_jog_frame(&q_same, armed0, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f_zero, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs_zero = r.fill_obs(0.02);
    let v_zero = serde_json::to_value(&obs_zero).unwrap();
    assert_eq!(
        v_zero["jog_echo"],
        serde_json::json!({
            "lease_generation": r.gen,
            "armed": armed0,
            "driven_seq": 1,
            "driven_reached": true
        }),
        "zero-change step must emit jog_echo with driven_reached: true"
    );
    for _ in 0..3 {
        r.fx.core.tick_control(0.02);
    }
    assert!(
        r.fx.core.servo_target.is_none(),
        "2-tick normal settle via finish_servo_reference must clear servo_target"
    );
    assert_eq!(
        r.jog_snapshot().0,
        armed0,
        "normal settle must NOT advance jog_gen"
    );

    // (c1) Lead-capped step: place commanded_positions[0] right at `meas + lead` while target is
    // `meas + lead + 0.08` (< 0.35 rad). `actual_tgt == meas + lead == commanded_positions[0]`, so
    // the stepper itself reaches `actual_tgt`, yet `lead_capped[0] == true` forces `driven_reached: false`!
    let lead = r.fx.core.config.servo_max_lead_rad;
    let meas0 = r.fx.core.measured_positions[0];
    r.fx.core.commanded_positions[0] = meas0 + lead;
    r.fx.core.target_positions[0] = meas0 + lead;
    r.fx.core.commanded_velocities.fill(0.0);
    let mut q_lead = r.fx.core.commanded_positions.clone();
    q_lead[0] = meas0 + lead + 0.08;
    let f_lead = r.build_jog_frame(&q_lead, armed0, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f_lead, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs_lead = r.fill_obs(0.04);
    let v_lead = serde_json::to_value(&obs_lead).unwrap();
    assert_eq!(
        v_lead["jog_echo"],
        serde_json::json!({
            "lease_generation": r.gen,
            "armed": armed0,
            "driven_seq": 2,
            "driven_reached": false
        }),
        "lead-capped step must set driven_reached == false and update driven_seq"
    );

    // (c2) Velocity-limited step (not lead-capped): align measured = commanded and step toward +0.20 rad.
    r.fx.core.commanded_positions = INSPECT.to_vec();
    r.fx.core.measured_positions = INSPECT.to_vec();
    r.fx.core.target_positions = INSPECT.to_vec();
    r.fx.core.commanded_velocities.fill(0.0);
    r.fx.core.servo_lead_stall.fill(None);
    drv_st.lock().unwrap().q = INSPECT.to_vec();
    let q_vel = r.pose_offset(0.20);
    let f_vel = r.build_jog_frame(&q_vel, armed0, 3, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f_vel, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs_vel = r.fill_obs(0.06);
    let v_vel = serde_json::to_value(&obs_vel).unwrap();
    assert_eq!(
        v_vel["jog_echo"],
        serde_json::json!({
            "lease_generation": r.gen,
            "armed": armed0,
            "driven_seq": 3,
            "driven_reached": false
        }),
        "velocity-limited step must set driven_reached == false and driven_seq == 3"
    );

    // (d) First frame dropped (seq 1 never delivered), then seq 2 consumed & stepped -> driven_seq == 2.
    let armed_drop_first = r.advance_via_abort(OffRtAbortClass::BacklogFull);
    r.fx.core.tick_control(0.02); // release prior retained target
    let q_seq2 = r.pose_offset(0.01);
    let f_seq2 =
        r.build_jog_frame(&q_seq2, armed_drop_first, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f_seq2, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs_seq2 = r.fill_obs(0.08);
    let v_seq2 = serde_json::to_value(&obs_seq2).unwrap();
    assert_eq!(v_seq2["jog_echo"]["armed"].as_u64(), Some(armed_drop_first));
    assert_eq!(v_seq2["jog_echo"]["driven_seq"].as_u64(), Some(2));

    // (e) None echoed (frames dropped before RT): `jog_echo` never appears for `armed_none`.
    let armed_none = r.advance_via_abort(OffRtAbortClass::BacklogFull);
    for step in 0..5 {
        r.fx.core.tick_control(0.02);
        let obs_none = r.fill_obs(0.10 + 0.02 * step as f64);
        let v_none = serde_json::to_value(&obs_none).unwrap();
        assert_ne!(
            v_none["jog_echo"]["armed"].as_u64(),
            Some(armed_none),
            "dropped frames must never produce a jog_echo for armed_none"
        );
    }
    // Also confirm on a fresh rig where no frames ever reach RT, `jog_echo` key stays absent.
    let mut fresh = RtJogRig::default_dm();
    let fresh_armed = fresh.jog_snapshot().0;
    fresh.fx.core.tick_control(0.02);
    let v_fresh = serde_json::to_value(fresh.fill_obs(0.02)).unwrap();
    assert_eq!(v_fresh["jog_gen"].as_u64(), Some(fresh_armed));
    assert!(!v_fresh.as_object().unwrap().contains_key("jog_echo"));
}

/// T14 (RT): Inactivity deadline cap with injected delay between RT TTL check and `servo_slice_rt`.
/// When `frame.deadline` is `ctx_now + 20ms` (receipt ~180ms before TTL check) and an injected
/// delay elapses before `servo_slice_rt`, `jog_rt.active_inactivity` is capped at
/// `frame.deadline + 200ms` (strictly earlier than `now + 200ms`), releasing the target and
/// advancing `jog_gen` (`MOTION_TIMEOUT`) once past that capped deadline.
#[test]
fn t14_inactivity_deadline_cap_with_injected_delay_and_dropped_frames() {
    let mut r = RtJogRig::default_dm();
    let armed = r.jog_snapshot().0;

    // Simulate 120ms injected delay between RT TTL check (`ctx_now`) and `servo_slice_rt` (`real_now`):
    // - Receipt was ~180ms before `ctx_now` -> `frame.deadline = ctx_now + 20ms = real_now - 120ms`.
    // - At `ctx_now`, TTL check passes (`ctx_now <= frame.deadline`).
    // - At `real_now` inside `servo_slice_rt`:
    //     uncapped deadline would be `real_now + 200ms`
    //     capped deadline is `frame.deadline + 200ms = real_now + 80ms` (120ms earlier!).
    let real_now = Instant::now();
    let injected_delay = Duration::from_millis(120);
    let ctx_now = real_now - injected_delay - Duration::from_millis(20);
    let frame_deadline = ctx_now + Duration::from_millis(20);
    let capped_deadline = frame_deadline + Duration::from_millis(200);
    let uncapped_deadline = real_now + Duration::from_millis(200);
    assert!(
        capped_deadline + Duration::from_millis(100) < uncapped_deadline,
        "capped deadline must be strictly earlier than now + 200ms"
    );

    let q = r.pose_offset(0.25);
    let frame = r.build_jog_frame(&q, armed, 1, ctx_now, frame_deadline);
    assert_eq!(r.consume_at(&frame, ctx_now), Ok(()));
    assert!(r.fx.core.servo_target.is_some());

    // Immediately after consumption (well before `capped_deadline`), stepping works and emits echo.
    r.fx.core.tick_control(0.02);
    assert!(
        r.fx.core.servo_target.is_some(),
        "target must remain active before capped deadline"
    );
    assert_eq!(r.jog_snapshot().0, armed);
    let obs_active = r.fill_obs(0.02);
    assert_eq!(obs_active.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((armed, 1)));

    // Wait just past `capped_deadline`, strictly BEFORE `uncapped_deadline` (`real_now + 200ms`).
    while Instant::now() <= capped_deadline + Duration::from_millis(2) {
        std::thread::sleep(Duration::from_millis(2));
    }
    assert!(
        Instant::now() < uncapped_deadline - Duration::from_millis(40),
        "test must check release strictly before uncapped now + 200ms"
    );

    r.fx.core.tick_control(0.02);
    assert!(
        r.fx.core.servo_target.is_none(),
        "retained jog target must release once past capped deadline (frame.deadline + 200ms)"
    );
    assert_eq!(r.jog_snapshot(), (armed + 1, "MOTION_TIMEOUT".to_string()));
    assert_eq!(r.stop.current(), 0);
    assert_eq!(r.stop.applied(), 0);

    // Boundary check: if injected delay already pushed `frame.deadline + 200ms` into the past
    // (still passing TTL at `ctx_now`), target releases on the very next tick with 0 wait.
    let armed2 = r.jog_snapshot().0;
    let t2 = Instant::now();
    let ctx2 = t2 - Duration::from_millis(230);
    let dl2 = ctx2 + Duration::from_millis(20); // t2 - 210ms -> dl2 + 200ms = t2 - 10ms < t2
    let f2 = r.build_jog_frame(&q, armed2, 1, ctx2, dl2);
    assert_eq!(r.consume_at(&f2, ctx2), Ok(()));
    r.fx.core.tick_control(0.02);
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.jog_snapshot(), (armed2 + 1, "MOTION_TIMEOUT".to_string()));
}

/// T15: Mailbox replacement invariant (§2.1):
/// - Same-`armed` frames on same stream coalesce (`Submitted::Coalesced`) and newest is consumed
///   with NO abort (`jog_gen` unchanged).
/// - With an unconsumed current jog frame (`last.jog_armed == jog_gen`), policy submission returns
///   `Submitted::Busy`, non-jog servo submission returns `Submitted::Busy`, and the jog frame stays
///   and is consumed.
/// - After `jog_gen` advances, the stale jog frame in the mailbox IS replaceable (`Submitted::Coalesced`)
///   by policy and non-jog servo frames.
/// - Installing a non-jog servo target over a retained jog-tagged target advances `jog_gen`
///   (`SUPERSEDED`), and a subsequent jog frame naming the old `armed` is refused `JOG_ENDED`.
#[test]
fn t15_mailbox_coalesce_busy_stale_replace_and_non_jog_supersede() {
    let mut r = RtJogRig::default_dm();
    let armed = r.jog_snapshot().0;
    let now = r.fx.now();
    let auth = r.authority();

    // 1. Same-`armed` frames on same stream coalesce (`Submitted::Coalesced`) with no abort.
    let q1 = r.pose_offset(0.02);
    let q2 = r.pose_offset(0.05);
    let f1 = r.build_jog_frame(&q1, armed, 1, now, now + Duration::from_secs(1));
    let f2 = r.build_jog_frame(&q2, armed, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f1), Submitted::Accepted);
    assert_eq!(
        r.port.writer_mut().submit(f2),
        Submitted::Coalesced { replaced: f1.seq }
    );
    assert_eq!(r.jog_snapshot().0, armed, "same-armed coalesce must not abort");

    // 2. With unconsumed current jog frame (`f2`), policy AND non-jog servo return `Submitted::Busy`,
    //    and a different-armed jog frame also returns `Submitted::Busy`; `f2` stays and is consumed.
    let policy_q = r.pose_offset(0.09);
    let p_target = PolicyTarget {
        action_id: 77,
        stamp: PolicyStamp {
            authority: auth,
            authorization: 1,
            max_input_age: Duration::from_secs(1),
        },
        targets: &policy_q,
        input_at: now,
        vision_at: None,
        vision_frame_id: None,
    };
    assert_eq!(
        r.port.submit_policy(&p_target),
        Submitted::Busy,
        "policy submission must get Busy while current jog frame is unconsumed"
    );

    let non_jog_q = r.pose_offset(0.08);
    let mut non_jog = r.build_jog_frame(&non_jog_q, 0, 0, now, now + Duration::from_secs(1));
    non_jog.kin_hash = 0;
    assert_eq!(
        r.port.writer_mut().submit(non_jog),
        Submitted::Busy,
        "non-jog servo submission must get Busy while current jog frame is unconsumed"
    );

    let other_armed = r.build_jog_frame(&non_jog_q, armed + 5, 1, now, now + Duration::from_secs(1));
    assert_eq!(
        r.port.writer_mut().submit(other_armed),
        Submitted::Busy,
        "different-armed jog submission must get Busy while current jog frame is unconsumed"
    );
    assert_eq!(r.jog_snapshot().0, armed);

    // Step RT: `f2` (the newest coalesced jog frame) is the one consumed and echoed!
    let rep = r.fx.step();
    assert_eq!(rep.target, Some((f2.seq, Ok(()))));
    assert!((r.fx.core.servo_target.as_ref().unwrap()[0] - q2[0]).abs() < 1e-6);
    assert_eq!(r.jog_snapshot().0, armed);
    let obs = r.fill_obs(0.02);
    assert_eq!(obs.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((armed, 2)));

    // 3. After `jog_gen` advances, a stale unconsumed jog frame IS replaceable by both
    //    non-jog servo frames and policy frames.
    let q3 = r.pose_offset(0.07);
    let stale_a = r.build_jog_frame(&q3, armed, 3, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(stale_a), Submitted::Accepted);
    let armed_next = r.advance_via_abort(OffRtAbortClass::IngressRefused);
    assert_eq!(armed_next, armed + 1);

    let non_jog_replace = TargetFrame {
        kin_hash: 0,
        jog_armed: 0,
        jog_seq: 0,
        ..r.build_jog_frame(&non_jog_q, 0, 0, now, now + Duration::from_secs(1))
    };
    assert_eq!(
        r.port.writer_mut().submit(non_jog_replace),
        Submitted::Coalesced {
            replaced: stale_a.seq
        },
        "stale unconsumed jog frame must be replaceable by non-jog servo frame"
    );
    // Consume the replacement frame so the slot is clean.
    let _ = r.fx.step();

    // Now test stale jog frame replaced by a policy frame!
    let stale_b = r.build_jog_frame(&q3, armed, 4, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(stale_b), Submitted::Accepted);
    // `stale_b.jog_armed == armed != armed_next`, so policy replaces it cleanly (`Coalesced`).
    let mut p_frame = r.build_jog_frame(&policy_q, 0, 0, now, now + Duration::from_secs(1));
    p_frame.stream = policy_stream(88);
    p_frame.policy_generation = 1;
    p_frame.replaceable = false;
    p_frame.kin_hash = 0;
    assert_eq!(
        r.port.writer_mut().submit(p_frame),
        Submitted::Coalesced {
            replaced: stale_b.seq
        },
        "stale unconsumed jog frame must be replaceable by policy frame"
    );
    // Drain policy frame from mailbox (refused STREAM_NOT_AUTHORIZED because servo stream owns it).
    let _ = r.fx.step();

    // 4. Installing a non-jog servo target over a retained jog-tagged target advances `jog_gen`
    //    (`SUPERSEDED`), and a subsequent jog frame naming the old `armed` is refused `JOG_ENDED`.
    let armed_cur = r.jog_snapshot().0;
    let now = r.fx.now();
    let q_jog = r.pose_offset(0.03);
    let f_jog = r.build_jog_frame(&q_jog, armed_cur, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f_jog), Submitted::Accepted);
    assert!(matches!(r.fx.step().target, Some((_, Ok(())))));
    assert_eq!(r.jog_snapshot().0, armed_cur);

    // Install a non-jog servo target over the retained jog target.
    let q_plain = r.pose_offset(0.04);
    let mut f_plain = r.build_jog_frame(&q_plain, 0, 0, now, now + Duration::from_secs(1));
    f_plain.kin_hash = 0;
    assert_eq!(r.port.writer_mut().submit(f_plain), Submitted::Accepted);
    assert!(matches!(r.fx.step().target, Some((_, Ok(())))));
    assert_eq!(
        r.jog_snapshot(),
        (armed_cur + 1, "SUPERSEDED".to_string()),
        "non-jog servo target over retained jog target must advance jog_gen with SUPERSEDED"
    );
    assert_eq!(r.stop.current(), 0);

    // Spec F §6.3: releasing a non-jog target (or when no current-gen jog target is held)
    // MUST NOT advance `jog_gen`.
    let armed_non_jog = r.jog_snapshot().0;
    assert!(r.fx.core.servo_target.is_some());
    r.fx.core.stop_motion();
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(
        r.jog_snapshot().0,
        armed_non_jog,
        "releasing a non-jog target must not advance jog_gen"
    );

    // Subsequent jog frame naming the old `armed_cur` is refused `JOG_ENDED`.
    let stale_jog = r.build_jog_frame(&q_jog, armed_cur, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&stale_jog, now), Err("JOG_ENDED"));
}

/// Major 2: An aborted jog gesture's retained gripper target is fenced BEFORE `tick_gripper_stall`
/// runs, so zero jaw movement occurs on the next tick after abort.
#[test]
fn aborted_jog_gripper_target_is_fenced_before_tick_gripper_stall() {
    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let mut r = RtJogRig::new(cfg, None, Some(&INSPECT));
    let g = r.fx.core.config.gripper_index().unwrap();
    let (jaw_mid, dir) = {
        let gp = r.fx.core.config.gripper_policy.as_mut().unwrap();
        gp.max_close_torque_nm = Some(0.5);
        ((gp.open_rad + gp.closed_rad) * 0.5, (gp.closed_rad - gp.open_rad).signum())
    };
    r.fx.core.commanded_positions[g] = jaw_mid;
    r.fx.core.measured_positions[g] = jaw_mid;
    r.fx.core.target_positions[g] = jaw_mid;
    let jaw0 = jaw_mid;
    let armed = r.jog_snapshot().0;
    let now = r.fx.now();

    let mut q = r.fx.core.commanded_positions.clone();
    let lim = &r.fx.core.config.limits[g];
    q[g] = (jaw0 + 0.2 * dir).clamp(lim.min_position, lim.max_position);
    let frame = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&frame, now), Ok(()));

    // Settle the arm target while leaving the force-cap gripper ramp regulating on the tagged jaw.
    r.fx.core.gripper_stream_lease = Some(r.gen);
    r.fx.core.gripper_stream_target = Some(q[g]);
    r.fx.core.gripper_stalled = true;
    r.fx.core.gripper_force_capped = true;
    r.fx.core.gripper_stall_sign = dir;
    r.fx.core.gripper_cap_ramp = Some(CapRamp::from_trip(0.7, 0.1));

    // While still armed, one tick regulates the jaw forward.
    r.fx.core.tick_control(0.02);
    let jaw_after_armed = r.fx.core.commanded_positions[g];
    assert!(
        (jaw_after_armed - jaw0) * dir > 0.0,
        "armed jog gripper ramp must regulate jaw before abort"
    );

    // Abort the jog gesture via off-RT `request_abort`; on the very next tick,
    // `fence_jog_targets_rt()` -> `jog_gen_now()` runs BEFORE `tick_gripper_stall`,
    // so `gripper_stream_target` is cleared and the jaw moves 0 rad.
    assert!(r.request_abort_current(armed, OffRtAbortClass::BacklogFull));
    r.fx.core.tick_control(0.02);
    assert!(
        r.fx.core.gripper_stream_target.is_none(),
        "aborted jog gripper target must be cleared before tick_gripper_stall"
    );
    assert_eq!(
        r.fx.core.commanded_positions[g], jaw_after_armed,
        "zero jaw movement allowed after jog abort"
    );
}

/// Major 3: A zero-change jog target settles after 2 ticks (`servo_target == None`, `jog_gen`
/// unchanged), yet gesture-level inactivity tracking survives settle and advances `jog_gen`
/// with `MOTION_TIMEOUT` once past `frame.deadline + 200ms`.
#[test]
fn settled_zero_change_jog_still_times_out_after_capped_inactivity_deadline() {
    let mut r = RtJogRig::default_dm();
    let armed = r.jog_snapshot().0;

    // Receipt ~100ms in the past with `frame.deadline = real_now - 100ms` ->
    // capped inactivity deadline = `frame.deadline + 200ms = real_now + 100ms`.
    let real_now = Instant::now();
    let ctx_now = real_now - Duration::from_millis(120);
    let frame_deadline = ctx_now + Duration::from_millis(20);
    let capped_deadline = frame_deadline + Duration::from_millis(200);

    let q_same = r.fx.core.commanded_positions.clone();
    let frame = r.build_jog_frame(&q_same, armed, 1, ctx_now, frame_deadline);
    assert_eq!(r.consume_at(&frame, ctx_now), Ok(()));
    assert!(r.fx.core.servo_target.is_some());

    // 2 ticks settle the zero-change target (`servo_target == None`) without ending `jog_gen`.
    r.fx.core.tick_control(0.02);
    r.fx.core.tick_control(0.02);
    assert!(
        r.fx.core.servo_target.is_none(),
        "zero-change jog target must settle after 2 ticks"
    );
    assert_eq!(
        r.jog_snapshot().0,
        armed,
        "settling a single target must not prematurely advance jog_gen"
    );
    let obs_settled = r.fill_obs(0.04);
    assert_eq!(
        obs_settled.jog_echo.map(|e| (e.armed, e.driven_seq, e.driven_reached)),
        Some((armed, 1, true))
    );

    // Wait just past `frame.deadline + 200ms` with no further frames; next tick fires MOTION_TIMEOUT.
    while Instant::now() <= capped_deadline + Duration::from_millis(2) {
        std::thread::sleep(Duration::from_millis(2));
    }
    r.fx.core.tick_control(0.02);
    assert_eq!(
        r.jog_snapshot(),
        (armed + 1, "MOTION_TIMEOUT".to_string()),
        "settled zero-change jog must still time out past gesture inactivity deadline"
    );
}

/// Minimal scheduled Feetech driver whose `last_target_tx_sent_mask()` is test-controlled.
struct MockFeetechTxDriver {
    q: Arc<Mutex<Vec<f32>>>,
    sent_mask: Arc<AtomicU64>,
}

impl BoundedTxExt for MockFeetechTxDriver {
    fn last_target_tx_sent_mask(&self) -> u64 {
        self.sent_mask.load(Ordering::Acquire)
    }
}

impl RtDriverExt for MockFeetechTxDriver {
    fn rt_io_bounds(&self) -> RtIoBounds {
        RtIoBounds {
            unit: IoUnit::SerialTransaction,
            max_tx_per_release: 16,
            max_rx_per_release: 16,
            worst_unit_time: Duration::from_micros(500),
            axis_watchdog: None,
            stall_limit: Duration::from_millis(50),
            evidence_reads_required: 1,
            exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
        }
    }
    fn begin_release(&mut self, _io: ReleaseIo) {}
    fn supports_feetech_release_schedule(&self) -> bool { true }
    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
    }
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let n = self.q.lock().unwrap().len().min(out.len());
        out[..n].fill(TorqueEvidence::UNKNOWN);
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = (1u64 << hold.len()) - 1;
        Ok(StopOutput::Sent { mask })
    }
}

impl ArmDriver for MockFeetechTxDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            temperature_feedback: true,
            load_feedback: false,
            torque_feedback: false,
            velocity_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
        }
    }
    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> { Some(self) }
    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> { Some(self) }
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> { Some(self) }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> { Some(self) }
    fn enable_state(&self) -> EnableState { EnableState::Enabled }
    fn is_feedback_valid(&self) -> bool { true }
    fn is_enabled(&self) -> bool { true }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.q.lock().unwrap().len()]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(Instant::now()); self.q.lock().unwrap().len()]
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        Ok(self.q.lock().unwrap().iter().map(|&position| JointState {
            position,
            velocity: 0.0,
            torque: 0.0,
            temperature: 30.0,
        }).collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mask = self.sent_mask.load(Ordering::Acquire);
        let mut q = self.q.lock().unwrap();
        for (i, t) in targets.iter().enumerate() {
            if i < q.len() && (mask & (1u64 << i)) != 0 {
                q[i] = t.position;
            }
        }
        Ok(())
    }
    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> { Ok(()) }
}

/// Major 4: Scheduled Feetech `jog_echo` acceptance boundary:
/// - Odd slot does NOT advance `jog_echo`.
/// - Unpaid even slot restores `jog_echo` to the last paid `feetech_accepted_echo`.
/// - Paid even slot commits `jog_echo`, which subsequent odd/unpaid slots preserve.
#[test]
fn scheduled_feetech_jog_echo_only_commits_on_paid_even_slot() {
    let cfg = ArmConfig::from_profile_file("profiles/so_arm101.json").unwrap();
    let dof = cfg.dof;
    let all_mask = (1u64 << dof) - 1;
    let q_state = Arc::new(Mutex::new(vec![0.0f32; dof]));
    let sent_mask = Arc::new(AtomicU64::new(all_mask));
    let drv = MockFeetechTxDriver {
        q: Arc::clone(&q_state),
        sent_mask: Arc::clone(&sent_mask),
    };

    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.rt_executor_owned = true;
    core.lease_enabled = false;
    core.tick(0.02);
    let raw_drv = core.driver.take().unwrap().into_driver_recover_for_safe_hold();
    core.driver = Some(DriverSlot::exclusive(raw_drv));
    core.is_torqued = true;
    core.torque_intent = TorqueIntent::On;
    core.safety.set_torque(true).unwrap();
    core.commanded_positions.fill(0.0);
    core.measured_positions.fill(0.0);
    core.target_positions.fill(0.0);
    core.prewarm_rt_buffers();
    core.prewarm_observation_slots();
    core.bump_motion_config_revision();
    core.core.authorize_stream(TargetAuthority {
        stream: Some(servo_stream(0)),
        ..TargetAuthority::default()
    });

    let armed = core.core.hub().jog_fence().current();

    let tick_slot = |c: &mut SupervisorInner, index: u64| {
        let now = Instant::now();
        let sched = ReleaseSchedule {
            index,
            scheduled_at: now,
            cutoff: now + Duration::from_millis(18),
        };
        c.testing_tick_feetech_release(sched, &mut Instant::now);
    };
    let install_jog = |c: &mut SupervisorInner, q0: f32, jog_seq: u32| {
        let kin_hash = c.core.hub().kin_model().active_kin_hash();
        assert_ne!(kin_hash, 0);
        let now = Instant::now();
        let mut q = [0.0f32; MAX_DOF];
        q[0] = q0;
        let frame = TargetFrame {
            arm: ArmId::LOCAL,
            boot: BOOT,
            stream: servo_stream(0),
            seq: u64::from(jog_seq),
            authority: Authority {
                lease_generation: 0,
                epoch: c.safety.epoch_id(),
                stop_generation: 0,
                config_revision: c.workspace_revision,
                parent_generation: 0,
            },
            policy_generation: 0,
            input_at: now,
            vision_at: None,
            vision_frame_id: None,
            deadline: now + Duration::from_secs(1),
            dof: dof as u8,
            q,
            replaceable: true,
            kin_hash,
            jog_armed: armed,
            jog_seq,
        };
        let ctx = CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: 0,
        };
        assert_eq!(c.consume_target_frame(&frame, &ctx), Ok(()));
    };

    // Initialize Feetech baseline on idle even slot 0.
    tick_slot(&mut core, 0);
    assert!(core.current_observation().jog_echo.is_none());

    // Install jog seq = 1.
    install_jog(&mut core, 0.05, 1);

    // Odd slot (index 1) must NOT advance jog_echo even if sent_mask == all_mask.
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 1);
    assert!(
        core.current_observation().jog_echo.is_none(),
        "odd Feetech slot must not advance jog_echo"
    );

    // Unpaid even slot (index 2, sent_mask == 0) must restore jog_echo to None.
    sent_mask.store(0, Ordering::Release);
    tick_slot(&mut core, 2);
    assert!(
        core.current_observation().jog_echo.is_none(),
        "unpaid even Feetech slot must restore jog_echo to last paid echo (None)"
    );

    // Paid even slot (index 4, sent_mask == all_mask) must commit seq = 1.
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 4);
    assert_eq!(
        core.current_observation().jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "paid even Feetech slot must commit jog_echo"
    );

    // Install jog seq = 2.
    install_jog(&mut core, 0.08, 2);

    // Odd slot (index 5) must retain seq = 1 (not leak seq = 2).
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 5);
    assert_eq!(
        core.current_observation().jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "odd Feetech slot must preserve last paid echo (seq 1)"
    );

    // Unpaid even slot (index 6, partial sent_mask) must restore seq = 1.
    sent_mask.store(0b00_0111, Ordering::Release);
    tick_slot(&mut core, 6);
    assert_eq!(
        core.current_observation().jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 1)),
        "partial-tx unpaid even slot must restore jog_echo to last paid echo (seq 1)"
    );

    // Paid even slot (index 8) commits seq = 2.
    sent_mask.store(all_mask, Ordering::Release);
    tick_slot(&mut core, 8);
    assert_eq!(
        core.current_observation().jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 2)),
        "paid even slot must commit jog_echo seq 2"
    );
}

/// Major 8 + Minor 1 + un-leased abort guard:
/// - Mailbox with unconsumed `jog_seq = 2` rejects `jog_seq = 1` and `jog_seq = 2` of the same
///   `armed` with `Submitted::Busy`, leaving `jog_seq = 2` intact and consumed.
/// - `TargetPort::submit_servo` reports `"a jog target is waiting to be applied"` when blocked by
///   an active jog frame, and `"a policy target is waiting to be applied"` when blocked by policy.
/// - An un-leased caller (`lease_generation == 0`) hitting refusal in `TargetPort::submit_servo`
///   cannot abort an active lease holder's `jog_gen`.
#[test]
fn mailbox_jog_seq_monotonicity_busy_message_and_unleased_abort_guard() {
    let mut r = RtJogRig::default_dm();
    let armed = r.jog_snapshot().0;
    let now = r.fx.now();
    let auth = r.authority();

    // Minor 1 (jog pending): submit a jog frame through `TargetPort::submit_servo`, then submit
    // a non-jog servo frame on the same port -> gets jog-specific `MOTION_BUSY` message.
    let q2 = r.pose_offset(0.05);
    let q1 = r.pose_offset(0.02);
    let mut servo_stream_a = ServoStream::new();
    servo_stream_a.lease_granted(r.gen);
    let jog_msg = ServoMessage {
        sequence_id: Some(10),
        positions: &q2,
        authority: auth,
        received_at: now,
        calibration_busy: false,
        kin_hash: r.kin_hash(),
        jog_armed: armed,
        jog_seq: 1,
    };
    assert!(
        r.port.submit_servo(&mut servo_stream_a, &jog_msg).is_none(),
        "jog frame via TargetPort must be accepted"
    );
    let non_jog_msg = ServoMessage {
        sequence_id: Some(11),
        positions: &q1,
        authority: auth,
        received_at: now,
        calibration_busy: false,
        kin_hash: 0,
        jog_armed: 0,
        jog_seq: 0,
    };
    let busy_jog = r
        .port
        .submit_servo(&mut servo_stream_a, &non_jog_msg)
        .expect("must return MOTION_BUSY");
    assert_eq!(busy_jog["code"], "MOTION_BUSY", "{busy_jog}");
    assert_eq!(
        busy_jog["message"], "a jog target is waiting to be applied",
        "{busy_jog}"
    );
    // Drain the pending jog frame.
    let _ = r.fx.step();

    // Minor 1 (policy pending): non-jog servo gets policy-specific Busy message.
    let p_target = PolicyTarget {
        action_id: 91,
        stamp: PolicyStamp {
            authority: auth,
            authorization: 1,
            max_input_age: Duration::from_secs(1),
        },
        targets: &q1,
        input_at: now,
        vision_at: None,
        vision_frame_id: None,
    };
    assert_eq!(r.port.submit_policy(&p_target), Submitted::Accepted);
    let non_jog_msg2 = ServoMessage {
        sequence_id: Some(12),
        ..non_jog_msg
    };
    let busy_pol = r
        .port
        .submit_servo(&mut servo_stream_a, &non_jog_msg2)
        .expect("must return MOTION_BUSY");
    assert_eq!(busy_pol["code"], "MOTION_BUSY", "{busy_pol}");
    assert_eq!(
        busy_pol["message"], "a policy target is waiting to be applied",
        "{busy_pol}"
    );
    let _ = r.fx.step();

    // Spec F §2 / Spec C §2 (T15): mailbox no longer enforces `jog_seq` ordering; instead RT
    // consumption enforces strict monotonicity above `installed_seq` (`install(9) -> consume(8)`
    // is refused `INVALID_JOG`, advances `jog_gen`, installs no target, and keeps `driven_seq == 9`).
    r.next_seq = r.port.last_seq() + 10;
    let f9 = r.build_jog_frame(&q2, armed, 9, now, now + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f9), Submitted::Accepted);
    let rep9 = r.fx.step();
    assert_eq!(rep9.target, Some((f9.seq, Ok(()))));
    assert_eq!(
        r.fill_obs(0.02).jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 9))
    );
    let now2 = r.fx.now();
    let f8 = r.build_jog_frame(&q1, armed, 8, now2, now2 + Duration::from_secs(1));
    assert_eq!(r.port.writer_mut().submit(f8), Submitted::Accepted);
    let rep8 = r.fx.step();
    assert_eq!(rep8.target, Some((f8.seq, Err("INVALID_JOG"))));
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.jog_snapshot(), (armed + 1, "INVALID_JOG".to_string()));
    assert_eq!(
        r.fill_obs(0.04).jog_echo.map(|e| (e.armed, e.driven_seq)),
        Some((armed, 9))
    );

    // Un-leased caller (`lease_generation == 0`) cannot abort an active lease holder's `jog_gen`.
    let armed_active = r.jog_snapshot().0;
    assert_eq!(r.fx.core.current_active_lease_gen(), r.gen);
    let mut unleased_stream = ServoStream::new();
    let unleased_msg = ServoMessage {
        sequence_id: None, // forces immediate `missing_sequence_id` refusal
        positions: &q1,
        authority: Authority {
            lease_generation: 0,
            ..auth
        },
        received_at: now,
        calibration_busy: false,
        kin_hash: r.kin_hash(),
        jog_armed: armed_active,
        jog_seq: 9,
    };
    let rej = r
        .port
        .submit_servo(&mut unleased_stream, &unleased_msg)
        .expect("missing_sequence_id refusal");
    assert_eq!(rej["reason"], "missing_sequence_id", "{rej}");
    assert_eq!(
        r.jog_snapshot().0,
        armed_active,
        "un-leased submit_servo refusal must never abort active lease holder's jog_gen"
    );
}
