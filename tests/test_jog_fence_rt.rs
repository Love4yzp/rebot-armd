//! RT / mailbox / property / observation tests for the `jog_gen` gesture fence
//! (wasm-jog-spec §2.1, §3.3, §5 A6: T4, T5, T6, T10, T14, T15).

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, ArmObservation, JointState, KeepoutBox, MotionLimitReason};
use armd::power::predict_static_holding_current_a;
use armd::rt_core::broker::{Authority, BootId, Broker, Capacities};
use armd::rt_core::config_iface::ConfigDomain;
use armd::rt_core::ids::ArmId;
use armd::rt_core::jog_fence::{JogCauseCode, JogFence};
use armd::rt_core::mailbox::{PolicyValidityBounds, Submitted, TargetFrame, MAX_DOF};
use armd::rt_core::ops::{CommitCtx, PlanSlot, ReleaseFixture};
use armd::rt_core::urgent::StopRequests;
use armd::supervisor::targets::{
    policy_stream, servo_stream, PolicyStamp, PolicyTarget, ServoStream, TargetPort,
};
use armd::SupervisorInner;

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
        tw.set_jog_fence(fx.core.core.hub().jog_fence().clone());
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

    fn jog_snapshot(&self) -> (u64, JogCauseCode) {
        self.fx.core.core.hub().jog_fence().snapshot()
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
             want_cause: JogCauseCode,
             expect_action_running: bool| {
                let (gen_before, _) = r.jog_snapshot();
                let sg_before = r.stop.current();
                let applied_before = r.stop.applied();
                let err = r.consume_at(frame, now).unwrap_err();
                assert_eq!(err, want_code, "expected RT refusal {want_code}");
                assert_eq!(
                    r.jog_snapshot(),
                    (gen_before + 1, want_cause),
                    "refusal {want_code} must advance jog_gen by 1 with {want_cause:?}"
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
        check_refusal_keeps_action(
            &mut r,
            &expired,
            "DEADLINE_EXPIRED",
            JogCauseCode::DeadlineExpired,
            true,
        );

        // 2. CONFIG_BUSY
        assert!(r.fx.core.core.config_mut().begin_reconcile(ConfigDomain::Workspace, 0));
        let armed = r.jog_snapshot().0;
        let cfg_busy = r.build_jog_frame(&valid_q, armed, 2, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(
            &mut r,
            &cfg_busy,
            "CONFIG_BUSY",
            JogCauseCode::ConfigBusy,
            true,
        );
        assert!(r.fx.core.core.config_mut().finish_reconcile(ConfigDomain::Workspace));

        // 3. MODEL_STALE
        let armed = r.jog_snapshot().0;
        let mut stale = r.build_jog_frame(&valid_q, armed, 3, now, now + Duration::from_secs(1));
        stale.kin_hash ^= 1;
        check_refusal_keeps_action(
            &mut r,
            &stale,
            "MODEL_STALE",
            JogCauseCode::ModelStale,
            true,
        );

        // 4. CALIBRATION_BUSY
        r.fx.core.calibration_busy = true;
        let armed = r.jog_snapshot().0;
        let cal_busy = r.build_jog_frame(&valid_q, armed, 4, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(
            &mut r,
            &cal_busy,
            "CALIBRATION_BUSY",
            JogCauseCode::CalibrationBusy,
            true,
        );
        r.fx.core.calibration_busy = false;

        // 5. MOTION_BUSY (while quintic trajectory is running)
        let armed = r.jog_snapshot().0;
        let motion_busy = r.build_jog_frame(&valid_q, armed, 5, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(
            &mut r,
            &motion_busy,
            "MOTION_BUSY",
            JogCauseCode::MotionBusy,
            true,
        );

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
        check_refusal_keeps_action(
            &mut r,
            &oob,
            "SOFT_LIMIT_EXCEEDED",
            JogCauseCode::JointLimit,
            false,
        );

        // 7. WORKSPACE_VIOLATION
        let armed = r.jog_snapshot().0;
        let ws_frame = r.build_jog_frame(&q_mid, armed, 7, now, now + Duration::from_secs(1));
        check_refusal_keeps_action(
            &mut r,
            &ws_frame,
            "WORKSPACE_VIOLATION",
            JogCauseCode::WorkspaceViolation,
            false,
        );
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
        assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::MotionTimeout));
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
        assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::DirtyJump));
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
        assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::BlockedHold));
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
        assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::KeepoutHold));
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
        assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::StaticLoadHold));
        assert_eq!(r.stop.current(), 0);
        assert_eq!(r.stop.applied(), 0);
    }
}

/// T5:
/// - Property test (>= 500 deterministic seeded steps): `jog_abort(a, code)` with `a != current`
///   NEVER changes `jog_gen` or `jog_cause`.
/// - Interleaved with Stop + re-arm at `new_armed`: late `jog_abort(old_armed, ...)` does NOT
///   disturb `jog_gen == new_armed`, and the re-armed gesture's frames continue to be consumed
///   and stepped.
#[test]
fn t5_jog_abort_property_and_interleaved_stop_rearm() {
    // Part A: 600-step deterministic seeded property test on `JogFence`.
    let fence = JogFence::new();
    let codes = [
        JogCauseCode::Stop,
        JogCauseCode::Epoch,
        JogCauseCode::Lease,
        JogCauseCode::MotionTimeout,
        JogCauseCode::DirtyJump,
        JogCauseCode::BlockedHold,
        JogCauseCode::KeepoutHold,
        JogCauseCode::StaticLoadHold,
        JogCauseCode::Superseded,
        JogCauseCode::ModelStale,
        JogCauseCode::BacklogFull,
        JogCauseCode::InvalidJog,
        JogCauseCode::MotionBusy,
        JogCauseCode::ConfigBusy,
        JogCauseCode::DeadlineExpired,
        JogCauseCode::JointLimit,
        JogCauseCode::WorkspaceViolation,
        JogCauseCode::JogEnded,
    ];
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
        let before = fence.snapshot();
        let cur = before.0;
        let r = next_rand();
        let code = codes[(r as usize) % codes.len()];
        match step % 5 {
            0..=2 => {
                // Non-matching `a != cur`: 0, older, future, out-of-range high bits, u64::MAX.
                let bad_a = match (r >> 8) % 5 {
                    0 => 0,
                    1 => cur.saturating_sub(1),
                    2 => cur + 1 + ((r >> 16) % 7),
                    3 => (1u64 << 56) | cur,
                    _ => u64::MAX,
                };
                assert_ne!(bad_a, cur);
                assert_eq!(fence.abort(bad_a, code), Err(cur));
                assert_eq!(
                    fence.snapshot(),
                    before,
                    "step {step}: abort({bad_a}) mutated fence from {before:?}"
                );
                non_matching_aborts += 1;
            }
            3 => {
                assert_eq!(fence.abort(cur, code), Ok(cur + 1));
                assert_eq!(fence.snapshot(), (cur + 1, code));
                matching_aborts += 1;
            }
            _ => {
                assert_eq!(fence.advance(code), cur + 1);
                assert_eq!(fence.snapshot(), (cur + 1, code));
                advances += 1;
            }
        }
    }
    assert!(non_matching_aborts >= 350 && matching_aborts >= 100 && advances >= 100);

    // Part B: Interleaved with Stop + re-arm on full RT rig.
    let mut r = RtJogRig::default_dm();
    let old_armed = r.jog_snapshot().0;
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
    assert_eq!(new_cause, JogCauseCode::Stop);

    // Re-arm gesture 2 at `new_armed` with `stop_generation == 1`.
    let now = r.fx.now();
    let q2 = r.pose_offset(0.06);
    let f2 = r.build_jog_frame(&q2, new_armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&f2, now), Ok(()));
    r.fx.core.tick_control(0.02);
    let obs2 = r.fill_obs(0.04);
    assert_eq!(obs2.jog_echo.map(|e| (e.armed, e.driven_seq)), Some((new_armed, 1)));

    // Late aborts from `old_armed` (both direct and via stale RT consumption refusal) MUST NOT
    // disturb `jog_gen == new_armed` or `jog_cause`.
    assert_eq!(r.fence().abort(old_armed, JogCauseCode::BacklogFull), Err(new_armed));
    assert_eq!(r.fence().abort(old_armed, JogCauseCode::ModelStale), Err(new_armed));
    let stale_frame = r.build_jog_frame(&q1, old_armed, 99, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&stale_frame, now), Err("JOG_ENDED"));
    assert_eq!(r.jog_snapshot(), (new_armed, JogCauseCode::Stop));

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

/// T6: Off-RT `stops.request()` pending BEFORE RT applies the stop:
/// - Observation `stop_generation` still reports `stops.applied()` (0).
/// - A jog frame carrying `stop_generation = 0` is refused `STOPPED` at RT consumption
///   (`CommitCtx.stop_generation == stops.current() == 1`) BEFORE RT applies the stop.
#[test]
fn t6_pending_off_rt_stop_request_refuses_frames_before_rt_applies() {
    let mut r = RtJogRig::default_dm();
    let obs0 = r.fill_obs(0.0);
    assert_eq!(obs0.stop_generation, 0);
    assert_eq!(r.stop.current(), 0);
    assert_eq!(r.stop.applied(), 0);

    let armed = r.jog_snapshot().0;
    let now = r.fx.now();
    let q = r.pose_offset(0.04);
    // Frame built with `stop_generation == 0` BEFORE the off-RT stop request.
    let frame = r.build_jog_frame(&q, armed, 1, now, now + Duration::from_secs(1));
    assert_eq!(frame.authority.stop_generation, 0);

    // Off-RT stop request advances `stops.current()` to 1 while `stops.applied()` stays 0.
    assert_eq!(r.stop.request(), 1);
    assert_eq!(r.stop.current(), 1);
    assert_eq!(r.stop.applied(), 0);

    // Observation still reports applied stop generation (0).
    let obs_pending = r.fill_obs(0.02);
    assert_eq!(
        obs_pending.stop_generation, 0,
        "observation stop_generation must report stops.applied() while stop is pending"
    );

    // RT consumption sees `CommitCtx.stop_generation == stops.current() == 1` and refuses STOPPED
    // BEFORE RT calls `apply_pending_stop`.
    let err = r.consume_at(&frame, now).unwrap_err();
    assert_eq!(err, "STOPPED");
    assert_eq!(r.stop.applied(), 0, "stop was not applied yet");
    assert!(r.fx.core.servo_target.is_none());
    assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::Stop));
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
    let armed_drop_first = r.fence().advance(JogCauseCode::Stop);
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
    let armed_none = r.fence().advance(JogCauseCode::Stop);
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
/// delay elapses before `servo_slice_rt`, `servo_target_inactivity_deadline` is capped at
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
    assert_eq!(r.jog_snapshot(), (armed + 1, JogCauseCode::MotionTimeout));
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
    assert_eq!(r.jog_snapshot(), (armed2 + 1, JogCauseCode::MotionTimeout));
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
    let armed_next = r.fence().advance(JogCauseCode::ModelStale);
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
        (armed_cur + 1, JogCauseCode::Superseded),
        "non-jog servo target over retained jog target must advance jog_gen with SUPERSEDED"
    );
    assert_eq!(r.stop.current(), 0);

    // Subsequent jog frame naming the old `armed_cur` is refused `JOG_ENDED`.
    let stale_jog = r.build_jog_frame(&q_jog, armed_cur, 2, now, now + Duration::from_secs(1));
    assert_eq!(r.consume_at(&stale_jog, now), Err("JOG_ENDED"));
}
