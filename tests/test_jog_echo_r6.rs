//! r6 self-describing jog echo tests (design-feetech-echo-r6-codex.md):
//!
//! 1. `r6_exact_batch_feetech_scheduled_odd_partial_zero_failed_and_lifecycle`:
//!    - odd slot toward target 1, even slot toward newer target 2 -> echo only on paid even slot,
//!      driven_seq == 2, positions == exact submitted batch
//!    - installed-but-unstepped target never labels the echo
//!    - nonzero partial mask on even slot leaves echo untouched and rolls back working reference
//!    - failed even write (`Deferred` / `Error`) leaves echo untouched and invalidates provenance
//!    - zero-change submission updates echo and settle + jaw-only regulation leaves last jog echo intact
//!    - lifecycle clearing on gen bump, torque off, and ownership change
//! 2. `r6_property_random_slot_sequences_echo_exact_and_monotonic`:
//!    - seeded random sequences of odd/even, paid/partial/deferred/error, new/kept/zero-change targets:
//!      published echo.positions always equals a fully submitted batch, driven_seq never decreases
//!      within a gesture, and odd/partial/failed slots never mutate echo
//! 3. `r6_so_arm101_mock_end_to_end_jog`:
//!    - live SO-ARM101 RT executor + HTTP/WS: capability available, model_rev exposed, WS jog frames
//!      produce self-describing `jog_echo` JSON `{lease_generation, armed, driven_seq, positions}`,
//!      Stop clears echo
//! 4. `r6_damiao_echo_matches_submitted_batch_and_partial_or_deferred_withholds`:
//!    - Damiao profile: full-mask `Complete` publishes echo.positions == exact submitted batch
//!      (including tracking-lead output shaping when enabled); partial `sent_mask` or `Deferred`
//!      withholds echo; verifies `size_of::<JogEcho>() <= 64` and active-slice JSON serialization
//! 5. `r6_feetech_unscheduled_echo_requires_proven_full_mask`:
//!    - Unscheduled Feetech path (`schedule: None`): full-mask submission publishes exact batch,
//!      partial mask / deferred withholds it.

#[path = "common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::ext::BoundedTxExt;
use armd::driver::rt_contract::{
    ExemptTxBound, ExemptTxClass, IoUnit, ReleaseIo, ReleaseIoUsed, ReleaseSchedule, RtDriverExt,
    RtIoBounds, StopOutput, TorqueEvidence,
};
use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget, TxBatchOutcome,
};
use armd::model::{JogEcho, JointState};
use armd::rt_core::broker::{Authority, BootId};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::ids::ArmId;
use armd::rt_core::jog_fence::OffRtAbortClass;
use armd::rt_core::mailbox::{TargetAuthority, TargetFrame, MAX_DOF};
use armd::rt_core::ops::CommitCtx;
use armd::rt_core::publish::Snapshot;
use armd::supervisor::targets::servo_stream;
use armd::supervisor_lock::DriverSlot;
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth, SupervisorInner, TorqueIntent};
use common::{controller, rpc, send};
use serde_json::json;
use tokio::net::TcpListener;

const BOOT: BootId = BootId(66);

#[derive(Debug, Clone, Copy)]
enum NextWriteMode {
    CompleteFull,
    CompletePartial(u64),
    Deferred,
    Error,
}

#[derive(Debug, Clone)]
struct RecordedBatch {
    positions: Vec<f32>,
    sent_mask: u64,
    complete: bool,
}

struct RecordingDriverState {
    q: Vec<f32>,
    mode: NextWriteMode,
    last_sent_mask: u64,
    batches: Vec<RecordedBatch>,
    scheduled: bool,
}

struct RecordingDriver {
    st: Arc<Mutex<RecordingDriverState>>,
}

impl RecordingDriver {
    fn new(q: Vec<f32>, scheduled: bool) -> (Self, Arc<Mutex<RecordingDriverState>>) {
        let st = Arc::new(Mutex::new(RecordingDriverState {
            q,
            mode: NextWriteMode::CompleteFull,
            last_sent_mask: 0,
            batches: Vec::new(),
            scheduled,
        }));
        (Self { st: Arc::clone(&st) }, st)
    }
}

impl BoundedTxExt for RecordingDriver {
    fn last_target_tx_sent_mask(&self) -> u64 {
        self.st.lock().unwrap().last_sent_mask
    }
}

impl RtDriverExt for RecordingDriver {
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
    fn begin_release(&mut self, _io: ReleaseIo) {
        self.st.lock().unwrap().last_sent_mask = 0;
    }
    fn supports_feetech_release_schedule(&self) -> bool {
        self.st.lock().unwrap().scheduled
    }
    fn end_release(&mut self) -> ReleaseIoUsed {
        ReleaseIoUsed { rx: 0, tx: 0, rx_drained: true }
    }
    fn torque_evidence_into(&self, out: &mut [TorqueEvidence]) -> usize {
        let n = self.st.lock().unwrap().q.len().min(out.len());
        out[..n].fill(TorqueEvidence::UNKNOWN);
        n
    }
    fn write_stop_hold(&mut self, hold: &[JointTarget]) -> Result<StopOutput, ArmDriverError> {
        let mask = (1u64 << hold.len()) - 1;
        Ok(StopOutput::Sent { mask })
    }
}

impl ArmDriver for RecordingDriver {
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
    fn tx_ext(&self) -> Option<&dyn BoundedTxExt> {
        Some(self)
    }
    fn tx_ext_mut(&mut self) -> Option<&mut dyn BoundedTxExt> {
        Some(self)
    }
    fn rt_ext(&self) -> Option<&dyn RtDriverExt> {
        if self.st.lock().unwrap().scheduled {
            Some(self)
        } else {
            None
        }
    }
    fn rt_ext_mut(&mut self) -> Option<&mut dyn RtDriverExt> {
        if self.st.lock().unwrap().scheduled {
            Some(self)
        } else {
            None
        }
    }
    fn enable_state(&self) -> EnableState {
        EnableState::Enabled
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn is_enabled(&self) -> bool {
        true
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        vec![Some(Duration::ZERO); self.st.lock().unwrap().q.len()]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(Instant::now()); self.st.lock().unwrap().q.len()]
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let q = self.st.lock().unwrap().q.clone();
        Ok(q.into_iter()
            .map(|position| JointState {
                position,
                velocity: 0.0,
                torque: 0.0,
                temperature: 25.0,
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        match self.write_joint_targets_bounded(targets)? {
            TxBatchOutcome::Complete => Ok(()),
            _ => Err(ArmDriverError::Transport(armd::transport::TransportError::WouldBlock)),
        }
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        let mut st = self.st.lock().unwrap();
        let full_mask = (1u64 << targets.len()) - 1;
        let positions: Vec<f32> = targets.iter().map(|t| t.position).collect();
        match st.mode {
            NextWriteMode::CompleteFull => {
                st.last_sent_mask = full_mask;
                st.q.copy_from_slice(&positions);
                st.batches.push(RecordedBatch {
                    positions,
                    sent_mask: full_mask,
                    complete: true,
                });
                Ok(TxBatchOutcome::Complete)
            }
            NextWriteMode::CompletePartial(mask) => {
                st.last_sent_mask = mask;
                st.batches.push(RecordedBatch {
                    positions,
                    sent_mask: mask,
                    complete: true,
                });
                Ok(TxBatchOutcome::Complete)
            }
            NextWriteMode::Deferred => {
                st.last_sent_mask = 0;
                st.batches.push(RecordedBatch {
                    positions,
                    sent_mask: 0,
                    complete: false,
                });
                Ok(TxBatchOutcome::Deferred { pending: 1 })
            }
            NextWriteMode::Error => {
                st.last_sent_mask = 0;
                st.batches.push(RecordedBatch {
                    positions,
                    sent_mask: 0,
                    complete: false,
                });
                Err(ArmDriverError::Transport(
                    armd::transport::TransportError::Timeout,
                ))
            }
        }
    }
    fn set_torque(&mut self, _enabled: bool) -> Result<(), ArmDriverError> {
        Ok(())
    }
}

fn so101_cfg() -> ArmConfig {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    let mut cfg = ArmConfig::from_profile_file(path).expect("load profiles/so_arm101.json");
    cfg.lease_timeout_ms = 600_000;
    cfg
}

fn setup_feetech_core(
    cfg: ArmConfig,
    scheduled: bool,
) -> (SupervisorInner, Arc<Mutex<RecordingDriverState>>, u64) {
    let dof = cfg.dof;
    let init_q = vec![0.0f32; dof];
    let (drv, drv_st) = RecordingDriver::new(init_q.clone(), scheduled);
    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.rt_executor_owned = true;
    core.lease_enabled = false;
    core.tick(0.02);
    let raw = core
        .driver
        .take()
        .unwrap()
        .into_driver_recover_for_safe_hold();
    core.driver = Some(DriverSlot::exclusive(raw));
    core.is_torqued = true;
    core.torque_intent = TorqueIntent::On;
    core.safety.set_torque(true).unwrap();
    core.commanded_positions = init_q.clone();
    core.measured_positions = init_q.clone();
    core.target_positions = init_q;
    core.prewarm_rt_buffers();
    core.prewarm_observation_slots();
    core.bump_motion_config_revision();
    let hash = core.core.hub().kin_model().active_kin_hash();
    assert_ne!(hash, 0, "Feetech active_kin_hash must be non-zero");
    core.core.hub().kin_model().set_hash_for_test(hash);
    core.core.authorize_stream(TargetAuthority {
        stream: Some(servo_stream(0)),
        ..TargetAuthority::default()
    });
    (core, drv_st, hash)
}

fn build_jog_frame(
    core: &SupervisorInner,
    hash: u64,
    armed: u64,
    jog_seq: u32,
    server_seq: u64,
    pos: &[f32],
    now: Instant,
) -> TargetFrame {
    let mut q = [0.0f32; MAX_DOF];
    q[..pos.len()].copy_from_slice(pos);
    TargetFrame {
        arm: ArmId::LOCAL,
        boot: BOOT,
        stream: servo_stream(0),
        seq: server_seq,
        authority: Authority {
            lease_generation: 0,
            epoch: core.safety.epoch_id(),
            stop_generation: core.current_observation().stop_generation,
            config_revision: core.workspace_revision,
            parent_generation: 0,
        },
        policy_generation: 0,
        input_at: now,
        vision_at: None,
        vision_frame_id: None,
        deadline: now + Duration::from_secs(5),
        dof: pos.len() as u8,
        q,
        replaceable: true,
        kin_hash: hash,
        jog_armed: armed,
        jog_seq,
    }
}

fn tick_feetech_slot(core: &mut SupervisorInner, index: u64) {
    let now = Instant::now();
    let sched = ReleaseSchedule {
        index,
        scheduled_at: now,
        cutoff: now + Duration::from_millis(18),
    };
    core.testing_tick_feetech_release(sched, &mut Instant::now);
}

#[test]
fn r6_exact_batch_feetech_scheduled_odd_partial_zero_failed_and_lifecycle() {
    let cfg = so101_cfg();
    let dof = cfg.dof;
    let all_mask = (1u64 << dof) - 1;
    let (mut core, drv_st, _hash0) = setup_feetech_core(cfg, true);

    // Slot 0 (even, idle): establishes baseline and 40 ms scheduled served_period hash.
    tick_feetech_slot(&mut core, 0);
    let hash = core.core.hub().kin_model().active_kin_hash();
    assert_ne!(hash, 0);
    core.core.hub().kin_model().set_hash_for_test(hash);
    let armed = core.current_observation().jog_gen;
    assert!(core.current_observation().jog_echo.is_none());

    let mut srv_seq = 1u64;
    let ctx_now = |c: &SupervisorInner| {
        let now = Instant::now();
        CommitCtx {
            arm: ArmId::LOCAL,
            boot: BOOT,
            now,
            stop_generation: c.current_observation().stop_generation,
        }
    };

    // 1. Odd slot toward target seq 1, even slot toward newer target seq 2:
    //    odd slot must NOT publish; even slot publishes driven_seq == 2 with exact batch.
    let mut q1 = vec![0.0f32; dof];
    q1[0] = 0.12;
    let ctx1 = ctx_now(&core);
    let f1 = build_jog_frame(&core, hash, armed, 1, srv_seq, &q1, ctx1.now);
    srv_seq += 1;
    core.consume_target_frame(&f1, &ctx1).unwrap();
    tick_feetech_slot(&mut core, 1); // odd slot
    assert!(
        core.current_observation().jog_echo.is_none(),
        "odd slot toward seq 1 must never publish jog_echo"
    );

    let mut q2 = vec![0.0f32; dof];
    q2[0] = 0.22;
    q2[1] = 0.08;
    let ctx2 = ctx_now(&core);
    let f2 = build_jog_frame(&core, hash, armed, 2, srv_seq, &q2, ctx2.now);
    srv_seq += 1;
    core.consume_target_frame(&f2, &ctx2).unwrap();
    // Installed seq 2 but not stepped yet: echo must still be None (never labeled by install alone).
    assert!(
        core.current_observation().jog_echo.is_none(),
        "installing seq 2 before stepping must not label jog_echo"
    );
    tick_feetech_slot(&mut core, 2); // even slot (paid full mask)
    let batch2 = drv_st
        .lock()
        .unwrap()
        .batches
        .last()
        .expect("slot 2 submitted batch")
        .clone();
    assert_eq!(batch2.sent_mask, all_mask);
    let obs2 = core.current_observation();
    let echo2 = obs2.jog_echo.expect("paid even slot 2 must publish jog_echo");
    assert_eq!((echo2.armed, echo2.driven_seq), (armed, 2));
    assert_eq!(
        echo2.positions(),
        batch2.positions.as_slice(),
        "echo.positions must equal the exact submitted batch"
    );

    // 2. Nonzero partial mask on even slot: echo stays at echo2, working ref rolls back.
    let mut q3 = batch2.positions.clone();
    q3[0] += 0.15;
    let ctx3 = ctx_now(&core);
    let f3 = build_jog_frame(&core, hash, armed, 3, srv_seq, &q3, ctx3.now);
    srv_seq += 1;
    core.consume_target_frame(&f3, &ctx3).unwrap();
    // Install seq 3 without stepping: echo still at 2.
    assert_eq!(core.current_observation().jog_echo, Some(echo2));
    tick_feetech_slot(&mut core, 3); // odd slot steps toward 3
    assert_eq!(core.current_observation().jog_echo, Some(echo2));
    drv_st.lock().unwrap().mode = NextWriteMode::CompletePartial(all_mask & !(1u64 << 2));
    tick_feetech_slot(&mut core, 4); // even slot with nonzero partial mask
    let obs4 = core.current_observation();
    assert_eq!(
        obs4.jog_echo,
        Some(echo2),
        "nonzero partial mask on even slot must leave jog_echo untouched"
    );
    assert_eq!(
        obs4.commanded_positions, batch2.positions,
        "partial mask even slot must roll back working reference to baseline"
    );

    // 3. Failed even writes (`Deferred` and zero-mask `Complete`): echo stays at echo2.
    let mut q4 = batch2.positions.clone();
    q4[0] += 0.10;
    let ctx4 = ctx_now(&core);
    let f4 = build_jog_frame(&core, hash, armed, 4, srv_seq, &q4, ctx4.now);
    srv_seq += 1;
    core.consume_target_frame(&f4, &ctx4).unwrap();
    tick_feetech_slot(&mut core, 5); // odd slot
    drv_st.lock().unwrap().mode = NextWriteMode::Deferred;
    tick_feetech_slot(&mut core, 6); // failed even write (Deferred)
    assert_eq!(
        core.current_observation().jog_echo,
        Some(echo2),
        "Deferred even write must leave jog_echo untouched"
    );
    tick_feetech_slot(&mut core, 7); // odd slot
    drv_st.lock().unwrap().mode = NextWriteMode::CompletePartial(0);
    tick_feetech_slot(&mut core, 8); // failed even write (zero-mask Complete)
    assert_eq!(
        core.current_observation().jog_echo,
        Some(echo2),
        "zero-mask even write must leave jog_echo untouched"
    );

    // Subsequent paid full-mask even write publishes seq 4 with exact submitted batch.
    drv_st.lock().unwrap().mode = NextWriteMode::CompleteFull;
    tick_feetech_slot(&mut core, 9);
    tick_feetech_slot(&mut core, 10);
    let batch10 = drv_st.lock().unwrap().batches.last().unwrap().clone();
    let echo10 = core.current_observation().jog_echo.expect("paid slot 10 echo");
    assert_eq!((echo10.armed, echo10.driven_seq), (armed, 4));
    assert_eq!(echo10.positions(), batch10.positions.as_slice());

    // 4. Zero-change submission + settle + jaw-only regulation leaves last jog echo intact.
    // Bring velocities to zero first by submitting current positions.
    let mut slot = 11u64;
    let q_hold = core.commanded_positions.clone();
    let ctx5 = ctx_now(&core);
    let f5 = build_jog_frame(&core, hash, armed, 5, srv_seq, &q_hold, ctx5.now);
    srv_seq += 1;
    core.consume_target_frame(&f5, &ctx5).unwrap();
    // Run pairs until settled (velocity -> 0 and servo_target cleared via finish_servo_reference).
    for _ in 0..20 {
        tick_feetech_slot(&mut core, slot);
        slot += 1;
        tick_feetech_slot(&mut core, slot);
        slot += 1;
        if core.servo_target.is_none() {
            break;
        }
    }
    assert!(core.servo_target.is_none(), "zero-change target must settle cleanly");
    assert_eq!(
        core.current_observation().jog_gen,
        armed,
        "normal settle must keep active jog_gen"
    );
    let settled_echo = core.current_observation().jog_echo.expect("zero-change echo");
    assert_eq!((settled_echo.armed, settled_echo.driven_seq), (armed, 5));
    let settled_batch = drv_st.lock().unwrap().batches.last().unwrap().clone();
    assert_eq!(settled_echo.positions(), settled_batch.positions.as_slice());

    // Now run jaw-only regulation after settle: `gripper_stream_target` is Some, `servo_target` is None.
    let g = core.config.gripper_index().expect("so_arm101 gripper index");
    core.gripper_stream_target = Some((core.commanded_positions[g] + 0.05).clamp(-0.1, 1.5));
    let batches_before_jaw = drv_st.lock().unwrap().batches.len();
    tick_feetech_slot(&mut core, slot);
    slot += 1;
    tick_feetech_slot(&mut core, slot);
    slot += 1;
    assert!(
        drv_st.lock().unwrap().batches.len() > batches_before_jaw,
        "jaw-only regulation must still submit even-slot bus batch"
    );
    assert_eq!(
        core.current_observation().jog_echo,
        Some(settled_echo),
        "jaw-only regulation after settle must leave the last jog echo intact"
    );
    core.gripper_stream_target = None;

    // 5a. Lifecycle clearing: gen bump (off-RT abort).
    assert!(core
        .core
        .hub()
        .jog_fence()
        .request_abort(0, armed, OffRtAbortClass::BacklogFull));
    let _ = core.publish_at(1.0, 100, false);
    let obs_after_bump = core.current_observation();
    assert!(obs_after_bump.jog_gen > armed);
    assert!(
        obs_after_bump.jog_echo.is_none(),
        "gen bump must clear jog_echo"
    );

    // Re-arm at new gen, submit one paid even slot.
    let armed2 = obs_after_bump.jog_gen;
    let q_re = core.commanded_positions.clone();
    let ctx6 = ctx_now(&core);
    let f6 = build_jog_frame(&core, hash, armed2, 1, srv_seq, &q_re, ctx6.now);
    srv_seq += 1;
    core.consume_target_frame(&f6, &ctx6).unwrap();
    tick_feetech_slot(&mut core, slot);
    slot += 1;
    tick_feetech_slot(&mut core, slot);
    slot += 1;
    assert!(core.current_observation().jog_echo.is_some());

    // 5b. Lifecycle clearing: torque off (and stays None after re-enabling torque).
    core.is_torqued = false;
    core.torque_intent = TorqueIntent::Off;
    core.safety.set_torque(false).unwrap();
    let _ = core.publish_at(1.1, 101, false);
    assert!(
        core.current_observation().jog_echo.is_none(),
        "torque off must clear jog_echo"
    );
    core.is_torqued = true;
    core.torque_intent = TorqueIntent::On;
    core.safety.set_torque(true).unwrap();
    let _ = core.publish_at(1.2, 102, false);
    assert!(
        core.current_observation().jog_echo.is_none(),
        "re-enabling torque must not resurrect pre-torque-off jog_echo"
    );

    // Re-submit paid even slot at current gen.
    let armed3 = core.current_observation().jog_gen;
    let ctx7 = ctx_now(&core);
    let f7 = build_jog_frame(&core, hash, armed3, 2, srv_seq, &q_re, ctx7.now);
    core.consume_target_frame(&f7, &ctx7).unwrap();
    tick_feetech_slot(&mut core, slot);
    slot += 1;
    tick_feetech_slot(&mut core, slot);
    assert!(core.current_observation().jog_echo.is_some());

    // 5c. Lifecycle clearing: ownership change (`rt_executor_owned: true -> false`).
    core.rt_executor_owned = false;
    let _ = core.publish_at(1.3, 103, false);
    let obs_owner = core.current_observation();
    assert_eq!(obs_owner.jog_cause.code.as_str(), "OWNER_CHANGE");
    assert!(
        obs_owner.jog_echo.is_none(),
        "ownership change must clear jog_echo"
    );

    // 5d. Hard transport error latches BusLoss fault and clears jog_echo.
    let (mut err_core, err_drv_st, _err_h0) = setup_feetech_core(so101_cfg(), true);
    tick_feetech_slot(&mut err_core, 0);
    let err_hash = err_core.core.hub().kin_model().active_kin_hash();
    err_core.core.hub().kin_model().set_hash_for_test(err_hash);
    let err_armed = err_core.current_observation().jog_gen;
    let err_ctx = ctx_now(&err_core);
    let err_f1 = build_jog_frame(&err_core, err_hash, err_armed, 1, 1, &vec![0.0f32; dof], err_ctx.now);
    err_core.consume_target_frame(&err_f1, &err_ctx).unwrap();
    tick_feetech_slot(&mut err_core, 1);
    tick_feetech_slot(&mut err_core, 2);
    assert!(err_core.current_observation().jog_echo.is_some());
    let mut err_q2 = vec![0.0f32; dof];
    err_q2[0] = 0.05;
    let err_ctx2 = ctx_now(&err_core);
    let err_f2 = build_jog_frame(&err_core, err_hash, err_armed, 2, 2, &err_q2, err_ctx2.now);
    err_core.consume_target_frame(&err_f2, &err_ctx2).unwrap();
    tick_feetech_slot(&mut err_core, 3);
    err_drv_st.lock().unwrap().mode = NextWriteMode::Error;
    tick_feetech_slot(&mut err_core, 4);
    let err_obs = err_core.current_observation();
    assert!(err_obs.jog_gen > err_armed, "hard TX error fault must advance jog_gen");
    assert!(err_obs.jog_echo.is_none(), "hard TX error fault must clear jog_echo");
}

struct SplitMix64(u64);
impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
}

#[test]
fn r6_property_random_slot_sequences_echo_exact_and_monotonic() {
    let cfg = so101_cfg();
    let dof = cfg.dof;
    let all_mask = (1u64 << dof) - 1;

    for seed in 1u64..=16 {
        let mut rng = SplitMix64(seed.wrapping_mul(0x517c_c1b7_2722_0a95));
        let (mut core, drv_st, _hash0) = setup_feetech_core(cfg.clone(), true);
        tick_feetech_slot(&mut core, 0);
        let hash = core.core.hub().kin_model().active_kin_hash();
        assert_ne!(hash, 0);
        core.core.hub().kin_model().set_hash_for_test(hash);
        let armed = core.current_observation().jog_gen;

        let mut jog_seq = 0u32;
        let mut srv_seq = 1u64;
        let mut prev_echo: Option<JogEcho> = None;
        let mut prev_driven_seq = 0u32;
        let mut full_batches: Vec<Vec<f32>> = Vec::new();
        let mut paid_count = 0usize;

        for slot_idx in 1u64..=60 {
            // Randomly install a new valid jog target (within 0.20 rad of current commanded).
            let action = rng.next() % 5;
            if action < 3 || jog_seq == 0 {
                jog_seq += 1;
                let mut q = core.commanded_positions.clone();
                if action != 2 {
                    // non-zero nudge inside limits and < 0.35 rad dirty-jump threshold
                    let delta = ((rng.next() % 11) as f32 - 5.0) * 0.015;
                    let j = (rng.next() as usize) % (dof - 1);
                    let lim = &core.config.limits[j];
                    q[j] = (q[j] + delta).clamp(lim.min_position + 0.05, lim.max_position - 0.05);
                }
                let now = Instant::now();
                let f = build_jog_frame(&core, hash, armed, jog_seq, srv_seq, &q, now);
                srv_seq += 1;
                let ctx = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now, stop_generation: 0 };
                core.consume_target_frame(&f, &ctx).unwrap();
            }

            let is_even = slot_idx % 2 == 0;
            let write_mode = match rng.next() % 5 {
                0 | 1 => NextWriteMode::CompleteFull,
                2 => {
                    let drop_bit = (rng.next() as usize) % dof;
                    NextWriteMode::CompletePartial(all_mask & !(1u64 << drop_bit))
                }
                3 => NextWriteMode::CompletePartial(0),
                _ => NextWriteMode::Deferred,
            };
            drv_st.lock().unwrap().mode = write_mode;
            let batches_before = drv_st.lock().unwrap().batches.len();

            tick_feetech_slot(&mut core, slot_idx);

            let new_batches: Vec<RecordedBatch> = drv_st.lock().unwrap().batches[batches_before..].to_vec();
            let mut slot_paid_batch = None;
            for b in &new_batches {
                if b.complete && (b.sent_mask & all_mask) == all_mask {
                    full_batches.push(b.positions.clone());
                    slot_paid_batch = Some(b.positions.clone());
                    paid_count += 1;
                }
            }

            let obs = core.current_observation();
            assert_eq!(obs.jog_gen, armed, "seed {seed} slot {slot_idx}: gesture stayed active");

            if let Some(e) = obs.jog_echo {
                assert_eq!(e.armed, armed);
                assert_eq!(e.positions().len(), dof);
                assert!(e.positions().iter().all(|x| x.is_finite()));
                assert!(
                    e.driven_seq >= prev_driven_seq,
                    "seed {seed} slot {slot_idx}: driven_seq regressed {} < {}",
                    e.driven_seq,
                    prev_driven_seq
                );
                assert!(
                    e.driven_seq <= jog_seq,
                    "seed {seed} slot {slot_idx}: driven_seq {} > installed {}",
                    e.driven_seq,
                    jog_seq
                );
                assert!(
                    full_batches.iter().any(|b| b.as_slice() == e.positions()),
                    "seed {seed} slot {slot_idx}: echo.positions {:?} not in fully submitted batches",
                    e.positions()
                );
                prev_driven_seq = e.driven_seq;
            }

            if !is_even || slot_paid_batch.is_none() {
                assert_eq!(
                    obs.jog_echo, prev_echo,
                    "seed {seed} slot {slot_idx}: odd/partial/failed slot mutated jog_echo"
                );
            } else if let Some(paid_pos) = slot_paid_batch {
                if let Some(e) = obs.jog_echo {
                    if Some(e) != prev_echo {
                        assert_eq!(
                            e.positions(),
                            paid_pos.as_slice(),
                            "seed {seed} slot {slot_idx}: updated echo must match this slot's paid batch"
                        );
                    }
                }
            }
            prev_echo = obs.jog_echo;
        }
        assert!(paid_count >= 5, "seed {seed} must exercise paid slots");
    }
}

async fn wait_snap<F>(sup: &Arc<ArmSupervisor>, timeout: Duration, pred: F) -> Arc<Snapshot>
where
    F: Fn(&Snapshot) -> bool,
{
    let dl = Instant::now() + timeout;
    loop {
        if let Some(s) = sup.hub().latest() {
            if pred(&s) {
                return s;
            }
        }
        assert!(Instant::now() < dl, "timed out waiting for snapshot");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn r6_so_arm101_mock_end_to_end_jog() {
    let cfg = so101_cfg();
    let dof = cfg.dof;
    let sup = Arc::new(ArmSupervisor::new(cfg));
    let handle = sup
        .start_executor(ExecutorConfig::for_tests(Duration::from_millis(10)))
        .await
        .expect("start SO-ARM101 RT executor");
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let router = create_router(sup.clone(), OperatorAuth::disabled());
    tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });

    let s_model = wait_snap(&sup, Duration::from_secs(5), |s| s.obs.model_rev.is_some()).await;
    let model_rev = s_model.obs.model_rev.unwrap().as_str().to_string();

    // Verify GET /api/v1/kinematics/model exposes the self-tested model for SO-ARM101.
    let resp = reqwest::get(format!("http://{addr}/api/v1/kinematics/model"))
        .await
        .unwrap();
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body: serde_json::Value = resp.json().await.unwrap();
    assert_eq!(body["self_test"]["ok"], true, "{body}");
    assert_ne!(body["wasm_jog"]["reason"], "feetech_unsupported", "{body}");
    assert!(
        body["wasm_jog"]["available"] == true || body["wasm_jog"]["reason"] == "no_artifact",
        "{body}"
    );
    assert_eq!(body["model_rev"].as_str(), Some(model_rev.as_str()));

    let (mut ws, gen) = controller(addr).await;
    let s_leased = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.owner.lease_generation == gen
    })
    .await;
    let ack = rpc(
        &mut ws,
        gen,
        s_leased.obs.epoch_id,
        "/api/v1/torque",
        json!({"enable": true}),
    )
    .await;
    assert_eq!(ack["type"], "command_ack", "{ack}");

    let s0 = wait_snap(&sup, Duration::from_secs(3), |s| s.obs.is_torqued).await;
    let armed = s0.obs.jog_gen;
    let sg = s0.obs.stop_generation;
    let ep = s0.obs.epoch_id;
    let start_q = s0.obs.commanded_positions.clone();

    // Send 3 monotonic jog frames without sequence_id (matching B2 wire format).
    let mut prev_seq = 0u32;
    for step in 1u32..=3 {
        let mut q = start_q.clone();
        q[0] += 0.03 * step as f32;
        send(
            &mut ws,
            json!({
                "type": "servo",
                "client_id": "test_controller",
                "generation": gen,
                "epoch_id": ep,
                "model_rev": model_rev,
                "jog": { "armed": armed, "stop_generation": sg, "seq": step },
                "positions": q,
            }),
        )
        .await;
        let s = wait_snap(&sup, Duration::from_secs(2), |s| {
            s.obs.jog_echo.is_some_and(|e| {
                e.lease_generation == gen && e.armed == armed && e.driven_seq >= step
            })
        })
        .await;
        let e = s.obs.jog_echo.unwrap();
        assert!(e.driven_seq >= prev_seq);
        prev_seq = e.driven_seq;
        assert_eq!(e.positions().len(), dof);
        assert!(e.positions().iter().all(|x| x.is_finite()));
        let wire = serde_json::to_value(&e).unwrap();
        let obj = wire.as_object().unwrap();
        assert_eq!(obj.len(), 4, "wire JogEcho must have exactly 4 keys: {wire}");
        assert!(!obj.contains_key("driven_reached"), "driven_reached must be absent: {wire}");
        assert_eq!(obj["positions"].as_array().unwrap().len(), dof);
    }

    // Stop clears jog_echo and advances jog_gen.
    let stop_ack = rpc(&mut ws, gen, ep, "/api/v1/motion/stop", json!({})).await;
    assert_eq!(stop_ack["type"], "command_ack", "{stop_ack}");
    let s_stopped = wait_snap(&sup, Duration::from_secs(2), |s| {
        s.obs.jog_gen > armed && s.obs.jog_echo.is_none()
    })
    .await;
    assert!(s_stopped.obs.stop_generation > sg);
    assert!(s_stopped.obs.jog_echo.is_none());

    tokio::task::spawn_blocking(move || handle.stop_and_join())
        .await
        .unwrap();
}

#[test]
fn r6_damiao_echo_matches_submitted_batch_and_partial_or_deferred_withholds() {
    assert!(
        core::mem::size_of::<JogEcho>() <= 64,
        "JogEcho inline size {} exceeds 64 bytes",
        core::mem::size_of::<JogEcho>()
    );

    let cfg = ArmConfig {
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    let dof = cfg.dof;
    assert_eq!(dof, 7);
    let all_mask = (1u64 << dof) - 1;
    let pose = vec![0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];
    let (drv, drv_st) = RecordingDriver::new(pose.clone(), false);
    let mut core = SupervisorInner::new(cfg).with_driver(Box::new(drv));
    core.rt_executor_owned = true;
    core.lease_enabled = false;
    core.tick(0.02);
    let raw = core
        .driver
        .take()
        .unwrap()
        .into_driver_recover_for_safe_hold();
    core.driver = Some(DriverSlot::exclusive(raw));
    core.is_torqued = true;
    core.torque_intent = TorqueIntent::On;
    core.safety.set_torque(true).unwrap();
    core.commanded_positions = pose.clone();
    core.measured_positions = pose.clone();
    core.target_positions = pose.clone();
    core.bump_motion_config_revision();
    let hash = core.core.hub().kin_model().active_kin_hash();
    assert_ne!(hash, 0);
    core.core.hub().kin_model().set_hash_for_test(hash);
    core.core.authorize_stream(TargetAuthority {
        stream: Some(servo_stream(0)),
        ..TargetAuthority::default()
    });

    let armed = core.current_observation().jog_gen;
    let now = Instant::now();
    let ctx = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now, stop_generation: 0 };

    // 1. Full-mask Complete -> echo.positions == exact submitted Damiao batch.
    let mut q1 = pose.clone();
    q1[0] += 0.06;
    let f1 = build_jog_frame(&core, hash, armed, 1, 1, &q1, now);
    core.consume_target_frame(&f1, &ctx).unwrap();
    drv_st.lock().unwrap().mode = NextWriteMode::CompleteFull;
    core.tick_control(0.02);
    let batch1 = drv_st.lock().unwrap().batches.last().unwrap().clone();
    let echo1 = core.current_observation().jog_echo.expect("DM full-mask echo");
    assert_eq!((echo1.armed, echo1.driven_seq), (armed, 1));
    assert_eq!(echo1.positions(), batch1.positions.as_slice());
    let json1 = serde_json::to_value(&echo1).unwrap();
    assert_eq!(json1["positions"].as_array().unwrap().len(), 7);
    let back: JogEcho = serde_json::from_value(json1).unwrap();
    assert_eq!(back, echo1);

    // 2. Partial mask (e.g. J7 bit missing) -> echo must NOT update.
    let mut q2 = batch1.positions.clone();
    q2[0] += 0.06;
    let f2 = build_jog_frame(&core, hash, armed, 2, 2, &q2, now);
    core.consume_target_frame(&f2, &ctx).unwrap();
    drv_st.lock().unwrap().mode = NextWriteMode::CompletePartial(all_mask & !(1u64 << 6));
    core.tick_control(0.02);
    assert_eq!(
        core.current_observation().jog_echo,
        Some(echo1),
        "DM partial mask (missing J7) must withhold echo update"
    );

    // 3. Deferred write -> echo must NOT update.
    let mut q3 = batch1.positions.clone();
    q3[0] += 0.08;
    let f3 = build_jog_frame(&core, hash, armed, 3, 3, &q3, now);
    core.consume_target_frame(&f3, &ctx).unwrap();
    drv_st.lock().unwrap().mode = NextWriteMode::Deferred;
    core.tick_control(0.02);
    assert_eq!(
        core.current_observation().jog_echo,
        Some(echo1),
        "DM Deferred write must withhold echo update"
    );

    // 4. Subsequent full-mask Complete updates echo to driven_seq == 3 and exact submitted batch.
    drv_st.lock().unwrap().mode = NextWriteMode::CompleteFull;
    core.tick_control(0.02);
    let batch4 = drv_st.lock().unwrap().batches.last().unwrap().clone();
    let echo4 = core.current_observation().jog_echo.expect("DM recovered echo");
    assert_eq!((echo4.armed, echo4.driven_seq), (armed, 3));
    assert_eq!(echo4.positions(), batch4.positions.as_slice());
}

#[test]
fn r6_feetech_unscheduled_echo_requires_proven_full_mask() {
    let cfg = so101_cfg();
    let dof = cfg.dof;
    let all_mask = (1u64 << dof) - 1;
    let (mut core, drv_st, hash) = setup_feetech_core(cfg, false);

    let armed = core.current_observation().jog_gen;
    let now = Instant::now();
    let ctx = CommitCtx { arm: ArmId::LOCAL, boot: BOOT, now, stop_generation: 0 };

    // Partial mask -> no echo.
    let mut q1 = vec![0.0f32; dof];
    q1[0] = 0.05;
    let f1 = build_jog_frame(&core, hash, armed, 1, 1, &q1, now);
    core.consume_target_frame(&f1, &ctx).unwrap();
    drv_st.lock().unwrap().mode = NextWriteMode::CompletePartial(all_mask & !(1u64 << 1));
    core.tick_control(0.02);
    assert!(
        core.current_observation().jog_echo.is_none(),
        "unscheduled Feetech partial mask must not publish jog_echo"
    );

    // Full mask -> publishes echo matching exact submitted batch.
    drv_st.lock().unwrap().mode = NextWriteMode::CompleteFull;
    core.tick_control(0.02);
    let batch = drv_st.lock().unwrap().batches.last().unwrap().clone();
    let echo = core
        .current_observation()
        .jog_echo
        .expect("unscheduled Feetech full mask must publish jog_echo");
    assert_eq!((echo.armed, echo.driven_seq), (armed, 1));
    assert_eq!(echo.positions(), batch.positions.as_slice());

    // Keep unused atomic warning away if needed.
    let _ = AtomicU64::new(0).load(Ordering::Relaxed);
}
