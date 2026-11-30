//! In-process driver feedback for a release through the actual supervisor tracking path.
use super::{counted, max_z_and_reach_at, Fixture};
use armd::chain::bench_timing::measure_release;
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::{ArmConfig, JointState, KeepoutBox};
use armd::rt_core::broker::{BootId, Broker, Capacities, ClientId, RequestId, Submit};
use armd::rt_core::ops::{Checkpoint, CoreOps, PlanSlot, ReleaseFixture, ReleaseReport};
use armd::rt_core::requests::motion::{
    prepare_motion, stage_jog, MotionPlanSnapshot, MotionRequest,
};
use armd::safety::{BoundedFaultReason, FaultCode, SafetyLogEvent};
use armd::tracking::{JointTrackingConfig, TrackingHistoryState};
use armd::SupervisorInner;
use std::sync::atomic::{AtomicU32, AtomicU8, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// A driver whose feedback follows the last target, without allocating on the hot calls.
struct EchoDriver {
    dof: usize,
    q: Vec<f32>,
    v: Vec<f32>,
    enabled: bool,
    rx_at: Vec<Option<Instant>>,
    seqs: Vec<u64>,
    drift: Arc<AtomicU32>,
}

impl EchoDriver {
    fn new(q: &[f32], drift: Arc<AtomicU32>) -> Self {
        let dof = q.len();
        Self {
            dof,
            q: q.to_vec(),
            v: vec![0.0; dof],
            enabled: false,
            rx_at: vec![None; dof],
            seqs: vec![0; dof],
            drift,
        }
    }
}

impl ArmDriver for EchoDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn is_feedback_valid(&self) -> bool {
        true
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        self.rx_at.iter().map(|t| t.map(|t| t.elapsed())).collect()
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        self.seqs.clone()
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        self.rx_at.clone()
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(self.dof);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let now = Instant::now();
        self.q[0] += f32::from_bits(self.drift.swap(0, Ordering::Relaxed));
        out.clear();
        for i in 0..self.dof {
            out.push(JointState {
                position: self.q[i],
                velocity: self.v[i],
                torque: 0.0,
                temperature: 30.0,
            });
            self.rx_at[i] = Some(now);
            self.seqs[i] += 1;
        }
        Ok(())
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.extend(self.rx_at.iter().map(|t| t.map(|t| t.elapsed())));
    }
    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        self.rx_at.len() == dof
            && self
                .rx_at
                .iter()
                .all(|t| t.is_some_and(|t| t.elapsed() <= max_age))
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.extend(
            self.rx_at
                .iter()
                .map(|t| t.map(|t| t.elapsed().as_millis() as u64)),
        );
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.extend_from_slice(&self.seqs);
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.extend_from_slice(&self.rx_at);
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (i, t) in targets.iter().enumerate().take(self.dof) {
            self.q[i] = t.position;
            self.v[i] = t.velocity.unwrap_or(0.0);
        }
        Ok(())
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        self.enabled = enable;
        Ok(())
    }
}

pub(super) struct Prepared {
    release: ReleaseFixture<SupervisorInner>,
    _broker: Broker<PlanSlot>,
    request: RequestId,
    checkpoint: Arc<AtomicU8>,
}

pub(super) struct Sample {
    pub report: ReleaseReport,
    pub primary_refused_budget: bool,
    pub braking_refused_budget: bool,
    pub raw_cells: usize,
    pub cells: usize,
    pub sweeps: usize,
    pub stop: bool,
    pub elapsed_us: f64,
    pub non_sweep_us: f64,
    pub phase_us: [f64; 3],
    pub allocs: usize,
    pub frees: usize,
}

impl Prepared {
    pub(super) fn new(fixture: &Fixture, keepout: bool) -> Self {
        let mut cfg = ArmConfig::rebot_dm();
        cfg.collision = None;
        cfg.power_budget = None;
        cfg.torque_guard = None;
        let mut tracking = JointTrackingConfig::rebot_dm();
        tracking.enabled = true;
        cfg.joint_tracking = Some(tracking);
        cfg.tcp_offset = [0.0; 3];
        let mut workspace = fixture.ws.clone();
        let reach_limit = workspace.max_reach_m.as_mut().expect("reach slot");
        if keepout {
            // Keep the same slot count and put an actual box on the tangential yaw path.
            // A shallow contact within the 0.1 mm tolerance makes even small steps subdivide.
            *reach_limit = 2.0;
            if workspace.keepout_boxes.is_empty() {
                // Use 14 geometries × 8 slots instead of 16 × 7 at the 119-slot size.
                workspace
                    .check_points_end_m
                    .truncate(workspace.check_points_end_m.len() - 2);
            }
            let (top, _) =
                max_z_and_reach_at(&fixture.model, &workspace, &fixture.cam, &fixture.q_in_a);
            let near_box = KeepoutBox {
                name: "tangent_yaw".into(),
                min_m: [-1.0, -1.0, (top - 0.00009) as f32],
                max_m: [1.0, 1.0, 1.0],
            };
            if let Some(first) = workspace.keepout_boxes.first_mut() {
                *first = near_box;
            } else {
                workspace.keepout_boxes.push(near_box);
            }
        } else {
            // Tighten the tangential reach clearance from 0.20 mm to 0.05 mm.
            *reach_limit -= 0.00015;
        }
        cfg.camera_mount = fixture.cam.clone();
        cfg.arm_model = fixture.model.clone();
        cfg.base_check_points_end_m
            .clone_from(&workspace.check_points_end_m);
        cfg.workspace = Some(workspace);
        cfg.permanent_tool_check_points_end_m.clear();
        cfg.transient_payload_check_points_end_m.clear();
        let drift = Arc::new(AtomicU32::new(0));
        let mut owner = SupervisorInner::new(cfg)
            .with_driver(Box::new(EchoDriver::new(&fixture.q_in_a, drift.clone())));
        owner.lease_enabled = false;
        owner.rt_executor_owned = true;
        owner.prewarm_rt_buffers();
        owner.safety.set_deferred_logging(true);
        owner.tick(0.02);
        let stamp = owner.current_admission_stamp();
        owner
            .check_admission(stamp)
            .and_then(SupervisorInner::enable_torque)
            .unwrap();
        let boot = BootId::fresh();
        let (mut release, mut broker, _, _) = ReleaseFixture::new(
            owner,
            boot,
            Capacities {
                commands: 1,
                plans: 1,
                replies: 2,
            },
        );
        for _ in 0..4 {
            release.step();
        }
        let core = &mut release.core;
        assert_eq!(core.rt_workspace_caps().total_slots, fixture.expected_slots);
        let snapshot = MotionPlanSnapshot::from_supervisor(core);
        let mut target = core.commanded_positions.clone();
        target[0] += 0.0001;
        let plan = prepare_motion(&snapshot, &MotionRequest::jog(target, Some(0.4), None))
            .expect("prepare grazing fixture's jog");
        // Seed a previously issued leading output and its velocity. The new jog's active
        // tracking continuation grazes the active constraint, and the braking candidate still moves.
        let mut issued = core.commanded_positions.clone();
        issued[0] -= 0.01;
        let mut velocity = vec![0.0; core.config.dof];
        velocity[0] = -0.35;
        core.tracking.last_nominal = Some((
            core.commanded_positions.clone(),
            core.commanded_velocities.clone(),
        ));
        core.tracking.last_issued_positions = Some(issued);
        core.tracking.last_issued_velocities = Some(velocity);
        core.tracking.history_state = TrackingHistoryState::Issued;
        let ctx = release.ctx(release.now());
        let write = |slot: &mut PlanSlot| stage_jog(slot, &plan.slot);
        let request = broker
            .submit(
                ClientId(0),
                1,
                release.core.authority(&ctx),
                release.now() + Duration::from_secs(5),
                Submit::Install(&write),
            )
            .unwrap();
        // The next feedback sample differs from the certificate's measured start, so Step 3
        // spends its real live-bridge cell.
        drift.store(0.00001_f32.to_bits(), Ordering::Relaxed);
        let checkpoint = Arc::new(AtomicU8::new(0));
        let record = checkpoint.clone();
        release.on_checkpoint(move |point| {
            let index = match point {
                Checkpoint::BeforeCommit => 1,
                Checkpoint::BeforeTarget => 2,
                Checkpoint::BeforeOutput => 3,
            };
            record.store(index, Ordering::Relaxed);
        });
        Self {
            release,
            _broker: broker,
            request,
            checkpoint,
        }
    }

    pub(super) fn sample(&mut self) -> Sample {
        let clock = self.release.clock().clone();
        let mut at = [None; 3];
        let ((report, timing), allocs, frees) = counted(|| {
            measure_release(|| {
                self.release.step_with_clock(|| {
                    let phase = self.checkpoint.swap(0, Ordering::Relaxed);
                    if phase > 0 {
                        at[usize::from(phase - 1)] = Some(Instant::now());
                    }
                    clock.now()
                })
            })
        });
        let micros = |begin: Instant, end: Instant| (end - begin).as_secs_f64() * 1e6;
        assert_eq!(timing.non_sweep + timing.sweep, timing.end - timing.start);
        assert!(!timing.sweep.is_zero(), "adaptive sweep was timed");
        let core = &mut self.release.core;
        let mut primary_refused_budget = false;
        while let Some(event) = core.safety.pop_log_event() {
            let SafetyLogEvent::Fault {
                reason: BoundedFaultReason::Other(reason),
                code,
                ..
            } = event
            else {
                continue;
            };
            primary_refused_budget |= code == FaultCode::Other
                && reason.as_str()
                    == "Joint tracking output rejected: sweep_budget (tracking_lead)";
        }
        let braking_refused_budget = core.safety.has_latched_fault_code(FaultCode::ServoNoBrake)
            && core.workspace_violation.as_ref().is_some_and(|detail| {
                detail.constraint_id.as_deref() == Some("sweep_budget")
                    && detail.violation_phase.as_deref() == Some("tracking_fallback")
            });
        let at = at.map(|checkpoint| checkpoint.expect("release checkpoint observed"));
        Sample {
            report,
            primary_refused_budget,
            braking_refused_budget,
            raw_cells: core.release_raw_cert_cells_used(),
            cells: core.release_cert_cells_used(),
            sweeps: core.tracking.last_tick_sweep_evals,
            stop: core.tracking.holding_fallback_pose,
            elapsed_us: micros(timing.start, timing.end),
            non_sweep_us: timing.non_sweep.as_secs_f64() * 1e6,
            phase_us: [
                micros(at[0], at[1]),
                micros(at[1], at[2]),
                micros(at[2], timing.end),
            ],
            allocs,
            frees,
        }
    }

    pub(super) fn installed(&self, sample: &Sample) -> bool {
        matches!(sample.report.command, Some((id, Ok(_))) if id == self.request)
    }
}
