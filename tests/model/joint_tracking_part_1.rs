#[path = "../common/mod.rs"]
mod common;

use std::sync::{Arc, Mutex};
use std::time::Duration;

use armd::collision::CollisionPolicy;
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointMode, JointModeExt, JointTarget};
use armd::model::{ArmConfig, JointState, KeepoutBox, MotionLimitReason};
use armd::motion::{plan_cartesian, GripperCommand, GripperRequest, Speed};
use armd::recording::RecordFrame;
use armd::replay::{plan_frames, ReplayRequest};
use armd::torque_guard::TorqueGuardPolicy;
use armd::tracking::{JointTrackingConfig, JointTrackingJoint, TrackingStrategy};
use armd::{
    ArmObservation, FaultCode, SafetyState, StopPolicy, SupervisorInner, TrajectoryPlanner,
};
use common::INSPECT;

const DT: f64 = 0.02;

/// First-order lag + controllable fault/contact/staleness test driver.
#[derive(Clone)]
struct TrackingTestState {
    dof: usize,
    q: Vec<f32>,
    v: Vec<f32>,
    tau: Vec<f32>,
    enabled: EnableState,
    /// Per-joint first-order time constant tau_s (`dq/dt = (q_out - q) / tau_s`);
    /// 0.0 means instant follow (q = q_out).
    tau_s: Vec<f32>,
    /// Optional pinned position per joint (joint cannot move from this position).
    pinned: Vec<Option<f32>>,
    /// Optional forced measured torque per joint.
    forced_torque: Vec<Option<f32>>,
    /// Optional rigid gripper block `(block_rad, stiffness_nm_per_rad)` on `gripper_idx`.
    gripper_block: Option<(usize, f32, f32)>,
    /// Reported feedback age per joint.
    feedback_age: Duration,
    /// Every frame written via `write_joint_targets`.
    written: Vec<Vec<JointTarget>>,
    /// Include gravity model torque in reported torques when 6+ DOF arm.
    include_gravity_torque: bool,
    /// When true, the next `write_joint_targets` call fails with a bus error (auto-clears).
    fail_next_write: bool,
    /// When `Some(k)`, the next `write_joint_targets` applies joints `0..k` to the plant,
    /// records the partial prefix in `partial_written`, and fails on joint `k` (auto-clears).
    fail_write_at_joint: Option<usize>,
    /// Prefixes actually transmitted before a partial write failure.
    partial_written: Vec<Vec<JointTarget>>,
    /// Current per-joint mode as last confirmed by `set_joint_modes`.
    modes: Vec<JointMode>,
    /// Recorded `(modes, hold_targets)` pairs from every `set_joint_modes` call.
    mode_hold_frames: Vec<(Vec<JointMode>, Vec<JointTarget>)>,
    /// When true, the next `set_joint_modes` call fails (auto-clears).
    fail_mode_switch: bool,
    /// Reported `DriverCapabilities::velocity_feedback` (default true).
    velocity_feedback: bool,
    /// Last `set_strict_mode_handover` value received.
    strict_mode_handover: Option<bool>,
    /// Reported per-joint feedback receive instants (`ArmDriver::feedback_instants`); when
    /// None they are derived from the reported ages.
    feedback_instants: Option<Vec<std::time::Instant>>,
}

impl TrackingTestState {
    fn new(q0: &[f32], tau_s: Vec<f32>) -> Self {
        let dof = q0.len();
        Self {
            dof,
            q: q0.to_vec(),
            v: vec![0.0; dof],
            tau: vec![0.0; dof],
            enabled: EnableState::Disabled,
            tau_s,
            pinned: vec![None; dof],
            forced_torque: vec![None; dof],
            gripper_block: None,
            feedback_age: Duration::ZERO,
            written: Vec::new(),
            include_gravity_torque: true,
            fail_next_write: false,
            fail_write_at_joint: None,
            partial_written: Vec::new(),
            modes: vec![JointMode::Position; dof],
            mode_hold_frames: Vec::new(),
            fail_mode_switch: false,
            velocity_feedback: true,
            strict_mode_handover: None,
            feedback_instants: None,
        }
    }
}

#[derive(Clone)]
struct TrackingTestDriver(Arc<Mutex<TrackingTestState>>);

impl TrackingTestDriver {
    fn new(q0: &[f32], tau_s: Vec<f32>) -> Self {
        Self(Arc::new(Mutex::new(TrackingTestState::new(q0, tau_s))))
    }
    fn with<R>(&self, f: impl FnOnce(&mut TrackingTestState) -> R) -> R {
        f(&mut self.0.lock().unwrap())
    }
}

impl ArmDriver for TrackingTestDriver {
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: self.0.lock().unwrap().velocity_feedback,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }
    fn enable_state(&self) -> EnableState {
        self.0.lock().unwrap().enabled
    }
    fn is_feedback_valid(&self) -> bool {
        self.0.lock().unwrap().feedback_age <= Duration::from_millis(250)
    }
    fn is_enabled(&self) -> bool {
        self.0.lock().unwrap().enabled == EnableState::Enabled
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let s = self.0.lock().unwrap();
        vec![Some(s.feedback_age); s.dof]
    }
    fn fresh_joint_positions_into(
        &self,
        joints: &[usize],
        max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        let s = self.0.lock().unwrap();
        if s.feedback_age > max_age || out.len() < joints.len() {
            return false;
        }
        for (slot, &j) in out.iter_mut().zip(joints.iter()) {
            let Some(&p) = s.q.get(j) else {
                return false;
            };
            if !p.is_finite() {
                return false;
            }
            *slot = p;
        }
        true
    }
    fn feedback_instants(&self) -> Vec<Option<std::time::Instant>> {
        if let Some(instants) = self.0.lock().unwrap().feedback_instants.clone() {
            return instants.into_iter().map(Some).collect();
        }
        let now = std::time::Instant::now();
        self.feedback_ages().into_iter().map(|a| a.and_then(|a| now.checked_sub(a))).collect()
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let s = self.0.lock().unwrap();
        let g = if s.include_gravity_torque && s.dof >= 6 {
            let mut q6 = [0.0_f32; 6];
            q6.copy_from_slice(&s.q[..6]);
            armd::compute_gravity_torques(&q6).ok()
        } else {
            None
        };
        Ok((0..s.dof)
            .map(|i| {
                let model_tau = if let Some(forced) = s.forced_torque[i] {
                    forced
                } else {
                    let grav = g.as_ref().and_then(|gt| gt.get(i).copied()).unwrap_or(0.0);
                    grav + s.tau[i]
                };
                JointState {
                    position: s.q[i],
                    velocity: s.v[i],
                    torque: model_tau,
                    temperature: 30.0,
                }
            })
            .collect())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut s = self.0.lock().unwrap();
        if s.fail_next_write {
            s.fail_next_write = false;
            return Err(ArmDriverError::Protocol("simulated write failure".into()));
        }
        let fail_at = s.fail_write_at_joint.take();
        let limit = fail_at.map_or(s.dof, |k| k.min(s.dof));
        if fail_at.is_some() {
            s.partial_written.push(targets[..limit.min(targets.len())].to_vec());
        } else {
            s.written.push(targets.to_vec());
        }
        if s.enabled != EnableState::Enabled {
            return if let Some(k) = fail_at {
                Err(ArmDriverError::Protocol(format!("simulated partial write failure at joint {}", k + 1)))
            } else {
                Ok(())
            };
        }
        for (i, t) in targets.iter().enumerate().take(limit) {
            if let Some(pin) = s.pinned[i] {
                s.q[i] = pin;
                s.v[i] = 0.0;
                continue;
            }
            let tau_i = s.tau_s[i];
            let (mut q_next, mut v_next) = if tau_i > 1e-6 {
                // Exact integration of dq/dt = (q_out - q) / tau_i over DT with ZOH q_out.
                let alpha = 1.0 - (-DT / f64::from(tau_i)).exp();
                let qn = f64::from(s.q[i]) + (f64::from(t.position) - f64::from(s.q[i])) * alpha;
                let vn = (f64::from(t.position) - qn) / f64::from(tau_i);
                (qn as f32, vn as f32)
            } else {
                let vn = ((f64::from(t.position) - f64::from(s.q[i])) / DT) as f32;
                (t.position, vn)
            };

            if let Some((g_idx, block, stiffness)) = s.gripper_block {
                if i == g_idx {
                    if q_next >= block {
                        q_next = block;
                        v_next = 0.0;
                        s.tau[i] = (stiffness * (t.position - block)).max(0.0);
                    } else {
                        s.tau[i] = if v_next.abs() > 0.05 { 0.40 * v_next.signum() } else { 0.0 };
                    }
                }
            }
            s.q[i] = q_next;
            s.v[i] = v_next;
        }
        if let Some(k) = fail_at {
            return Err(ArmDriverError::Protocol(format!("simulated partial write failure at joint {}", k + 1)));
        }
        Ok(())
    }
    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        let mut s = self.0.lock().unwrap();
        s.enabled = if enabled { EnableState::Enabled } else { EnableState::Disabled };
        if !enabled {
            s.v.fill(0.0);
        }
        Ok(())
    }
    armd::ext_accessors!(joint_mode);
}
impl armd::driver::JointModeExt for TrackingTestDriver {
    fn supports_mit_mode_switch(&self) -> bool { true }
    fn set_strict_mode_handover(&mut self, strict: bool) { self.0.lock().unwrap().strict_mode_handover = Some(strict); }
    fn set_joint_modes(&mut self, modes: &[JointMode], hold: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut s = self.0.lock().unwrap();
        if s.fail_mode_switch {
            s.fail_mode_switch = false;
            return Err(ArmDriverError::HardwareFault("simulated mode-switch failure".into()));
        }
        s.modes = modes.to_vec();
        s.mode_hold_frames.push((modes.to_vec(), hold.to_vec()));
        // Honour the mode-switch hold frame immediately on the plant when torqued.
        if s.enabled == EnableState::Enabled {
            for (i, t) in hold.iter().enumerate().take(s.dof) {
                if let Some(pin) = s.pinned[i] {
                    s.q[i] = pin;
                    s.v[i] = 0.0;
                    continue;
                }
                let tau_i = s.tau_s[i];
                if tau_i > 1e-6 {
                    let alpha = 1.0 - (-DT / f64::from(tau_i)).exp();
                    let qn = f64::from(s.q[i]) + (f64::from(t.position) - f64::from(s.q[i])) * alpha;
                    let vn = (f64::from(t.position) - qn) / f64::from(tau_i);
                    s.q[i] = qn as f32;
                    s.v[i] = vn as f32;
                } else {
                    s.q[i] = t.position;
                    s.v[i] = 0.0;
                }
            }
        }
        Ok(())
    }
}

fn rig_at(config: ArmConfig, q0: &[f32], tau_s: Vec<f32>) -> (SupervisorInner, TrackingTestDriver) {
    let drv = TrackingTestDriver::new(q0, tau_s);
    let mut inner = SupervisorInner::new(config).with_driver(Box::new(drv.clone()));
    inner.lease_enabled = false;
    inner.commanded_positions = q0.to_vec();
    inner.measured_positions = q0.to_vec();
    inner.target_positions = q0.to_vec();
    inner.tick(DT);
    { let __s = inner.current_admission_stamp(); inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::enable_torque(__a)) }.unwrap();
    inner.tick(DT);
    assert!(inner.safety.state().is_operational(), "{:?}", inner.safety.state());
    (inner, drv)
}

fn lead_config(enabled: bool, lag_j1: f32) -> JointTrackingConfig {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = enabled;
    jt.joints[0].strategy = TrackingStrategy::PositionLead;
    jt.joints[0].lag_s = lag_j1;
    jt
}

/// Bit-exact comparison of two `JointTarget` vectors.
fn assert_targets_bit_eq(a: &[Vec<JointTarget>], b: &[Vec<JointTarget>], label: &str) {
    assert_eq!(a.len(), b.len(), "{label}: frame count mismatch");
    for (k, (fa, fb)) in a.iter().zip(b).enumerate() {
        assert_eq!(fa.len(), fb.len(), "{label}: tick {k} dof mismatch");
        for (j, (ta, tb)) in fa.iter().zip(fb).enumerate() {
            assert_eq!(ta.position.to_bits(), tb.position.to_bits(), "{label}: tick {k} joint {j} position");
            assert_eq!(ta.velocity.map(f32::to_bits), tb.velocity.map(f32::to_bits), "{label}: tick {k} joint {j} velocity");
            assert_eq!(ta.torque.map(f32::to_bits), tb.torque.map(f32::to_bits), "{label}: tick {k} joint {j} torque");
            assert_eq!(ta.kp.map(f32::to_bits), tb.kp.map(f32::to_bits), "{label}: tick {k} joint {j} kp");
            assert_eq!(ta.kd.map(f32::to_bits), tb.kd.map(f32::to_bits), "{label}: tick {k} joint {j} kd");
        }
    }
}

/// Compare observation fields (ignoring wall-clock `timestamp` and `since_ms`).
fn assert_obs_equiv(a: &[ArmObservation], b: &[ArmObservation], label: &str) {
    assert_eq!(a.len(), b.len(), "{label}: obs count mismatch");
    let bits_vec = |v: &[f32]| -> Vec<u32> { v.iter().map(|x| x.to_bits()).collect() };
    for (k, (oa, ob)) in a.iter().zip(b).enumerate() {
        assert_eq!(bits_vec(&oa.positions), bits_vec(&ob.positions), "{label}: tick {k} positions");
        assert_eq!(bits_vec(&oa.velocities), bits_vec(&ob.velocities), "{label}: tick {k} velocities");
        assert_eq!(bits_vec(&oa.torques), bits_vec(&ob.torques), "{label}: tick {k} torques");
        assert_eq!(bits_vec(&oa.commanded_positions), bits_vec(&ob.commanded_positions), "{label}: tick {k} commanded");
        assert_eq!(oa.is_torqued, ob.is_torqued, "{label}: tick {k} is_torqued");
        assert_eq!(oa.safety_state, ob.safety_state, "{label}: tick {k} safety_state");
        assert_eq!(oa.fault, ob.fault, "{label}: tick {k} fault");
        assert_eq!(oa.gripper, ob.gripper, "{label}: tick {k} gripper");
        assert_eq!(
            oa.motion_limit.as_ref().map(|m| (m.reason, m.joint)),
            ob.motion_limit.as_ref().map(|m| (m.reason, m.joint)),
            "{label}: tick {k} motion_limit"
        );
    }
}

/// Phase 1 Test 1: With tracking missing or `enabled=false`, frames and observations
/// must be bit-identical across quintic, path, replay, stream, braking, park and jaw contact.
#[test]
fn tracking_off_wire_equivalence() {
    let run_scenario_with = |joint_tracking: Option<JointTrackingConfig>, mit_record: bool| -> (Vec<Vec<JointTarget>>, Vec<ArmObservation>) {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            joint_tracking,
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -4.0];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.25, 0.25, 0.25, 0.10, 0.05, 0.05, 0.15]);
        if mit_record {
            // Phase 2: an MIT qualification record in the calibration changes nothing while MIT is not requested
            inner.set_calibration(Some(armd::calibration::CalibrationFile { mit_qualification: serde_json::to_value(mit_record_fixture()).ok(), ..Default::default() }));
        }
        // m1: with tracking absent or disabled, output history must stay empty after enable/tick.
        assert!(inner.tracking.last_issued_positions.is_none(), "history must stay empty when tracking is off");
        assert!(inner.tracking.last_issued_velocities.is_none(), "velocity history must stay empty when tracking is off");
        let mut obs_log = Vec::new();
        let mut step = |inner: &mut SupervisorInner, n: usize| {
            for _ in 0..n {
                obs_log.push(inner.tick(DT));
            }
        };

        // 1. Quintic move
        let inp = inner.plan_input().unwrap();
        let mut goal = [0.0_f64; 6];
        for i in 0..6 {
            goal[i] = f64::from(q0[i]);
        }
        goal[0] += 0.12;
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_joint_goal(__a, &inp, &goal, 0.5, "joint_move", None, None)) } }.unwrap();
        step(&mut inner, 120);

        // 2. Cartesian path move
        let inp = inner.plan_input().unwrap();
        let mut pose = inner.config.arm_model.fk_f32(&inner.commanded_positions).unwrap();
        pose.p[1] += 0.03;
        let path = plan_cartesian(&inp, pose, Speed::default()).unwrap();
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_path(__a, &inp, path, "move_to", None)) } }.unwrap();
        step(&mut inner, 120);

        // 3. Replay move
        let start = inner.commanded_positions.clone();
        let replay_frames: Vec<RecordFrame> = (0..=40)
            .map(|k| {
                let t = k as f64 * DT;
                let s = (1.0 - (2.0 * std::f64::consts::PI * t / 0.8).cos()) as f32 / 2.0;
                let mut q = start.clone();
                q[0] += 0.05 * s;
                RecordFrame { timestamp: 10.0 + t, observation_state: q.clone(), action: q }
            })
            .collect();
        let epoch = inner.safety.epoch_id();
        let r_in = inner
            .replay_input(
                ReplayRequest { episode: "eq".into(), speed: 1.0, gripper: false, tag: None, allow_stale: false },
                epoch,
            )
            .unwrap();
        let r_plan = plan_frames(r_in, &replay_frames).unwrap();
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_replay(__a, r_plan)) } }.unwrap();
        step(&mut inner, 120);

        // 4. Servo streaming + 5. Braking (dropping servo target mid-motion)
        let epoch = inner.safety.epoch_id();
        let mut target = inner.commanded_positions.clone();
        for _ in 0..20 {
            target[0] += 0.004;
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).and_then(|__a| armd::SupervisorInner::servo(__a, target.clone(), epoch)) } }.unwrap();
            step(&mut inner, 1);
        }
        inner.servo_target = None; // begin controlled braking
        step(&mut inner, 40);

        // 6. Jaw contact (rigid object at -1.75 rad)
        drv.with(|s| s.gripper_block = Some((6, -1.75, 25.0)));
        let epoch = inner.safety.epoch_id();
        { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                GripperRequest {
                    command: GripperCommand::Close,
                    fraction: None,
                    grasp: true,
                    speed: 1.0,
                    timeout_s: Some(5.0),
                    tag: None,
                },
                epoch,
            )) } }
            .unwrap();
        step(&mut inner, 150);

        // 7. Park (NormalUnload)
        drv.with(|s| s.gripper_block = None);
        inner.apply_stop_policy(StopPolicy::NormalUnload);
        step(&mut inner, 200);

        // 8. Park completes: the settle hold ends with torque off (bounded), then idle ticks.
        // At the resting pose the arm sits on its mechanical support: the fake plant stops
        // reporting gravity load so the support-torque check of the settle can pass.
        drv.with(|s| s.include_gravity_torque = false);
        let mut park_ticks = 0;
        while inner.is_torqued && park_ticks < 2000 {
            step(&mut inner, 1);
            park_ticks += 1;
        }
        assert!(!inner.is_torqued, "park must complete with torque off within 2000 extra ticks");
        step(&mut inner, 10);

        let frames = drv.with(|s| s.written.clone());
        (frames, obs_log)
    };

    let run_scenario = |jt: Option<JointTrackingConfig>| run_scenario_with(jt, false);
    let (frames_none, obs_none) = run_scenario(None);
    let (frames_disabled, obs_disabled) = run_scenario(Some(JointTrackingConfig::rebot_dm()));
    // Phase 2 (MIT not enabled): a disabled block holding MIT joints, and no block with an MIT
    // qualification record stored
    let (frames_mit_disabled, obs_mit_disabled) = run_scenario_with(Some(mit_keys_block(false)), true);
    let (frames_mit_record, obs_mit_record) = run_scenario_with(None, true);

    assert!(frames_none.len() > 700, "expected full multi-producer trace, got {}", frames_none.len());
    assert!(
        obs_none.last().is_some_and(|o| !o.is_torqued) && obs_none.iter().any(|o| o.is_torqued),
        "the trace must end with the park completed (torque off)"
    );
    assert_targets_bit_eq(&frames_none, &frames_disabled, "tracking_off_wire_equivalence");
    assert_obs_equiv(&obs_none, &obs_disabled, "tracking_off_wire_equivalence");
    assert_targets_bit_eq(&frames_none, &frames_mit_disabled, "disabled block with MIT joints + record");
    assert_obs_equiv(&obs_none, &obs_mit_disabled, "disabled block with MIT joints + record");
    assert_targets_bit_eq(&frames_none, &frames_mit_record, "no block + MIT record");
    assert_obs_equiv(&obs_none, &obs_mit_record, "no block + MIT record");

    // M7: Compare ALL disabled modes bit-for-bit against the pre-change trace fixture
    // recorded on baseline commit e4f72b6 (before joint_tracking existed).
    // Note: in e4f72b6, tick 1027 ended `ParkRelease::Opening` early under the legacy
    // instantaneous-velocity stillness rule (`|v7| < 0.05` while J7 was still moving toward
    // the opening target); under the net-progress stillness/stall rule, J7 finishes moving
    // before closing (+26 ticks). All four disabled-tracking variants remain bit-identical
    // over the full completed trace above, and bit-identical to e4f72b6 over all 1027 ticks
    // prior to that ParkRelease settle cutoff (quintic, path, replay, servo, braking, grasp
    // jaw contact, and park approach).
    #[derive(serde::Deserialize)]
    struct RecordedTarget {
        p: u32,
        v: Option<u32>,
        t: Option<u32>,
        kp: Option<u32>,
        kd: Option<u32>,
    }
    #[derive(serde::Deserialize)]
    struct RecordedObs {
        positions: Vec<u32>,
        velocities: Vec<u32>,
        torques: Vec<u32>,
        commanded_positions: Vec<u32>,
        is_torqued: bool,
        safety_state: String,
        fault: Option<String>,
        gripper: Option<String>,
        motion_limit: Option<String>,
    }
    #[derive(serde::Deserialize)]
    struct RecordedTrace {
        source_commit: String,
        frames: Vec<Vec<RecordedTarget>>,
        obs: Vec<RecordedObs>,
    }

    #[derive(serde::Deserialize)]
    struct RecordedMeta {
        source_commit: String,
        short_commit: String,
        command: String,
        generator: String,
        fixture: String,
        frames: usize,
        obs: usize,
        sha256: String,
    }

    let meta_path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/tracking_off_e4f72b6_trace.meta.json");
    let meta_raw = std::fs::read_to_string(meta_path)
        .unwrap_or_else(|e| panic!("failed to read e4f72b6 provenance meta {meta_path}: {e}"));
    let meta: RecordedMeta = serde_json::from_str(&meta_raw).expect("valid e4f72b6 provenance JSON");
    assert_eq!(meta.short_commit, "e4f72b6");
    assert!(meta.source_commit.starts_with("e4f72b6"), "unexpected source_commit {}", meta.source_commit);
    assert!(!meta.command.is_empty() && !meta.generator.is_empty() && !meta.fixture.is_empty());
    assert_eq!(meta.sha256.len(), 64, "provenance sha256 must be 64 hex chars");

    let fixture_path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/tracking_off_e4f72b6_trace.json");
    let raw = std::fs::read_to_string(fixture_path)
        .unwrap_or_else(|e| panic!("failed to read e4f72b6 fixture {fixture_path}: {e}"));
    let baseline: RecordedTrace = serde_json::from_str(&raw).expect("valid e4f72b6 trace JSON");
    assert_eq!(baseline.source_commit, meta.source_commit);
    assert_eq!(baseline.frames.len(), meta.frames);
    assert_eq!(baseline.obs.len(), meta.obs);

    // Since e4f72b6:
    // - the gripper torque cap latches on the first over-cap sample (GRIPPER_FORCE_CAP_TICKS 1,
    //   was 2), which changes the grasp into the stiff block of step 6 from its first over-cap
    //   sample on (not before GRASP_CAP_FIRST_TICK);
    // - tick 1027 ended ParkRelease::Opening early under the legacy instantaneous-velocity rule.
    // The fixture is compared bit-for-bit up to the earlier of those cutoffs; every disabled mode
    // is then compared bit-for-bit with joint_tracking=None over the whole completed trace below.
    const LEGACY_PARK_RELEASE_STILL_TICK: usize = 1027;
    const GRASP_CAP_FIRST_TICK: usize = 540;
    let first_gripper_diff = frames_none.iter().zip(baseline.frames.iter())
        .position(|(got, exp)| got.get(6).map(|t| t.position.to_bits()) != exp.get(6).map(|t| t.p))
        .unwrap_or(baseline.frames.len());
    assert!(first_gripper_diff >= GRASP_CAP_FIRST_TICK, "gripper differs from e4f72b6 at tick {first_gripper_diff}, before the grasp");
    let first_obs_diff = obs_none.iter().zip(baseline.obs.iter())
        .position(|(go, eo)| go.commanded_positions.get(6).map(|x| x.to_bits()) != eo.commanded_positions.get(6).copied()
            || go.positions.get(6).map(|x| x.to_bits()) != eo.positions.get(6).copied())
        .unwrap_or(baseline.obs.len());
    assert!(first_obs_diff >= GRASP_CAP_FIRST_TICK, "gripper observation differs from e4f72b6 at {first_obs_diff}, before the grasp");
    let frame_prefix = first_gripper_diff.min(LEGACY_PARK_RELEASE_STILL_TICK);
    let obs_prefix = first_obs_diff.min(LEGACY_PARK_RELEASE_STILL_TICK);
    let check_against_baseline = |label: &str, frames: &[Vec<JointTarget>], obs: &[ArmObservation]| {
        assert!(frames.len() >= LEGACY_PARK_RELEASE_STILL_TICK, "{label}: frame count too short");
        for (k, (got, exp)) in frames.iter().zip(baseline.frames.iter()).enumerate().take(frame_prefix) {
            assert_eq!(got.len(), exp.len(), "{label}: tick {k} dof vs e4f72b6");
            for (j, (gt, et)) in got.iter().zip(exp.iter()).enumerate() {
                assert_eq!(gt.position.to_bits(), et.p, "{label}: tick {k} joint {j} position vs e4f72b6");
                assert_eq!(gt.velocity.map(f32::to_bits), et.v, "{label}: tick {k} joint {j} velocity vs e4f72b6");
                assert_eq!(gt.torque.map(f32::to_bits), et.t, "{label}: tick {k} joint {j} torque vs e4f72b6");
                assert_eq!(gt.kp.map(f32::to_bits), et.kp, "{label}: tick {k} joint {j} kp vs e4f72b6");
                assert_eq!(gt.kd.map(f32::to_bits), et.kd, "{label}: tick {k} joint {j} kd vs e4f72b6");
            }
        }
        assert!(obs.len() >= LEGACY_PARK_RELEASE_STILL_TICK, "{label}: obs count too short");
        let bits = |v: &[f32]| -> Vec<u32> { v.iter().map(|x| x.to_bits()).collect() };
        for (k, (go, eo)) in obs.iter().zip(baseline.obs.iter()).enumerate().take(obs_prefix) {
            assert_eq!(bits(&go.positions), eo.positions, "{label}: tick {k} positions vs e4f72b6");
            assert_eq!(bits(&go.velocities), eo.velocities, "{label}: tick {k} velocities vs e4f72b6");
            assert_eq!(bits(&go.torques), eo.torques, "{label}: tick {k} torques vs e4f72b6");
            assert_eq!(bits(&go.commanded_positions), eo.commanded_positions, "{label}: tick {k} commanded vs e4f72b6");
            assert_eq!(go.is_torqued, eo.is_torqued, "{label}: tick {k} is_torqued vs e4f72b6");
            assert_eq!(format!("{:?}", go.safety_state), eo.safety_state, "{label}: tick {k} safety_state vs e4f72b6");
            assert_eq!(go.fault.as_ref().map(|f| format!("{f:?}")), eo.fault, "{label}: tick {k} fault vs e4f72b6");
            // `baseline` (learned free-motion torque) was added after e4f72b6
            let gripper = go.gripper.clone().map(|g| format!("{:?}", armd::model::GripperObs { baseline: None, ..g }).replace(", baseline: None", ""));
            assert_eq!(gripper, eo.gripper, "{label}: tick {k} gripper vs e4f72b6");
            assert_eq!(
                go.motion_limit.as_ref().map(|m| format!("{:?}:{:?}", m.reason, m.joint)),
                eo.motion_limit,
                "{label}: tick {k} motion_limit vs e4f72b6"
            );
        }
        assert!(obs.iter().all(|o| o.fault.is_none()), "{label}: unexpected fault during completed trace");
    };
    check_against_baseline("joint_tracking=None vs e4f72b6", &frames_none, &obs_none);
    check_against_baseline("joint_tracking=enabled:false vs e4f72b6", &frames_disabled, &obs_disabled);
    check_against_baseline("disabled block with MIT joints + record vs e4f72b6", &frames_mit_disabled, &obs_mit_disabled);
    check_against_baseline("no block + MIT record vs e4f72b6", &frames_mit_record, &obs_mit_record);
    // the whole trace, every disabled mode against joint_tracking=None
    let same = |label: &str, frames: &[Vec<JointTarget>], obs: &[ArmObservation]| {
        assert_eq!(frames.len(), frames_none.len(), "{label}: frame count vs None");
        for (k, (a, b)) in frames.iter().zip(frames_none.iter()).enumerate() {
            for (j, (x, y)) in a.iter().zip(b.iter()).enumerate() {
                assert_eq!((x.position.to_bits(), x.velocity.map(f32::to_bits), x.torque.map(f32::to_bits), x.kp.map(f32::to_bits), x.kd.map(f32::to_bits)),
                    (y.position.to_bits(), y.velocity.map(f32::to_bits), y.torque.map(f32::to_bits), y.kp.map(f32::to_bits), y.kd.map(f32::to_bits)),
                    "{label}: tick {k} joint {j} vs None");
            }
        }
        assert_eq!(obs.len(), obs_none.len(), "{label}: obs count vs None");
        for (k, (a, b)) in obs.iter().zip(obs_none.iter()).enumerate() {
            let key = |o: &ArmObservation| (o.positions.iter().map(|x| x.to_bits()).collect::<Vec<_>>(), o.commanded_positions.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
                o.torques.iter().map(|x| x.to_bits()).collect::<Vec<_>>(), o.is_torqued, format!("{:?}", o.safety_state), format!("{:?}", o.gripper), o.motion_limit.as_ref().map(|m| format!("{:?}:{:?}", m.reason, m.joint)));
            assert_eq!(key(a), key(b), "{label}: tick {k} obs vs None");
        }
    };
    same("joint_tracking=enabled:false", &frames_disabled, &obs_disabled);
    same("disabled block with MIT joints + record", &frames_mit_disabled, &obs_mit_disabled);
    same("no block + MIT record", &frames_mit_record, &obs_mit_record);
}

/// Tracking block with J4 and J5 on strategy `mit` (Phase 2 keys), `enabled` as given.
fn mit_keys_block(enabled: bool) -> JointTrackingConfig {
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = enabled;
    for k in [3, 4] {
        let j = &mut jt.joints[k];
        j.strategy = TrackingStrategy::Mit;
        j.kp = 8.0;
        j.kd = 0.2;
        j.hold_kp = Some(8.0);
        j.hold_kd = Some(0.2);
        j.effort_limit_nm = 2.0;
        j.gravity_scale = 1.0;
    }
    jt
}

fn mit_record_fixture() -> armd::mit::MitQualificationFile {
    serde_json::from_value(serde_json::json!({"version": 1, "joints": [{
        "profile_id": "rebot_b601dm", "joint": 4, "joint_name": "joint4", "zero_fingerprint": armd::mit::zero_fingerprint(0.0),
        "motor_id": 4, "reply_id": 20, "esc_id": 4, "mst_id": 20, "sw_ver": 942747703, "pmax": 12.5, "vmax": 30.0, "tmax": 10.0,
        "timeout_raw": 2000, "timeout_unit_us": 50, "timeout_unit_verified": true, "tested_response": "disabled",
        "measured_expiry_ms": 101.0, "worst_latency_ms": 8.0, "load_envelope": "supported", "max_kp": 15.0, "max_kd": 0.5, "effort_ceiling_nm": 4.0,
        "date": "2026-11-22T00:00:00Z", "trace_id": "t"}]})).unwrap()
}

/// Phase 1 Test 2: Integrates `dq/dt = (q_out - q) / 0.68` at 20 ms with a smooth
/// <= 0.03 rad/s reference below the lead cap; requires moving RMS <= 3 mrad and
/// >= 60% reduction versus off.
#[test]
fn lead_first_order_tracking() {
    let run = |enabled: bool| -> (f64, f32, f32) {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(enabled, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        // J1 follows first-order lag tau = 0.68 s; other joints instant.
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        drv.with(|s| s.written.clear());

        // Smooth quintic on J1: 0.0 -> 0.08 rad in 5.5 s.
        // Peak velocity = 1.875 * 0.08 / 5.5 = 0.02727 rad/s <= 0.03 rad/s.
        // Peak lead = 0.68 * 0.02727 = 0.0185 rad < 0.030 rad (below lead cap).
        let target = vec![0.08, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &target,
            &[0.0; 7],
            Some(5.5),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));

        let mut sq_err_sum = 0.0_f64;
        let mut moving_samples = 0usize;
        let mut peak_v = 0.0_f32;
        let mut peak_lead = 0.0_f32;

        // 5.5 s = 275 ticks + 25 settle ticks
        for _ in 0..300 {
            let obs = inner.tick(DT);
            let v_d = inner.commanded_velocities[0];
            peak_v = peak_v.max(v_d.abs());
            let q_d = obs.commanded_positions[0];
            let q_m = obs.positions[0];
            let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
            peak_lead = peak_lead.max((q_out - q_d).abs());

            // Verify observation preserves nominal q_d (not q_out)
            assert_eq!(obs.commanded_positions[0].to_bits(), inner.commanded_positions[0].to_bits());
            assert!(inner.safety.state().is_operational(), "unexpected fault: {:?}", inner.safety.state());

            if v_d.abs() > 1e-3 {
                let err = f64::from(q_d - q_m);
                sq_err_sum += err * err;
                moving_samples += 1;
            }
        }
        assert!(moving_samples >= 200, "expected >= 200 moving samples, got {moving_samples}");
        let rms = (sq_err_sum / moving_samples as f64).sqrt();
        (rms, peak_v, peak_lead)
    };

    let (rms_off, peak_v_off, peak_lead_off) = run(false);
    let (rms_on, peak_v_on, peak_lead_on) = run(true);
    let reduction_pct = (1.0 - rms_on / rms_off) * 100.0;

    eprintln!(
        "lead_first_order_tracking: moving_rms_off={:.6} rad ({:.3} mrad), moving_rms_on={:.6} rad ({:.3} mrad), reduction={:.2}%, peak_v={:.4} rad/s, peak_lead_on={:.4} rad",
        rms_off,
        rms_off * 1000.0,
        rms_on,
        rms_on * 1000.0,
        reduction_pct,
        peak_v_on,
        peak_lead_on
    );

    assert!(peak_v_off <= 0.0301 && peak_v_on <= 0.0301, "reference speed exceeded 0.03 rad/s: {peak_v_on}");
    assert_eq!(peak_lead_off, 0.0, "tracking off must emit zero lead");
    assert!(peak_lead_on > 0.015 && peak_lead_on < 0.030, "expected unclipped positive lead, got {peak_lead_on}");
    assert!(rms_on <= 0.003, "moving RMS with lead on {:.6} rad > 3 mrad", rms_on);
    assert!(
        reduction_pct >= 60.0,
        "expected >= 60% RMS reduction vs off, got {reduction_pct:.2}% (off={rms_off:.6}, on={rms_on:.6})"
    );
}

/// Phase 1 Test 3: Covers reversal, clipping, coupled keep-out, stale feedback,
/// and unsafe return to nominal.
#[test]
fn lead_limits_and_withdrawal() {
    // --- (a) Reversal & (b) Clipping ---
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        drv.with(|s| s.written.clear());

        // Forward quintic 0.0 -> 0.35 rad in 5.0 s: peak v_d = 0.131 rad/s (exceeds clip 0.030/0.68 = 0.0441),
        // peak a_d = 0.081 rad/s^2 (clip corner accel ~2.7 rad/s^2 < 5.0 rad/s^2).
        let fwd = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.35, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(fwd, None));

        let mut max_pos_lead = 0.0_f32;
        let mut clipped_ticks = 0usize;
        for _ in 0..260 {
            let obs = inner.tick(DT);
            assert!(inner.safety.state().is_operational(), "forward fault: {:?}", inner.safety.state());
            let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
            let lead = q_out - obs.commanded_positions[0];
            assert!(lead.abs() <= 0.030 + 1e-5, "lead {lead} exceeded max_lead_rad 0.030");
            max_pos_lead = max_pos_lead.max(lead);
            if lead >= 0.0299 {
                clipped_ticks += 1;
            }
        }
        assert!(max_pos_lead >= 0.0299 && clipped_ticks >= 50, "expected clipping plateau, max={max_pos_lead}, ticks={clipped_ticks}");
        // At rest after forward move: zero velocity -> zero lead.
        let end_lead = drv.with(|s| s.written.last().unwrap()[0].position) - inner.commanded_positions[0];
        assert!(end_lead.abs() <= 1e-5, "expected zero lead at reversal rest, got {end_lead}");

        // Reverse quintic 0.35 -> 0.0 rad in 5.0 s.
        let rev = TrajectoryPlanner::plan(
            &inner.commanded_positions,
            &[0.0; 7],
            &[0.0; 7],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(rev, None));

        let mut min_neg_lead = 0.0_f32;
        for _ in 0..260 {
            let obs = inner.tick(DT);
            assert!(inner.safety.state().is_operational(), "reverse fault: {:?}", inner.safety.state());
            let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
            let lead = q_out - obs.commanded_positions[0];
            assert!(lead.abs() <= 0.030 + 1e-5, "reverse lead {lead} exceeded max_lead_rad 0.030");
            min_neg_lead = min_neg_lead.min(lead);
        }
        assert!(min_neg_lead <= -0.0299, "expected negative clipped lead during reversal, got {min_neg_lead}");
        let final_lead = drv.with(|s| s.written.last().unwrap()[0].position) - inner.commanded_positions[0];
        assert!(final_lead.abs() <= 1e-5, "expected zero lead after reverse stop, got {final_lead}");
    }

    // --- (c) Coupled keep-out (multiplier backoff without mutating servo_ws_min_depths) ---
    {
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        jt.joints[0].lag_s = 0.68;
        jt.joints[1].lag_s = 0.65;

        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            joint_tracking: Some(jt),
            ..ArmConfig::rebot_dm()
        };
        let q0 = INSPECT;
        // Compute TCP at q0 and at q_full = q0 + (0.015, 0.015) on J1, J2.
        let p0 = cfg.arm_model.fk_f32(&q0).unwrap().p;
        let mut q_full = q0;
        q_full[0] += 0.020;
        q_full[1] += 0.020;
        let p_full = cfg.arm_model.fk_f32(&q_full).unwrap().p;
        // Place a small keep-out box covering p_full (and excluding p0 and midpoint p_half).
        let mut q_half = q0;
        q_half[0] += 0.010;
        q_half[1] += 0.010;
        let p_half = cfg.arm_model.fk_f32(&q_half).unwrap().p;
        let dir = [p_full[0] - p0[0], p_full[1] - p0[1], p_full[2] - p0[2]];
        let d_norm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        assert!(d_norm > 0.005, "coupled motion should move TCP measurably");
        // Small keepout centered around p_full that does not touch p0 or p_half.
        let half_box = 0.002_f32;
        let kb = KeepoutBox {
            name: "coupled_lead_box".into(),
            min_m: [p_full[0] as f32 - half_box, p_full[1] as f32 - half_box, p_full[2] as f32 - half_box],
            max_m: [p_full[0] as f32 + half_box, p_full[1] as f32 + half_box, p_full[2] as f32 + half_box],
        };
        // Verify box blocks q_full but clears q0 and q_half.
        cfg.workspace.as_mut().unwrap().keepout_boxes.push(kb);
        let ws = cfg.workspace.as_ref().unwrap();
        assert!(cfg.arm_model.workspace_violation(&q0, ws, &cfg.camera_mount).total == 0.0);
        assert!(cfg.arm_model.workspace_violation(&q_half, ws, &cfg.camera_mount).total == 0.0);
        assert!(cfg.arm_model.workspace_violation(&q_full, ws, &cfg.camera_mount).total > 0.0);
        let _ = p_half;

        // Higher accel limits here so we isolate pure keepout multiplier backoff from accel limits.
        cfg.limits[0].max_acceleration = 100.0;
        cfg.limits[1].max_acceleration = 100.0;
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        // Set a sentinel servo_ws_min_depths to verify candidate evaluation never mutates it.
        let (ws_ref, cam_ref) = inner.workspace_policy().unwrap();
        let eval = armd::chain::WorkspaceEvaluator::new(&inner.config.arm_model, ws_ref, cam_ref);
        let mut c0 = eval.alloc_buf();
        eval.eval_into(&q0, &mut c0, "test").unwrap();
        let sentinel = eval.init_min_depths(&c0);
        inner.servo_ws_min_depths = Some((inner.workspace_revision, sentinel.clone()));

        // Request velocities producing base_lead ~ (+0.020, +0.020) on J1, J2 -> mult 1.0 hits keepout!
        inner.commanded_velocities[0] = 0.020 / 0.68;
        inner.commanded_velocities[1] = 0.020 / 0.65;
        let jt_ref = inner.config.joint_tracking.as_ref().unwrap().clone();
        // The lead candidate enters the box: the lead is withdrawn (shaped, here from zero).
        let out = inner.compute_position_lead_output(DT, &jt_ref).expect("should withdraw the lead");
        assert_eq!(out.multiplier, 0.0, "expected the withdrawal candidate, got {}", out.multiplier);
        // Combined output must clear the keepout box.
        let ws = inner.config.workspace.as_ref().unwrap();
        assert_eq!(inner.config.arm_model.workspace_violation(&out.positions, ws, &inner.config.camera_mount).total, 0.0);
        // Live escape bookkeeping must be untouched.
        assert_eq!(inner.servo_ws_min_depths.as_ref().unwrap().1.as_slice(), sentinel.as_slice());
    }

    // --- (d) Stale feedback ---
    {
        // Subcase d1: small lead + stale feedback (> 100 ms, < 500 ms) -> withdraws to 0 lead safely.
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        // Small smooth velocity -> lead = 0.68 * 0.002 = 0.00136 rad (within 5.0 * 0.02^2 = 0.002 rad).
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(10.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..100 {
            inner.tick(DT);
        }
        let lead_before = drv.with(|s| s.written.last().unwrap()[0].position) - inner.commanded_positions[0];
        assert!(lead_before > 0.0005 && lead_before < 0.0018, "expected small active lead, got {lead_before}");

        // Feedback ages to 150 ms (> 100 ms freshness gate, < 500 ms bus loss).
        drv.with(|s| s.feedback_age = Duration::from_millis(150));
        let obs = inner.tick(DT);
        assert!(inner.safety.state().is_operational(), "safe stale withdrawal should stay operational: {:?}", inner.safety.state());
        let q_out = drv.with(|s| s.written.last().unwrap()[0].position);
        assert!((q_out - obs.commanded_positions[0]).abs() <= 1e-6, "stale feedback must suppress lead, got q_out={q_out} vs q_d={}", obs.commanded_positions[0]);

        // Subcase d2: large active lead + stale feedback -> shaped withdrawal, no fault.
        let cfg2 = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let (mut inner2, drv2) = rig_at(cfg2, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let traj2 = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.08, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(5.5),
            &inner2.config.limits,
        )
        .unwrap();
        let _ = inner2.safety.mark_motion_started();
        inner2.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj2, None));
        for _ in 0..130 {
            inner2.tick(DT);
        }
        let prev_confirmed = inner2.tracking.last_issued_positions.clone().unwrap();
        let lead_big = prev_confirmed[0] - inner2.commanded_positions[0];
        assert!(lead_big > 0.015, "expected large active lead, got {lead_big}");

        // Stale feedback requests zero lead: the lead is withdrawn smoothly (bounded rate and
        // acceleration), the motion continues, no fault (the Phase 1 one-tick drop faulted).
        let writes_before = drv2.with(|s| s.written.len());
        drv2.with(|s| s.feedback_age = Duration::from_millis(150));
        let mut prev_lead = lead_big;
        for k in 0..40 {
            let obs2 = inner2.tick(DT);
            assert!(obs2.safety_state.is_operational(), "stale withdrawal tick {k} must not fault: {:?}", obs2.safety_state);
            let q_out = drv2.with(|s| s.written.last().unwrap()[0].position);
            let lead = q_out - obs2.commanded_positions[0];
            assert!(lead <= prev_lead + 1e-6 && lead >= -1e-6, "tick {k}: lead {lead} must shrink monotonically from {prev_lead}");
            prev_lead = lead;
        }
        assert!(prev_lead.abs() <= 1e-5, "lead must be withdrawn within 0.8 s, still {prev_lead}");
        let frames = drv2.with(|s| s.written[writes_before - 2..].to_vec());
        for w in frames.windows(3) {
            let v1 = f64::from(w[1][0].position - w[0][0].position) / DT;
            let v2 = f64::from(w[2][0].position - w[1][0].position) / DT;
            assert!(v2.abs() <= 2.0 + 1e-4 && ((v2 - v1) / DT).abs() <= 5.0 + 1e-2, "issued v {v2:.4} a {:.3}", (v2 - v1) / DT);
        }
        drv2.with(|s| s.feedback_age = Duration::ZERO);
    }

    // --- (e) Unsafe return to nominal (keep-out between last_issued and nominal q_d) ---
    {
        // Both streaming (recoverable workspace hold) and trajectory (fault).
        for streaming in [true, false] {
            let mut jt = JointTrackingConfig::rebot_dm();
            jt.enabled = true;
            jt.joints[0].lag_s = 0.68;
            let mut cfg = ArmConfig {
                lease_timeout_ms: 600_000,
                joint_tracking: Some(jt),
                ..ArmConfig::rebot_dm()
            };
            cfg.limits[0].max_acceleration = 100.0;
            let q0 = INSPECT;
            let mut q_lead = q0;
            q_lead[0] += 0.008; // 0.40 rad/s over DT <= 0.45 rad/s active cap so keep-out check governs
            let mut q_mid = q0;
            q_mid[0] += 0.004;
            let p_mid = cfg.arm_model.fk_f32(&q_mid).unwrap().p;

            let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
            // Simulate that previous tick successfully issued q_lead, and now q_d is back at q0
            // with a keep-out box sitting squarely on the midpoint of last_issued -> q_d!
            inner.tracking.record_issued(q_lead.to_vec(), vec![0.0; 7]);
            let half_box = 0.0008_f32;
            inner.config.workspace.as_mut().unwrap().keepout_boxes.push(KeepoutBox {
                name: "return_block".into(),
                min_m: [p_mid[0] as f32 - half_box, p_mid[1] as f32 - half_box, p_mid[2] as f32 - half_box],
                max_m: [p_mid[0] as f32 + half_box, p_mid[1] as f32 + half_box, p_mid[2] as f32 + half_box],
            });
            inner.workspace_revision += 1;

            if streaming {
                inner.servo_target = Some(q0.to_vec());
                inner.servo_stream_active = true;
            } else {
                let traj = TrajectoryPlanner::plan(&q0, &[0.0; 7], &q0, &[0.0; 7], Some(1.0), &inner.config.limits).unwrap();
                inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
            }
            let writes_before = drv.with(|s| s.written.len());
            let obs = inner.tick(DT);
            assert!(inner.servo_target.is_none() && inner.active_trajectory.is_none(), "motion must terminate");
            // B2: fallback must NOT send rejected q0 across the keep-out box; it must preserve
            // last confirmed output q_lead on the rejection tick AND subsequent hold ticks!
            let fallback_frame = drv.with(|s| s.written[writes_before].clone());
            assert!(
                (fallback_frame[0].position - q_lead[0]).abs() <= 1e-6,
                "fallback must preserve q_lead {}, never send rejected q0 {}: got {}",
                q_lead[0],
                q0[0],
                fallback_frame[0].position
            );
            assert_eq!(fallback_frame[0].velocity, Some(0.0));
            if streaming {
                assert_eq!(obs.motion_limit.as_ref().map(|m| m.reason), Some(MotionLimitReason::Workspace));
                assert!(obs.workspace_violation.is_some());
            } else {
                assert!(matches!(obs.safety_state, SafetyState::Fault(_)), "trajectory unsafe return must fault, got {:?}", obs.safety_state);
            }
            // Next tick in hold/fault must STILL hold q_lead, never jumping across the keep-out to q0.
            let next_idx = drv.with(|s| s.written.len());
            inner.tick(DT);
            let next_frame = drv.with(|s| s.written[next_idx].clone());
            assert!(
                (next_frame[0].position - q_lead[0]).abs() <= 1e-6,
                "subsequent hold tick must stay at q_lead {}, got {}",
                q_lead[0],
                next_frame[0].position
            );
        }
    }
}

/// Phase 1 Test 4: Independently trips following error, path stall, collision, and
/// torque hold using measured inputs with position-lead tracking enabled, and checks
/// jaw squeeze numerically (7-DOF B601-DM and 6-DOF 5+1 follower).
#[test]
fn tracking_safety_references() {
    // --- (a) Following error trips on nominal q_d vs fresh q_m (never subtracts lag) ---
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        // Keep POSVEL_LAG_GAIN and servo_max_lead_rad invariants valid (0.45/1.5 = 0.30 < 0.35, 0.20 < 0.35).
        cfg.following_error.max_error_rad = 0.35;
        cfg.following_error.persistence_ms = 40;
        let q0 = [0.0_f32; 7];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        drv.with(|s| s.pinned[0] = Some(0.0));

        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.50, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[0.0; 7],
            Some(5.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));

        let mut tripped = false;
        let mut tripped_nom_err = 0.0_f32;
        for _ in 0..250 {
            std::thread::sleep(Duration::from_millis(5));
            let obs = inner.tick(DT);
            if matches!(obs.safety_state, SafetyState::Fault(_)) {
                assert_eq!(obs.fault.as_ref().map(|f| f.code), Some(FaultCode::FollowingError));
                tripped = true;
                break;
            }
            tripped_nom_err = (obs.commanded_positions[0] - obs.positions[0]).abs();
        }
        assert!(tripped, "expected FollowingError fault on pinned joint with tracking enabled (max err {tripped_nom_err})");
        assert!(tripped_nom_err >= 0.35, "expected trip only after nominal error crossed 0.35 rad, got {tripped_nom_err}");
    }

    // --- (a2) Streaming directional allowance trims added lead relative to q_m ---
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0_f32; 7];
        let (mut inner, _drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let stream_lead = inner.config.servo_max_lead_rad;
        // Put q_d 0.005 rad short of q_m + stream_lead, with v_d wanting +0.025 rad lead.
        inner.servo_target = Some(vec![stream_lead + 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        inner.measured_positions[0] = 0.0;
        inner.commanded_positions[0] = stream_lead - 0.005;
        inner.commanded_velocities[0] = 0.025 / 0.68;
        inner.tracking.record_issued(inner.commanded_positions.clone(), inner.commanded_velocities.clone());
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
        // Allow accel for single-shot unit check of directional trimming.
        inner.config.limits[0].max_acceleration = 100.0;
        let out = inner.compute_position_lead_output(DT, &jt).unwrap();
        assert!(
            out.positions[0] <= inner.measured_positions[0] + stream_lead + 1e-5,
            "streaming q_out {} exceeded q_m + servo_max_lead_rad ({})",
            out.positions[0],
            inner.measured_positions[0] + stream_lead
        );
        assert!(
            (out.positions[0] - (inner.measured_positions[0] + stream_lead)).abs() <= 1e-4,
            "expected lead trimmed tightly to remaining allowance, got {}",
            out.positions[0]
        );
    }

    // --- (b) Path stall trips TRACKING_STALL on nominal q_d vs q_m ---
    {
        let mut cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        // Raise following_error above LAG_STOP (0.45) so path stall fires independently.
        cfg.following_error.max_error_rad = 1.0;
        let q0 = INSPECT;
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        let inp = inner.plan_input().unwrap();
        let mut goal = inner.config.arm_model.fk_f32(&q0).unwrap();
        goal.p[1] += 0.12;
        let path = plan_cartesian(&inp, goal, Speed::default()).unwrap();
        let (id, _) = { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::install_path(__a, &inp, path, "move_to", None)) } }.unwrap();

        // Pin J1 0.50 rad away (> LAG_STOP 0.45 rad) so path rate drops to 0 and stalls after 1.0 s.
        drv.with(|s| s.pinned[0] = Some(q0[0] - 0.50));
        let mut stall_code = None;
        for _ in 0..100 {
            let obs = inner.tick(DT);
            if let Some(a) = obs.action.as_ref().filter(|a| a.id == id && !a.is_running()) {
                stall_code = a.code;
                break;
            }
        }
        assert_eq!(stall_code.as_deref(), Some("TRACKING_STALL"));
        assert!(inner.safety.state().is_operational(), "TRACKING_STALL should not latch spurious tracking fault");
    }

    // --- (c) Collision trips on measured residual, preserves jaw, discards tracking lead ---
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            collision: Some(CollisionPolicy {
                enabled: true,
                persist_ticks: 2,
                resume_after_s: 30.0,
                ..ArmConfig::rebot_dm().collision.unwrap()
            }),
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -2.5];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let traj = TrajectoryPlanner::plan(
            &q0,
            &[0.0; 7],
            &[0.10, -1.167, -1.565, 1.435, 0.0, 0.0, -2.5],
            &[0.0; 7],
            Some(6.0),
            &inner.config.limits,
        )
        .unwrap();
        let _ = inner.safety.mark_motion_started();
        inner.active_trajectory = Some(armd::motion::ActiveTrajectory::quintic(traj, None));
        for _ in 0..100 {
            inner.tick(DT);
        }
        let lead_before = drv.with(|s| s.written.last().unwrap()[0].position) - inner.commanded_positions[0];
        assert!(lead_before > 0.008, "expected active lead before collision, got {lead_before}");

        // Inject +5.0 N·m residual on J1 (threshold 2.0 N·m) for 3 ticks.
        drv.with(|s| s.tau[0] = 5.0);
        for _ in 0..3 {
            inner.tick(DT);
        }
        assert!(inner.collision.hold.is_some(), "collision guard must trip");
        assert!(inner.active_trajectory.is_none(), "collision must cancel motion");
        let last_written = drv.with(|s| s.written.last().unwrap().clone());
        // Lead discarded: q_out == nominal hold pose (measured pose) on arm joints.
        assert!(
            (last_written[0].position - inner.commanded_positions[0]).abs() <= 1e-6,
            "collision must discard lead: written {} vs hold {}",
            last_written[0].position,
            inner.commanded_positions[0]
        );
        // Jaw command preserved.
        assert!((last_written[6].position - (-2.5)).abs() <= 1e-5, "collision must preserve jaw");
    }

    // --- (d) Torque hold trips on measured torque and enforces directional boundary on q_out ---
    {
        let cfg = ArmConfig {
            lease_timeout_ms: 600_000,
            workspace: None,
            torque_guard: Some(TorqueGuardPolicy { enabled: true, ratio: 0.60, persist_ms: 40, ..Default::default() }),
            joint_tracking: Some(lead_config(true, 0.68)),
            ..ArmConfig::rebot_dm()
        };
        let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -2.5];
        let (mut inner, drv) = rig_at(cfg, &q0, vec![0.0; 7]);
        // Force +18.0 N·m on J1 (threshold = 0.60 * 28 = 16.8 N·m, sign = +1).
        drv.with(|s| s.forced_torque[0] = Some(18.0));
        for _ in 0..4 {
            inner.tick(DT);
        }
        let hold = inner.torque_guard.hold.expect("torque guard must trip");
        assert_eq!(hold.joint, 0);
        assert_eq!(hold.sign, 1.0);
        assert!(inner.safety.state().is_operational(), "torque trip should hold without spurious fault");

        // Relax torque slightly below trip threshold while keeping hold active.
        drv.with(|s| s.forced_torque[0] = Some(5.0));
        // Even if commanded velocity tries to point in the +1 (push) direction, tracking lead
        // must NEVER push q_out past hold_q in the push direction.
        inner.commanded_velocities[0] = 0.03;
        let jt = inner.config.joint_tracking.as_ref().unwrap().clone();
        let out_push = inner.compute_position_lead_output(DT, &jt).unwrap();
        assert!(
            (out_push.positions[0] - hold.hold_q) * hold.sign <= 1e-6,
            "lead pushed into torque hold: q_out={} vs hold_q={}",
            out_push.positions[0],
            hold.hold_q
        );

        // Relieving direction (-1): lead is allowed strictly on the relieving side.
        inner.commanded_velocities[0] = -0.02;
        let out_retreat = inner.compute_position_lead_output(DT, &jt).unwrap();
        assert!(
            (out_retreat.positions[0] - hold.hold_q) * hold.sign <= 1e-6,
            "retreat must stay on relieving side: q_out={} vs hold_q={}",
            out_retreat.positions[0],
            hold.hold_q
        );
    }

    // --- (e) Jaw squeeze numerical check: 7-DOF B601-DM and 6-DOF (5+1) follower ---
    {
        let run_jaw = |enabled: bool| -> Vec<(f32, f32, f32)> {
            let cfg = ArmConfig {
                lease_timeout_ms: 600_000,
                workspace: None,
                joint_tracking: Some(lead_config(enabled, 0.68)),
                ..ArmConfig::rebot_dm()
            };
            let q0 = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, -4.0];
            let (mut inner, drv) = rig_at(cfg, &q0, vec![0.68, 0.0, 0.0, 0.0, 0.0, 0.0, 0.22]);
            drv.with(|s| s.gripper_block = Some((6, -1.75, 25.0)));
            let epoch = inner.safety.epoch_id();
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                    GripperRequest {
                        command: GripperCommand::Close,
                        fraction: None,
                        grasp: true,
                        speed: 1.0,
                        timeout_s: Some(6.0),
                        tag: None,
                    },
                    epoch,
                )) } }
                .unwrap();
            let mut trace = Vec::new();
            for _ in 0..160 {
                let obs = inner.tick(DT);
                let q_out = drv.with(|s| s.written.last().unwrap()[6].position);
                trace.push((q_out, obs.positions[6], obs.torques[6]));
            }
            trace
        };

        let jaw_off = run_jaw(false);
        let jaw_on = run_jaw(true);
        assert_eq!(jaw_off.len(), jaw_on.len());
        let mut peak_squeeze_cmd = f32::NEG_INFINITY;
        for (k, ((co, mo, to), (cn, mn, tn))) in jaw_off.iter().zip(&jaw_on).enumerate() {
            assert_eq!(co.to_bits(), cn.to_bits(), "7-DOF jaw tick {k} command mismatch");
            assert_eq!(mo.to_bits(), mn.to_bits(), "7-DOF jaw tick {k} measured mismatch");
            assert_eq!(to.to_bits(), tn.to_bits(), "7-DOF jaw tick {k} torque mismatch");
            peak_squeeze_cmd = peak_squeeze_cmd.max(*cn);
        }
        // Verify contact + squeeze actually occurred past the rigid object at -1.75 rad.
        assert!(peak_squeeze_cmd > -1.75, "expected squeeze past contact -1.75, got {peak_squeeze_cmd}");

        // 6-DOF (5 arm joints + gripper at index 5) follower bypass check.
        let so101_path = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
        let run_6dof_jaw = |enabled: bool| -> Vec<f32> {
            let mut cfg = ArmConfig::from_profile_file(so101_path).unwrap();
            cfg.lease_timeout_ms = 600_000;
            cfg.workspace = None;
            cfg.joint_tracking = Some(JointTrackingConfig {
                enabled,
                joints: (0..cfg.arm_dof())
                    .map(|_| JointTrackingJoint {
                        strategy: TrackingStrategy::PositionLead,
                        lag_s: 0.40,
                        max_lead_rad: 0.030,
                        ..Default::default()
                    })
                    .collect(),
            });
            cfg.validate().unwrap();
            assert_eq!((cfg.dof, cfg.arm_dof(), cfg.gripper_index()), (6, 5, Some(5)));
            let mut q0 = cfg.home_positions.clone();
            let g_idx = cfg.gripper_index().unwrap();
            q0[g_idx] = cfg.gripper_policy.as_ref().unwrap().open_rad;
            let (mut inner, drv) = rig_at(cfg, &q0, vec![0.40, 0.0, 0.0, 0.0, 0.0, 0.15]);
            drv.with(|s| s.include_gravity_torque = false);
            let epoch = inner.safety.epoch_id();
            { let s = inner.current_admission_stamp(); { let __s = s; inner.check_admission(__s).map_err(armd::ArmError::from).and_then(|__a| armd::SupervisorInner::start_gripper(__a,
                    GripperRequest {
                        command: GripperCommand::Close,
                        fraction: None,
                        grasp: false,
                        speed: 1.0,
                        timeout_s: Some(5.0),
                        tag: None,
                    },
                    epoch,
                )) } }
                .unwrap();
            let mut cmds = Vec::new();
            for _ in 0..80 {
                let obs = inner.tick(DT);
                let q_out = drv.with(|s| s.written.last().unwrap()[g_idx].position);
                assert_eq!(q_out.to_bits(), obs.commanded_positions[g_idx].to_bits(), "6-DOF gripper must never get lead");
                cmds.push(q_out);
            }
            cmds
        };
        let cmds_off = run_6dof_jaw(false);
        let cmds_on = run_6dof_jaw(true);
        assert_eq!(cmds_off, cmds_on);
    }
}
