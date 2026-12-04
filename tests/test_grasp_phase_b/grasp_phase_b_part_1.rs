#[path = "../common/mod.rs"]
mod common;

use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget, MotorCurrentCap,
    PosForceEmitOutcome, PosForceIntent, PosForceIntentKind, PosForceIntentStamp, PosForceTxStatus,
    TorqueOutcome, TorqueProgress, TxBatchOutcome,
};
use armd::grasp::{
    self, BoxFuture, CamModel, Detection, DetectionFrame, DetectionSource, GraspDeps, GraspSetup,
    ModeInfo, ProviderModels, ResidentModels,
};
use armd::grasp_select::{self, PregraspMode, Strategy};
use armd::kinematics::{self, Pose, Vec3};
use armd::macro_action::{ActionId, ChildSpec, ChildTicket};
use armd::model::{CameraMount, JointState, KeepoutBox};
use armd::place;
use armd::rt_core::broker::{ClientId, DeliveryDecision, Outcome, Reply, Submit};
use armd::rt_core::config_iface::{ConfigDomain, ConfigProposal};
use armd::rt_core::executor::{ExecutorConfig, RtExecutorHandle};
use armd::rt_core::ops::{PlanSlot, Primitive};
use armd::rt_core::requests::actions::{
    install_begin_macro_admitted, install_macro_child, prepare_child_cartesian_slot_with_options,
    ActionSnapshot, ActionStamp, ActionSubmit, FinishMacroSpec, FinishState, HeldUpdate,
    MacroChildPayload, OwnerCheckCtx, PreparedApproachLeg, ResolvedCartesianLegs, StagedAction,
    StagedQuinticLeg, DEFAULT_ACTION_DEADLINE,
};
use armd::rt_core::requests::config::{
    run_config_commit, ConfigAuthContext, ConfigCandidate, ConfigCommitPlan, ConfigWriteOp,
    ReservePrecheck,
};
use armd::rt_core::requests::lease::{
    install_lease_acquire, ConnectionHandle, LeaseAcquire, LeaseInstallCtx, LeaseRelease,
    LeaseRequest,
};
use armd::rt_core::urgent::UrgentStop;
use armd::supervisor::OWNER_EXECUTOR;
use armd::{ArmConfig, ArmError, ArmSupervisor, SupervisorInner};
use serde_json::{json, Value};

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Owner {
    Legacy,
    Executor,
}

impl Owner {
    const BOTH: [Self; 2] = [Self::Legacy, Self::Executor];
}

// ---- Simulated Driver with TX Recording, Object Contact, Early Obstruction & Fault Injection ----

#[derive(Debug, Clone)]
struct ContactInject {
    pregrasp_tcp: Vec3,
    grasp_tcp: Vec3,
    trigger_from_pregrasp_m: f64,
    min_rem_to_grasp_m: f64,
    residual_nm: f32,
    armed: bool,
    fired: bool,
}

struct DriverSim {
    enabled: bool,
    pos: [f32; 7],
    vel: [f32; 7],
    tau: [f32; 7],
    open_rad: f32,
    closed_rad: f32,
    /// When `Some(j7)`, jaws stall at `j7` with holding torque when closing past it.
    object_j7: Option<f32>,
    /// When `Some(z)`, object slips out once TCP z exceeds `z` (for `DROPPED` test).
    drop_after_z: Option<f64>,
    dropped: bool,
    /// Optional early obstruction during insertion (for `COLLISION` test).
    contact: Option<ContactInject>,
    /// Simulated feedback and ordinary TX loss. Measured hold has its own TX path.
    inject_fault: bool,
    /// A live over-temperature sample with the transport still working.
    fault_temperature: Option<f32>,
    /// Owner feedback cutoff in the same ordered logs as output.
    fault_cutoff: Option<(usize, usize)>,
    /// Most recent measured pose reported to the driver caller.
    last_feedback_pose: [f32; 7],
    /// Enabled ordinary writes attempted after the first failed feedback read.
    fault_motion_attempts: usize,
    /// Realistic per-read feedback sequence and timestamp.
    fb_seq: u64,
    fb_instant: Instant,
    /// When true, expose active `PosForce` J7 mode and move J7 ONLY via `emit_pos_force_j7`.
    pos_force_active: bool,
    external_pf: bool,
    /// Every emitted J7 PosForce intent: `(timestamp, kind, is_stale, measured_pos_before_step)`.
    pf_intent_log: Vec<(Instant, PosForceIntentKind, bool, [f32; 7])>,
    /// Every TX write `(timestamp, enabled, is_estop_hold, target_positions)`.
    tx_log: Vec<(Instant, bool, bool, [f32; 7])>,
    /// Counts distinct close transitions (from open-side toward closed-side) to prove no regrip.
    close_transitions: usize,
    last_j7_cmd: f32,
    in_close_stroke: bool,
    arm_model: armd::chain::ArmModel,
    tcp_offset: [f64; 3],
}

struct PhaseBDriver {
    sim: Arc<Mutex<DriverSim>>,
}

fn fill_feedback(sim: &DriverSim, out: &mut Vec<JointState>) {
    out.clear();
    for i in 0..7 {
        out.push(JointState {
            position: sim.pos[i],
            velocity: sim.vel[i],
            torque: sim.tau[i],
            temperature: if i == 0 { sim.fault_temperature.unwrap_or(30.0) } else { 30.0 },
        });
    }
}

impl PhaseBDriver {
    fn new(
        cfg: &ArmConfig,
        q0: &[f32; 7],
        object_j7: Option<f32>,
        pos_force_active: bool,
    ) -> (Self, Arc<Mutex<DriverSim>>) {
        let gp = cfg.gripper_policy.as_ref().expect("gripper policy");
        let sim = Arc::new(Mutex::new(DriverSim {
            enabled: false,
            pos: *q0,
            vel: [0.0; 7],
            tau: [0.0; 7],
            open_rad: gp.open_rad,
            closed_rad: gp.closed_rad,
            object_j7,
            drop_after_z: None,
            dropped: false,
            contact: None,
            inject_fault: false,
            fault_temperature: None,
            fault_cutoff: None,
            last_feedback_pose: *q0,
            fault_motion_attempts: 0,
            fb_seq: 1,
            fb_instant: Instant::now(),
            pos_force_active,
            external_pf: false,
            pf_intent_log: Vec::new(),
            tx_log: Vec::new(),
            close_transitions: 0,
            last_j7_cmd: q0[6],
            in_close_stroke: false,
            arm_model: cfg.arm_model.clone(),
            tcp_offset: cfg.active_tool.tcp_offset_m,
        }));
        (Self { sim: Arc::clone(&sim) }, sim)
    }

    fn apply_j7_target(s: &mut DriverSim, desired_j7: f32, max_step: Option<f32>) {
        let close_dir = if s.closed_rad >= s.open_rad { 1.0f32 } else { -1.0f32 };
        let next_cmd = match max_step {
            Some(step) if step.is_finite() && step > 0.0 => {
                let d = desired_j7 - s.pos[6];
                if d.abs() <= step {
                    desired_j7
                } else {
                    s.pos[6] + step.copysign(d)
                }
            }
            _ => desired_j7,
        };
        let dj7 = (next_cmd - s.last_j7_cmd) * close_dir;
        if dj7 > 0.005 {
            if !s.in_close_stroke {
                s.close_transitions += 1;
                s.in_close_stroke = true;
            }
        } else if dj7 < -0.005 {
            s.in_close_stroke = false;
        }
        s.last_j7_cmd = next_cmd;
        let eff_obj = if s.dropped { None } else { s.object_j7 };
        if let Some(obj_j7) = eff_obj {
            let past_obj = (next_cmd - obj_j7) * close_dir >= 0.0;
            if past_obj {
                s.pos[6] = obj_j7;
                s.vel[6] = 0.0;
                s.tau[6] = 1.5 * close_dir;
                return;
            }
        }
        s.vel[6] = (next_cmd - s.pos[6]) / 0.02;
        s.pos[6] = next_cmd;
        s.tau[6] = 0.0;
    }
}

armd::memory_rt_ext!(PhaseBDriver);

impl ArmDriver for PhaseBDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            torque_feedback: true,
            temperature_feedback: true,
            ..Default::default()
        }
    }
    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }
    fn is_feedback_valid(&self) -> bool {
        !self.sim.lock().unwrap().inject_fault
    }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let now = Instant::now();
        let ts = self.sim.lock().unwrap().fb_instant;
        vec![Some(now.saturating_duration_since(ts)); 7]
    }
    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(self.sim.lock().unwrap().fb_instant); 7]
    }
    fn feedback_seqs(&self) -> Vec<u64> {
        vec![self.sim.lock().unwrap().fb_seq; 7]
    }
    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        vec![Some(self.sim.lock().unwrap().fb_instant); 7]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let now = Instant::now();
        let ts = self.sim.lock().unwrap().fb_instant;
        let age = now.saturating_duration_since(ts);
        out.clear();
        out.extend(std::iter::repeat_n(Some(age), 7));
    }
    fn feedback_all_within(&self, dof: usize, _max_age: Duration) -> bool {
        dof == 7 && !self.sim.lock().unwrap().inject_fault
    }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let now = Instant::now();
        let ts = self.sim.lock().unwrap().fb_instant;
        let ms = now.saturating_duration_since(ts).as_millis() as u64;
        out.clear();
        out.extend(std::iter::repeat_n(Some(ms), 7));
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let ts = self.sim.lock().unwrap().fb_instant;
        out.clear();
        out.extend(std::iter::repeat_n(Some(ts), 7));
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        let seq = self.sim.lock().unwrap().fb_seq;
        out.clear();
        out.extend(std::iter::repeat_n(seq, 7));
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let ts = self.sim.lock().unwrap().fb_instant;
        out.clear();
        out.extend(std::iter::repeat_n(Some(ts), 7));
    }
    fn enable_state(&self) -> EnableState {
        if self.sim.lock().unwrap().enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(7);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        if s.inject_fault || s.fault_temperature.is_some() {
            let cutoff = (s.tx_log.len(), s.pf_intent_log.len());
            s.fault_cutoff.get_or_insert(cutoff);
        }
        if s.inject_fault {
            return Err(ArmDriverError::HardwareFault("injected Phase B driver fault".into()));
        }
        s.fb_seq = s.fb_seq.saturating_add(1);
        s.fb_instant = Instant::now();
        s.last_feedback_pose = s.pos;
        fill_feedback(&s, out);
        Ok(())
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        let s = self.sim.lock().unwrap();
        if s.inject_fault {
            return None;
        }
        fill_feedback(&s, out);
        Some(())
    }
    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _dl: Instant,
        _max: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((7, false))
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        if s.inject_fault {
            if s.fault_cutoff.is_some() && s.enabled {
                s.fault_motion_attempts += 1;
            }
            return Err(ArmDriverError::HardwareFault("injected Phase B driver TX fault".into()));
        }
        let mut cmd = s.pos;
        for (i, t) in targets.iter().take(7).enumerate() {
            cmd[i] = t.position;
        }
        let now = Instant::now();
        let enabled = s.enabled;
        s.tx_log.push((now, enabled, false, cmd));
        if !enabled {
            return Ok(());
        }

        // When PosForce is active with external emitter, J7 moves ONLY via `emit_pos_force_j7`!
        let pos_force_external = s.pos_force_active && s.external_pf;
        if !pos_force_external {
            let close_dir = if s.closed_rad >= s.open_rad { 1.0f32 } else { -1.0f32 };
            let dj7 = (cmd[6] - s.last_j7_cmd) * close_dir;
            if dj7 > 0.005 {
                if !s.in_close_stroke {
                    s.close_transitions += 1;
                    s.in_close_stroke = true;
                }
            } else if dj7 < -0.005 {
                s.in_close_stroke = false;
            }
            s.last_j7_cmd = cmd[6];
        }

        // Arm joints 0..6: check optional early contact obstruction (only armed AFTER arriving
        // at pregrasp with open jaws, so pregrasp transition itself is never obstructed!).
        let mut obstructed = false;
        let cur_end = s.arm_model.fk_f32(&s.pos);
        let cur_tcp = cur_end.map(|e| armd::motion::end_to_tcp(&e, &s.tcp_offset));
        let cmd_tcp = s
            .arm_model
            .fk_f32(&cmd)
            .map(|e| armd::motion::end_to_tcp(&e, &s.tcp_offset));
        let jaws_open = (s.pos[6] - s.open_rad).abs() < 0.6;
        if let (Some(ref mut ci), Some(tcp)) = (s.contact.as_mut(), cur_tcp) {
            let d_pre = kinematics::norm(&kinematics::sub(&tcp.p, &ci.pregrasp_tcp));
            let d_grasp = kinematics::norm(&kinematics::sub(&tcp.p, &ci.grasp_tcp));
            if !ci.armed && jaws_open && d_pre < 0.008 {
                ci.armed = true;
            }
            if ci.armed && !ci.fired && d_pre >= ci.trigger_from_pregrasp_m && d_grasp >= ci.min_rem_to_grasp_m {
                ci.fired = true;
                obstructed = true;
            } else if ci.fired {
                // Once fired, check if command is still pushing deeper toward grasp_tcp;
                // once moving back toward pregrasp_tcp, clear obstruction so withdrawal runs!
                if let Some(ct) = cmd_tcp {
                    let cmd_d_grasp = kinematics::norm(&kinematics::sub(&ct.p, &ci.grasp_tcp));
                    if cmd_d_grasp <= d_grasp + 0.002 {
                        obstructed = true;
                    }
                }
            }
        }

        // Gravity torques for realistic J2/J3 residual (gravity + obstruction residual).
        let grav = s.arm_model.gravity_torques(&s.pos).unwrap_or([0.0; 8]);
        for i in 0..6 {
            if obstructed {
                s.vel[i] = 0.0;
                s.tau[i] = grav[i];
            } else {
                s.vel[i] = (cmd[i] - s.pos[i]) / 0.02;
                s.pos[i] = cmd[i];
                s.tau[i] = grav[i];
            }
        }
        if obstructed {
            let res = s.contact.as_ref().map_or(0.0, |c| c.residual_nm);
            s.tau[1] = grav[1] + res;
        }

        // Check post-lift drop trigger (only after the gripper has actually closed at least once).
        if s.close_transitions >= 1 {
            if let (Some(dz), Some(end)) = (s.drop_after_z, s.arm_model.fk_f32(&s.pos)) {
                let tcp = armd::motion::end_to_tcp(&end, &s.tcp_offset);
                if tcp.p[2] >= dz {
                    s.dropped = true;
                }
            }
        }

        // Gripper joint 6: stall on object when closing unless dropped (only when non-PosForce).
        if !pos_force_external {
            let close_dir = if s.closed_rad >= s.open_rad { 1.0f32 } else { -1.0f32 };
            let eff_obj = if s.dropped { None } else { s.object_j7 };
            if let Some(obj_j7) = eff_obj {
                let past_obj = (cmd[6] - obj_j7) * close_dir >= 0.0;
                if past_obj {
                    s.pos[6] = obj_j7;
                    s.vel[6] = 0.0;
                    s.tau[6] = 1.5 * close_dir;
                } else {
                    s.vel[6] = (cmd[6] - s.pos[6]) / 0.02;
                    s.pos[6] = cmd[6];
                    s.tau[6] = 0.0;
                }
            } else {
                s.vel[6] = (cmd[6] - s.pos[6]) / 0.02;
                s.pos[6] = cmd[6];
                s.tau[6] = 0.0;
            }
        }
        Ok(())
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        self.write_joint_targets(targets)?;
        Ok(TxBatchOutcome::Complete)
    }
    fn write_estop_hold(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        let mut cmd = s.pos;
        for (i, t) in targets.iter().take(7).enumerate() {
            cmd[i] = t.position;
        }
        let enabled = s.enabled;
        s.tx_log.push((Instant::now(), enabled, true, cmd));
        Ok(())
    }
    fn write_estop_hold_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<TxBatchOutcome, ArmDriverError> {
        self.write_estop_hold(targets)?;
        Ok(TxBatchOutcome::Complete)
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        s.enabled = enable;
        Ok(())
    }
    fn begin_torque_budgeted(
        &mut self,
        enable: bool,
        _max: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        s.enabled = enable;
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn poll_torque_budgeted(
        &mut self,
        _dl: Instant,
        _max: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
    fn abort_enable(&mut self) {}
    fn torque_transition_pending(&self) -> bool {
        false
    }
    armd::ext_accessors!(pos_force);
}
impl armd::driver::PosForceExt for PhaseBDriver {
    fn motor_current_cap(&self) -> Option<MotorCurrentCap> {
        let s = self.sim.lock().unwrap();
        s.pos_force_active.then_some(MotorCurrentCap {
            joint: 6,
            mode: "pos_force",
            current_raw: Some(2500),
            active: true,
            calibrated: true,
            ceiling_torque_nm: Some(1.5),
            torque_reference: None,
            close_speed_rad_s: Some(2.0),
            note: "phase_b_sim_pos_force",
        })
    }
    fn set_external_pos_force_emitter(&mut self, enabled: bool) { self.sim.lock().unwrap().external_pf = enabled; }
    fn pos_force_feedback_fresh(&self) -> bool { !self.sim.lock().unwrap().inject_fault }
    fn pos_force_last_fresh_position(&self) -> Option<f32> { Some(self.sim.lock().unwrap().pos[6]) }
    fn emit_pos_force_j7(
        &mut self,
        intent: PosForceIntent,
        current: PosForceIntentStamp,
    ) -> Result<PosForceEmitOutcome, ArmDriverError> {
        let mut s = self.sim.lock().unwrap();
        if !s.pos_force_active {
            return Ok(PosForceEmitOutcome::NotApplicable);
        }
        let stale = intent.stamp.is_stale_against(current);
        let snap_pos = s.pos;
        s.pf_intent_log.push((Instant::now(), intent.kind, stale, snap_pos));
        if s.enabled && !s.inject_fault {
            if let PosForceIntentKind::Target { position, velocity, .. } = intent.kind {
                if !stale {
                    let step = velocity.filter(|v| v.is_finite() && *v > 0.0).map(|v| v * 0.02);
                    Self::apply_j7_target(&mut s, position, step);
                }
            } else {
                // Hold / Stop keeps current measured J7 stationary (maintaining stall torque if holding).
                s.vel[6] = 0.0;
                let close_dir = if s.closed_rad >= s.open_rad { 1.0f32 } else { -1.0f32 };
                let eff_obj = if s.dropped { None } else { s.object_j7 };
                if let Some(obj_j7) = eff_obj {
                    if (s.pos[6] - obj_j7).abs() < 0.05 {
                        s.tau[6] = 1.5 * close_dir;
                    }
                } else {
                    s.tau[6] = 0.0;
                }
            }
        }
        Ok(PosForceEmitOutcome::Sent {
            joint: 6,
            freeze: false,
            pf_status: PosForceTxStatus::Fresh,
        })
    }
}

// ---- Simulated Vision Source for Phase B Revalidation ----

struct VisionState {
    poly: Vec<[f64; 2]>,
    height_m: f64,
    table_z: f64,
    label: String,
    shift_xy: [f64; 2],
    rotate_deg: f64,
    visible: bool,
    duplicate_near: bool,
    stale_frames: bool,
    repeat_frame_id: Option<u64>,
    omit_policy_captured_at: bool,
    per_request: bool,
    mode_generation: Option<u64>,
    frame_generation: Option<u64>,
    preflight_delay: Option<Duration>,
    on_frame_hook: Option<Arc<dyn Fn(u64) + Send + Sync>>,
}

struct PhaseBVision {
    sup: Arc<ArmSupervisor>,
    cam: CamModel,
    arm_model: armd::chain::ArmModel,
    next_id: AtomicU64,
    mode_info_calls: AtomicU64,
    state: Mutex<VisionState>,
}

impl PhaseBVision {
    fn new(
        sup: Arc<ArmSupervisor>,
        cam: CamModel,
        arm_model: armd::chain::ArmModel,
        poly: Vec<[f64; 2]>,
        height_m: f64,
        table_z: f64,
    ) -> Arc<Self> {
        Arc::new(Self {
            sup,
            cam,
            arm_model,
            next_id: AtomicU64::new(10),
            mode_info_calls: AtomicU64::new(0),
            state: Mutex::new(VisionState {
                poly,
                height_m,
                table_z,
                label: "banana".into(),
                shift_xy: [0.0, 0.0],
                rotate_deg: 0.0,
                visible: true,
                duplicate_near: false,
                stale_frames: false,
                repeat_frame_id: None,
                omit_policy_captured_at: false,
                per_request: true,
                mode_generation: Some(1),
                frame_generation: Some(1),
                preflight_delay: None,
                on_frame_hook: None,
            }),
        })
    }

    fn transformed_poly(st: &VisionState) -> Vec<[f64; 2]> {
        let c = armd::grasp_select::geometry::centroid(&st.poly);
        let (sn, cs) = st.rotate_deg.to_radians().sin_cos();
        st.poly
            .iter()
            .map(|p| {
                let dx = p[0] - c[0];
                let dy = p[1] - c[1];
                [
                    c[0] + dx * cs - dy * sn + st.shift_xy[0],
                    c[1] + dx * sn + dy * cs + st.shift_xy[1],
                ]
            })
            .collect()
    }

    async fn build_frame(&self) -> DetectionFrame {
        let q = if self.sup.owner_mode() == OWNER_EXECUTOR {
            self.sup
                .hub()
                .latest()
                .map(|s| s.rt.positions.to_vec())
                .unwrap_or_else(|| vec![0.0; 7])
        } else {
            self.sup.inner().read().await.measured_positions.clone()
        };
        let pose = self.arm_model.fk(&kinematics::q6(&q));
        let (
            frame_id,
            captured_at,
            policy_captured_at,
            model_generation,
            detections,
            hook,
        ) = {
            let st = self.state.lock().unwrap();
            let fid = st
                .repeat_frame_id
                .unwrap_or_else(|| self.next_id.fetch_add(1, Ordering::SeqCst));
            let now = Instant::now();
            let cap = if st.stale_frames {
                now - Duration::from_secs(30)
            } else {
                now
            };
            let pol_cap = if st.omit_policy_captured_at { None } else { Some(cap) };
            let mut dets = Vec::new();
            if st.visible {
                let poly = Self::transformed_poly(&st);
                let mut b = [1.0f64, 1.0, 0.0, 0.0];
                let mut ok = true;
                for z in [st.table_z, st.table_z + st.height_m] {
                    for v in &poly {
                        if let Some(p) = self.cam.project(&pose, &[v[0], v[1], z]) {
                            let n = self.cam.to_norm(p);
                            b = [b[0].min(n[0]), b[1].min(n[1]), b[2].max(n[0]), b[3].max(n[1])];
                        } else {
                            ok = false;
                        }
                    }
                }
                if ok && b[2] > b[0] && b[3] > b[1] {
                    let contour: Option<Vec<[f64; 2]>> = poly
                        .iter()
                        .map(|v| {
                            self.cam
                                .project(&pose, &[v[0], v[1], st.table_z + st.height_m * 0.5])
                                .map(|p| self.cam.to_norm(p))
                        })
                        .collect();
                    let det = Detection {
                        label: st.label.clone(),
                        score: 0.92,
                        raw_score_valid: true,
                        box_norm: [
                            b[0].clamp(0.0, 1.0),
                            b[1].clamp(0.0, 1.0),
                            b[2].clamp(0.0, 1.0),
                            b[3].clamp(0.0, 1.0),
                        ],
                        angle_deg: None,
                        angle_conf: None,
                        grasp_width_px: None,
                        mask_focus: false,
                        disp_fg: None,
                        disp_bg: None,
                        depth_conf: None,
                        length_px: None,
                        jaw_clear: None,
                        depth_angle_deg: None,
                        depth_angle_conf: None,
                        depth_width_px: None,
                        contour_norm: contour.map(Ok),
                    };
                    dets.push(det.clone());
                    if st.duplicate_near {
                        let mut dup = det;
                        dup.score = 0.90;
                        dup.box_norm = [
                            (dup.box_norm[0] + 0.015).clamp(0.0, 1.0),
                            (dup.box_norm[1] + 0.010).clamp(0.0, 1.0),
                            (dup.box_norm[2] + 0.015).clamp(0.0, 1.0),
                            (dup.box_norm[3] + 0.010).clamp(0.0, 1.0),
                        ];
                        dets.push(dup);
                    }
                }
            }
            (fid, cap, pol_cap, st.frame_generation, dets, st.on_frame_hook.clone())
        };
        if let Some(h) = hook {
            h(frame_id);
        }
        DetectionFrame {
            frame_id,
            captured_at,
            policy_captured_at,
            image_size_px: self.cam.size,
            detections,
            depth: None,
            model_generation,
        }
    }
}

impl DetectionSource for PhaseBVision {
    fn inference_enabled(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async { Ok(true) })
    }
    fn set_inference(&self, _enabled: bool) -> BoxFuture<'_, Result<(), String>> {
        Box::pin(async { Ok(()) })
    }
    fn next_frame(
        &self,
        _after: Option<u64>,
        _wait_ms: u64,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move {
            tokio::time::sleep(Duration::from_millis(8)).await;
            Ok(Some(self.build_frame().await))
        })
    }
    fn mode_info(&self) -> BoxFuture<'_, Result<ModeInfo, String>> {
        Box::pin(async move {
            self.mode_info_calls.fetch_add(1, Ordering::Relaxed);
            let (per_req, gen, delay) = {
                let st = self.state.lock().unwrap();
                (st.per_request, st.mode_generation, st.preflight_delay)
            };
            if let Some(d) = delay {
                tokio::time::sleep(d).await;
            }
            Ok(ModeInfo {
                reported: true,
                instance_id: None,
                per_request_pipelines: per_req,
                yolo_available: true,
                aruco_available: false,
                depth_available: false,
                gray_available: false,
                gray_format: Ok(None),
                upstream_loopback: true,
                depth_metric: false,
                model_kind: Some("segment".into()),
                vision: Ok(None),
                models: gen.map(|g| ProviderModels {
                    generation: g,
                    resident: ResidentModels {
                        detector: Some("yolo-seg".into()),
                        depth: None,
                    },
                    swap_state: "idle".into(),
                    swap_error: None,
                    catalogue: Default::default(),
                    catalogue_kinds: Default::default(),
                    catalogue_metric: Default::default(),
                    ion: None,
                }),
            })
        })
    }
    fn per_request_pipelines(&self) -> BoxFuture<'_, Result<bool, String>> {
        Box::pin(async move { Ok(self.state.lock().unwrap().per_request) })
    }
    fn trigger_with_focus(
        &self,
        _pipelines: &'static [&'static str],
        _wait_ms: u64,
        _focus: Option<&grasp::MaskFocus>,
    ) -> BoxFuture<'_, Result<Option<DetectionFrame>, String>> {
        Box::pin(async move { Ok(Some(self.build_frame().await)) })
    }
}

// ---- Scene & Dual-Owner Rig Helpers ----

fn banana(mid: [f64; 2], rc: f64, half_deg: f64, w: f64, turn_deg: f64) -> Vec<[f64; 2]> {
    let n = 12;
    let (h, t) = (half_deg.to_radians(), turn_deg.to_radians());
    let mut pts = Vec::new();
    for k in 0..=n {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc + w / 2.0) * a.cos(), (rc + w / 2.0) * a.sin()]);
    }
    for k in (0..=n).rev() {
        let a = -h + 2.0 * h * k as f64 / n as f64;
        pts.push([(rc - w / 2.0) * a.cos(), (rc - w / 2.0) * a.sin()]);
    }
    pts.iter()
        .map(|p| {
            let x = p[0] - rc;
            let (xr, yr) = (x * t.cos() - p[1] * t.sin(), x * t.sin() + p[1] * t.cos());
            [mid[0] + xr, mid[1] + yr]
        })
        .collect()
}

fn fast_mounted_config() -> (ArmConfig, GraspSetup) {
    let mut c = ArmConfig {
        collision: None,
        lease_timeout_ms: 600_000,
        ..ArmConfig::rebot_dm()
    };
    c.camera_mount = CameraMount {
        rot_deg: 90.0,
        tilt_deg: -38.0,
        offset_m: Some([-0.0731, 0.0005, 0.0660]),
        ..CameraMount::default()
    };
    if let Some(gp) = c.gripper_policy.as_mut() {
        gp.close_speed_rad_s = Some(2.0);
    }
    if let Some(dg) = c.damiao_gripper.as_mut() {
        dg.close_speed_rad_s = 2.0;
    }
    let s = GraspSetup {
        fx_px: 824.0,
        fy_px: 824.0,
        camera_tilt_deg: -38.0,
        approach_speed_mps: 0.14,
        descend_speed_mps: 0.12,
        settle_delay_s: 0.02,
        post_lift_settle_ms: 40,
        lost_timeout_s: 0.35,
        lost_frames: 3,
        recheck_tol_px: 35.0,
        phase_timeout_s: 30.0,
        timeout_s: 60.0,
        ..GraspSetup::default()
    };
    (c, s)
}

fn solve_camera_down(config: &ArmConfig, setup: &GraspSetup, lens: Vec3) -> [f64; 6] {
    let arm = &config.arm_model;
    let cam = CamModel::assumed(arm, setup, &config.camera_mount);
    let az = lens[1].atan2(lens[0]);
    let r0 = kinematics::mat_mul(
        &kinematics::axis_r(&[0.0, 0.0, 1.0], az),
        &grasp::look_down(&arm.fk(&INSPECT).r),
    );
    let r = grasp::camera_down(&r0, &cam.rec);
    let off = kinematics::mat_vec(&r, &cam.offset);
    let goal = Pose::new(r, kinematics::sub(&lens, &off));
    let lo = [-3.1, -2.05, -2.6, -3.1, -2.05, -6.2];
    let hi = [3.1, 2.05, 2.6, 3.1, 2.05, 6.2];
    let mut q = INSPECT;
    q[0] = az;
    for _ in 0..200 {
        let sol = arm.solve_dls(&goal, &q, &lo, &hi, kinematics::PAR.w);
        q = sol.q;
        if sol.ok {
            return q;
        }
    }
    panic!("camera-down start at {lens:?} unreachable");
}

fn adaptive_request(cam: &CamModel, start: &Pose, table_z: f64, poly: &[[f64; 2]], h: f64) -> Value {
    let mut b = [1.0f64, 1.0, 0.0, 0.0];
    for z in [table_z, table_z + h] {
        for v in poly {
            let px = cam.to_norm(cam.project(start, &[v[0], v[1], z]).expect("in view"));
            b = [b[0].min(px[0]), b[1].min(px[1]), b[2].max(px[0]), b[3].max(px[1])];
        }
    }
    let contour: Vec<[f64; 2]> = poly
        .iter()
        .map(|v| cam.to_norm(cam.project(start, &[v[0], v[1], table_z + h / 2.0]).unwrap()))
        .collect();
    json!({
        "label": "banana",
        "box_norm": b,
        "frame_id": 7,
        "strategy": "adaptive",
        "evidence": {
            "contour": contour,
            "height_m": [h * 0.9, h],
            "payload_kg": 0.12
        }
    })
}

struct Rig {
    owner: Owner,
    sup: Arc<ArmSupervisor>,
    sim: Arc<Mutex<DriverSim>>,
    vision: Arc<PhaseBVision>,
    cam: CamModel,
    start_end: Pose,
    setup: GraspSetup,
    handle: Option<RtExecutorHandle>,
    sink_replies: Arc<Mutex<Vec<(ClientId, Reply)>>>,
    ticker_stop: Arc<AtomicBool>,
    conn_id: u64,
}

impl Rig {
    async fn start(
        owner: Owner,
        config: ArmConfig,
        setup: GraspSetup,
        q_arm: [f64; 6],
        poly: Vec<[f64; 2]>,
        height_m: f64,
        object_j7: Option<f32>,
        lease_enabled: bool,
    ) -> Self {
        Self::start_with_pos_force(owner, config, setup, q_arm, poly, height_m, object_j7, lease_enabled, false).await
    }

    async fn start_with_pos_force(
        owner: Owner,
        config: ArmConfig,
        setup: GraspSetup,
        q_arm: [f64; 6],
        poly: Vec<[f64; 2]>,
        height_m: f64,
        object_j7: Option<f32>,
        lease_enabled: bool,
        pos_force_active: bool,
    ) -> Self {
        let gp = config.gripper_policy.as_ref().expect("gripper policy");
        let start_j7 = gp.closed_rad;
        let q7: [f32; 7] = std::array::from_fn(|i| if i < 6 { q_arm[i] as f32 } else { start_j7 });
        let (drv, sim) = PhaseBDriver::new(&config, &q7, object_j7, pos_force_active);
        let cam = CamModel::assumed(&config.arm_model, &setup, &config.camera_mount);
        let start_end = config.arm_model.fk(&q_arm);
        let arm_model = config.arm_model.clone();
        let sup = Arc::new(ArmSupervisor::new(config).with_driver(Box::new(drv)));
        sup.set_lease_enabled(lease_enabled).await;
        {
            let mut inner = sup.inner().write().await;
            inner.set_grasp_setup(setup.clone());
            inner.commanded_positions = q7.to_vec();
            inner.measured_positions = q7.to_vec();
            inner.target_positions = q7.to_vec();
            if owner == Owner::Legacy {
                let _ = inner.register_live_connection(41);
                if lease_enabled {
                    let ch = ConnectionHandle::from_ws_id(41).unwrap();
                    let now = Instant::now();
                    install_lease_acquire(
                        &mut inner,
                        &LeaseAcquire {
                            connection: ch,
                            label: armd::model::HolderLabel::new("connection:41"),
                            has_label: true,
                        },
                        &LeaseInstallCtx {
                            expected_arm: armd::rt_core::ids::ArmId::LOCAL,
                            expected_boot: armd::rt_core::broker::BootId(1),
                            stamp_arm: armd::rt_core::ids::ArmId::LOCAL,
                            stamp_boot: armd::rt_core::broker::BootId(1),
                            now,
                            request_id: 1,
                            client: ClientId(41),
                            deadline: now + Duration::from_secs(5),
                            enforce_single_use: false,
                        },
                    )
                    .unwrap();
                }
            }
            if owner == Owner::Legacy {
                let stamp = inner.current_admission_stamp();
                let adm = inner.check_admission(stamp).unwrap();
                SupervisorInner::enable_torque(adm).unwrap();
            }
            for _ in 0..3 {
                inner.tick(0.02);
            }
        }
        let vision = PhaseBVision::new(sup.clone(), cam.clone(), arm_model, poly, height_m, setup.table_z_m);
        let sink_replies = Arc::new(Mutex::new(Vec::<(ClientId, Reply)>::new()));
        let ticker_stop = Arc::new(AtomicBool::new(false));
        let handle = match owner {
            Owner::Legacy => {
                sup.start_dispatcher().unwrap();
                let sup_t = sup.clone();
                let stop_t = ticker_stop.clone();
                tokio::spawn(async move {
                    while !stop_t.load(Ordering::Acquire) {
                        sup_t.tick(0.02).await;
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                });
                None
            }
            Owner::Executor => {
                let h = sup
                    .start_executor(ExecutorConfig::for_tests(Duration::from_millis(5)))
                    .await
                    .unwrap();
                sup.register_ws_connection(41).await.unwrap();
                assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
                assert!(
                    sup.inner().write().await.acquire_lease("probe").is_err(),
                    "legacy shell must be detached under OWNER_EXECUTOR"
                );
                let out = Arc::clone(&sink_replies);
                h.attach_external_reply_sink(Arc::new(move |c, r| {
                    out.lock().unwrap().push((c, r));
                    DeliveryDecision::Delivered
                }));
                for _ in 0..100 {
                    if sup.hub().latest().is_some_and(|s| !s.rt.owner.boot.is_zero()) {
                        break;
                    }
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                if lease_enabled {
                    let auth = sup.hub().latest().unwrap().rt.owner.authority;
                    let ch = ConnectionHandle::from_ws_id(41).unwrap();
                    let _ = h
                        .broker()
                        .lock()
                        .unwrap()
                        .submit(
                            ClientId(41),
                            1,
                            auth,
                            Instant::now() + Duration::from_secs(5),
                            Submit::Lease(LeaseRequest::Acquire(LeaseAcquire {
                                connection: ch,
                                label: armd::model::HolderLabel::new("connection:41"),
                                has_label: true,
                            })),
                        )
                        .unwrap();
                    for _ in 0..100 {
                        h.pump_broker_replies();
                        if sup.hub().latest().is_some_and(|s| s.rt.owner.authority.lease_generation > 0) {
                            break;
                        }
                        tokio::time::sleep(Duration::from_millis(5)).await;
                    }
                    assert!(
                        sup.hub().latest().unwrap().rt.owner.authority.lease_generation > 0,
                        "executor lease must be acquired"
                    );
                }
                armd::driver::rt_contract::testing::arm_executor_as(&h, 41).await;
                Some(h)
            }
        };
        Self {
            owner,
            sup,
            sim,
            vision,
            cam,
            start_end,
            setup,
            handle,
            sink_replies,
            ticker_stop,
            conn_id: 41,
        }
    }

    async fn admission_stamp(&self) -> armd::supervisor::AdmissionStamp {
        let mut s = if self.owner == Owner::Executor {
            self.sup.capture_admission_stamp()
        } else {
            self.sup.inner().read().await.current_admission_stamp()
        };
        s.connection_id = self.conn_id;
        s
    }

    async fn plan_and_stamp_adaptive(
        &self,
        body: &Value,
    ) -> Result<(grasp::PlannedGrasp, armd::supervisor::AdmissionStamp), ArmError> {
        let adm = self.admission_stamp().await;
        let pending = match self.owner {
            Owner::Legacy => {
                let inner = self.sup.inner().read().await;
                grasp::prepare(&inner, body, inner.safety.epoch_id())?
            }
            Owner::Executor => {
                let snap = ActionSnapshot::capture(
                    &self.sup,
                    adm,
                    Instant::now() + DEFAULT_ACTION_DEADLINE,
                )
                .await?;
                grasp::prepare_from_snapshot(&snap, body, snap.owner.authority.epoch)?
            }
        };
        let mut planned = tokio::task::spawn_blocking(move || grasp::plan(pending))
            .await
            .unwrap()?;
        grasp::preflight(self.vision.as_ref(), &mut planned).await?;
        Ok((planned, adm))
    }

    async fn plan_adaptive(&self, body: &Value) -> Result<grasp::PlannedGrasp, ArmError> {
        Ok(self.plan_and_stamp_adaptive(body).await?.0)
    }

    async fn start_adaptive_with_stamp(
        &self,
        planned: grasp::PlannedGrasp,
        adm: armd::supervisor::AdmissionStamp,
    ) -> Result<(u64, f64), ArmError> {
        match self.owner {
            Owner::Legacy => {
                let mut inner = self.sup.inner().write().await;
                grasp::begin_with_stamp(
                    &mut inner,
                    adm,
                    &self.sup,
                    self.vision.clone(),
                    planned,
                )
            }
            Owner::Executor => {
                grasp::begin_executor(&self.sup, adm, self.vision.clone(), planned).await
            }
        }
    }

    async fn start_adaptive(&self, planned: grasp::PlannedGrasp) -> Result<(u64, f64), ArmError> {
        let adm = self.admission_stamp().await;
        self.start_adaptive_with_stamp(planned, adm).await
    }

    async fn wait_action_end(&self, action_id: u64, timeout: Duration) -> (String, Option<String>, Option<bool>) {
        let dl = Instant::now() + timeout;
        match self.owner {
            Owner::Legacy => {
                while Instant::now() < dl {
                    {
                        let inner = self.sup.inner().read().await;
                        if let Some(a) = inner.last_action.as_ref().filter(|a| a.id == action_id) {
                            if a.state != "running" {
                                return (
                                    a.state.as_str().to_string(),
                                    a.code.as_ref().map(|c| c.as_str().to_string()),
                                    a.holding,
                                );
                            }
                        }
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
                panic!("legacy action {action_id} did not finish within {timeout:?}");
            }
            Owner::Executor => {
                let h = self.handle.as_ref().unwrap();
                while Instant::now() < dl {
                    h.pump_broker_replies();
                    let found = self.sink_replies.lock().unwrap().iter().find_map(|(_, r)| match r {
                        Reply::Terminal { action, outcome, .. } if *action == ActionId(action_id) => {
                            Some(*outcome)
                        }
                        _ => None,
                    });
                    if let Some(outcome) = found {
                        let (state, code) = match outcome {
                            Outcome::Completed => ("done".to_string(), None),
                            Outcome::Cancelled(_) | Outcome::Stopped | Outcome::Superseded => {
                                ("cancelled".to_string(), None)
                            }
                            Outcome::Failed(code) => ("failed".to_string(), Some(code.to_string())),
                        };
                        let holding = self
                            .sup
                            .hub()
                            .latest()
                            .map(|s| s.rt.owner.held.is_some());
                        return (state, code, holding);
                    }
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
                let latest = self.sup.hub().latest();
                panic!(
                    "executor action {action_id} did not finish within {timeout:?}; macro={:?} safety={:?}",
                    latest.as_ref().map(|s| s.rt.owner.macro_state),
                    latest.as_ref().map(|s| &s.obs.safety_state),
                );
            }
        }
    }

    fn executor_terminal_count(&self, action_id: u64) -> usize {
        if let Some(h) = self.handle.as_ref() {
            h.pump_broker_replies();
        }
        self.sink_replies
            .lock()
            .unwrap()
            .iter()
            .filter(|(_, r)| matches!(r, Reply::Terminal { action, .. } if *action == ActionId(action_id)))
            .count()
    }

    async fn held_label(&self) -> Option<String> {
        match self.owner {
            Owner::Legacy => self.sup.inner().read().await.held.as_ref().map(|h| h.label.clone()),
            Owner::Executor => self
                .sup
                .hub()
                .latest()
                .and_then(|s| s.rt.owner.held.map(|h| h.label.as_str().to_string())),
        }
    }

    async fn measured_positions(&self) -> [f32; 7] {
        let v = match self.owner {
            Owner::Legacy => self.sup.inner().read().await.measured_positions.clone(),
            Owner::Executor => self.sup.hub().latest().unwrap().rt.positions.to_vec(),
        };
        std::array::from_fn(|i| v[i])
    }

    async fn bump_grasp_setup_revision(&self) {
        let mut new_setup = self.setup.clone();
        new_setup.lift_height_m += 0.002;
        match self.owner {
            Owner::Legacy => {
                let mut inner = self.sup.inner().write().await;
                inner.set_grasp_setup(new_setup);
                inner.grasp_setup_revision += 1;
            }
            Owner::Executor => {
                let env = self.sup.hub().prep_env().unwrap();
                let latest = self.sup.hub().latest().unwrap();
                let auth = ConfigAuthContext {
                    admission: self.admission_stamp().await,
                    lease_holder: None,
                };
                let proposal = ConfigProposal {
                    domain: ConfigDomain::GraspSetup,
                    expected_revision: env.grasp_setup_revision,
                    candidate: armd::rt_core::config_iface::CandidateId(1),
                    stamp: armd::rt_core::broker::Stamp {
                        arm: latest.rt.owner.arm,
                        boot: latest.rt.owner.boot,
                        request: armd::rt_core::broker::RequestId(1),
                        client: ClientId(self.conn_id),
                        client_seq: 1,
                        authority: latest.rt.owner.authority,
                        deadline: Instant::now() + Duration::from_secs(5),
                    },
                };
                let plan = ConfigCommitPlan {
                    proposal,
                    auth,
                    precheck: ReservePrecheck::GraspSetup {
                        new_camera_tilt_deg: new_setup.camera_tilt_deg as f32,
                        allow_during_calibration_busy: false,
                    },
                    candidate: ConfigCandidate::GraspSetup {
                        setup: new_setup.clone(),
                        effective_floor: None,
                        ws_eval_bufs: None,
                    },
                    write: ConfigWriteOp::Volatile,
                    expected_workspace_revision: None,
                    expected_poses_revision: None,
                };
                run_config_commit(
                    &self.sup,
                    plan,
                    || Ok(()),
                    move |pub_cfg, act| {
                        pub_cfg.config.grasp = Some(new_setup);
                        pub_cfg.grasp_setup_revision = act.revision;
                    },
                )
                .await
                .expect("executor grasp_setup commit");
            }
        }
    }

    fn shutdown(mut self) {
        self.ticker_stop.store(true, Ordering::Release);
        if let Some(h) = self.handle.take() {
            h.stop_and_join();
        }
    }
}

// ============================================================================
// 1. Oblique Geometry End-to-End + J7 Intent Invariance + Place Handoff
// ============================================================================

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn phase_b_oblique_grasp_and_place_both_owners() {
    for owner in Owner::BOTH {
        let (cfg, mut setup) = fast_mounted_config();
        setup.tasks.insert("plain".into(), serde_json::from_value(json!({})).unwrap());
        setup.spill_safe_labels.push("banana".into());
        setup.spill_max_tilt_deg = 1.0;
        let gp = cfg.gripper_policy.clone().unwrap();
        let obj_j7 = gp.closed_rad + 0.35 * (gp.open_rad - gp.closed_rad);
        let q0 = solve_camera_down(&cfg, &setup, [0.42, 0.0, 0.26]);
        let poly = banana([0.42, 0.0], 0.12, 30.0, 0.034, 90.0);
        let rig = Rig::start(owner, cfg.clone(), setup.clone(), q0, poly.clone(), 0.035, Some(obj_j7), false).await;

        let mut req = adaptive_request(&rig.cam, &rig.start_end, setup.table_z_m, &poly, 0.035);
        req["task"] = json!("plain");
        let mut dry_req = req.clone();
        dry_req["dry_run"] = json!(true);
        let dry = grasp::dry_run_task(&rig.sup, rig.vision.as_ref(), &dry_req).await.fields();
        assert_eq!(dry["reachable"], json!(true), "{owner:?} dry: {dry:?}");
        assert_eq!(dry["legacy"]["reachable"], json!(false), "far banana must fail legacy IK");
        assert_eq!(dry["legacy"]["code"], json!("IK_UNREACHABLE"));
        assert_eq!(dry["strategy"], json!("adaptive"));
        assert_eq!(dry["outcome"], json!("selected"));
        let tilt = dry["selected_candidate"]["tilt_deg"].as_f64().unwrap();
        assert!(tilt > 5.0, "{owner:?}: expected oblique tilt > 5 deg, got {tilt}");
        assert!(dry["expected_duration_s"].as_f64().unwrap() > 0.0);

        let mode_calls_before = rig.vision.mode_info_calls.load(Ordering::Relaxed);
        let planned = rig.plan_adaptive(&req).await.expect("adaptive plan");
        let route = planned.adaptive.as_ref().unwrap().route.clone();
        assert!(route.tilt_deg > 5.0, "live route must select oblique pose");
        assert!(
            (route.budget.nominal_total_s - dry["expected_duration_s"].as_f64().unwrap()).abs() < 1e-3,
            "dry-run / live duration parity"
        );

        let tx_start = rig.sim.lock().unwrap().tx_log.len();
        let (id, _dur) = rig.start_adaptive(planned).await.expect("begin adaptive");
        let (state, code, holding) = rig.wait_action_end(id, Duration::from_secs(20)).await;
        assert_eq!((state.as_str(), code.as_deref(), holding), ("done", None, Some(true)), "{owner:?}");
        assert_eq!(rig.held_label().await.as_deref(), Some("banana"), "{owner:?}");
        let action = rig.sup.get_observation().await.action.unwrap();
        assert_eq!((action.id, action.task.as_deref()), (id, Some("plain")), "{owner:?}");
        assert_eq!(rig.vision.mode_info_calls.load(Ordering::Relaxed) - mode_calls_before, 1, "{owner:?}");
        if owner == Owner::Executor {
            assert_eq!(rig.executor_terminal_count(id), 1, "exactly one terminal");
        }

        // Verify J7 never moves simultaneously with arm joints (arm-only children lock J7;
        // gripper-only children move J7 while arm holds still).
        let log = rig.sim.lock().unwrap().tx_log[tx_start..].to_vec();
        let mut arm_only_ticks = 0usize;
        let mut j7_only_ticks = 0usize;
        for w in log.windows(2) {
            if !w[0].1 || !w[1].1 {
                continue;
            }
            let arm_d = (0..6).map(|i| (w[1].3[i] - w[0].3[i]).abs()).fold(0.0f32, f32::max);
            let j7_d = (w[1].3[6] - w[0].3[6]).abs();
            if arm_d > 5e-4 {
                arm_only_ticks += 1;
                assert!(
                    j7_d < 1e-4,
                    "{owner:?}: J7 moved ({j7_d}) during arm motion (arm_d={arm_d}) — J7 must be intent-only"
                );
            } else if j7_d > 5e-4 {
                j7_only_ticks += 1;
            }
        }
        assert!(arm_only_ticks > 10 && j7_only_ticks > 5, "{owner:?}: arm={arm_only_ticks}, j7={j7_only_ticks}");

        // Verify lifted TCP orientation preserved the oblique candidate orientation (never yaw_outward / look-down).
        let q_end = rig.measured_positions().await;
        let end_pose = cfg.arm_model.fk_f32(&q_end).unwrap();
        let tcp_end = armd::motion::end_to_tcp(&end_pose, &cfg.active_tool.tcp_offset_m);
        let rot_err_deg = kinematics::angle_between(&tcp_end.r, &route.plan.lift.r).to_degrees();
        assert!(rot_err_deg < 3.0, "{owner:?}: oblique orientation drifted by {rot_err_deg:.2} deg");

        // Follow-up `place` consumes `HeldObject` and clears `held` on BOTH owners!
        let place_body = json!({
            "position": [0.28, 0.08, setup.table_z_m + 0.04],
            "approach_height_m": 0.05,
            "release": true,
            "retreat": true
        });
        let place_id = match owner {
            Owner::Legacy => {
                let pending_p = {
                    let inner = rig.sup.inner().read().await;
                    place::prepare(&inner, &place_body, inner.safety.epoch_id()).unwrap()
                };
                let planned_p = place::plan(pending_p).unwrap();
                assert!(planned_p.orientation_levelled);
                let adm = rig.admission_stamp().await;
                let mut inner = rig.sup.inner().write().await;
                place::begin_with_stamp(&mut inner, adm, &rig.sup, planned_p).unwrap().0
            }
            Owner::Executor => {
                let adm = rig.admission_stamp().await;
                let snap = ActionSnapshot::capture(&rig.sup, adm, Instant::now() + DEFAULT_ACTION_DEADLINE).await.unwrap();
                let pending_p = place::prepare_from_snapshot(&snap, &place_body, snap.owner.authority.epoch).unwrap();
                let planned_p = place::plan(pending_p).unwrap();
                assert!(planned_p.orientation_levelled);
                place::begin_executor(&rig.sup, adm, planned_p).await.unwrap().0
            }
        };
        let (p_state, p_code, _) = rig.wait_action_end(place_id, Duration::from_secs(20)).await;
        assert_eq!((p_state.as_str(), p_code.as_deref()), ("done", None), "{owner:?}: place failed");
        assert_eq!(rig.held_label().await, None, "{owner:?}: place must clear HeldObject");
        let action = rig.sup.get_observation().await.action.unwrap();
        assert_eq!((action.id, action.orientation.as_deref()), (place_id, Some("levelled")), "{owner:?}");

        rig.shutdown();
    }
}
