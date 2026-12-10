// ============================================================================
// Single-entry-point authority check (reuses A1 AdmissionStamp/ClosedConnections/ConsumedStamps)
// ============================================================================

/// Caller authority context carried from ingress through staging, reservation, and activation.
#[derive(Debug, Clone, Copy)]
pub struct ConfigAuthContext {
    pub admission: AdmissionStamp,
    /// `Some((connection_id_label, lease_generation))` when a WS lease is required;
    /// `None` for lease-free REST writes (`POST /api/v1/tool/commissioning/confirm`).
    pub lease_holder: Option<(HolderLabel, u64)>,
}

/// Domain-specific precheck executed atomically on the owner inside [`ReserveConfig`].
pub enum ReservePrecheck {
    Keepout,
    Collision { enabling: bool },
    GripperCalibration { candidate_policy: Option<GripperPolicy> },
    PosesSave,
    PosesDelete { deleting_pose_id: HolderLabel },
    Sequences {
        steps: Option<Vec<Step>>,
        deleting_sequence_id: Option<HolderLabel>,
        /// Pose + replay-episode pins installed atomically on the owner when `Reserve` grants.
        reserved_pins: Option<crate::sequences::ReservedSequencePins>,
    },
    GraspSetup {
        new_camera_tilt_deg: f32,
        allow_during_calibration_busy: bool,
    },
    ToolCommissioning {
        tool_id: HolderLabel,
        tool_config_digest: HolderLabel,
    },
    Calibration {
        allow_during_calibration_busy: bool,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
        require_kinematics_disarmed: bool,
        expected_grasp_setup_revision: Option<u64>,
        /// A camera calibration apply: the camera epoch it was admitted in (fix7 3).
        expected_camera_epoch: Option<u64>,
    },
    SoftwareJointZero {
        allow_during_calibration_busy: bool,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
        expected_gripper_calib_revision: Option<u64>,
        is_hardware_motor_zero: bool,
    },
    MitCommissioning {
        allow_during_calibration_busy: bool,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
        require_driver: bool,
    },
}

/// Zero-allocation domain precondition bundle rechecked at pre-rename `VerifyAuthority`.
#[derive(Debug, Clone, Copy, Default)]
pub struct VerifyDomainChecks {
    pub expected_grasp_setup_revision: Option<u64>,
    pub expected_gripper_calib_revision: Option<u64>,
    pub require_workspace_unblocked: bool,
    pub require_kinematics_disarmed: bool,
    pub require_software_zero_idle: bool,
    pub require_mit_torque_off: bool,
    pub expected_txn_id: Option<u64>,
    pub operator_grant: Option<crate::auth::OperatorGrant>,
    /// The camera epoch must still be this one (a camera calibration apply, fix7 3).
    pub expected_camera_epoch: Option<u64>,
}

/// Kind of executor-mode calibration transaction started via `ConfigRequest::BeginCalibrationTxn`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalibrationTxnKind {
    /// Authoritative live-authority + `calibration_busy` check before body parsing for zero paths.
    IngressBusyCheck,
    /// Authoritative preflight (`begin_checks` + live lease/epoch/stop) before body parsing.
    CameraPreflight,
    CameraApply {
        require_kinematics_disarmed: bool,
        dry_run: bool,
    },
    CameraRestore,
    SoftwareZero {
        set_busy: bool,
    },
    MotorZero {
        set_busy: bool,
    },
    JointZeroRestore,
    MitTimeout {
        dry_run: bool,
    },
    MitQualification,
}

/// Stack-only snapshot returned by `BeginCalibrationTxn` / `SampleCalibrationState` (0 alloc on RT).
#[derive(Debug, Clone, Copy)]
pub struct CalibrationStateSample {
    pub positions: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub dof: usize,
    pub has_driver: bool,
    pub feedback_valid: bool,
    pub feedback_instants: [Option<Instant>; crate::rt_core::mailbox::MAX_DOF],
    pub is_torqued: bool,
    pub safety_state: SafetyStateTag,
    pub epoch_id: u64,
    pub calibration_revision: u64,
}

/// Pre-built candidate payload swapped into `SupervisorInner` in-place during [`ActivateConfig`].
pub enum ConfigCandidate {
    Keepout {
        profile_boxes: Vec<KeepoutBox>,
        runtime_boxes: Vec<KeepoutBox>,
        effective_boxes: Vec<KeepoutBox>,
        ws_eval_bufs: EvalBufs,
    },
    Collision {
        enabled: Option<bool>,
        sensitivity: Option<Sensitivity>,
    },
    GripperCalibration {
        offset_rad: Option<f32>,
        policy: GripperPolicy,
        jaw_opening: Option<JawOpening>,
        clear_stale: bool,
    },
    Poses {
        next_list: PoseList,
    },
    Sequences {
        next_file: SequenceFile,
    },
    GraspSetup {
        setup: GraspSetup,
        ws_eval_bufs: Option<EvalBufs>,
    },
    ToolCommissioning {
        tool_id: HolderLabel,
        tool_config_digest: HolderLabel,
        confirmed_at: String,
    },
    Calibration {
        calibration: Option<CalibrationFile>,
        #[cfg(feature = "policy-runtime")]
        calibration_digest: String,
        camera_mount: CameraMount,
        arm_model: ArmModel,
        kinematics_changed: bool,
        next_pose_list: Option<PoseList>,
        grasp_setup: Option<GraspSetup>,
        expected_grasp_setup_revision: Option<u64>,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
        effective_floor: Option<(f32, &'static str)>,
        ws_eval_bufs: Option<EvalBufs>,
    },
    SoftwareJointZero {
        new_offsets: [f32; crate::rt_core::mailbox::MAX_DOF],
        dof: usize,
        is_hardware_motor_zero: bool,
        zeroed_mask: u64,
        raw_after: [f32; crate::rt_core::mailbox::MAX_DOF],
        calibration: Option<CalibrationFile>,
        #[cfg(feature = "policy-runtime")]
        calibration_digest: String,
        next_arm_model: Option<ArmModel>,
        next_pose_list: Option<(PoseList, bool)>,
        next_gripper_stale: Option<CalibrationStale>,
        expected_gripper_calib_revision: Option<u64>,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
        effective_floor: Option<(f32, &'static str)>,
        ws_eval_bufs: Option<EvalBufs>,
        reset_gripper_baseline: bool,
        replacement_baseline: Option<crate::gripper_baseline::FreeTorqueBaseline>,
        replacement_baseline_pending: Option<Vec<crate::gripper_baseline::MoveRecord>>,
    },
    MitQualification {
        calibration: Option<CalibrationFile>,
        #[cfg(feature = "policy-runtime")]
        calibration_digest: String,
        expected_txn_id: Option<u64>,
        operator_grant: crate::auth::OperatorGrant,
    },
}

/// Reserve `proposal.domain` at `proposal.expected_revision` after authority + domain prechecks.
pub struct ReserveConfig {
    pub proposal: ConfigProposal,
    pub auth: ConfigAuthContext,
    pub precheck: ReservePrecheck,
    /// When `Some(rev)`, requires `core.workspace_revision == rev` (for candidates carrying
    /// workspace-dependent `EvalBufs`, floor, or camera-mount inputs).
    pub expected_workspace_revision: Option<u64>,
    /// When `Some(rev)`, requires `core.poses.revision == rev` (for candidates carrying
    /// precomputed `pose_tcps`).
    pub expected_poses_revision: Option<u64>,
}

/// Mark a granted reservation renamed on disk (`Reserved` -> `PersistedAwaitingActivation`).
pub struct PersistedConfig {
    pub reservation: Reservation,
    pub durability: Durability,
}

/// Activate a held reservation (volatile or persisted) by swapping `candidate` in-place.
pub struct ActivateConfig {
    pub reservation: Reservation,
    pub auth: ConfigAuthContext,
    /// Non-None if off-thread operator auth or connection lease generation was revoked
    /// after rename and before activation: owner enters `Reconciling` without mutating state.
    pub revoked_off_thread: Option<&'static str>,
    pub candidate: ConfigCandidate,
    /// Confirmed durability achieved before activation (`Durability::Durable` after parent-dir
    /// fsync succeeds, or `Durability::Volatile` when no disk file was written).
    pub durability: Durability,
    pub expected_workspace_revision: Option<u64>,
    pub expected_poses_revision: Option<u64>,
}

/// Release a held reservation (`Cleared` before rename; `Reconciling` after rename).
pub struct ReleaseConfig {
    pub reservation: Reservation,
}

/// Complete post-rename reconciliation once parent-directory fsync succeeds: rechecks live
/// authority (allowing the bounded reconciliation retry window) and domain invariants, swaps
/// `candidate` in-place, and calls `ConfigAuthority::finish_reconcile` to lift motion inhibit.
pub struct FinishReconcileConfig {
    pub domain: ConfigDomain,
    pub expected_from: u64,
    pub proposal: ConfigProposal,
    pub auth: ConfigAuthContext,
    pub candidate: ConfigCandidate,
    pub expected_workspace_revision: Option<u64>,
    pub expected_poses_revision: Option<u64>,
    /// When `Some(tid)`, atomically installs `calibration_busy = true; calibration_txn_id = Some(tid)`
    /// as `HoldState::Reconciling` clears so no new calibration can start before this retry unlinks
    /// its pending commit marker and calls `EndCalibrationTxn { txn_id: tid, force_reconcile: false }`.
    pub cleanup_marker_txn_id: Option<u64>,
}

/// Owner-routed gravity compensation request (mock zero-alloc; hardware uses PR0C ModeSwitch).
pub enum GravityCompOp {
    Enter {
        admission: AdmissionStamp,
        lease_holder: Option<(HolderLabel, u64)>,
        operator: crate::auth::OperatorRequirement,
        policy: Option<crate::model::GravityCompPolicy>,
        scale: Option<f32>,
        damping_kd: Option<crate::gravity_comp::GravityCompDampingInput>,
    },
    Exit {
        lease_holder: Option<(HolderLabel, u64)>,
        operator: crate::auth::OperatorRequirement,
        expected_epoch: Option<u64>,
        code: &'static str,
        message: &'static str,
    },
}

/// Result of admitting hardware gravity-comp entry on the RT owner.
#[derive(Debug, Clone, Copy)]
pub enum GravityCompEnterOutcome {
    Immediate(GravityCompReply),
    Session(u64),
}

/// Admission-bound MIT qualification proof committed after off-RT `check_gate` succeeds on
/// fresh `ReadIdentityForEnable` readback, consumed once at `enable_prepare_rt_precheck`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MitGateProof {
    pub admission_request_id: u64,
    pub connection_id: u64,
    pub lease_generation: u64,
    pub estop_epoch: u64,
    pub stop_gen: u64,
    pub calibration_revision: u64,
    pub motion_config_revision: u64,
    pub zero_offsets_hash: u64,
    pub holdoff: Duration,
    pub verified_at: Instant,
}

/// Allocation-free tag mirroring `SafetyState` for owner replies without cloning `FaultReason`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SafetyStateTag {
    Booting,
    Idle,
    Armed,
    Moving,
    EStop,
    Fault,
}

impl SafetyStateTag {
    pub fn from_state(state: &crate::safety::SafetyState) -> Self {
        match state {
            crate::safety::SafetyState::Booting => Self::Booting,
            crate::safety::SafetyState::Idle => Self::Idle,
            crate::safety::SafetyState::Armed => Self::Armed,
            crate::safety::SafetyState::Moving => Self::Moving,
            crate::safety::SafetyState::EStop => Self::EStop,
            crate::safety::SafetyState::Fault(_) => Self::Fault,
        }
    }

    pub fn to_json_with_hub(self, sup: &ArmSupervisor) -> Value {
        match self {
            Self::Booting => json!("Booting"),
            Self::Idle => json!("Idle"),
            Self::Armed => json!("Armed"),
            Self::Moving => json!("Moving"),
            Self::EStop => json!("EStop"),
            Self::Fault => sup
                .hub()
                .latest()
                .map_or_else(|| json!("Fault"), |s| json!(s.obs.safety_state)),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct GravityCompReply {
    pub active: bool,
    pub epoch_id: u64,
    pub is_torqued: bool,
    pub safety_state: SafetyStateTag,
}

/// Outcome of a successful [`ActivateConfig`].
#[derive(Debug, Clone, Copy)]
pub struct ConfigActivated {
    pub revision: u64,
    pub durability: Durability,
    pub workspace_revision: u64,
    pub motion_config_revision: u64,
    pub poses_revision: u64,
    pub gripper_calib_revision: u64,
    pub grasp_setup_revision: u64,
    pub calibration_revision: u64,
    pub epoch_id: u64,
    pub is_torqued: bool,
    pub safety_state: SafetyStateTag,
    pub gravity_comp_active: bool,
    pub activated_at: Instant,
    pub limit_min: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub limit_max: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub limit_vel: [f32; crate::rt_core::mailbox::MAX_DOF],
    pub limit_len: usize,
}

impl ConfigActivated {
    fn from_core(
        core: &SupervisorInner,
        revision: u64,
        durability: Durability,
        activated_at: Instant,
    ) -> Self {
        let mut limit_min = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let mut limit_max = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let mut limit_vel = [0.0f32; crate::rt_core::mailbox::MAX_DOF];
        let limit_len = core
            .config
            .limits
            .len()
            .min(crate::rt_core::mailbox::MAX_DOF);
        for i in 0..limit_len {
            limit_min[i] = core.config.limits[i].min_position;
            limit_max[i] = core.config.limits[i].max_position;
            limit_vel[i] = core.config.limits[i].max_velocity;
        }
        Self {
            revision,
            durability,
            workspace_revision: core.workspace_revision,
            motion_config_revision: core.motion_config_revision,
            poses_revision: core.poses.revision,
            gripper_calib_revision: core.gripper_calib_revision,
            grasp_setup_revision: core.grasp_setup_revision,
            calibration_revision: core.calibration_revision,
            epoch_id: core.safety.epoch_id(),
            is_torqued: core.is_torqued,
            safety_state: SafetyStateTag::from_state(core.safety.state()),
            gravity_comp_active: core.gravity_comp_active(),
            activated_at,
            limit_min,
            limit_max,
            limit_vel,
            limit_len,
        }
    }
}

/// All owner-side configuration and companion maintenance requests routed via `MaintenanceOp::Config`.
pub enum ConfigRequest {
    Reserve(ReserveConfig),
    /// Re-verifies live owner authority + hold grant + dependency revisions immediately before
    /// atomic filesystem commit (`rename_only` or `remove_file`), zero-alloc on `armd-control`.
    VerifyAuthority {
        domain: ConfigDomain,
        grant: GrantId,
        proposal: ConfigProposal,
        auth: ConfigAuthContext,
        expected_workspace_revision: Option<u64>,
        expected_poses_revision: Option<u64>,
        domain_checks: VerifyDomainChecks,
    },
    Persisted(PersistedConfig),
    Activate(ActivateConfig),
    FinishReconcile(FinishReconcileConfig),
    LatchConfigReconcileFault {
        domain: ConfigDomain,
        message: BoundedText<{ crate::safety::SAFETY_LOG_TEXT_CAPACITY }>,
    },
    Release(ReleaseConfig),
    ForceReconcile(ConfigDomain),
    SampleTableCapture,
    GravityComp(GravityCompOp),
    /// Admits a hardware gravity-comp entry PR0C `ModeSwitch` session (`POS_VEL -> MIT`) on RT
    /// (zero alloc), binding a typed P-F1 `SessionTerminalReservation` from the shared router.
    StartGravityCompEnter {
        admission: AdmissionStamp,
        lease_holder: Option<(HolderLabel, u64)>,
        policy: Option<crate::model::GravityCompPolicy>,
        scale: Option<f32>,
        damping_kd: Option<crate::gravity_comp::GravityCompDampingInput>,
        operator: crate::auth::OperatorRequirement,
        deadline: Instant,
        client: ClientId,
        reservation: Option<crate::rt_core::reply_router::SessionTerminalReservation>,
    },
    /// Requests a stop-direction MIT handback (`MIT -> POS_VEL`) via PR0C `ModeSwitch` on RT
    /// (used before gravity-comp entry or torque rearm when MIT is currently active).
    RequestMitHandBack {
        reason: crate::supervisor::MitHandBackReason,
        admission: AdmissionStamp,
        lease_holder: Option<(HolderLabel, u64)>,
        operator: crate::auth::OperatorRequirement,
        deadline: Instant,
        client: ClientId,
        reservation: Option<crate::rt_core::reply_router::SessionTerminalReservation>,
    },
    /// Records an admission-bound one-shot MIT qualification proof verified off-RT against fresh
    /// `ReadIdentityForEnable` readback + `mit::check_gate`, consumed at `enable_prepare_rt_precheck`.
    RecordMitGateProof(MitGateProof),
    InspectHold(ConfigDomain),
    /// Zero-alloc check on live owner whether `episode_id` may be deleted (not referenced by
    /// saved sequences, active running sequence pins, or an active `Sequences` save reservation).
    CheckEpisodeDeleteAllowed(HolderLabel),
    /// Zero-alloc start/preflight of an executor calibration or software-zero transaction.
    BeginCalibrationTxn {
        txn_id: u64,
        auth: ConfigAuthContext,
        operator_grant: crate::auth::OperatorGrant,
        expected_epoch: u64,
        expected_stop_gen: u64,
        kind: CalibrationTxnKind,
    },
    /// Zero-alloc transaction-bound cleanup of `calibration_busy` / `motor_zero_busy`.
    /// When `force_reconcile` is true, atomically enters `HoldState::Reconciling` before clearing
    /// busy flags so an abnormal drop after remote Vision mutation never lifts motion inhibit.
    EndCalibrationTxn {
        txn_id: u64,
        force_reconcile: bool,
    },
    /// Zero-alloc live authority + zero state check + joint reading/freshness sample.
    SampleCalibrationState {
        auth: ConfigAuthContext,
        operator_grant: crate::auth::OperatorGrant,
        expected_epoch: u64,
        expected_stop_gen: u64,
        expected_txn_id: Option<u64>,
        require_zero_state_checks: bool,
        check_authority: bool,
    },
    /// Installs active `RunPins` on the live owner (`OWNER_EXECUTOR`) with zero alloc/free on
    /// `armd-control`; any displaced or stale pins are retired off-thread via `ConfigRetiredPayloads`.
    InstallSequenceRunPins(crate::sequences::RunPins),
    /// Clears `RunPins` for `action_id` on the live owner (`OWNER_EXECUTOR`) with zero free on
    /// `armd-control`.
    ClearSequenceRunPins { action_id: u64 },
    /// Starts one tick-driven non-blocking hardware commissioning op on the RT owner (0 alloc).
    StartCommissioning(crate::mit::CommissioningStartRequest),
    /// Binds durable `.calibration_commit.pending` marker proof to an active `Reserved` calibration
    /// hold before irreversible hardware commissioning TX (B2; 0 alloc).
    BindCommissioningMarker { grant_id: GrantId },
    /// Polls status and per-joint outcomes of commissioning op `op_id` (0 alloc).
    PollCommissioning { op_id: u64 },
    /// Cancels an active commissioning op matching `op_id` (stale ids ignored; forces
    /// `Reconciling` if hardware or disk was already mutated; 0 alloc).
    CancelCommissioning { op_id: u64, reason: &'static str },
    /// Clears a terminal commissioning slot owned by `op_id` once off-thread handling completes.
    ClearCommissioning {
        op_id: u64,
        clean_complete: bool,
        force_reconcile: bool,
    },
    /// Starts one tick-driven PR0C `ModeSwitch` session on `SessionSlot::ExclusiveOutput` (0 alloc).
    /// Routed requests on `OWNER_EXECUTOR` MUST carry a move-only [`SessionTerminalReservation`]
    /// obtained from [`ActionReplyRouter`] before enqueue; internal/Legacy requests pass `None`.
    StartModeSwitch(
        ModeSwitchStartRequest,
        Option<crate::rt_core::reply_router::SessionTerminalReservation>,
    ),
    /// Cancels active `ModeSwitch` session matching `session_id` (stale IDs ignored; 0 alloc).
    CancelModeSwitch { session_id: u64, reason: &'static str },
    /// Clears terminal `ModeSwitch` session slot matching `session_id` once terminal flush completes.
    ClearModeSwitch { session_id: u64 },
    /// Commits an intermediate durable `calibration.json` update (e.g. pre-hardware MIT
    /// qualification invalidation during `motor_zero`) on the single held `Calibration`
    /// reservation without releasing it, advancing `reservation.from` in lockstep (0 alloc/free).
    CommitIntermediateCalibration {
        reservation: Reservation,
        auth: ConfigAuthContext,
        calibration: Option<CalibrationFile>,
        #[cfg(feature = "policy-runtime")]
        calibration_digest: String,
        expected_txn_id: u64,
        operator_grant: crate::auth::OperatorGrant,
    },
    /// Updates `SupervisorInner::operator_auth_enforced` on the active owner (0 alloc, 0 lock).
    SetOperatorAuthEnforced(bool),
    /// Bounded, read-only per-joint motor commissioning identity scan (0 alloc on `armd-control`).
    MotorIdentityScan,
}

impl ConfigRequest {
    /// Static command path attributed to this config request in lock diagnostics (zero allocation).
    pub fn command_label(&self) -> &'static str {
        match self {
            Self::Reserve(r) => r.proposal.domain.command_path(),
            Self::VerifyAuthority { domain, .. }
            | Self::LatchConfigReconcileFault { domain, .. }
            | Self::ForceReconcile(domain)
            | Self::InspectHold(domain) => domain.command_path(),
            Self::Persisted(p) => p.reservation.domain().command_path(),
            Self::Activate(a) => a.reservation.domain().command_path(),
            Self::FinishReconcile(f) => f.domain.command_path(),
            Self::Release(r) => r.reservation.domain().command_path(),
            Self::SampleTableCapture => "/api/v1/grasp/setup",
            Self::GravityComp(_) | Self::StartGravityCompEnter { .. } => "/api/v1/mode/gravity_comp",
            Self::RequestMitHandBack { .. } | Self::RecordMitGateProof(_) => "/api/v1/torque",
            Self::CheckEpisodeDeleteAllowed(_) => "/api/v1/episodes/delete",
            Self::BeginCalibrationTxn { .. }
            | Self::EndCalibrationTxn { .. }
            | Self::SampleCalibrationState { .. }
            | Self::StartCommissioning(_)
            | Self::BindCommissioningMarker { .. }
            | Self::PollCommissioning { .. }
            | Self::CancelCommissioning { .. }
            | Self::ClearCommissioning { .. }
            | Self::CommitIntermediateCalibration { .. } => "/api/v1/calibration",
            Self::StartModeSwitch(..)
            | Self::CancelModeSwitch { .. }
            | Self::ClearModeSwitch { .. } => "mode_switch",
            Self::InstallSequenceRunPins(_) | Self::ClearSequenceRunPins { .. } => {
                "/api/v1/action/run_sequence"
            }
            Self::SetOperatorAuthEnforced(_) => "/api/v1/auth/enforced",
            Self::MotorIdentityScan => "/api/v1/commissioning/motor_scan",
        }
    }
}

/// Zero-allocation refusal for `ConfigRequest::MotorIdentityScan`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorScanRefusal {
    Armed,
    MotionBusy,
    ConfigBusy,
    UnsupportedDriver,
    DriverContended,
    DriverError(&'static str),
}

/// Reply produced on the owner and read off-thread from `ConfigExchange`.
pub enum ConfigReply {
    Reserved(Result<Reservation, ConfigError>),
    AuthorityVerified(Result<(), ConfigError>),
    Persisted(Result<Reservation, ConfigError>),
    Activated(Result<ConfigActivated, ConfigError>),
    ReconcileFaultLatched,
    Released(Released),
    ReconcilingForced,
    TableCaptureSampled(Result<([f32; 8], usize), ConfigError>),
    GravityCompDone(Result<GravityCompReply, ConfigError>),
    GravityCompEnterStarted(Result<GravityCompEnterOutcome, ConfigError>),
    MitHandBackStarted(Result<Option<u64>, ConfigError>),
    MitGateProofRecorded(bool),
    HoldInspected {
        config_inhibited: bool,
        state: Option<crate::rt_core::config_iface::HoldState>,
    },
    EpisodeDeleteAllowed(bool),
    CalibrationTxnBegan(Result<CalibrationStateSample, ConfigError>),
    CalibrationTxnEnded(Option<crate::model::MotorSettingsRestoreWatermark>),
    CalibrationStateSampled(Result<CalibrationStateSample, ConfigError>),
    SequenceRunPinsUpdated,
    CommissioningStarted(Result<u64, ConfigError>),
    CommissioningMarkerBound(Result<(), &'static str>),
    CommissioningPolled(Option<crate::mit::CommissioningSnapshot>),
    CommissioningCancelled(Option<crate::mit::CommissioningSnapshot>),
    CommissioningCleared(bool),
    ModeSwitchStarted(Result<u64, ConfigError>),
    ModeSwitchCancelled(Option<crate::motor_mode::ModeSwitchSnapshot>),
    ModeSwitchCleared(bool),
    /// Reservation, calibration revision and model generation after the commit.
    IntermediateCalibrationCommitted(Result<(Reservation, u64), ConfigError>),
    OperatorAuthEnforced(bool),
    MotorIdentityScanned(Result<crate::driver::MotorScanSnapshot, MotorScanRefusal>),
}

/// Inline, `Copy`, zero-allocation request to admit a PR0C `ModeSwitch` session on the active owner.
#[derive(Debug, Clone, Copy)]
pub struct ModeSwitchStartRequest {
    pub plan: crate::motor_mode::ModeSwitchPlan,
    pub admission: AdmissionStamp,
    pub operator: crate::auth::OperatorRequirement,
    pub deadline: Instant,
    pub client: ClientId,
}

/// Displaced or unused heap payloads carried back inside the SAME `Box<ConfigExchange>`
/// and dropped strictly off-thread (zero `dealloc` on `armd-control`).
#[derive(Default)]
pub struct ConfigRetiredPayloads {
    pub keepout_profile: Option<Vec<KeepoutBox>>,
    pub keepout_runtime: Option<Vec<KeepoutBox>>,
    pub keepout_effective: Option<Vec<KeepoutBox>>,
    pub eval_bufs: Option<EvalBufs>,
    pub gripper_policy: Option<GripperPolicy>,
    pub jaw_opening: Option<JawOpening>,
    pub gripper_stale: Option<CalibrationStale>,
    pub pose_list: Option<PoseList>,
    pub sequence_file: Option<SequenceFile>,
    pub reserved_sequence_pins: Option<crate::sequences::ReservedSequencePins>,
    pub run_sequence_pins: Option<crate::sequences::RunPins>,
    pub steps: Option<Vec<Step>>,
    pub grasp_setup: Option<GraspSetup>,
    pub string_a: Option<String>,
    pub string_b: Option<String>,
    pub calibration_file: Option<CalibrationFile>,
    pub arm_model: Option<ArmModel>,
    pub gripper_baseline: Option<crate::gripper_baseline::FreeTorqueBaseline>,
    pub gripper_baseline_pending: Option<Vec<crate::gripper_baseline::MoveRecord>>,
    pub(crate) tracking: crate::tracking::TrackingRetiredBuffers,
    pub gravity_comp_policy: Option<crate::model::GravityCompPolicy>,
    pub unused_candidate: Option<ConfigCandidate>,
    pub session_terminal_handoff: Option<crate::rt_core::reply_router::SessionTerminalHandoff>,
}

/// Single heap allocation carrying a config request into `armd-control` and its reply +
/// retired heap payloads back out so `armd-control` executes 0 allocs and 0 deallocs.
pub struct ConfigExchange {
    pub req: Option<ConfigRequest>,
    pub reply: Option<ConfigReply>,
    pub retired: ConfigRetiredPayloads,
}

impl ConfigExchange {
    pub fn new(req: ConfigRequest) -> Box<Self> {
        Box::new(Self {
            req: Some(req),
            reply: None,
            retired: ConfigRetiredPayloads::default(),
        })
    }
}
