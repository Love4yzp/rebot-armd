//! Owner-side configuration commit requests (stage 3 A8 / PR C).
//!
//! All configuration writes (WS `PreparedConfigWrite`, calibration commit paths,
//! REST `post_tool_commissioning_confirm`) and published configuration readers flow
//! through this module on both `RtOwner::Legacy` and `RtOwner::Executor`:
//!
//! - Preparation, serialization, staging (`StagedWrite::stage`), atomic rename
//!   (`StagedWrite::rename_only`), and parent-directory fsync (`sync_parent_dir`)
//!   always run OFF the control thread and OFF `SupervisorLock`.
//! - Owner mutations run through [`ReserveConfig`], [`PersistedConfig`],
//!   [`ActivateConfig`], and [`ReleaseConfig`] carried inside a single
//!   preallocated `Box<ConfigExchange>` so `armd-control` performs zero heap
//!   allocations and zero heap frees across reserve, persist, activate, release,
//!   and failure paths.
//! - Authority rechecks reuse A1's [`AdmissionStamp`], [`ClosedConnections`], and
//!   [`ConsumedStamps`] through one single entry point ([`check_config_authority`]).
//! - Pre-rename failure aborts staging and releases the hold (`Released::Cleared`).
//!   Post-rename failure moves the hold to `HoldState::Reconciling` so live state
//!   stays unchanged and motion stays inhibited.

// `ConfigError` and `ConfigExchange` variants are intentionally kept unboxed (stack / inline
// inside the single preallocated `Box<ConfigExchange>`) so `armd-control` performs strictly
// zero heap allocations and zero heap frees across every config request and error path.
#![allow(clippy::result_large_err, clippy::large_enum_variant)]

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde_json::{json, Value};

use crate::calibration::{CalibrationFile, CalibrationStale};
use crate::chain::{ArmModel, EvalBufs};
use crate::collision::{CollisionConfig, CollisionPolicy, Sensitivity};
use crate::grasp::GraspSetup;
use crate::gripper_calib::GripperCalibrationResponse;
use crate::keepout::{Keepout, KeepoutState, SourcedBox};
use crate::model::{
    ArmConfig, CalibrationToolInfo, CalibrationTools, CameraMount, Capabilities,
    GraspWidthCheck, GripperCalibrationTool, GripperPolicy, HolderLabel, JawOpening,
    KeepoutBox, MotorZeroSupport, MotorZeroTool,
};
use crate::motion::MotionError;
use crate::persist::{PendingDirSync, PendingWrite, PublishOutcome, StagedWrite};
use crate::poses::{NamedPose, PoseList, PoseStore, PoseTcp};
use crate::recording::store::EpisodeStore;
use crate::rt_core::broker::{Authority, BootId, ClientId, RequestId, Stamp};
use crate::rt_core::config_iface::{
    Activated, CandidateId, ConfigAuthority, ConfigDomain, ConfigProposal, Durability,
    GrantId, Released, Reservation, Reserved,
};
use crate::rt_core::ids::ArmId;
use crate::rt_core::ops::{CommitCtx, CoreOps};
use crate::safety::BoundedText;
use crate::sequences::{Sequence, SequenceFile, SequenceStore, Step};
use crate::supervisor::{
    AdmissionStamp, ArmError, ArmSupervisor, SupervisorInner,
    OWNER_EXECUTOR, OWNER_LEGACY,
};
use crate::supervisor::config::CONFIG_PROPOSAL_BUDGET;

static NEXT_CONFIG_REQ_SEQ: AtomicU64 = AtomicU64::new(1);
static NEXT_CALIB_TXN_ID: AtomicU64 = AtomicU64::new(1);

/// Allocates a unique non-zero calibration transaction ID for executor-mode busy ownership.
pub fn next_calibration_txn_id() -> u64 {
    NEXT_CALIB_TXN_ID.fetch_add(1, Ordering::Relaxed)
}

/// Three-valued persistence commit outcome preserved across calibration and config commits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommitDisposition {
    /// Disk rename + parent-dir fsync + post-rename authority recheck + live activation succeeded.
    Applied,
    /// Failure occurred at or after rename (or activation outcome is unknown); old live state
    /// remains active and `HoldState::Reconciling` blocks motion until reconciled.
    Uncertain,
    /// Failure occurred strictly before any rename mutated disk; staged files were discarded
    /// and the reservation was released (`Cleared`).
    Unattempted,
}

/// Durable marker file written before multi-file calibration batch rename and removed only after
/// live activation (or bounded reconciliation) succeeds. If present at startup, the process
/// crashed mid-batch and startup enters `HoldState::Reconciling` to inhibit motion.
pub const CALIBRATION_PENDING_MARKER_NAME: &str = ".calibration_commit.pending";

pub(crate) fn pending_commit_marker_path(calib_path: &Path) -> PathBuf {
    let dir = calib_path
        .parent()
        .filter(|d| !d.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    dir.join(CALIBRATION_PENDING_MARKER_NAME)
}

pub(crate) fn write_pending_commit_marker(path: &Path, text: &str) -> Result<(), String> {
    let staged = StagedWrite::stage(path.to_path_buf(), text.to_string())?;
    let ds = staged.rename_only()?;
    match ds.sync_parent_dir() {
        PublishOutcome::Published => Ok(()),
        PublishOutcome::PublishedDurabilityUnconfirmed(w) => Err(format!(
            "pending commit marker {} renamed but parent dir fsync failed: {w}",
            path.display()
        )),
    }
}

pub(crate) fn remove_pending_commit_marker(path: &Path) -> Result<(), String> {
    match std::fs::remove_file(path) {
        Ok(()) => match PendingDirSync::for_path(path).sync_parent_dir() {
            PublishOutcome::Published => Ok(()),
            PublishOutcome::PublishedDurabilityUnconfirmed(w) => {
                tracing::warn!(
                    "Removed calibration commit marker {} but parent dir fsync failed: {w}",
                    path.display()
                );
                Err(format!(
                    "removed pending commit marker {} but parent dir fsync failed: {w}",
                    path.display()
                ))
            }
        },
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => {
            tracing::warn!("Could not remove calibration commit marker {}: {e}", path.display());
            Err(format!("could not remove calibration commit marker {}: {e}", path.display()))
        }
    }
}

/// Default delay between bounded post-rename parent-directory fsync reconciliation retries.
pub const DEFAULT_RECONCILE_RETRY_INTERVAL: std::time::Duration = std::time::Duration::from_secs(1);
/// Default maximum number of bounded post-rename reconciliation retry attempts before latching a fault.
pub const DEFAULT_RECONCILE_MAX_ATTEMPTS: u32 = 30;

// ============================================================================
// Published configuration snapshot (off-RT readers + off-thread prepare)
// ============================================================================

/// Immutable off-RT snapshot of configuration and startup capabilities.
///
/// Updated off-thread before ownership transfer (`start_executor_with_hooks`) and
/// after every committed config, calibration, zero-check, or joint-zero mutation.
/// Never locked or mutated on `armd-control`.
#[derive(Clone)]
pub struct PublishedConfig {
    pub config: ArmConfig,
    pub follower: Option<String>,
    pub keepout: Keepout,
    pub collision_enabled: bool,
    pub collision_sensitivity: Sensitivity,
    pub collision_runtime: bool,
    pub collision_path: Option<PathBuf>,
    pub collision_revision: u64,
    pub collision_active: bool,
    pub collision_torque_feedback: bool,
    pub base_gripper_policy: Option<GripperPolicy>,
    pub gripper_calib_path: Option<PathBuf>,
    pub gripper_calib_offset: Option<f32>,
    pub gripper_calib_jaw_opening: Option<JawOpening>,
    pub gripper_calib_invalid: bool,
    pub gripper_calib_stale: Option<CalibrationStale>,
    pub gripper_calib_revision: u64,
    pub poses: PoseStore,
    pub sequences: SequenceStore,
    pub episodes: EpisodeStore,
    pub max_episode_s: f64,
    pub grasp_setup_revision: u64,
    pub tool_commissioning_path: Option<PathBuf>,
    pub tool_commissioning_confirmed_at: Option<String>,
    pub tool_commissioning_revision: u64,
    pub calibration: Option<CalibrationFile>,
    pub calibration_revision: u64,
    pub calibration_busy: bool,
    pub calibration_txn_id: Option<u64>,
    pub calibration_quarantined: bool,
    pub calibration_load_error: Option<String>,
    pub profile_camera_mount: CameraMount,
    pub profile_floor_z_m: Option<f32>,
    pub floor_source: &'static str,
    pub workspace_revision: u64,
    pub joint_zero_offsets: Vec<f32>,
    pub zero_convention: crate::joint_zero::ZeroConvention,
    pub feetech_qualification: bool,
    pub operator_auth_enforced: bool,
    pub has_driver: bool,
    pub driver_supports_nonblocking_mode_switch: bool,
    pub driver_torque_feedback: bool,
    pub driver_temperature_feedback: bool,
    pub driver_supports_automatic_unload: bool,
    pub driver_motor_current_cap: Option<Value>,
    pub driver_motor_zero_support: MotorZeroSupport,
    pub driver_config_error: Option<String>,
    pub gravity_compensated: bool,
    pub gravity_comp_supported: bool,
    pub torque_guard_thresholds: Vec<Option<f32>>,
    pub effective_planned_close_speed: f64,
    pub policy_live_allowed: bool,
    #[cfg(feature = "policy-runtime")]
    pub policy_ledger_path: Option<PathBuf>,
    pub fallback_measured_positions: Vec<f32>,
    pub cell: Option<Arc<crate::cell::CellContext>>,
}

impl PublishedConfig {
    // `from_inner` and capture/finalize helpers live in `crate::supervisor::config::published`.

    pub fn profile_keepout(&self) -> Vec<KeepoutBox> {
        self.keepout.profile.clone().unwrap_or_else(|| {
            self.config
                .workspace
                .as_ref()
                .map(|ws| ws.keepout_boxes.clone())
                .unwrap_or_default()
        })
    }

    pub fn keepout_state(&self) -> KeepoutState {
        let tag = |b: &KeepoutBox, source| SourcedBox {
            name: b.name.clone(),
            min_m: b.min_m,
            max_m: b.max_m,
            source,
        };
        let boxes = self
            .profile_keepout()
            .iter()
            .map(|b| tag(b, "profile"))
            .chain(self.keepout.runtime_boxes.iter().map(|b| tag(b, "runtime")))
            .collect();
        KeepoutState {
            boxes,
            source: if self.keepout.runtime { "runtime" } else { "profile" },
            revision: self.keepout.revision,
        }
    }

    pub fn workspace_policy(&self) -> Option<(&crate::model::WorkspacePolicy, &CameraMount)> {
        self.config.kinematics?;
        self.config.workspace.as_ref().map(|ws| (ws, &self.config.camera_mount))
    }

    pub fn collision_policy(&self) -> CollisionPolicy {
        self.config.collision.unwrap_or_default()
    }

    pub fn collision_available(&self) -> bool {
        crate::collision::collision_available(&self.config, self.collision_torque_feedback)
    }

    pub fn collision_thresholds(&self) -> [f32; 6] {
        let p = self.collision_policy();
        let f = self.collision_sensitivity.factor();
        std::array::from_fn(|j| p.thresholds_nm[j] * f)
    }

    pub fn collision_config(&self, live_active: Option<bool>) -> CollisionConfig {
        let p = self.collision_policy();
        CollisionConfig {
            available: self.collision_available(),
            enabled: self.collision_enabled,
            sensitivity: self.collision_sensitivity,
            thresholds_nm: self.collision_thresholds(),
            profile_thresholds_nm: p.thresholds_nm,
            persist_ticks: p.persist_ticks,
            clear_ratio: p.clear_ratio,
            resume_after_s: p.resume_after_s,
            max_auto_resumes: p.max_auto_resumes,
            escalate_window_s: p.escalate_window_s,
            source: if self.collision_runtime { "runtime" } else { "profile" },
            active: if self.collision_enabled {
                live_active.unwrap_or(self.collision_active)
            } else {
                false
            },
            revision: self.collision_revision,
        }
    }

    pub fn gripper_calibration_response(&self) -> GripperCalibrationResponse {
        let policy = self.config.gripper_policy.clone();
        let calibrated = policy.as_ref().is_some_and(|p| p.is_calibrated());
        let jaw_opening = policy.as_ref().and_then(|p| p.jaw_opening.clone());
        GripperCalibrationResponse {
            offset_rad: self.gripper_calib_offset,
            jaw_opening,
            calibrated,
            policy,
            ts: None,
            stale: self.gripper_calib_stale.clone(),
            revision: self.gripper_calib_revision,
        }
    }

    pub fn tool_commissioning_response(&self) -> Value {
        json!({
            "active_tool": self.config.active_tool,
            "commissioning_required": self.config.active_tool.commissioning_required,
            "confirmed_at": self.tool_commissioning_confirmed_at,
            "revision": self.tool_commissioning_revision,
        })
    }

    pub fn joint_names(&self) -> Vec<String> {
        self.config.limits.iter().map(|l| l.name.clone()).collect()
    }

    pub fn grasp_setup(&self) -> Option<GraspSetup> {
        if !self.config.has_cartesian_with_gripper()
            || self.config.kinematics.is_none()
            || self.config.gripper_policy.is_none()
        {
            return None;
        }
        let mut s = self.config.grasp.clone()?;
        s.camera_tilt_deg = f64::from(self.config.camera_mount.tilt_deg);
        Some(s)
    }

    pub fn grasp_width_check(&self, max_grasp_width_m: f64) -> Option<GraspWidthCheck> {
        self.config
            .gripper_policy
            .as_ref()
            .map(|p| crate::model::check_grasp_width(p, max_grasp_width_m, self.gripper_calib_invalid))
    }

    pub fn camera_calibrated(&self) -> bool {
        self.calibration
            .as_ref()
            .is_some_and(|c| c.camera_mount.q_end_cam.is_some())
    }

    #[cfg(feature = "policy-runtime")]
    pub fn active_calibration_digest(&self) -> String {
        SupervisorInner::calibration_digest_of(self.calibration.as_ref())
    }

    pub fn pose_tcp(&self, q: &[f32]) -> Option<PoseTcp> {
        self.config.kinematics?;
        let pose = self.config.tcp_pose_f32(q)?;
        Some(PoseTcp {
            position: pose.p,
            rpy: crate::kinematics::r_to_rpy(&pose.r),
        })
    }

    pub fn recompute_pose_tcp_for(&self, arm_model: &ArmModel, p: &NamedPose) -> Option<PoseTcp> {
        let cfg_pid = self.config.profile_id.as_ref();
        let pose_pid = p.profile_id.as_ref().or(self.poses.list.profile_id.as_ref());
        if let (Some(pp), Some(cp)) = (pose_pid, cfg_pid) {
            if pp != cp {
                return None;
            }
        }
        let pose_arm_dof = p.arm_dof.or(self.poses.list.arm_dof);
        if self.config.arm_dof() == 5 && pose_arm_dof.is_none() {
            return None;
        }
        if pose_arm_dof.is_some_and(|ad| ad != self.config.arm_dof()) {
            return None;
        }
        if p.gripper_joint.is_some_and(|gj| Some(gj) != self.config.gripper_index()) {
            return None;
        }
        if let Some(ref jn) = p.joint_names {
            let cfg_jn = self.joint_names();
            if jn != &cfg_jn {
                return None;
            }
        }
        if p.positions.len() != self.config.dof {
            return None;
        }
        for (v, l) in p.positions.iter().zip(&self.config.limits) {
            if !v.is_finite() || *v < l.min_position || *v > l.max_position {
                return None;
            }
        }
        self.config.kinematics?;
        let mut tmp_cfg = self.config.clone();
        tmp_cfg.arm_model = arm_model.clone();
        let pose = tmp_cfg.tcp_pose_f32(&p.positions)?;
        Some(PoseTcp {
            position: pose.p,
            rpy: crate::kinematics::r_to_rpy(&pose.r),
        })
    }

    pub fn poses_response(&self) -> Value {
        let default_joint_names = self
            .poses
            .list
            .joint_names
            .clone()
            .unwrap_or_else(|| self.joint_names());
        let poses: Vec<Value> = self
            .poses
            .list
            .poses
            .iter()
            .map(|p| crate::poses::pose_response_value(p, &default_joint_names))
            .collect();
        let mut obj = serde_json::Map::new();
        if let Some(profile_id) = &self.poses.list.profile_id {
            obj.insert("profile_id".into(), Value::String(profile_id.clone()));
        }
        if let Some(arm_dof) = self.poses.list.arm_dof {
            obj.insert("arm_dof".into(), json!(arm_dof));
        }
        if let Some(gripper_joint) = self.poses.list.gripper_joint {
            obj.insert("gripper_joint".into(), json!(gripper_joint));
        }
        obj.insert(
            "joint_names".into(),
            json!(self.poses.list.joint_names.as_ref().unwrap_or(&default_joint_names)),
        );
        obj.insert("poses".into(), Value::Array(poses));
        obj.insert("revision".into(), json!(self.poses.revision));
        Value::Object(obj)
    }

    /// True when sequence `id` is actively running in this published snapshot.
    /// `ArmSupervisor::published_config` guarantees `self.sequences.pins` holds only active pins.
    pub fn is_sequence_running(&self, id: &str) -> bool {
        self.sequences
            .is_sequence_running_with_pins(id, self.sequences.pins.as_ref())
    }

    pub fn sequence_view(&self, s: &Sequence) -> Value {
        let mut stale = Vec::new();
        let mut missing = Vec::new();
        for (i, step) in s.steps.iter().enumerate() {
            match step {
                Step::Pose { pose_id, .. } => match self.poses.by_id(pose_id) {
                    None => missing.push(i),
                    Some(p) if p.stale.is_some() => stale.push(i),
                    _ => {}
                },
                Step::Replay { episode_id, .. } => match self.episodes.get(episode_id) {
                    None => missing.push(i),
                    Some(e) if e.joint_zero.stale_against(&self.joint_zero_offsets) => stale.push(i),
                    _ => {}
                },
                _ => {}
            }
        }
        let mut v = serde_json::to_value(s).unwrap_or_default();
        v["stale_steps"] = json!(stale);
        v["missing_steps"] = json!(missing);
        v["running"] = json!(self.is_sequence_running(&s.id));
        v
    }

    pub fn capabilities(&self) -> Capabilities {
        let mut caps = Capabilities::from_config(&self.config);
        caps.gravity_comp = self.gravity_comp_supported;
        caps.collision_guard = self.collision_available();
        caps.torque_guard &= self.driver_torque_feedback;
        caps.power_budget &= self.driver_torque_feedback;
        caps.auto_yaw = self.config.arm_dof() == 5;
        #[cfg(feature = "policy-runtime")]
        if let Some(ref mut pr) = caps.policy_runtime {
            pr.modes = if self.policy_live_allowed {
                vec!["shadow".to_string(), "live_sim".to_string()]
            } else {
                vec!["shadow".to_string(), "live_gated".to_string()]
            };
        }
        caps.calibration_tools = Some(self.calibration_tools_with(&caps));
        if let Some(t) = caps.teach.as_mut() {
            t.episodes = self.episodes.enabled();
        }
        caps.cell = self.cell.as_ref().map(|c| c.capabilities());
        caps
    }

    pub fn calibration_tools(&self) -> CalibrationTools {
        self.calibration_tools_with(&Capabilities::from_config(&self.config))
    }

    pub fn calibration_tools_with(&self, caps: &Capabilities) -> CalibrationTools {
        let no_grasp = "this profile has no grasp setup (the camera calibration needs one)";
        let kin_reason = if self.config.arm_model.chain().is_some() {
            "this profile uses a URDF chain; the kinematic correction applies to the built-in model only"
        } else {
            no_grasp
        };
        let mut support = self.driver_motor_zero_support.clone();
        let (motor, software) = (support.supported, self.config.zero_reference.is_some());
        let methods: Vec<String> = [(software, "software"), (motor, "motor")]
            .into_iter()
            .filter(|(ok, _)| *ok)
            .map(|(_, m)| m.to_string())
            .collect();
        if software && !motor {
            support = MotorZeroSupport {
                supported: true,
                notes: support
                    .reason
                    .take()
                    .map(|r| vec![format!("motor zero: {r}")])
                    .unwrap_or_default(),
                ..Default::default()
            };
        }
        let any = motor || software;
        let motor_zero = MotorZeroTool {
            joints: if any { (1..=self.config.dof).collect() } else { Vec::new() },
            requires: if any {
                ["lease", "torque_off", "no_action", "no_fault"]
                    .map(String::from)
                    .to_vec()
            } else {
                Vec::new()
            },
            max_offset_deg: crate::model::MOTOR_ZERO_MAX_OFFSET_DEG,
            verify_mrad: crate::model::MOTOR_ZERO_VERIFY_MRAD,
            invalidates: if any {
                ["kinematics", "camera", "poses", "gripper_calibration"]
                    .map(String::from)
                    .to_vec()
            } else {
                Vec::new()
            },
            zero_pose: self.config.zero_pose.clone(),
            motor,
            software,
            methods,
            support,
        };
        let policy = self
            .config
            .gripper_policy
            .as_ref()
            .filter(|_| self.config.gripper_index().is_some());
        let gripper = GripperCalibrationTool {
            supported: policy.is_some(),
            zero_check: policy.is_some_and(|p| p.zero_check_supported),
            calibration: policy.is_some(),
            reason: policy
                .is_none()
                .then(|| "this profile has no gripper joint with a gripper policy".to_string()),
        };
        CalibrationTools {
            camera: CalibrationToolInfo::new(caps.calibration_apply, Vec::new(), no_grasp),
            kinematics: CalibrationToolInfo::new(caps.calibration_kinematics, vec![2, 3, 4, 5], kin_reason),
            motor_zero,
            gripper,
        }
    }

    pub fn watchdog_effect(&self) -> &'static str {
        if self.config.resting_pose.is_some() && self.driver_supports_automatic_unload {
            "park_then_torque_off"
        } else {
            "hold_and_fault"
        }
    }

    pub fn refresh_effective_floor_in_place(&mut self) {
        let Some(profile) = self.profile_floor_z_m else {
            return;
        };
        let (_, fp) = crate::calibration::file_fingerprints(
            self.calibration.as_ref(),
            &self.config.camera_mount,
            &self.joint_zero_offsets,
            Some(&self.config.active_tool.config_digest),
        );
        let legacy_fp = crate::calibration::legacy_file_fingerprint(
            self.calibration.as_ref(),
            &self.config.camera_mount,
            &self.joint_zero_offsets,
        );
        let (floor, source, _) = crate::calibration::effective_floor_for_with_grasp(
            profile,
            self.calibration.as_ref(),
            &fp,
            Some(&legacy_fp),
            &self.config.active_tool,
            self.config.grasp.as_ref(),
        );
        self.floor_source = source;
        if let Some(ws) = self.config.workspace.as_mut() {
            if ws.floor_z_m != floor {
                ws.floor_z_m = floor;
            }
        }
    }
}

struct PublishedConfigSlot {
    config: Arc<PublishedConfig>,
    legacy_lock_gen: u64,
}

/// Off-RT published configuration store shared by REST readers, off-thread prepare,
/// commit orchestrators, and `armd-persist` (`zero_check`). Never touched on `armd-control`.
pub struct PublishedConfigHub {
    slot: crate::rt_core::rt_gate::RtGuardedRwLock<PublishedConfigSlot>,
    available: AtomicBool,
}

impl PublishedConfigHub {
    pub fn new(initial: PublishedConfig, legacy_lock_gen: u64) -> Self {
        Self {
            slot: crate::rt_core::rt_gate::RtGuardedRwLock::new("PublishedConfigHub::slot", PublishedConfigSlot {
                config: Arc::new(initial),
                legacy_lock_gen,
            }),
            available: AtomicBool::new(true),
        }
    }

    pub fn latest(&self) -> Option<Arc<PublishedConfig>> {
        if !self.available.load(Ordering::Acquire) {
            return None;
        }
        let g = self.slot.read().unwrap_or_else(|e| e.into_inner());
        Some(Arc::clone(&g.config))
    }

    pub fn latest_with_gen(&self) -> (Arc<PublishedConfig>, u64) {
        let g = self.slot.read().unwrap_or_else(|e| e.into_inner());
        (Arc::clone(&g.config), g.legacy_lock_gen)
    }

    /// Returns `(config, legacy_lock_gen)` only when the hub is available, preventing
    /// a Legacy cache-hit fast path from returning a snapshot after `set_available(false)`.
    pub fn latest_with_gen_if_available(&self) -> Option<(Arc<PublishedConfig>, u64)> {
        if !self.available.load(Ordering::Acquire) {
            return None;
        }
        let g = self.slot.read().unwrap_or_else(|e| e.into_inner());
        if !self.available.load(Ordering::Acquire) {
            return None;
        }
        Some((Arc::clone(&g.config), g.legacy_lock_gen))
    }

    pub fn set_available(&self, available: bool) {
        self.available.store(available, Ordering::Release);
    }

    pub fn publish(&self, next: PublishedConfig, legacy_lock_gen: u64) {
        let next = Arc::new(next);
        let displaced = {
            let mut g = self.slot.write().unwrap_or_else(|e| e.into_inner());
            let old = std::mem::replace(&mut g.config, next);
            g.legacy_lock_gen = legacy_lock_gen;
            self.available.store(true, Ordering::Release);
            old
        };
        drop(displaced);
    }

    /// Publishes a Legacy read snapshot only if `legacy_lock_gen` is strictly newer than the
    /// currently published generation, preventing a slower concurrent Legacy reader from
    /// overwriting a newer snapshot after dropping its read guard. Any displaced or rejected
    /// payload is dropped strictly after releasing the hub write guard.
    pub fn publish_if_newer(&self, next: PublishedConfig, legacy_lock_gen: u64) -> Arc<PublishedConfig> {
        let next = Arc::new(next);
        let (result, displaced) = {
            let mut g = self.slot.write().unwrap_or_else(|e| e.into_inner());
            if legacy_lock_gen > g.legacy_lock_gen {
                let old = std::mem::replace(&mut g.config, next);
                g.legacy_lock_gen = legacy_lock_gen;
                (Arc::clone(&g.config), Some(old))
            } else {
                (Arc::clone(&g.config), Some(next))
            }
        };
        drop(displaced);
        result
    }

    /// Publishes a pre-built Legacy `Arc<PublishedConfig>` only if the hub is available,
    /// `can_publish()` holds under the hub write guard (preventing a delayed Legacy finalizer
    /// from publishing into the Executor's epoch or a failed/transferring owner), and
    /// `legacy_lock_gen` is strictly newer than the currently published generation. Any
    /// displaced or rejected `Arc` is dropped strictly after releasing the hub write guard.
    pub fn publish_legacy_arc_if_newer(
        &self,
        next: Arc<PublishedConfig>,
        legacy_lock_gen: u64,
        can_publish: impl FnOnce() -> bool,
    ) -> Option<Arc<PublishedConfig>> {
        let (result, displaced) = {
            let mut g = self.slot.write().unwrap_or_else(|e| e.into_inner());
            if !self.available.load(Ordering::Acquire) || !can_publish() {
                (None, Some(next))
            } else if legacy_lock_gen > g.legacy_lock_gen {
                let old = std::mem::replace(&mut g.config, next);
                g.legacy_lock_gen = legacy_lock_gen;
                (Some(Arc::clone(&g.config)), Some(old))
            } else {
                (Some(Arc::clone(&g.config)), Some(next))
            }
        };
        drop(displaced);
        result
    }

    /// Promote a verified Clear limits patch while its source and owner remain current.
    pub(crate) fn replace_if_current(
        &self,
        source: &Arc<PublishedConfig>,
        patch: Arc<PublishedConfig>,
        owner_is_current: impl FnOnce() -> bool,
    ) -> bool {
        let displaced = {
            let mut g = self.slot.write().unwrap_or_else(|e| e.into_inner());
            if !self.available.load(Ordering::Acquire)
                || !Arc::ptr_eq(&g.config, source)
                || !owner_is_current()
            {
                return false;
            }
            std::mem::replace(&mut g.config, patch)
        };
        drop(displaced);
        true
    }

    pub fn update(&self, mutate: impl FnOnce(&mut PublishedConfig)) {
        let displaced = {
            let mut g = self.slot.write().unwrap_or_else(|e| e.into_inner());
            let mut next = (*g.config).clone();
            mutate(&mut next);
            std::mem::replace(&mut g.config, Arc::new(next))
        };
        drop(displaced);
    }

    /// Updates published gripper calibration state off-thread after `armd-persist`
    /// activates a `gripper_zero_check(store_offset=true)` write.
    pub fn apply_zero_check_commit(
        &self,
        offset_rad: f32,
        policy: GripperPolicy,
        jaw_opening: Option<JawOpening>,
        new_revision: u64,
    ) {
        self.update(|cfg| {
            if cfg.base_gripper_policy.is_none() {
                cfg.base_gripper_policy = cfg.config.gripper_policy.clone();
            }
            cfg.config.gripper_policy = Some(policy);
            cfg.gripper_calib_offset = Some(offset_rad);
            if jaw_opening.is_some() {
                cfg.gripper_calib_jaw_opening = jaw_opening;
            }
            cfg.gripper_calib_invalid = false;
            cfg.gripper_calib_revision = new_revision;
        });
    }

    /// Precomputes `(effective_floor, floor_source)` off-thread for candidate `joint_zero_offsets`
    /// so `SetJointZeroOffsets` on `armd-control` never allocates strings to recompute fingerprints.
    pub fn precompute_effective_floor_for_offsets(&self, offsets: &[f32]) -> Option<(f32, &'static str)> {
        let cfg = self.latest()?;
        let profile = cfg.profile_floor_z_m?;
        let (_, fp) = crate::calibration::file_fingerprints(
            cfg.calibration.as_ref(),
            &cfg.config.camera_mount,
            offsets,
            Some(&cfg.config.active_tool.config_digest),
        );
        let legacy_fp = crate::calibration::legacy_file_fingerprint(
            cfg.calibration.as_ref(),
            &cfg.config.camera_mount,
            offsets,
        );
        let (floor, source, _) = crate::calibration::effective_floor_for_with_grasp(
            profile,
            cfg.calibration.as_ref(),
            &fp,
            Some(&legacy_fp),
            &cfg.config.active_tool,
            cfg.config.grasp.as_ref(),
        );
        Some((floor, source))
    }

    /// Updates published joint-zero offsets off-thread after `SetJointZeroOffsets` succeeds.
    pub fn apply_joint_zero_offsets(&self, offsets: &[f32]) {
        self.update(|cfg| {
            let changed = cfg.joint_zero_offsets.as_slice() != offsets;
            if changed {
                cfg.calibration_revision += 1;
            }
            if cfg.joint_zero_offsets.len() > 5
                && offsets.len() > 5
                && cfg.joint_zero_offsets[5] != offsets[5]
            {
                cfg.zero_convention = Default::default();
            }
            cfg.joint_zero_offsets = offsets.to_vec();
            if changed {
                cfg.refresh_effective_floor_in_place();
            }
        });
    }
}

/// 503 `CONFIG_UNAVAILABLE`: published configuration state is unavailable.
pub fn config_unavailable() -> ArmError {
    ArmError::Rejected {
        status: 503,
        code: "CONFIG_UNAVAILABLE".into(),
        message: "Published configuration state is unavailable while ownership is transitioning or failed".into(),
    }
}

/// 503 `EXECUTOR_CAPABILITY_UNSUPPORTED`: fail-closed refusal for hardware mutations
/// unsupported on the RT executor thread.
pub fn executor_capability_unsupported(detail: &str) -> ArmError {
    ArmError::Rejected {
        status: 503,
        code: "EXECUTOR_CAPABILITY_UNSUPPORTED".into(),
        message: detail.into(),
    }
}

// ============================================================================
// Stack-only RT errors (0 alloc on armd-control)
// ============================================================================

/// Allocation-free refusal produced on `armd-control` and formatted into
/// `ArmError` / `CalibError` strictly off-thread.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigError {
    RevisionMismatch { expected: u64, current: u64 },
    Busy(&'static str),
    Unsupported(&'static str),
    MotionBusy { subject: &'static str, reason: &'static str },
    InvalidCommand(&'static str),
    DriverLimitRejected(BoundedText<256>),
    PoseInUse,
    SequenceRefMissing { step: usize, is_pose: bool },
    SequenceRunning,
    PlanStale(&'static str),
    LeaseLost,
    EpochMismatch { current_epoch: u64 },
    Stopped,
    StampConsumed,
    WrongTarget,
    DeadlineExpired,
    ConnectionClosed,
    Reconciling(&'static str),
    NotHeld,
    ExecutorCapabilityUnsupported(&'static str),
    GravityCompRejected {
        code: BoundedText<48>,
        message: BoundedText<256>,
    },
    GcExitOutsideWorkspace {
        outside_edge: Option<HolderLabel>,
        outside_part_kind: u8,
        outside_depth_bits: u64,
        outside_recovery_dir: Option<crate::chain::WorkspaceRecoveryDir>,
    },
    CalibPrecondition {
        status: u16,
        code: &'static str,
        message: &'static str,
    },
    CalibPreconditionText {
        status: u16,
        code: &'static str,
        message: BoundedText<256>,
    },
    OwnerStopped,
    OwnerQueueFull,
}

impl ConfigError {
    pub fn to_arm_error(&self) -> ArmError {
        match self {
            Self::RevisionMismatch { expected, current } => ArmError::PolicyRevisionMismatch {
                expected: *expected,
                current: *current,
            },
            Self::Busy(msg) => ArmError::Rejected {
                status: 409,
                code: "CONFIG_BUSY".into(),
                message: (*msg).into(),
            },
            Self::Unsupported(msg) => MotionError::Unsupported((*msg).into()).into(),
            Self::MotionBusy { subject, reason } => {
                MotionError::MotionBusy(format!("{subject} cannot change while {reason}")).into()
            }
            Self::InvalidCommand(msg) => MotionError::InvalidCommand((*msg).into()).into(),
            Self::DriverLimitRejected(msg) => MotionError::InvalidCommand(msg.as_str().into()).into(),
            Self::PoseInUse => ArmError::Rejected {
                status: 409,
                code: "IN_USE".into(),
                message: "Pose is referenced by a sequence".into(),
            },
            Self::SequenceRefMissing { step, is_pose } => ArmError::detailed(
                422,
                "SEQUENCE_REF_MISSING",
                format!(
                    "step {step}: referenced {} no longer exists",
                    if *is_pose { "pose" } else { "episode" }
                ),
                json!({ "step": step }),
            ),
            Self::SequenceRunning => ArmError::Rejected {
                status: 409,
                code: "SEQUENCE_RUNNING".into(),
                message: "the sequence is running; stop it first".into(),
            },
            Self::PlanStale(msg) => MotionError::PlanStale((*msg).into()).into(),
            Self::LeaseLost | Self::ConnectionClosed => ArmError::Rejected {
                status: 409,
                code: "LEASE_LOST".into(),
                message: "This connection lost the lease while persisting configuration".into(),
            },
            Self::EpochMismatch { .. } => ArmError::Rejected {
                status: 409,
                code: "EPOCH_MISMATCH".into(),
                message: "Command epoch is no longer current".into(),
            },
            Self::Stopped => ArmError::Rejected {
                status: 409,
                code: "STOPPED".into(),
                message: "configuration change overtaken by an authorized stop".into(),
            },
            Self::StampConsumed => ArmError::Rejected {
                status: 409,
                code: "STAMP_CONSUMED".into(),
                message: "configuration admission stamp was already consumed".into(),
            },
            Self::WrongTarget => ArmError::Rejected {
                status: 409,
                code: "WRONG_TARGET".into(),
                message: "configuration proposal targets another arm or stale boot identity".into(),
            },
            Self::DeadlineExpired => ArmError::Rejected {
                status: 409,
                code: "DEADLINE_EXPIRED".into(),
                message: "configuration proposal deadline expired before reservation".into(),
            },
            Self::Reconciling(code) => ArmError::Rejected {
                status: 409,
                code: (*code).into(),
                message: format!(
                    "configuration persisted on disk but activation failed ({code}); reconciling required"
                ),
            },
            Self::NotHeld => ArmError::Internal("configuration operation attempted without active reservation".into()),
            Self::ExecutorCapabilityUnsupported(msg) => executor_capability_unsupported(msg),
            Self::GravityCompRejected { code, message } => {
                let status = match code.as_str() {
                    "OPERATOR_REQUIRED" => 403,
                    "UNSUPPORTED" | "GRAVITY_MODEL_UNAVAILABLE" => 422,
                    "NOT_ARMED" => 412,
                    "INVALID_COMMAND" => 400,
                    "RECLAIM_BACKPRESSURE" => 503,
                    _ => 409,
                };
                ArmError::Rejected {
                    status,
                    code: code.as_str().into(),
                    message: message.as_str().into(),
                }
            }
            Self::GcExitOutsideWorkspace {
                outside_edge,
                outside_part_kind,
                outside_depth_bits,
                outside_recovery_dir,
            } => {
                let (message, details) = match (*outside_edge, *outside_recovery_dir) {
                    (Some(edge), Some(recovery_dir)) => {
                        let depth_m = f64::from_bits(*outside_depth_bits);
                        let info = crate::chain::WorkspaceOutsideInfo {
                            edge,
                            part_kind: *outside_part_kind,
                            depth_m,
                            recovery_dir,
                        };
                        let mut msg = String::new();
                        crate::chain::write_gc_exit_outside_workspace_message(&mut msg, &info);
                        (
                            msg,
                            json!({
                                "workspace_edge": edge.as_str(),
                                "workspace_depth_m": depth_m,
                                "workspace_recovery_dir": recovery_dir,
                                "workspace_unverified": false,
                            }),
                        )
                    }
                    _ => (
                        "measured pose workspace clearance could not be verified; wait for fresh feedback or use Stop/E-stop".to_string(),
                        json!({ "workspace_unverified": true }),
                    ),
                };
                ArmError::detailed(409, "GC_EXIT_OUTSIDE_WORKSPACE", message, details)
            }
            Self::CalibPrecondition { status, code, message } => ArmError::Rejected {
                status: *status,
                code: (*code).into(),
                message: (*message).into(),
            },
            Self::CalibPreconditionText { status, code, message } => ArmError::Rejected {
                status: *status,
                code: (*code).into(),
                message: message.as_str().into(),
            },
            Self::OwnerStopped => ArmError::Rejected {
                status: 503,
                code: "EXECUTOR_STOPPED".into(),
                message: "RT executor stopped before completing configuration request".into(),
            },
            Self::OwnerQueueFull => ArmError::Rejected {
                status: 503,
                code: "BACKLOG_FULL".into(),
                message: "RT executor maintenance queue is full".into(),
            },
        }
    }
}

/// Single authority check for `ReserveConfig`, `VerifyAuthority`, `ActivateConfig`,
/// and `FinishReconcile`.
///
mod authority;
pub(crate) use authority::{check_config_authority, check_config_authority_inner};

// These source files share the config module's private request and commit types.
include!("config/exchange_types.rs");
include!("config/owner_exchange.rs");
include!("config/owner_activation.rs");

#[cfg(test)]
#[path = "config/owner_kin_hash_tests.rs"]
mod owner_kin_hash_tests;
include!("config/commit_types.rs");
include!("config/commit_pipeline.rs");
include!("config/commit_backend.rs");
include!("config/gripper_zero_commit.rs");

/// Pre-builds an `EvalBufs` off-thread for a given `(ArmModel, WorkspacePolicy, CameraMount, tcp_offset)`.
pub fn prepare_eval_bufs_off_thread(
    arm_model: &ArmModel,
    ws: &crate::model::WorkspacePolicy,
    cam: &CameraMount,
    tcp_offset: [f64; 3],
) -> EvalBufs {
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(arm_model, ws, cam, tcp_offset);
    bufs
}

/// Reserves a typed P-F1 session terminal RAII guard on `OWNER_EXECUTOR`, failing closed on
/// EVERY router admission refusal (`NoDestination`, `RepliesFull`, `Disconnected`, `Stopped`, etc.)
/// so no Executor session is ever admitted without a bound router terminal. Returns `Ok(None)`
/// only when `handle` is `None` (`OWNER_LEGACY`).
fn reserve_session_terminal_fail_closed(
    handle: Option<&crate::rt_core::executor::RtExecutorHandle>,
    client: ClientId,
) -> Result<Option<crate::rt_core::reply_router::SessionTerminalReservationGuard>, ArmError> {
    use crate::rt_core::broker::AdmitError;
    use crate::rt_core::reply_router::{ExternalDestinationPolicy, ExternalSubmitError};
    let Some(h) = handle else {
        return Ok(None);
    };
    let policy = if client.0 != 0 {
        ExternalDestinationPolicy::ConnectionOnly
    } else {
        ExternalDestinationPolicy::ConnectionOrGlobal
    };
    match h.reserve_session_terminal(
        client,
        crate::supervisor::next_mode_switch_terminal_action_id(),
        policy,
    ) {
        Ok(guard) => Ok(Some(guard)),
        Err(ExternalSubmitError::NoDestination) => Err(ArmError::Rejected {
            status: 503,
            code: "EXECUTOR_ROUTING_PENDING".into(),
            message: "RT executor has no reply destination bound for this session".into(),
        }),
        Err(ExternalSubmitError::Admit(AdmitError::RepliesFull)) => Err(ArmError::Rejected {
            status: 503,
            code: "REPLIES_FULL".into(),
            message: "session terminal reply queue is full".into(),
        }),
        Err(ExternalSubmitError::Admit(AdmitError::Disconnected)) => Err(ArmError::Rejected {
            status: 409,
            code: "LEASE_LOST".into(),
            message: "client connection is disconnected".into(),
        }),
        Err(ExternalSubmitError::Admit(other)) => Err(ArmError::Rejected {
            status: 503,
            code: "EXECUTOR_ROUTING_PENDING".into(),
            message: format!("session terminal credit refused: {other:?}"),
        }),
        Err(ExternalSubmitError::Stopped) => Err(ArmError::Rejected {
            status: 503,
            code: "EXECUTOR_UNAVAILABLE".into(),
            message: "RT executor is not running".into(),
        }),
        Err(ExternalSubmitError::NotAnExternalAction) => Err(ArmError::Internal(
            "session terminal reservation rejected as non-external action".into(),
        )),
    }
}

/// Runs a stop-direction MIT handback (`MIT -> POS_VEL`) via PR0C `ModeSwitch` on the active
/// owner (`OWNER_LEGACY` or `OWNER_EXECUTOR`) and waits via `read_services` until terminal.
#[allow(clippy::too_many_arguments)]
pub async fn run_executor_mit_hand_back(
    sup: &ArmSupervisor,
    reason: crate::supervisor::MitHandBackReason,
    admission: AdmissionStamp,
    lease_holder: Option<(HolderLabel, u64)>,
    operator: crate::auth::OperatorRequirement,
    client: ClientId,
    timeout: Duration,
) -> Result<(), ArmError> {
    use crate::motor_mode::ModeProgress;

    let handle = sup.executor_handle();
    let mut terminal_guard = reserve_session_terminal_fail_closed(handle.as_ref(), client)?;
    let reservation = terminal_guard.as_mut().and_then(|g| g.stage_for_admission());
    let deadline = Instant::now() + timeout;
    let start_res = sup
        .dispatch_config_request_owned_reliable(ConfigRequest::RequestMitHandBack {
            reason,
            admission,
            lease_holder,
            operator,
            deadline,
            client,
            reservation,
        })
        .await;
    let session_id = match start_res {
        Ok(ConfigReply::MitHandBackStarted(Ok(Some(sid)))) => {
            if let Some(g) = terminal_guard.as_mut() {
                g.commit_transferred();
            }
            sid
        }
        Ok(ConfigReply::MitHandBackStarted(Ok(None))) => return Ok(()),
        Ok(ConfigReply::MitHandBackStarted(Err(e))) => return Err(e.to_arm_error()),
        Err(e) => return Err(e.to_arm_error()),
        _ => return Err(ArmError::Internal("unexpected MIT handback reply".into())),
    };
    let wait_deadline = Instant::now() + timeout + Duration::from_millis(250);
    match sup.await_mode_switch_session(session_id, wait_deadline).await {
        Ok(Some(snap)) => match snap.progress {
            ModeProgress::Confirmed => Ok(()),
            other => Err(ArmError::Rejected {
                status: 409,
                code: "MIT_HAND_BACK_FAILED".into(),
                message: format!("MIT hand back failed: {other:?}"),
            }),
        },
        Ok(None) => Err(ArmError::Rejected {
            status: 409,
            code: "MIT_HAND_BACK_FAILED".into(),
            message: "MIT hand back timed out".into(),
        }),
        Err(e) => Err(e.to_arm_error()),
    }
}

/// Owner-routed gravity-compensation enter/exit command (shared across `Legacy` and `Executor`).
///
/// Mock (driverless) entry/exit runs zero-alloc on the owner; hardware drivers supporting
/// non-blocking mode switch (Damiao on both `Legacy` and `Executor`) execute `POS_VEL <-> MIT`
/// switching through the shared PR0C `ModeSwitch` service inside a PR0B `ExclusiveOutput` session.
pub async fn gravity_comp_command(
    sup: &Arc<ArmSupervisor>,
    admission: AdmissionStamp,
    lease_holder: Option<(HolderLabel, u64)>,
    operator: crate::auth::OperatorRequirement,
    enable: bool,
    scale: Option<f32>,
    damping_kd: Option<Vec<f32>>,
) -> Result<GravityCompReply, ArmError> {
    gravity_comp_command_with_auth(
        sup,
        admission,
        lease_holder,
        operator,
        ClientId(admission.connection_id),
        enable,
        scale,
        damping_kd,
    )
    .await
}

/// Owner-routed gravity-compensation enter/exit command carrying explicit live `OperatorRequirement`
/// and `ClientId` for PR0B/PR0C hardware `ModeSwitch` sessions.
#[allow(clippy::too_many_arguments)]
pub async fn gravity_comp_command_with_auth(
    sup: &ArmSupervisor,
    admission: AdmissionStamp,
    lease_holder: Option<(HolderLabel, u64)>,
    operator: crate::auth::OperatorRequirement,
    client: ClientId,
    enable: bool,
    scale: Option<f32>,
    damping_kd: Option<Vec<f32>>,
) -> Result<GravityCompReply, ArmError> {
    use crate::gravity_comp::GravityCompDampingInput;
    use crate::motor_mode::{ModeProgress, ModeSwitchFailure};
    use crate::rt_core::publish::ReadRequirements;

    let pub_cfg = sup.published_config().await?;
    // Converge ALL hardware drivers supporting non-blocking mode switch (Damiao on both
    // OWNER_LEGACY and OWNER_EXECUTOR) onto PR0C ModeSwitch + SAFE-HOLD, keeping the direct
    // GravityCompOp::Enter path when driverless or on drivers without non-blocking mode switch
    // (synchronous Legacy drivers run `set_joint_modes`; Executor fails closed with 422 UNSUPPORTED).
    let use_mode_switch = pub_cfg.has_driver && pub_cfg.driver_supports_nonblocking_mode_switch;

    if enable {
        let policy = pub_cfg
            .config
            .gravity_comp
            .clone()
            .filter(|_| pub_cfg.config.six_plus_gripper() && pub_cfg.config.gravity_model.is_some());
        // Carry raw damping_kd to the RT owner without pre-validating so idempotence
        // (`gravity_comp.is_some()`) and state blockers (`NOT_ARMED`, etc.) take precedence
        // identically to legacy.
        let damping_input = damping_kd.as_deref().map(GravityCompDampingInput::from_slice);

        if !use_mode_switch {
            let op = GravityCompOp::Enter {
                admission,
                lease_holder,
                operator,
                policy,
                scale,
                damping_kd: damping_input,
            };
            return match sup
                .dispatch_config_request(ConfigRequest::GravityComp(op))
                .await
            {
                Ok(ConfigReply::GravityCompDone(Ok(reply))) => Ok(reply),
                Ok(ConfigReply::GravityCompDone(Err(e))) => Err(e.to_arm_error()),
                Err(e) => Err(e.to_arm_error()),
                _ => Err(ArmError::Internal("unexpected gravity_comp reply".into())),
            };
        }

        // Hardware ModeSwitch path (Executor & Legacy Damiao): admit PR0B ModeSwitch session
        // (POS_VEL -> MIT) with P-F1 credit when on Executor.
        // If MIT tracking is active after entry validation passes, hand MIT back first (matching
        // legacy precedence where invalid requests never change the MIT owner).
        const ENTER_TIMEOUT: Duration = Duration::from_secs(3);
        let mut cur_admission = admission;
        let mut tried_mit_handback = false;
        let session_id = loop {
            let handle = sup.executor_handle();
            let mut terminal_guard = reserve_session_terminal_fail_closed(handle.as_ref(), client)?;
            let reservation = terminal_guard.as_mut().and_then(|g| g.stage_for_admission());
            let deadline = Instant::now() + ENTER_TIMEOUT;
            let res = sup
                .dispatch_config_request_owned_reliable(ConfigRequest::StartGravityCompEnter {
                    admission: cur_admission,
                    lease_holder,
                    policy: policy.clone(),
                    scale,
                    damping_kd: damping_input,
                    operator,
                    deadline,
                    client,
                    reservation,
                })
                .await;
            match res {
                Ok(ConfigReply::GravityCompEnterStarted(Ok(GravityCompEnterOutcome::Immediate(reply)))) => {
                    return Ok(reply);
                }
                Ok(ConfigReply::GravityCompEnterStarted(Ok(GravityCompEnterOutcome::Session(sid)))) => {
                    if let Some(g) = terminal_guard.as_mut() {
                        g.commit_transferred();
                    }
                    break sid;
                }
                Ok(ConfigReply::GravityCompEnterStarted(Err(ConfigError::GravityCompRejected {
                    ref code,
                    ..
                }))) if code.as_str() == "MIT_HAND_BACK_REQUIRED" && !tried_mit_handback => {
                    drop(terminal_guard);
                    tried_mit_handback = true;
                    run_executor_mit_hand_back(
                        sup,
                        crate::supervisor::MitHandBackReason::GravityCompEntry,
                        cur_admission,
                        lease_holder,
                        operator,
                        client,
                        Duration::from_secs(2),
                    )
                    .await
                    .map_err(|e| match e {
                        ArmError::Rejected { ref code, .. }
                            if matches!(
                                code.as_str(),
                                "MIT_HAND_BACK_FAILED"
                                    | "LEASE_LOST"
                                    | "EPOCH_MISMATCH"
                                    | "OPERATOR_REQUIRED"
                                    | "ESTOP_ACTIVE"
                                    | "REPLIES_FULL"
                                    | "EXECUTOR_UNAVAILABLE"
                            ) =>
                        {
                            e
                        }
                        ArmError::Safety(crate::safety::SafetyError::Stopped) => {
                            ArmError::Safety(crate::safety::SafetyError::Stopped)
                        }
                        other => ArmError::Rejected {
                            status: 409,
                            code: "MIT_HAND_BACK_FAILED".into(),
                            message: other.to_string(),
                        },
                    })?;
                    // Re-stamp with a fresh request_id while keeping original connection/lease/epoch/stop_gen.
                    cur_admission.request_id = crate::supervisor::next_admission_request_id();
                }
                Ok(ConfigReply::GravityCompEnterStarted(Err(e))) => return Err(e.to_arm_error()),
                Err(e) => return Err(e.to_arm_error()),
                _ => return Err(ArmError::Internal("unexpected gravity_comp enter reply".into())),
            }
        };

        // Wait via shared `await_mode_switch_session` (`read_services`) until terminal.
        let wait_deadline = Instant::now() + ENTER_TIMEOUT + Duration::from_millis(250);
        let final_snap = match sup.await_mode_switch_session(session_id, wait_deadline).await {
            Ok(Some(snap)) => snap,
            Ok(None) => {
                return Err(ArmError::Rejected {
                    status: 409,
                    code: "GRAVITY_COMP_SWITCH_FAILED".into(),
                    message: "gravity_comp mode-switch session timed out".into(),
                });
            }
            Err(e) => return Err(e.to_arm_error()),
        };

        match final_snap.progress {
            ModeProgress::Confirmed => {
                let svc = sup
                    .read_services(ReadRequirements::identity())
                    .await?;
                Ok(GravityCompReply {
                    active: svc.snapshot.rt.owner.gravity_comp_active,
                    epoch_id: svc.snapshot.obs.epoch_id,
                    is_torqued: svc.snapshot.obs.is_torqued,
                    safety_state: SafetyStateTag::from_state(&svc.snapshot.obs.safety_state),
                })
            }
            ModeProgress::StoppedRecovered { reason: ModeSwitchFailure::Stopped } => {
                Err(ArmError::Safety(crate::safety::SafetyError::Stopped))
            }
            ModeProgress::RolledBack { failed_joint, reason }
            | ModeProgress::FailedClean { failed_joint, reason }
            | ModeProgress::Ambiguous { failed_joint, reason } => Err(ArmError::Rejected {
                status: 409,
                code: "GRAVITY_COMP_SWITCH_FAILED".into(),
                message: format!(
                    "gravity_comp mode switch failed on J{}: {} ({:?})",
                    failed_joint + 1,
                    reason.code(),
                    final_snap.progress
                ),
            }),
            ModeProgress::StoppedRecovered { reason } => Err(ArmError::Rejected {
                status: 409,
                code: "GRAVITY_COMP_SWITCH_FAILED".into(),
                message: format!("gravity_comp mode switch revoked: {}", reason.code()),
            }),
            ModeProgress::Pending { .. } => Err(ArmError::Rejected {
                status: 409,
                code: "GRAVITY_COMP_SWITCH_FAILED".into(),
                message: "gravity_comp mode switch did not complete".into(),
            }),
        }
    } else {
        // Exit (`enable: false`): returns its synchronous reply immediately and transitions into
        // owner-internal stop-direction `Exiting -> ModeSwitch` (identical to safety exits, never
        // retaining or stranding a client P-F1 router credit on `ExitFailed`).
        let op = GravityCompOp::Exit {
            lease_holder,
            operator,
            expected_epoch: (admission.estop_epoch != 0).then_some(admission.estop_epoch),
            code: "REQUESTED",
            message: "Exit requested",
        };
        match sup
            .dispatch_config_request(ConfigRequest::GravityComp(op))
            .await
        {
            Ok(ConfigReply::GravityCompDone(Ok(reply))) => Ok(reply),
            Ok(ConfigReply::GravityCompDone(Err(e))) => Err(e.to_arm_error()),
            Err(e) => Err(e.to_arm_error()),
            _ => Err(ArmError::Internal("unexpected gravity_comp reply".into())),
        }
    }
}
