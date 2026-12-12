use serde::{Deserialize, Serialize};
use super::*;

/// `capabilities.calibration_tools` (also in `GET /api/v1/calibration`). A client renders only
/// the tools with `supported: true`; an unsupported tool carries `reason`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct CalibrationTools {
    /// Camera calibration (intrinsics, hand-eye mount, table height): WS `/api/v1/calibration/apply`.
    pub camera: CalibrationToolInfo,
    /// Kinematic fine calibration (`kinematics` in the apply); `joints` = the joints the
    /// wizard identifies (1-based).
    pub kinematics: CalibrationToolInfo,
    /// Motor zero: WS `/api/v1/calibration/motor_zero`.
    pub motor_zero: MotorZeroTool,
    /// Gripper zero check (`/api/v1/action/gripper_zero_check`) and opening table
    /// (`/api/v1/gripper/calibration`).
    pub gripper: GripperCalibrationTool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct CalibrationToolInfo {
    pub supported: bool,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl CalibrationToolInfo {
    pub fn new(supported: bool, joints: Vec<usize>, reason: &str) -> Self {
        Self { supported, joints: if supported { joints } else { Vec::new() }, reason: (!supported).then(|| reason.to_string()) }
    }
}

/// What a driver can do for the motor zero tool ([`crate::driver::ArmDriver::motor_zero_support`]).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct MotorZeroSupport {
    pub supported: bool,
    /// `set_current`: the current position of each joint becomes its zero.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub method: Option<String>,
    /// Where the new zero is kept: `motor_flash` (in the motor), `simulator` (the simulated
    /// encoder, until armd restarts), `process` (the mock follower).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub persist: Option<String>,
    /// The persistence above was checked on hardware (power cycle).
    pub persist_verified: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason_code: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
}

impl MotorZeroSupport {
    pub fn unsupported(reason: impl Into<String>) -> Self { Self { reason: Some(reason.into()), ..Default::default() } }

    pub fn unsupported_with_code(code: impl Into<String>, reason: impl Into<String>) -> Self {
        Self { reason_code: Some(code.into()), reason: Some(reason.into()), ..Default::default() }
    }

    pub fn set_current(persist: &str, persist_verified: bool, notes: Vec<String>) -> Self {
        Self { supported: true, method: Some("set_current".into()), persist: Some(persist.into()), persist_verified, reason_code: None, reason: None, notes }
    }
}

/// Largest |reading| (deg) a joint may have for a motor zero without `force`.
pub const MOTOR_ZERO_MAX_OFFSET_DEG: u32 = 45;
/// |reading| (mrad) every zeroed joint must reach within 1 s after the set-zero command.
pub const MOTOR_ZERO_VERIFY_MRAD: u32 = 10;

/// `calibration_tools.motor_zero`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct MotorZeroTool {
    #[serde(flatten)]
    pub support: MotorZeroSupport,
    /// Joints that can be zeroed (1-based).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub joints: Vec<usize>,
    /// Conditions of a real run: `lease`, `torque_off`, `no_action`, `no_fault`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub requires: Vec<String>,
    /// [`MOTOR_ZERO_MAX_OFFSET_DEG`]: a joint farther from 0 needs `force`.
    pub max_offset_deg: u32,
    /// [`MOTOR_ZERO_VERIFY_MRAD`].
    pub verify_mrad: u32,
    /// Calibrations a zero invalidates: `kinematics` (removed), `camera`, `poses`,
    /// `gripper_calibration` (marked stale).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub invalidates: Vec<String>,
    /// `method: "motor"` is available (the driver's set-zero command, `supported` above refers to
    /// the tool as a whole).
    pub motor: bool,
    /// `method: "software"` is available (the profile has a `zero_reference`): calibration.json
    /// `joint_zero`, every driver, reversible.
    pub software: bool,
    /// Available methods, the default first.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub methods: Vec<String>,
    /// The profile's description of the zero pose (all motors at 0).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub zero_pose: Option<ZeroPoseDoc>,
}

/// `calibration_tools.gripper`.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct GripperCalibrationTool {
    pub supported: bool,
    /// `/api/v1/action/gripper_zero_check` is available (gripper policy `zero_check_supported`).
    pub zero_check: bool,
    /// `/api/v1/gripper/calibration` (opening table, offset) is available.
    pub calibration: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Profile field `zero_pose`: what the arm looks like with every motor at 0 (documentation for
/// the motor zero tool; the 3D view renders the pose itself).
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct ZeroPoseDoc {
    /// The whole pose in one sentence.
    pub description: String,
    /// One entry per joint (J1.. in order; may be shorter than `dof`).
    pub joints: Vec<String>,
    /// How to hold the gripper while its zero is set.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gripper: Option<String>,
    /// Where the description comes from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

impl ZeroPoseDoc {
    /// The B601-DM zero pose = its rest / home pose (official convention, every joint 0).
    pub fn rebot_b601() -> Self {
        Self {
            description: "The folded rest pose (the home and park pose): upper arm level pointing back from the shoulder, forearm folded back over it, gripper level pointing straight forward, jaws opening sideways, gripper fully closed (tool about 0.26 m in front of the base, 0.19 m high). Every joint reads 0 here after the zero.".into(),
            joints: vec![
                "J1 base: arm plane facing forward (+x)".into(),
                "J2 shoulder: upper arm level, pointing back".into(),
                "J3 elbow: forearm folded back over the upper arm".into(),
                "J4 wrist pitch: gripper level".into(),
                "J5 wrist yaw: gripper pointing straight forward".into(),
                "J6 wrist roll: as folded in the rest pose, jaws opening sideways, camera holder on top".into(),
            ],
            gripper: Some("Gripper fully closed".into()),
            source: Some("official convention (Seeed-Projects/reBotArm_control_py: URDF angle = motor angle, zero at the folded rest pose); built-in FK of assets/reBot-DevArm_gripper.urdf; gripper: wiki.seeedstudio.com/rebot_arm_b601_dm_lerobot (zero position = gripper fully closed)".into()),
        }
    }
}

/// Profile field `calibration_tool`: the tool whose fingertip the calibration wizard measures.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CalibrationToolSpec {
    /// Tool identity (1..64 of A-Z a-z 0-9 _ - .); a stored fingertip measurement is bound to it.
    pub tool_id: String,
    /// Height (m) of the fingertip sticker's bottom edge above the tool's lowest point when
    /// the tool points down; None = unknown.
    #[serde(default)]
    pub edge_to_low_m: Option<f64>,
}

impl CalibrationToolSpec {
    /// B601-DM parallel gripper: sticker edge about 2.3 mm above the finger's lowest point
    /// (two caliper readings on the office unit, 2026-11-20; approximate).
    pub fn b601dm_gripper() -> Self { Self { tool_id: "b601dm_gripper".into(), edge_to_low_m: Some(0.0023) } }

    pub fn validate(&self) -> Result<(), String> {
        if !valid_tool_id(&self.tool_id) { return Err("calibration_tool.tool_id must be 1..64 of A-Z a-z 0-9 _ - .".into()); }
        if self.edge_to_low_m.is_some_and(|e| !e.is_finite() || !(-0.10..=0.10).contains(&e)) {
            return Err("calibration_tool.edge_to_low_m must be in [-0.10, 0.10] m".into());
        }
        Ok(())
    }
}

/// 1..64 of A-Z a-z 0-9 _ - .
pub fn valid_tool_id(id: &str) -> bool {
    !id.is_empty() && id.len() <= 64 && id.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.'))
}

/// Profile field `zero_reference`: the pose the joint zero refers to.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ZeroReference {
    /// One value per joint: URDF angles (rad) for the arm joints, the joint value for others
    /// (gripper closed = 0 on the B601-DM).
    pub positions: Vec<f64>,
    /// Pose name (`rest`).
    #[serde(default = "default_zero_reference_name")]
    pub name: String,
}

fn default_zero_reference_name() -> String { "rest".into() }

impl ZeroReference {
    /// B601-DM: the folded rest pose, URDF 0 on J1..J6, gripper closed (0).
    pub fn rebot_b601() -> Self { Self { positions: vec![0.0; 7], name: "rest".into() } }
}

/// Observation schema for clients
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ObservationSchema {
    #[serde(default)]
    pub profile_id: Option<String>,
    #[serde(default)]
    pub arm_dof: usize,
    #[serde(default)]
    pub gripper_joint: Option<usize>,
    #[serde(default)]
    pub orientation_dof: usize,
    pub dof: usize,
    pub joint_names: Vec<String>,
    pub fields: Vec<SchemaField>,
    pub limits: Vec<JointLimit>,
    #[serde(default)]
    pub workspace: Option<WorkspacePolicy>,
    #[serde(default)]
    pub camera_mount: CameraMount,
    /// Revision of the committed calibration `camera_mount` belongs to (observation
    /// `calibration_revision`).
    #[serde(default)]
    pub calibration_revision: u64,
    #[serde(default)]
    pub kinematics: Option<KinematicsModel>,
    #[serde(default)]
    pub capabilities: Capabilities,
    #[serde(default)]
    pub gripper_policy: Option<GripperPolicy>,
    /// Effective servo-streaming speed cap per joint (rad/s): min(`servo_max_velocity`,
    /// joint limit); the joint limit where no cap applies. Empty in older schemas.
    #[serde(default)]
    pub servo_max_velocity: Vec<f32>,
    /// Servo lead cap (rad); null in older schemas.
    #[serde(default)]
    pub servo_max_lead_rad: Option<f32>,
    /// Profile speed cap on planned motion; null when the profile sets none.
    #[serde(default)]
    pub speed_cap: Option<SpeedCap>,
    /// Same-side final approach settings (`src/backlash.rs`); null = every motion approaches
    /// directly. The cockpit's fine calibration pre-pose follows `delta_deg` and the sign rule.
    #[serde(default)]
    pub backlash_approach: Option<crate::backlash::BacklashApproach>,
    /// Profile home pose (rad, one value per joint); null in older schemas.
    #[serde(default)]
    pub home_positions: Option<Vec<f32>>,
    /// Profile resting-pose policy (tolerances, stillness and support-torque limits); null
    /// when the profile has none and in older schemas.
    #[serde(default)]
    pub resting_pose: Option<RestingPosePolicy>,
    /// Per-joint tolerance (rad) around the rest pose for torque disable while stopped; null in older schemas.
    #[serde(default)]
    pub rest_pose_tolerance_rad: Option<f32>,
    /// Torque-saturation guard policy; null when the profile has none (and in older schemas).
    #[serde(default)]
    pub torque_guard: Option<crate::torque_guard::TorqueGuardInfo>,
    /// armd joint -> kinematic model (URDF) joint, one entry per arm joint: model angle =
    /// `sign * position + offset_rad`. Every pose, FK and IK of the API uses this mapping.
    /// Empty in older schemas (those assumed model = motor for J1..J6).
    #[serde(default)]
    pub model_joint_map: Vec<crate::chain::JointMap>,
    /// Kinematic correction of the built-in chain in effect (calibration.json `kinematics.joints`,
    /// J1..J6, applied after `model_joint_map`); null = the URDF chain. Absent in older schemas.
    #[serde(default)]
    pub kinematics_correction: Option<crate::kinematics::Correction>,
    /// Supply power budget in force; null when the profile has none (and in older schemas).
    #[serde(default)]
    pub power_budget: Option<crate::power::PowerBudget>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[cfg(not(target_arch = "wasm32"))]
    pub feetech_joints: Option<Vec<crate::protocol::feetech::FeetechJointCalib>>,
    /// The profile's `zero_reference` (the pose the joint zero refers to); absent without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero_reference: Option<ZeroReference>,
    /// calibration.json `joint_zero` in effect (src/joint_zero.rs); null = none (offsets 0).
    #[serde(default)]
    pub joint_zero: Option<serde_json::Value>,
    /// Joint zero check against `zero_reference` (`{status: "ok" | "legacy_j6" | "unchecked", message}`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub zero_convention: Option<serde_json::Value>,
    /// Active tool/gripper identity (`schema_version`, `id`, `is_stock`, `config_digest`, ...).
    #[serde(default)]
    pub active_tool: crate::tool::ActiveToolInfo,
    /// Physical resting contact point in `end_link` frame (m) for table datum derivation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physical_contact_end_m: Option<[f64; 3]>,
    /// Validated profile `ui` declaration (joint-only when the profile declares none).
    #[serde(default)]
    pub ui: arm_ui::ArmUi,
}

impl ObservationSchema {
    pub fn from_config(config: &ArmConfig) -> Self {
        let orientation_dof = match config.arm_dof() { _ if config.kinematics.is_none() => 0, d if d >= 6 => 3, 5 => 2, _ => 0 };
        Self {
            profile_id: config.profile_id.clone(),
            arm_dof: config.arm_dof(),
            gripper_joint: config.gripper_index(),
            orientation_dof,
            dof: config.dof,
            joint_names: config.joint_names.clone(),
            fields: vec![
                SchemaField {
                    name: "timestamp".to_string(),
                    dtype: "float64".to_string(),
                    shape: vec![1],
                    unit: Some("seconds".to_string()),
                },
                SchemaField {
                    name: "positions".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.dof],
                    unit: Some("radians".to_string()),
                },
                SchemaField {
                    name: "commanded_positions".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.dof],
                    unit: Some("radians".to_string()),
                },
                SchemaField {
                    name: "velocities".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.dof],
                    unit: Some("rad/s".to_string()),
                },
                SchemaField {
                    name: "torques".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.dof],
                    unit: Some("Nm".to_string()),
                },
                SchemaField {
                    name: "temperatures".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.dof],
                    unit: Some("celsius".to_string()),
                },
                SchemaField {
                    name: "is_torqued".to_string(),
                    dtype: "bool".to_string(),
                    shape: vec![1],
                    unit: None,
                },
                SchemaField {
                    name: "epoch_id".to_string(),
                    dtype: "uint64".to_string(),
                    shape: vec![1],
                    unit: None,
                },
                SchemaField {
                    name: "gravity_compensated".to_string(),
                    dtype: "bool".to_string(),
                    shape: vec![1],
                    unit: None,
                },
                SchemaField {
                    name: "gravity_torques".to_string(),
                    dtype: "float32".to_string(),
                    shape: vec![config.arm_dof()],
                    unit: Some("Nm".to_string()),
                },
            ],
            limits: config.limits.clone(),
            workspace: config.workspace.clone(),
            camera_mount: config.camera_mount.clone(),
            calibration_revision: 0,
            kinematics: config.kinematics,
            capabilities: Capabilities::from_config(config),
            gripper_policy: config.gripper_policy.clone(),
            servo_max_velocity: config.servo_limits().iter().map(|l| l.max_velocity).collect(),
            servo_max_lead_rad: Some(config.servo_max_lead_rad),
            speed_cap: config.speed_cap,
            backlash_approach: config.backlash_approach.clone(),
            home_positions: Some(config.home_positions.clone()),
            resting_pose: config.resting_pose.clone(),
            rest_pose_tolerance_rad: Some(config.rest_pose_tolerance_rad),
            torque_guard: crate::torque_guard::TorqueGuardInfo::from_config(config),
            model_joint_map: config.arm_model.joint_map(),
            kinematics_correction: config.arm_model.correction().copied(),
            power_budget: config.power_budget.clone().filter(|p| p.enabled),
            #[cfg(not(target_arch = "wasm32"))]
            feetech_joints: config.feetech.as_ref().map(|f| f.joints.clone()),
            zero_reference: config.zero_reference.clone(),
            joint_zero: None,
            zero_convention: None,
            active_tool: if config.active_tool.is_stock {
                crate::tool::stock_active_tool_info(config)
            } else {
                config.active_tool.clone()
            },
            physical_contact_end_m: config.effective_physical_contact_end_m(),
            ui: arm_ui::ArmUi::resolve(config),
        }
    }
}
