use std::sync::Arc;

use axum::{extract::State, http::StatusCode, Json};
use serde::{Deserialize, Serialize};

use crate::driver::MotorScanSnapshot;
use crate::rt_core::requests::config::{ConfigReply, ConfigRequest, MotorScanRefusal};
use crate::supervisor::ArmSupervisor;

use super::rest::ApiError;

/// Canonical `ScanSupportInfo::reason_code` values returned by `GET /api/v1/commissioning/motor_scan`
/// (and `calibration_tools.motor_zero.reason_code`). Every code here must have bilingual cockpit i18n
/// coverage under `ms.reason.<CODE>`.
pub const MOTOR_SCAN_REASON_CODES: &[&str] = &[
    "SW_ZERO_NO_REFERENCE",
    "HW_ZERO_UNVERIFIED",
    "HW_ZERO_UNSUPPORTED",
    "HW_ZERO_PROFILE_CALIBRATED",
    "WATCHDOG_RESTORE_UNVERIFIED",
    "WATCHDOG_RESTORE_UNSUPPORTED",
    "WATCHDOG_RESTORE_MOCK_MODE",
    "TELEMETRY_UNAVAILABLE",
];

/// Canonical HTTP error `code` values returned when `GET /api/v1/commissioning/motor_scan` is refused
/// or fails. Every code here must have bilingual cockpit i18n coverage under `ms.scan.err.<CODE>`.
pub const MOTOR_SCAN_ERROR_CODES: &[&str] = &[
    "MOTOR_SCAN_ARMED",
    "MOTION_BUSY",
    "CONFIG_BUSY",
    "UNSUPPORTED",
    "DRIVER_BUSY",
    "MOTOR_SCAN_FAILED",
    "OPERATOR_REQUIRED",
];

/// Canonical per-joint `MotorScanJoint::error` codes emitted by motor identity scan drivers.
/// Every code here must have bilingual cockpit i18n coverage under `ms.scan.jerr.<CODE>`.
pub const MOTOR_SCAN_JOINT_ERROR_CODES: &[&str] = &[
    "no_reply",
    "deadline_exceeded",
    "tx_budget_exhausted",
    "rx_budget_exhausted",
    "transport_error",
    "stop_inhibited",
    "ambiguous_reply",
    "late_reply",
    "line_busy",
    "rt_active_read_unavailable",
    "model_mismatch",
    "model_check_no_reply",
    "invalid_model_check",
    "invalid_motor_id",
];

/// Maps `SafetyError::ClearFaultRejected` messages with typed prefixes (`SCAN_*`,
/// `ADAPTER_UNQUALIFIED`) onto their canonical API error code while preserving legacy behavior.
pub(crate) fn map_clear_fault_rejected(msg: String) -> ApiError {
    if let Some(code) = crate::driver::UnqualifiedScanStatus::match_refusal_prefix(&msg) {
        return ApiError(StatusCode::CONFLICT, msg, code.into());
    }
    if msg.starts_with("ADAPTER_UNQUALIFIED") {
        return ApiError(StatusCode::CONFLICT, msg, "ADAPTER_UNQUALIFIED".into());
    }
    let mut err = ApiError(StatusCode::CONFLICT, msg, "CLEAR_FAULT_REJECTED".into());
    err.error = "ClearFaultRejected".into();
    err.safety_state = Some("Fault".into());
    err
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ScanSupportInfo {
    pub supported: bool,
    pub reason_code: Option<String>,
    pub detail: Option<String>,
    pub reason: Option<String>,
}

impl ScanSupportInfo {
    fn supported() -> Self {
        Self {
            supported: true,
            reason_code: None,
            detail: None,
            reason: None,
        }
    }

    fn unavailable(code: impl Into<String>, detail: impl Into<String>) -> Self {
        let detail_str = detail.into();
        Self {
            supported: false,
            reason_code: Some(code.into()),
            detail: Some(detail_str.clone()),
            reason: Some(detail_str),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MotorScanJoint {
    pub joint: usize,
    pub name: String,
    pub motor_id: Option<u16>,
    pub responded: bool,
    pub torque_state: String,
    pub model: Option<String>,
    pub firmware: Option<String>,
    pub uid: Option<String>,
    pub position_rad: Option<f32>,
    pub feedback_age_ms: Option<u64>,
    pub temperature_c: Option<f32>,
    pub voltage_v: Option<f32>,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MotorScanResponse {
    pub vendor: String,
    pub scan_kind: String,
    pub profile_id: Option<String>,
    pub read_only: bool,
    pub torque_state: String,
    pub daemon_torque_intent: bool,
    pub motion_admission_blocked: bool,
    pub admission_block_reason: Option<String>,
    pub doc_based_unqualified: bool,
    pub startup_notice: Option<String>,
    pub software_zero: ScanSupportInfo,
    pub hardware_zero: ScanSupportInfo,
    pub watchdog_restore: ScanSupportInfo,
    pub telemetry: ScanSupportInfo,
    pub joints: Vec<MotorScanJoint>,
}

fn format_uid_hex(bytes: [u8; 8]) -> String {
    format!(
        "{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
        bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7]
    )
}

fn refusal_to_api_error(refusal: MotorScanRefusal) -> ApiError {
    match refusal {
        MotorScanRefusal::Armed => ApiError(
            StatusCode::CONFLICT,
            "Motor identity scan refused while torque is enabled, disabling, or settling.".into(),
            "MOTOR_SCAN_ARMED".into(),
        ),
        MotorScanRefusal::MotionBusy => ApiError(
            StatusCode::CONFLICT,
            "Motor identity scan refused while arm motion or action is active.".into(),
            "MOTION_BUSY".into(),
        ),
        MotorScanRefusal::ConfigBusy => ApiError(
            StatusCode::CONFLICT,
            "Motor identity scan refused while calibration or commissioning is busy.".into(),
            "CONFIG_BUSY".into(),
        ),
        MotorScanRefusal::UnsupportedDriver => ApiError(
            StatusCode::NOT_IMPLEMENTED,
            "Motor identity scan is unsupported for this motor driver.".into(),
            "UNSUPPORTED".into(),
        ),
        MotorScanRefusal::DriverContended => ApiError(
            StatusCode::SERVICE_UNAVAILABLE,
            "Motor driver is busy; retry motor identity scan.".into(),
            "DRIVER_BUSY".into(),
        ),
        MotorScanRefusal::DriverError(code) => ApiError(
            StatusCode::SERVICE_UNAVAILABLE,
            format!("Motor identity scan failed: {code}"),
            "MOTOR_SCAN_FAILED".into(),
        ),
    }
}

fn build_response(
    snapshot: MotorScanSnapshot,
    published: &crate::rt_core::requests::config::PublishedConfig,
    startup_notice: Option<&'static str>,
) -> MotorScanResponse {
    let notice = startup_notice
        .or_else(|| {
            snapshot
                .doc_based_unqualified
                .then_some(crate::rt_core::executor::start_state::UNQUALIFIED_NOTICE)
        })
        .map(str::to_string);

    let software_zero = if published.config.zero_reference.is_some() {
        ScanSupportInfo::supported()
    } else {
        ScanSupportInfo::unavailable(
            "SW_ZERO_NO_REFERENCE",
            "Profile defines no zero_reference for software zeroing.",
        )
    };

    let hw_support = &published.driver_motor_zero_support;
    let hardware_zero = if hw_support.supported {
        ScanSupportInfo::supported()
    } else {
        let code = hw_support
            .reason_code
            .clone()
            .unwrap_or_else(|| "HW_ZERO_UNSUPPORTED".to_string());
        let detail = hw_support
            .reason
            .clone()
            .unwrap_or_else(|| "Hardware motor zero is not supported by this driver.".to_string());
        ScanSupportInfo::unavailable(code, detail)
    };

    let watchdog_restore = if snapshot.watchdog_restore_supported {
        ScanSupportInfo::supported()
    } else {
        let code = snapshot
            .watchdog_restore_reason_code
            .unwrap_or("WATCHDOG_RESTORE_UNSUPPORTED");
        let detail = snapshot
            .watchdog_restore_reason
            .unwrap_or("Startup watchdog restore is unavailable for this driver.");
        ScanSupportInfo::unavailable(code, detail)
    };

    let dof = snapshot.dof.min(snapshot.joints.len());
    let mut joints = Vec::with_capacity(dof);
    for (i, slot) in snapshot.joints[..dof].iter().enumerate() {
        let name = published
            .config
            .limits
            .get(i)
            .map(|l| l.name.clone())
            .or_else(|| published.config.joint_names.get(i).cloned())
            .unwrap_or_else(|| format!("joint{}", i + 1));

        let firmware = slot
            .firmware_u32
            .map(|v| format!("0x{v:08X}"))
            .or_else(|| slot.firmware_ver.map(|(maj, min)| format!("v{maj}.{min}")));

        joints.push(MotorScanJoint {
            joint: i + 1,
            name,
            motor_id: slot.motor_id,
            responded: slot.responded,
            torque_state: slot.torque_state.as_str().to_string(),
            model: slot.model_name.map(str::to_string),
            firmware,
            uid: slot.mcu_uid.map(format_uid_hex),
            position_rad: slot.position_rad,
            feedback_age_ms: slot.feedback_age_ms,
            temperature_c: slot.temperature_c,
            voltage_v: slot.voltage_v,
            error: slot.error.map(str::to_string),
        });
    }

    let torque_state = if joints.iter().any(|j| j.torque_state == "on") {
        "on"
    } else if !joints.is_empty() && joints.iter().all(|j| j.torque_state == "off") {
        "off"
    } else {
        "unknown"
    };

    let has_telemetry = joints
        .iter()
        .any(|j| j.position_rad.is_some() || j.temperature_c.is_some() || j.voltage_v.is_some());
    let telemetry = if has_telemetry {
        ScanSupportInfo::supported()
    } else {
        ScanSupportInfo::unavailable(
            "TELEMETRY_UNAVAILABLE",
            "No cached or live position, temperature, or voltage telemetry is available from scanned motors.",
        )
    };

    MotorScanResponse {
        vendor: snapshot.vendor.as_str().to_string(),
        scan_kind: snapshot.scan_kind.as_str().to_string(),
        profile_id: published.config.profile_id.clone(),
        read_only: snapshot.read_only,
        torque_state: torque_state.to_string(),
        daemon_torque_intent: snapshot.daemon_torque_intent,
        motion_admission_blocked: snapshot.motion_admission_blocked,
        admission_block_reason: snapshot.admission_block_reason.map(str::to_string),
        doc_based_unqualified: snapshot.doc_based_unqualified,
        startup_notice: notice,
        software_zero,
        hardware_zero,
        watchdog_restore,
        telemetry,
        joints,
    }
}

/// `GET /api/v1/commissioning/motor_scan`
pub async fn get_motor_scan(
    State(supervisor): State<Arc<ArmSupervisor>>,
) -> Result<Json<MotorScanResponse>, ApiError> {
    let reply = supervisor
        .dispatch_config_request(ConfigRequest::MotorIdentityScan)
        .await
        .map_err(|e| ApiError::from(e.to_arm_error()))?;

    let snapshot = match reply {
        ConfigReply::MotorIdentityScanned(Ok(snap)) => snap,
        ConfigReply::MotorIdentityScanned(Err(refusal)) => return Err(refusal_to_api_error(refusal)),
        _ => {
            return Err(ApiError(
                StatusCode::INTERNAL_SERVER_ERROR,
                "Unexpected owner reply for motor identity scan".into(),
                "INTERNAL_ERROR".into(),
            ));
        }
    };

    let published = supervisor.published_config().await.map_err(ApiError::from)?;
    let startup_notice = supervisor.legacy_safe_hold_control().startup_notice();
    Ok(Json(build_response(snapshot, &published, startup_notice)))
}
