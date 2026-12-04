use std::sync::Arc;

use axum::{extract::State, http::StatusCode, Json};
use serde::{Deserialize, Serialize};

use crate::driver::MotorScanSnapshot;
use crate::rt_core::requests::config::{ConfigReply, ConfigRequest, MotorScanRefusal};
use crate::supervisor::ArmSupervisor;

use super::rest::ApiError;

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ScanSupportInfo {
    pub supported: bool,
    pub reason: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MotorScanJoint {
    pub joint: usize,
    pub name: String,
    pub motor_id: Option<u16>,
    pub responded: bool,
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
    pub torque_enabled: bool,
    pub doc_based_unqualified: bool,
    pub startup_notice: Option<String>,
    pub software_zero: ScanSupportInfo,
    pub hardware_zero: ScanSupportInfo,
    pub watchdog_restore: ScanSupportInfo,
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
        MotorScanRefusal::UnsupportedFashionStar => ApiError(
            StatusCode::NOT_IMPLEMENTED,
            "FashionStar identity scan is unsupported until its adapter lands.".into(),
            "UNSUPPORTED".into(),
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

    let software_supported = published.config.zero_reference.is_some();
    let software_zero = ScanSupportInfo {
        supported: software_supported,
        reason: (!software_supported)
            .then(|| "Profile defines no zero_reference for software zeroing.".to_string()),
    };

    let hw_support = &published.driver_motor_zero_support;
    let hardware_zero = ScanSupportInfo {
        supported: hw_support.supported,
        reason: hw_support.reason.clone(),
    };

    let watchdog_restore = ScanSupportInfo {
        supported: snapshot.watchdog_restore_supported,
        reason: snapshot.watchdog_restore_reason.map(str::to_string),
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

    MotorScanResponse {
        vendor: snapshot.vendor.as_str().to_string(),
        scan_kind: snapshot.scan_kind.as_str().to_string(),
        profile_id: published.config.profile_id.clone(),
        read_only: snapshot.read_only,
        torque_enabled: false,
        doc_based_unqualified: snapshot.doc_based_unqualified,
        startup_notice: notice,
        software_zero,
        hardware_zero,
        watchdog_restore,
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
