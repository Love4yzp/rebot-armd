//! Startup configuration extraction and driver mounting helpers for RobStride and FashionStar.

use armd::model::ArmConfig;
use armd::protocol::fashionstar::ValidatedFashionStarConfig;
use armd::protocol::robstride::ValidatedRobStrideConfig;

pub(crate) fn prepare_robstride_startup(
    config: &ArmConfig,
) -> Result<ValidatedRobStrideConfig, String> {
    config.validate_rsfs_transport_profile("rebot-rs")?;
    let rs = config
        .robstride
        .as_ref()
        .ok_or_else(|| "rebot-rs requires robstride transport configuration in profile".to_string())?;
    rs.validate()
        .map_err(|e| format!("rebot-rs invalid robstride configuration: {e}"))
}

pub(crate) fn prepare_fashionstar_startup(
    follower: &str,
    config: &ArmConfig,
    port_override: Option<&str>,
) -> Result<ValidatedFashionStarConfig, String> {
    config.validate_rsfs_transport_profile(follower)?;
    let fs = config.fashionstar.as_ref().ok_or_else(|| {
        format!("{follower} requires fashionstar transport configuration in profile")
    })?;
    let mut validated = fs
        .validate()
        .map_err(|e| format!("{follower} invalid fashionstar configuration: {e}"))?;
    if let Some(raw_port) = port_override {
        let trimmed = raw_port.trim();
        if trimmed.is_empty() {
            return Err(format!(
                "{follower}: --follower-port must not be empty. Nothing was opened or sent to the arm."
            ));
        }
        validated.port = trimmed.to_string();
    }
    Ok(validated)
}

pub(crate) fn resolve_fashionstar_device(
    config: &ArmConfig,
    requested: Option<&str>,
) -> Option<String> {
    requested
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .or_else(|| {
            config
                .fashionstar
                .as_ref()
                .map(|fs| fs.port.trim().to_string())
                .filter(|s| !s.is_empty())
        })
}

#[cfg(target_os = "linux")]
pub(crate) fn open_robstride_driver(
    port: &str,
    cfg: ValidatedRobStrideConfig,
) -> Result<armd::driver::RobStrideArmDriver<armd::transport::SocketCanTransport>, String> {
    let lock = armd::rt_core::executor::StartupDeviceLock::can(port)
        .map_err(|e| format!("Cannot acquire RobStride CAN interface {port}: {e}"))?;
    let can = armd::transport::SocketCanTransport::open_locked(port, lock.into_file())
        .map_err(|e| format!("Cannot open RobStride CAN interface {port}: {e}"))?;
    Ok(armd::driver::RobStrideArmDriver::from_validated_config(can, cfg))
}

#[cfg(target_os = "linux")]
pub(crate) fn open_fashionstar_driver(
    follower: &str,
    cfg: ValidatedFashionStarConfig,
) -> Result<armd::driver::FashionStarArmDriver<armd::transport::SerialTransport>, String> {
    let port = cfg.port.clone();
    let baud_rate = cfg.baud_rate;
    let lock = armd::rt_core::executor::StartupDeviceLock::serial(&port)
        .map_err(|e| format!("Cannot acquire FashionStar serial device {port}: {e}"))?;
    let serial = armd::transport::SerialTransport::open_locked(
        armd::transport::SerialTransportConfig {
            port: port.clone(),
            baud_rate,
            timeout: std::time::Duration::from_millis(5),
            low_latency_1ms: true,
            rs485_rts_on_send: None,
        },
        lock.into_file(),
    )
    .map_err(|e| format!("Cannot open {follower} serial device {port} at {baud_rate} baud: {e}"))?;
    armd::driver::FashionStarArmDriver::from_serial_transport(serial, cfg)
        .map_err(|e| format!("Cannot prepare {follower} on {port}: {e}"))
}
