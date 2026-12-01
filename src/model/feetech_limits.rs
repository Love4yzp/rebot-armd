//! Raw STS3215 EEPROM and position evidence used by the qualification gate.

use serde::{Deserialize, Serialize};

use crate::rt_core::mailbox::MAX_DOF;

pub const FEETECH_POSITION_OUTSIDE_LIMITS: &str = "FEETECH_POSITION_OUTSIDE_LIMITS";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeetechServoLimits {
    pub id: u8,
    pub min: u16,
    pub max: u16,
    pub offset: u16,
    pub mode: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct FeetechLimitJoint {
    /// One-based joint number in profile order.
    pub joint: std::num::NonZeroU8,
    pub present: i16,
    pub min: u16,
    pub max: u16,
    pub mode: u8,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeetechSetting {
    HomingOffset,
    ProtectionCurrent,
    OverloadTorque,
    Mode,
    MinimumAngleLimit,
    MaximumAngleLimit,
}

impl FeetechSetting {
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::HomingOffset => "homing offset",
            Self::ProtectionCurrent => "protection current",
            Self::OverloadTorque => "overload torque",
            Self::Mode => "mode",
            Self::MinimumAngleLimit => "minimum angle limit",
            Self::MaximumAngleLimit => "maximum angle limit",
        }
    }
}

impl Serialize for FeetechSetting {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(self.as_str())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct FeetechSettingMismatch {
    pub servo_id: u8,
    pub setting: FeetechSetting,
    pub expected: i32,
    pub observed: i32,
}

impl std::fmt::Display for FeetechSettingMismatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f, "Servo {} {} (expected {}, observed {})",
            self.servo_id, self.setting.as_str(), self.expected, self.observed
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FeetechLimitRefusal {
    pub joints: [Option<FeetechLimitJoint>; MAX_DOF],
    /// Joint bits whose current settings or position could not be verified.
    pub unreadable_mask: u8,
    pub setting_mismatch: Option<FeetechSettingMismatch>,
}

impl std::fmt::Display for FeetechLimitRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(FEETECH_POSITION_OUTSIDE_LIMITS)?;
        if let Some(mismatch) = self.setting_mismatch {
            write!(f, " {mismatch}")?;
        }
        for j in self.joints.iter().flatten() {
            write!(
                f,
                " J{} (present {}, min {}, max {}, mode {})",
                j.joint, j.present, j.min, j.max, j.mode
            )?;
        }
        for axis in 0..MAX_DOF {
            if self.unreadable_mask & (1 << axis) != 0 {
                write!(f, " J{} (readback unverified)", axis + 1)?;
            }
        }
        Ok(())
    }
}
