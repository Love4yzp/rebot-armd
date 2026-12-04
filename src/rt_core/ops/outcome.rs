use super::Outcome;

/// Codes an action can end with ([`Outcome`] carries them as `&'static str`).
pub const TERMINAL_CODES: &[&str] = &[
    // stop / ownership / epoch
    "STOPPED", "CANCELLED", "SUPERSEDED", "LEASE_LOST", "DISCONNECTED", "EPOCH_MISMATCH", "PLAN_STALE", "PLAN_RETIRED", "CONTINUATION_MISMATCH", "CALIBRATION_CHANGED", "CONFIG_BUSY",
    "DEPLOYMENT_CHANGED", "TOOL_MISMATCH", "DATA_STALE", "NOT_ARMED", "MOTION_BUSY", "TRANSITION_BUSY", "HANDOVER_SETTLING", "DISABLE_PENDING",
    "INTERNAL", "UNSUPPORTED", "OPERATOR_REQUIRED", "DEADLINE_EXPIRED", "WRONG_TARGET", "INTERNAL_FAULT", "SAFE_HOLD",
    "SCAN_REQUIRED", "SCAN_RX_ERROR", "SCAN_TX_ERROR", "SCAN_STALE_OR_DUPLICATE", "SCAN_MODEL_MISMATCH", "SCAN_BUDGET_EXHAUSTED", "SCAN_AXIS_NO_REPLY", "ADAPTER_UNQUALIFIED",
    // faults and holds (FaultCode, SCREAMING_SNAKE_CASE)
    "ESTOP", "ESTOP_ACTIVE", "FAULT", "FAULT_ACTIVE", "BUS_LOSS", "THERMAL_TRIP", "JOINT_LIMIT", "WATCHDOG", "WATCHDOG_TIMEOUT",
    "FOLLOWING_ERROR", "CONTROL_DEADLINE", "INVALID_TELEMETRY", "DRIVER_WRITE_FAILED", "CAN_TX_STALLED", "J7_FEEDBACK_STALE", "HARDWARE_FAULT", "ENABLE_FAILED",
    "SERVO_NO_BRAKE", "GRIPPER_POSITION_WRAPPED", "HANDOVER_UNSETTLED", "GRAVITY_COMP_FAILED", "COLLISION", "COLLISION_HOLD", "BLOCKED_HOLD", "WORKSPACE_HOLD",
    "TORQUE_LIMIT", "TRACKING_STALL", "SAFETY_ERROR", "SAFETY_REJECTED", "SOFT_LIMIT_EXCEEDED", "FEEDBACK_UNAVAILABLE",
    "FEEDBACK_UNCONFIRMED", "FEEDBACK_STALE", "INVALID_FEEDBACK", "UNLOAD_FAILED", "TORQUE_OFF_WOULD_DROP", "ARM_NOT_AT_RESTING_POSE", "DRIVER_BUSY", "MOTOR_TIMEOUT_UNSET", "MOTOR_NO_REPLY", "MOTOR_RANGE_MISMATCH", "MOTOR_PREFLIGHT_FAILED",
    crate::model::FEETECH_POSITION_OUTSIDE_LIMITS, crate::driver::FEETECH_GOAL_MISMATCH,
    // motion and action failures
    "IK_UNREACHABLE", "IK_BRANCH_FLIP", "WORKSPACE_VIOLATION", "INVALID_COMMAND", "INVALID_TARGET", "JUMP_LIMIT", "STEP_LIMIT",
    "SERVO_INFEASIBLE", "SERVO_TARGET_DISCARDED", "STALE_INPUT", "MOTION_TIMEOUT", "GRIPPER_TIMEOUT", "GRASP_TIMEOUT",
    "PLACE_TIMEOUT", "TARGET_TIMEOUT", "SEQUENCE_TIMEOUT", "HOVER_TIMEOUT", "MEASURE_TIMEOUT", "MAX_SECONDS", "NOT_HOLDING", "TARGET_LOST", "TARGET_DISPLACED",
    "DROPPED", "OBJECT_HELD", "OBJECT_TOO_TALL", "TOO_WIDE", "CENTRING_FAILED", "DETECTION_UNAVAILABLE", "TASK_UNSUPPORTED",
    "OBSERVATION_UNAVAILABLE", "PERSIST_FAILED", "INVALID_CALIBRATION", "POLICY_REVISION_MISMATCH", "POLICY_NOT_ACTIVE", "POWER_LIMIT", "STATIC_LOAD_LIMIT",
    "LIFT_TORQUE", "INSUFFICIENT_EVIDENCE", "BUDGET_EXHAUSTED", "LEARN_BUFFER_UNAVAILABLE", "CALIBRATION_OBSTRUCTED", "CALIBRATION_TIMEOUT", "CALIBRATION_INCOMPLETE",
    "VISION_STALE", "INFERENCE_ERROR", "POLICY_REVOKED", "POLICY_FAILED", "MODEL_CHANGED", "HANDSHAKE_EXPIRED",
];

/// The static form of an action's code (None: it named none or an unlisted one).
fn terminal_code(code: Option<&str>) -> Option<&'static str> {
    let code = code?;
    TERMINAL_CODES.iter().find(|k| **k == code).copied()
}

/// How an ended action translates to an [`Outcome`] (state `running`: None).
pub fn outcome_of(state: &str, code: Option<&str>) -> Option<Outcome> {
    Some(match (state, terminal_code(code)) {
        ("running", _) => return None,
        ("done", _) => Outcome::Completed,
        ("cancelled", None | Some("STOPPED" | "CANCELLED")) => Outcome::Stopped,
        ("cancelled", Some("SUPERSEDED")) => Outcome::Superseded,
        ("cancelled", Some(c)) => Outcome::Cancelled(c),
        (_, c) => Outcome::Failed(c.unwrap_or("FAILED")),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn park_continuation_failure_codes_survive_terminal_translation() {
        for code in ["PLAN_RETIRED", "CONTINUATION_MISMATCH"] {
            assert_eq!(outcome_of("failed", Some(code)), Some(Outcome::Failed(code)));
        }
    }
}
