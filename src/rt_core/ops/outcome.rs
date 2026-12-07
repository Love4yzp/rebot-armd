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
    use std::collections::{BTreeMap, BTreeSet};

    fn parse_i18n_js(src: &str) -> BTreeMap<String, String> {
        let bytes = src.as_bytes();
        let mut i = 0usize;
        let mut out = BTreeMap::new();
        let read_quoted = |bytes: &[u8], idx: &mut usize| -> Option<String> {
            let quote = *bytes.get(*idx)?;
            if quote != b'\'' && quote != b'"' {
                return None;
            }
            *idx += 1;
            let mut s = String::new();
            while *idx < bytes.len() {
                let b = bytes[*idx];
                if b == b'\\' {
                    *idx += 1;
                    if *idx < bytes.len() {
                        let ch = src[*idx..].chars().next()?;
                        s.push(ch);
                        *idx += ch.len_utf8();
                    }
                } else if b == quote {
                    *idx += 1;
                    return Some(s);
                } else {
                    let ch = src[*idx..].chars().next()?;
                    s.push(ch);
                    *idx += ch.len_utf8();
                }
            }
            None
        };
        while i < bytes.len() {
            if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'/' {
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
                continue;
            }
            if i + 1 < bytes.len() && bytes[i] == b'/' && bytes[i + 1] == b'*' {
                i += 2;
                while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                    i += 1;
                }
                i = (i + 2).min(bytes.len());
                continue;
            }
            if bytes[i] == b'\'' || bytes[i] == b'"' {
                if let Some(key) = read_quoted(bytes, &mut i) {
                    let mut j = i;
                    while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                        j += 1;
                    }
                    if bytes.get(j) == Some(&b':') {
                        j += 1;
                        while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                            j += 1;
                        }
                        if let Some(val) = read_quoted(bytes, &mut j) {
                            out.insert(key, val);
                            i = j;
                            continue;
                        }
                    }
                }
            } else {
                i += 1;
            }
        }
        out
    }

    fn fault_code_wire(c: crate::safety::FaultCode) -> String {
        serde_json::to_value(c)
            .expect("serialize FaultCode")
            .as_str()
            .expect("FaultCode serializes as string")
            .to_string()
    }

    #[test]
    fn park_continuation_failure_codes_survive_terminal_translation() {
        for code in ["PLAN_RETIRED", "CONTINUATION_MISMATCH"] {
            assert_eq!(outcome_of("failed", Some(code)), Some(Outcome::Failed(code)));
        }
    }

    #[test]
    fn terminal_codes_are_unique_well_formed_and_cover_fault_codes() {
        let mut seen = BTreeSet::new();
        for &code in TERMINAL_CODES {
            assert!(
                !code.is_empty()
                    && code.as_bytes()[0].is_ascii_uppercase()
                    && code
                        .bytes()
                        .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_'),
                "TERMINAL_CODES entry is not SCREAMING_SNAKE_CASE: {code:?}"
            );
            assert!(seen.insert(code), "duplicate entry in TERMINAL_CODES: {code}");
            assert_eq!(
                outcome_of("failed", Some(code)),
                Some(Outcome::Failed(code)),
                "TERMINAL_CODES entry failed round-trip: {code}"
            );
        }
        assert_eq!(
            outcome_of("failed", Some("__UNLISTED_TEST_CODE__")),
            Some(Outcome::Failed("FAILED"))
        );

        for &fc in crate::safety::FaultCode::ALL {
            let wire = fault_code_wire(fc);
            if wire != "OTHER" {
                assert!(
                    seen.contains(wire.as_str()),
                    "FaultCode::{fc:?} ({wire}) missing from TERMINAL_CODES"
                );
            }
        }
    }

    #[test]
    fn cockpit_i18n_error_code_tables_match_armd_and_locales() {
        let en = parse_i18n_js(include_str!("../../api/cockpit/i18n/en.js"));
        let zh = parse_i18n_js(include_str!("../../api/cockpit/i18n/zh.js"));
        assert!(!en.is_empty() && !zh.is_empty());

        let fault_wires: BTreeSet<String> = crate::safety::FaultCode::ALL
            .iter()
            .copied()
            .map(fault_code_wire)
            .collect();

        // Every FaultCode must have non-empty title (`fc.<CODE>`) and recovery (`fc.<CODE>.do`) in en and zh.
        for code in &fault_wires {
            for suffix in ["", ".do"] {
                let key = format!("fc.{code}{suffix}");
                for (lang, map) in [("en", &en), ("zh", &zh)] {
                    let val = map
                        .get(&key)
                        .unwrap_or_else(|| panic!("missing cockpit i18n key {key} in {lang}.js"));
                    assert!(!val.trim().is_empty(), "empty cockpit i18n key {key} in {lang}.js");
                }
            }
        }

        // Every `fc.<CODE>*` key in cockpit i18n must correspond to a known FaultCode.
        for (lang, map) in [("en", &en), ("zh", &zh)] {
            for key in map.keys().filter(|k| k.starts_with("fc.")) {
                let code = key["fc.".len()..].split('.').next().unwrap_or("");
                assert!(
                    fault_wires.contains(code),
                    "cockpit {lang}.js key {key} references unknown FaultCode {code}"
                );
            }
        }

        // All cockpit error-code namespaces must stay in lockstep across en.js and zh.js.
        let namespaces = [
            "fc.",
            "grasp.code.",
            "ms.e.",
            "ep.code.",
            "gc.b.",
            "gc.x.",
            "mz.code.",
            "pose.code.",
            "tch.e.",
            "owner.hold.",
        ];
        for ns in namespaces {
            let en_ns: BTreeSet<&str> = en.keys().filter(|k| k.starts_with(ns)).map(String::as_str).collect();
            let zh_ns: BTreeSet<&str> = zh.keys().filter(|k| k.starts_with(ns)).map(String::as_str).collect();
            assert!(!en_ns.is_empty(), "expected keys in cockpit namespace {ns}");
            assert_eq!(en_ns, zh_ns, "cockpit i18n en/zh mismatch in namespace {ns}");
            for key in &en_ns {
                assert!(!en[*key].trim().is_empty(), "empty en.js value for {key}");
                assert!(!zh[*key].trim().is_empty(), "empty zh.js value for {key}");
            }
        }

        // Terminal action-code namespaces in cockpit must reference valid TERMINAL_CODES.
        let terminal_set: BTreeSet<&str> = TERMINAL_CODES.iter().copied().collect();
        for key in en.keys().filter(|k| k.starts_with("grasp.code.")) {
            let code = &key["grasp.code.".len()..];
            if code == "IK" {
                // `graspCodeKey` collapses `IK_*` (`IK_UNREACHABLE`, `IK_BRANCH_FLIP`) to `IK`.
                assert!(terminal_set.contains("IK_UNREACHABLE") && terminal_set.contains("IK_BRANCH_FLIP"));
            } else {
                assert!(
                    terminal_set.contains(code),
                    "cockpit grasp.code.{code} missing from TERMINAL_CODES"
                );
            }
        }
        for key in en.keys().filter(|k| k.starts_with("owner.hold.")) {
            let code = &key["owner.hold.".len()..];
            if !code.is_empty()
                && code.as_bytes()[0].is_ascii_uppercase()
                && code
                    .bytes()
                    .all(|b| b.is_ascii_uppercase() || b.is_ascii_digit() || b == b'_')
            {
                assert!(
                    terminal_set.contains(code),
                    "cockpit owner.hold.{code} missing from TERMINAL_CODES"
                );
            }
        }
    }
}
