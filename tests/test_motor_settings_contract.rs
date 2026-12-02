//! Milestone 1 contract tests: `ArmObservation.motor_settings`, Restore-terminal
//! retirement watermarks, match-row ageing, and shared `MOTOR_TIMEOUT_UNSET` formatting.

use axum::body::to_bytes;
use axum::http::StatusCode;
use axum::response::IntoResponse;
use serde_json::{json, Value};

use armd::api::rest::ApiError;
use armd::driver::{
    MotorTimeoutUnsetDetails, MotorTimeoutUnsetInfo, MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION,
    MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
};
use armd::model::{
    is_match_row_fresh, ArmObservation, MotorSettingsObservation, MotorSettingsRegister,
    MotorSettingsRestEvidence, MotorSettingsRestPlacement, MotorSettingsRestoreGate,
    MotorSettingsRestoreTarget, MotorSettingsRestoreWatermark, MotorSettingsRow,
    MotorSettingsRowStatus, MotorSettingsRows, MotorSettingsState, MotorSettingsTorqueEvidence,
    MotorSettingsWatermark, MOTOR_SETTINGS_MATCH_AGE_MS, MOTOR_SETTINGS_MAX_ROWS,
    MOTOR_SETTINGS_RESTORE_WATERMARK_KEY, MOTOR_SETTINGS_SWEEP_DEADLINE_MS,
    MOTOR_SETTINGS_SWEEP_PERIOD_MS,
};
use armd::rt_core::requests::lease::map_torque_code_to_api_error;
use armd::{ArmError, SafetyError};

fn assert_copy<T: Copy>() {}

fn row(
    joint: u8,
    register: MotorSettingsRegister,
    expected: u32,
    observed: Option<u32>,
    status: MotorSettingsRowStatus,
    sampled_at_ms: Option<u64>,
) -> MotorSettingsRow {
    MotorSettingsRow { joint, register, expected, observed, status, sampled_at_ms }
}

async fn api_error_rest_json(err: ApiError) -> (StatusCode, Value) {
    let resp = err.into_response();
    let status = resp.status();
    let bytes = to_bytes(resp.into_body(), 64 * 1024).await.expect("read body");
    (status, serde_json::from_slice(&bytes).expect("parse ApiError JSON"))
}

#[test]
fn motor_settings_types_are_copy_and_fieldwise_clone_preserves_them() {
    assert_copy::<MotorSettingsObservation>();
    assert_copy::<MotorSettingsRows>();
    assert_copy::<MotorSettingsRow>();
    assert_copy::<MotorSettingsWatermark>();
    assert_copy::<MotorSettingsRestoreWatermark>();
    assert_copy::<MotorSettingsRestoreTarget>();
    assert_copy::<MotorSettingsRestPlacement>();

    let mut rows = MotorSettingsRows::new();
    assert!(rows.upsert(row(
        2, MotorSettingsRegister::Timeout, 2000, Some(0), MotorSettingsRowStatus::Mismatch, Some(1_764_500_000_000),
    )));

    let mut src = ArmObservation::blank();
    src.motor_settings = Some(MotorSettingsObservation {
        state: MotorSettingsState::Mismatch,
        startup_restore_interrupted: true,
        restore_gate: MotorSettingsRestoreGate::Ready,
        torque_evidence: MotorSettingsTorqueEvidence::Off,
        rest_evidence: MotorSettingsRestEvidence::InEnvelope,
        last_sample_at_ms: Some(1_764_500_000_000),
        sample_age_ms: Some(90),
        restore_target: Some(MotorSettingsRestoreTarget { joints: [1, 2, 3, 4, 5, 6], timeout_counts: 2000 }),
        rest_placement: Some(MotorSettingsRestPlacement {
            in_range_mask: 0b0011_1111,
            feedback_valid_mask: 0b0011_1111,
            combined_in_envelope: true,
            failing_check: None,
        }),
        rows,
        watermark: Some(MotorSettingsWatermark {
            driver_generation: 3,
            sweep_start_uptime_ms: Some(42_000),
            oldest_sample_uptime_ms: Some(42_010),
            last_sample_uptime_ms: Some(42_620),
            last_mismatch_uptime_ms: None,
            first_seen_uptime_ms: Some(36_900),
            clock_synchronised: Some(true),
        }),
    });

    assert_eq!(src.clone().motor_settings, src.motor_settings);
    let mut dst = ArmObservation::blank();
    dst.clone_from(&src);
    assert_eq!(dst.motor_settings, src.motor_settings);
    let wire = serde_json::to_value(src.motor_settings.unwrap()).unwrap();
    assert_eq!(wire["startup_restore_interrupted"], true);
    let decoded: MotorSettingsObservation = serde_json::from_value(wire).unwrap();
    assert!(decoded.startup_restore_interrupted);
    println!("OBS_WITH_MOTOR_SETTINGS={}", serde_json::to_string(&src).unwrap());
}

#[test]
fn arm_observation_omits_motor_settings_when_none_and_roundtrips_legacy() {
    let obs = ArmObservation::blank();
    assert!(obs.motor_settings.is_none());
    let val = serde_json::to_value(&obs).expect("serialize without motor_settings");
    assert!(!val.as_object().unwrap().contains_key("motor_settings"), "{val}");
    println!("OBS_WITHOUT_MOTOR_SETTINGS={}", serde_json::to_string(&obs).unwrap());
    let roundtrip: ArmObservation = serde_json::from_value(val).expect("deserialize legacy");
    assert_eq!(roundtrip, obs);
}

#[test]
fn motor_settings_enum_spellings_match_spec() {
    fn check<T: serde::Serialize + serde::de::DeserializeOwned + PartialEq + std::fmt::Debug>(
        cases: &[(T, &str)],
    ) {
        for (v, expected) in cases {
            let wire = serde_json::to_value(v).unwrap();
            assert_eq!(wire, json!(expected));
            assert_eq!(&serde_json::from_value::<T>(wire).unwrap(), v);
        }
    }
    check(&[
        (MotorSettingsState::Ok, "ok"),
        (MotorSettingsState::ReadyToEnable, "ready_to_enable"),
        (MotorSettingsState::Unknown, "unknown"),
        (MotorSettingsState::Mismatch, "mismatch"),
    ]);
    check(&[
        (MotorSettingsRestoreGate::Unsupported, "unsupported"),
        (MotorSettingsRestoreGate::Stopped, "stopped"),
        (MotorSettingsRestoreGate::Busy, "busy"),
        (MotorSettingsRestoreGate::FeedbackStale, "feedback_stale"),
        (MotorSettingsRestoreGate::Settling, "settling"),
        (MotorSettingsRestoreGate::OffRest, "off_rest"),
        (MotorSettingsRestoreGate::TorqueOn, "torque_on"),
        (MotorSettingsRestoreGate::Ready, "ready"),
    ]);
    check(&[
        (MotorSettingsTorqueEvidence::Off, "off"),
        (MotorSettingsTorqueEvidence::On, "on"),
        (MotorSettingsTorqueEvidence::Unknown, "unknown"),
    ]);
    check(&[
        (MotorSettingsRestEvidence::InEnvelope, "in_envelope"),
        (MotorSettingsRestEvidence::OffRest, "off_rest"),
        (MotorSettingsRestEvidence::Unknown, "unknown"),
    ]);
    check(&[
        (MotorSettingsRegister::Timeout, "TIMEOUT"),
        (MotorSettingsRegister::CtrlMode, "CTRL_MODE"),
    ]);
    check(&[
        (MotorSettingsRowStatus::Match, "match"),
        (MotorSettingsRowStatus::Suspect, "suspect"),
        (MotorSettingsRowStatus::Mismatch, "mismatch"),
        (MotorSettingsRowStatus::PendingEnable, "pending_enable"),
        (MotorSettingsRowStatus::Unknown, "unknown"),
    ]);
}

#[test]
fn motor_settings_rows_sorted_by_one_based_joint_bounded_and_compact_when_healthy() {
    let input = [
        row(7, MotorSettingsRegister::CtrlMode, 4, None, MotorSettingsRowStatus::PendingEnable, None),
        row(5, MotorSettingsRegister::Timeout, 2000, Some(2000), MotorSettingsRowStatus::Match, Some(1_764_500_000_500)),
        row(1, MotorSettingsRegister::Timeout, 2000, Some(0), MotorSettingsRowStatus::Mismatch, Some(1_764_500_000_100)),
        row(3, MotorSettingsRegister::Timeout, 2000, Some(0), MotorSettingsRowStatus::Suspect, Some(1_764_500_000_300)),
        row(6, MotorSettingsRegister::Timeout, 2000, None, MotorSettingsRowStatus::Unknown, None),
        row(2, MotorSettingsRegister::Timeout, 2000, Some(0), MotorSettingsRowStatus::Mismatch, Some(1_764_500_000_200)),
        row(4, MotorSettingsRegister::Timeout, 2000, Some(2000), MotorSettingsRowStatus::Match, Some(1_764_500_000_400)),
    ];
    let mut rows = MotorSettingsRows::try_from_iter(input).expect("7 rows fit");
    assert_eq!(rows.len(), MOTOR_SETTINGS_MAX_ROWS);
    assert!(!rows.upsert(row(8, MotorSettingsRegister::Timeout, 2000, None, MotorSettingsRowStatus::Unknown, None)));

    let mismatch = MotorSettingsObservation {
        state: MotorSettingsState::Mismatch,
        startup_restore_interrupted: false,
        restore_gate: MotorSettingsRestoreGate::Ready,
        torque_evidence: MotorSettingsTorqueEvidence::Off,
        rest_evidence: MotorSettingsRestEvidence::InEnvelope,
        last_sample_at_ms: Some(1_764_500_000_500),
        sample_age_ms: None,
        restore_target: Some(MotorSettingsRestoreTarget { joints: [1, 2, 3, 4, 5, 6], timeout_counts: 2000 }),
        rest_placement: None,
        rows,
        watermark: Some(MotorSettingsWatermark {
            driver_generation: 2,
            sweep_start_uptime_ms: Some(50_000),
            oldest_sample_uptime_ms: Some(50_100),
            last_sample_uptime_ms: Some(50_500),
            last_mismatch_uptime_ms: None,
            first_seen_uptime_ms: Some(45_000),
            clock_synchronised: Some(false),
        }),
    };
    let v = serde_json::to_value(mismatch).expect("serialize mismatch");
    assert!(v.get("startup_restore_interrupted").is_none());
    let wire_rows = v["rows"].as_array().expect("rows present in mismatch");
    let joints: Vec<u64> = wire_rows.iter().map(|r| r["joint"].as_u64().unwrap()).collect();
    assert_eq!(joints, vec![1, 2, 3, 4, 5, 6, 7]);
    assert!(!wire_rows[5].as_object().unwrap().contains_key("observed"));
    assert!(!wire_rows[5].as_object().unwrap().contains_key("sampled_at_ms"));
    assert_eq!(wire_rows[6]["register"], json!("CTRL_MODE"));
    assert_eq!(wire_rows[6]["status"], json!("pending_enable"));

    let too_many: Vec<Value> = (1..=8)
        .map(|j| json!({"joint": j, "register": "TIMEOUT", "expected": 2000, "status": "unknown"}))
        .collect();
    assert!(serde_json::from_value::<MotorSettingsRows>(json!(too_many)).is_err());

    for state in [MotorSettingsState::Ok, MotorSettingsState::ReadyToEnable] {
        let mut healthy = mismatch;
        healthy.state = state;
        healthy.last_sample_at_ms = None;
        let hv = serde_json::to_value(healthy).expect("serialize healthy");
        let obj = hv.as_object().unwrap();
        assert!(!obj.contains_key("rows"), "rows omitted at {state:?}: {hv}");
        assert!(obj.contains_key("last_sample_at_ms") && obj["last_sample_at_ms"].is_null());
        assert!(!obj["watermark"].as_object().unwrap().contains_key("first_seen_uptime_ms"));
        assert_eq!(obj["watermark"]["sweep_start_uptime_ms"], json!(50_000));
        assert_eq!(obj["watermark"]["oldest_sample_uptime_ms"], json!(50_100));
    }
}

#[test]
fn restore_watermark_and_match_row_ageing_contract() {
    assert_eq!(MOTOR_SETTINGS_SWEEP_PERIOD_MS, 5_000);
    assert_eq!(MOTOR_SETTINGS_SWEEP_DEADLINE_MS, 1_000);
    assert_eq!(MOTOR_SETTINGS_MATCH_AGE_MS, 11_000);
    assert_eq!(MOTOR_SETTINGS_RESTORE_WATERMARK_KEY, "restore_watermark");
    assert!(is_match_row_fresh(5_000) && is_match_row_fresh(6_000) && is_match_row_fresh(11_000));
    assert!(!is_match_row_fresh(11_001));

    let receipt = MotorSettingsRestoreWatermark { retired_uptime_ms: 25_000, epoch_id: 9, driver_generation: 2 };
    let wire = serde_json::to_value(receipt).unwrap();
    assert_eq!(wire, json!({"retired_uptime_ms": 25_000, "epoch_id": 9, "driver_generation": 2}));
    assert_eq!(serde_json::from_value::<MotorSettingsRestoreWatermark>(wire).unwrap(), receipt);

    let wm = |gen_id, start| MotorSettingsWatermark {
        driver_generation: gen_id,
        sweep_start_uptime_ms: start,
        ..Default::default()
    };
    assert!(!receipt.is_superseded_by_sweep(9, &wm(2, Some(24_999))));
    assert!(!receipt.is_superseded_by_sweep(9, &wm(2, Some(25_000))));
    assert!(!receipt.is_superseded_by_sweep(9, &wm(2, None)));
    assert!(receipt.is_superseded_by_sweep(9, &wm(2, Some(25_001))));
    assert!(!receipt.is_superseded_by_sweep(10, &wm(2, Some(25_001))));
    assert!(!receipt.is_superseded_by_sweep(9, &wm(3, Some(30_000))));
}

#[tokio::test]
async fn motor_timeout_unset_shared_formatter_and_lease_fallback_regression() {
    assert_eq!(MOTOR_TIMEOUT_UNSET_RECOVERY_ACTION, "restore_motor_settings");
    assert_eq!(
        MOTOR_TIMEOUT_UNSET_REPAIR_HINT,
        "Enable restores it automatically when the motors are disabled; if it still fails, restore motor settings from the cockpit banner or restart the service."
    );

    let names: Vec<String> = (1..=7).map(|i| format!("joint_{i}")).collect();
    let mut info = MotorTimeoutUnsetInfo::empty();
    info.record(1, 2000, 0);
    info.record(5, 2000, 500);

    let (st_a, body_a) = api_error_rest_json(ArmError::Safety(SafetyError::motor_timeout_unset(info, &names)).into()).await;
    let (st_b, body_b) = api_error_rest_json(ApiError::motor_timeout_unset(Some(info), &names)).await;
    assert_eq!((st_a, st_b), (StatusCode::CONFLICT, StatusCode::CONFLICT));
    assert_eq!(body_a, body_b);
    assert_eq!(body_a["error"], json!("MOTOR_TIMEOUT_UNSET"));
    assert_eq!(body_a["code"], json!("MOTOR_TIMEOUT_UNSET"));
    assert_eq!(body_a["safety_state"], json!("Idle"));
    assert_eq!(body_a["recovery_action"], json!("restore_motor_settings"));
    assert_eq!(body_a["repair"], json!(MOTOR_TIMEOUT_UNSET_REPAIR_HINT));
    assert_eq!(body_a["joints"], json!(["joint_2", "joint_6"]));
    assert_eq!(body_a["expected"], json!({"joint_2": 2000, "joint_6": 2000}));
    assert_eq!(body_a["observed"], json!({"joint_2": 0, "joint_6": 500}));
    let msg = body_a["message"].as_str().unwrap();
    assert!(msg.contains("joint 2 TIMEOUT readback mismatch: expected 2000 counts, observed 0 counts"));
    assert!(msg.contains("(joint_2=0, joint_6=500)"));
    assert!(!msg.contains("Calibration page") && !msg.contains("cockpit banner") && !msg.contains("restart the service"));

    let (st_fb, body_fb) = api_error_rest_json(ApiError::motor_timeout_unset(None, &[])).await;
    let (st_em, body_em) = api_error_rest_json(ApiError::from_motor_timeout_unset_details(
        MotorTimeoutUnsetDetails::format(Some(MotorTimeoutUnsetInfo::empty()), &names),
    )).await;
    let (st_lr, body_lr) = api_error_rest_json(map_torque_code_to_api_error("MOTOR_TIMEOUT_UNSET", None)).await;
    assert_eq!((st_fb, st_em, st_lr), (StatusCode::CONFLICT, StatusCode::CONFLICT, StatusCode::CONFLICT));
    assert_eq!(body_fb, body_em);
    assert_eq!(body_lr, body_fb);
    assert_eq!(body_lr["recovery_action"], json!("restore_motor_settings"));
    assert_eq!(body_lr["repair"], json!(MOTOR_TIMEOUT_UNSET_REPAIR_HINT));
    assert_eq!(body_lr["joints"], json!([]));
    let fb_msg = body_lr["message"].as_str().unwrap();
    assert!(!fb_msg.contains("Calibration page") && !fb_msg.contains("cockpit banner") && !fb_msg.contains("restart the service"));
}
