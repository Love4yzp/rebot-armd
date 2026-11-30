use super::{ApiError, StatusCode, Value, json, rejection};
use axum::response::IntoResponse;

use crate::chain::{
    ArmModel, ReturnWitness, ReturnWitnessKind, WorkspaceEvaluator, WorkspaceFailureKindRt,
    WorkspaceFailureRt, workspace_failure_to_detailed_arm_error,
};
use crate::kinematics::{WORKSPACE_EPS, WorkspaceViolationDetail};

const PAIR: &str = "self_collision:base_plate:link6";
const RECOVERY: &str =
    "Support the arm, cut power or move it away from the base by hand, then restart.";

#[tokio::test]
async fn self_collision_return_recovery_in_http_ws_and_rt_detail() {
    let config = crate::model::ArmConfig::rebot_dm();
    let policy = config.workspace.as_ref().unwrap();
    let eval = WorkspaceEvaluator::new(&ArmModel::REBOT_DEV_ARM, policy, &config.camera_mount);
    let pair = policy
        .self_collision_pairs
        .iter()
        .position(|ids| ids == &["base_plate", "link6"])
        .unwrap();
    let slot = (eval.self_collision_slot_start + pair).try_into().unwrap();

    for (segment, allowance_m, cause) in [
        (
            0,
            0.004,
            Some(
                "The arm starts inside the modelled clearance of base_plate:link6; armd cannot plan a move out.",
            ),
        ),
        (
            0,
            WORKSPACE_EPS,
            Some(
                "The arm may start inside the modelled clearance of base_plate:link6; armd cannot verify this move.",
            ),
        ),
        (1, WORKSPACE_EPS, None),
    ] {
        // Synthetic return witness for a folded wrist near the base.
        let witness = ReturnWitness {
            kind: ReturnWitnessKind::ReturnUnverified,
            slot,
            segment,
            u_lo: 0.0,
            u_hi: 0.125,
            depth_lo_m: Some(0.0),
            depth_hi_m: Some(0.005),
            allowance_m: Some(allowance_m),
        };
        let failure = WorkspaceFailureRt {
            kind: WorkspaceFailureKindRt::ReturnCertificate {
                witness,
                clr: -0.004,
                start_outside: allowance_m > WORKSPACE_EPS,
            },
            phase: "plan",
        };
        let materialized = eval.materialize_failure_rt(&failure);
        let api_error =
            || ApiError::from(workspace_failure_to_detailed_arm_error(&materialized, None));
        let http = api_error().into_response();
        assert_eq!(http.status(), StatusCode::UNPROCESSABLE_ENTITY);
        let http: Value =
            serde_json::from_slice(&axum::body::to_bytes(http.into_body(), 4096).await.unwrap())
                .unwrap();
        let ws = rejection(api_error(), "command_reject", 1);
        assert_eq!(ws["status"], 422);
        let mut rt_ws = json!({});
        assert!(crate::workspace_msg::attach_workspace_refusal_fields(
            &mut rt_ws,
            eval.refusal_detail(&failure),
            "plan",
        ));
        for reply in [&http, &ws, &rt_ws] {
            assert_eq!(reply["constraint_id"], PAIR);
            assert_eq!(reply["violation_phase"], "plan");
            assert_eq!(reply["return_unverified"], true);
            assert_eq!(reply["witness"], json!(witness));
            assert_eq!(reply["message"], reply["reason"]);
            let message = reply["message"].as_str().unwrap();
            assert!(message.starts_with("return path unverified"));
            if let Some(cause) = cause {
                assert_eq!(
                    message,
                    format!("return path unverified. {cause} {RECOVERY}")
                );
            } else {
                assert!(message.starts_with(
                    "return path unverified near self_collision:base_plate:link6 on "
                ));
                assert!(!message.contains(RECOVERY));
            }
        }

        let mut rt = WorkspaceViolationDetail::preallocated_rt();
        eval.write_failure_detail_rt(&failure, &mut rt);
        assert_eq!(rt.constraint_id.as_deref(), Some(PAIR));
        assert_eq!(rt.reason.as_deref(), http["reason"].as_str());
    }
}

#[tokio::test]
async fn self_collision_overlap_recovery_when_move_deepens_or_makes_no_progress() {
    let config = crate::model::ArmConfig::rebot_dm();
    let policy = config.workspace.as_ref().unwrap();
    let eval = WorkspaceEvaluator::new(&ArmModel::REBOT_DEV_ARM, policy, &config.camera_mount);
    let pair = policy
        .self_collision_pairs
        .iter()
        .position(|ids| ids == &["base_plate", "link6"])
        .unwrap();
    let slot = eval.self_collision_slot_start + pair;
    let mut start_depths = vec![0.0; eval.total_slots];
    start_depths[slot] = 0.004;
    let expected = format!(
        "The arm starts inside the modelled clearance of base_plate:link6; armd cannot plan a move out. {RECOVERY}"
    );

    for end_clearance in [-0.005, -0.004] {
        let mut end_clearances = vec![0.01; eval.total_slots];
        end_clearances[slot] = end_clearance;
        let failure = eval
            .check_terminal_progress(&start_depths, &end_clearances, "plan")
            .unwrap_err();
        let api_error = || ApiError::from(workspace_failure_to_detailed_arm_error(&failure, None));
        let http = api_error().into_response();
        assert_eq!(http.status(), StatusCode::UNPROCESSABLE_ENTITY);
        let http: Value =
            serde_json::from_slice(&axum::body::to_bytes(http.into_body(), 4096).await.unwrap())
                .unwrap();
        let ws = rejection(api_error(), "command_reject", 1);
        let rt_failure = eval
            .check_terminal_progress_rt(&start_depths, &end_clearances, "plan")
            .unwrap_err();
        let mut rt_ws = json!({});
        assert!(crate::workspace_msg::attach_workspace_refusal_fields(
            &mut rt_ws,
            eval.refusal_detail(&rt_failure),
            "plan",
        ));
        for reply in [&http, &ws, &rt_ws] {
            assert_eq!(reply["constraint_id"], PAIR);
            assert_eq!(reply["message"], expected);
            assert_eq!(reply["reason"], expected);
        }
        let mut rt = WorkspaceViolationDetail::preallocated_rt();
        eval.write_failure_detail_rt(&rt_failure, &mut rt);
        assert_eq!(rt.reason.as_deref(), Some(expected.as_str()));
    }
}
