use super::*;
use crate::motion::MotionError;
use crate::rt_core::requests::config::PublishedConfig;
use crate::supervisor::{ArmError, SupervisorInner};
use serde_json::{json, Value};

fn fixture() -> (SupervisorInner, Value) {
    let pack: ToolPackConfig = serde_json::from_str(super::tests::SOFT_FINRAY_TOOL_JSON).unwrap();
    let config = apply_tool_overlay(&ArmConfig::rebot_dm(), &pack).unwrap();
    let body = json!({
        "confirm": true,
        "tool_id": config.active_tool.id,
        "tool_config_digest": config.active_tool.config_digest,
        "expected_revision": 12,
    });
    let mut inner = SupervisorInner::new(config);
    inner.tool_commissioning_revision = 12;
    inner.tool_commissioning_path = None;
    (inner, body)
}

async fn both(inner: &SupervisorInner, body: &Value) -> [Result<PreparedToolCommissioning, ArmError>; 2] {
    let published = PublishedConfig::from_inner(inner);
    [
        prepare_commissioning_confirm(inner, body, true),
        prepare_commissioning_confirm_off_thread(&published, body, true).await,
    ]
}

#[tokio::test]
async fn validation_precedes_strict_read_and_never_writes() {
    let (mut inner, mut body) = fixture();
    for result in both(&inner, &body).await {
        assert!(result.unwrap().write.is_none());
    }
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("commissioning.json");
    inner.tool_commissioning_path = Some(path.clone());
    for result in both(&inner, &body).await {
        assert_eq!(result.unwrap().write.unwrap().path, path);
    }
    assert!(!path.exists());

    let corrupt = b"{broken";
    std::fs::write(&path, corrupt).unwrap();
    body["confirm"] = json!(false);
    body["expected_revision"] = json!(11);
    for result in both(&inner, &body).await {
        assert!(matches!(result, Err(ArmError::Motion(MotionError::InvalidCommand(msg)))
            if msg == "confirm must be boolean true"));
    }
    body["confirm"] = json!(true);
    for result in both(&inner, &body).await {
        assert!(matches!(
            result,
            Err(ArmError::PolicyRevisionMismatch {
                expected: 11,
                current: 12
            })
        ));
    }
    body["expected_revision"] = json!(12);
    for result in both(&inner, &body).await {
        assert!(matches!(result, Err(ArmError::Rejected {status: 500, code, message})
            if code == "COMMISSIONING_STORE_DAMAGED" && message.contains("refusing to overwrite")));
    }
    assert_eq!(std::fs::read(path).unwrap(), corrupt);
    assert!(inner.config.active_tool.commissioning_required);
    assert_eq!(inner.tool_commissioning_revision, 12);
}

#[tokio::test]
async fn pending_write_replaces_only_exact_robot_tool_digest_matches() {
    let (mut inner, body) = fixture();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("commissioning.json");
    inner.tool_commissioning_path = Some(path.clone());
    let old = ToolCommissioningRecord {
        robot_id: active_robot_id(&inner.config),
        tool_id: inner.config.active_tool.id.clone(),
        tool_config_digest: inner.config.active_tool.config_digest.clone(),
        confirmed_at: "old".into(),
    };
    let keep = vec![
        ToolCommissioningRecord {
            robot_id: "other".into(),
            ..old.clone()
        },
        ToolCommissioningRecord {
            tool_id: "other".into(),
            ..old.clone()
        },
        ToolCommissioningRecord {
            tool_config_digest: "other".into(),
            ..old.clone()
        },
    ];
    let mut records = keep.clone();
    records.insert(0, old.clone());
    records.push(old.clone());
    let bytes = serde_json::to_vec(&ToolCommissioningFile { records }).unwrap();
    std::fs::write(&path, &bytes).unwrap();
    for result in both(&inner, &body).await {
        let prepared = result.unwrap();
        assert_eq!(prepared.base_revision, 12);
        assert_eq!(prepared.tool_id, old.tool_id);
        assert_eq!(prepared.tool_config_digest, old.tool_config_digest);
        assert_ne!(prepared.confirmed_at, old.confirmed_at);
        let write = prepared.write.unwrap();
        assert_eq!(write.path, path);
        let file: ToolCommissioningFile = serde_json::from_str(&write.text).unwrap();
        let mut expected = keep.clone();
        expected.push(ToolCommissioningRecord {
            confirmed_at: prepared.confirmed_at,
            ..old.clone()
        });
        assert_eq!(file.records, expected);
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
    }
}
