use super::*;
use serde_json::{json, Value};

type PackResult = Result<(String, Value), (StatusCode, &'static str, String)>;
type UploadResult = Result<Json<Value>, (StatusCode, Json<Value>)>;

#[derive(Clone, Copy)]
enum Kind {
    Scene,
    Tool,
}

async fn invalidate(state: &SandboxState, kind: Kind, id: Option<&str>) {
    {
        let mut st = state.active.write().await;
        match kind {
            Kind::Scene if id.is_none_or(|id| id == st.active_scene) => {
                st.cached_mjcf.clear();
                st.committed_scene_digest = None;
            }
            Kind::Tool if id.is_none_or(|id| id == st.active_tool) => {
                st.cached_mjcf.clear();
                st.committed_tool_digest = None;
            }
            _ => {}
        }
    }
    match (kind, id) {
        (_, None) => state.invalidate_bundle_cache_all().await,
        (Kind::Scene, Some(id)) => state.invalidate_bundle_cache_for_scene(id).await,
        (Kind::Tool, Some(id)) => state.invalidate_bundle_cache_for_tool(id).await,
    }
}

async fn upload(
    state: Arc<SandboxState>,
    permit_slot: Option<Extension<UploadPermitSlot>>,
    kind: Kind,
    id: Option<String>,
    write: impl FnOnce(&Path, Option<String>) -> PackResult + Send + 'static,
) -> UploadResult {
    let _act_guard = state.activate_lock.lock().await;
    invalidate(&state, kind, id.as_deref()).await;
    let root = state.root.clone();
    let permit = permit_slot.and_then(|Extension(slot)| slot.0.lock().ok()?.take());
    let (pack_id, val) = tokio::task::spawn_blocking(move || {
        let _permit = permit;
        write(&root, id)
    })
    .await
    .map_err(|e| {
        let msg = format!("Blocking task failed: {e}");
        (
            StatusCode::INTERNAL_SERVER_ERROR,
            Json(json!({"error": msg})),
        )
    })?
    .map_err(|(sc, code, msg)| (sc, Json(json!({"error": msg, "code": code}))))?;
    invalidate(&state, kind, Some(&pack_id)).await;
    Ok(Json(val))
}

/// POST /api/v1/sandbox/scenes
pub async fn upload_scene(
    Extension(state): Extension<Arc<SandboxState>>,
    permit_slot: Option<Extension<UploadPermitSlot>>,
    Json(payload): Json<UploadSceneRequest>,
) -> UploadResult {
    let write = move |root: &Path, id| {
        validate_and_write_pack::<SceneManifest>(
            root,
            "scene",
            "scenes",
            "scene.json",
            payload.scene_json.as_ref().map(|v| ("scene.json", v)),
            payload.world_xml.as_deref().map(|v| ("world.xml", v)),
            payload.files,
            payload.assets,
            id,
            Some("worldbody"),
            |m| (&m.id, &m.world_xml, &m.assets),
            |m, id| m.id = id,
            None,
        )
    };
    upload(state, permit_slot, Kind::Scene, payload.id, write).await
}

/// POST /api/v1/sandbox/tools
pub async fn upload_tool(
    Extension(state): Extension<Arc<SandboxState>>,
    permit_slot: Option<Extension<UploadPermitSlot>>,
    Json(payload): Json<UploadToolRequest>,
) -> UploadResult {
    let write = move |root: &Path, id| {
        validate_and_write_pack::<ToolManifest>(
            root,
            "tool",
            "tools",
            "tool.json",
            payload.tool_json.as_ref().map(|v| ("tool.json", v)),
            payload.tool_xml.as_deref().map(|v| ("tool.xml", v)),
            payload.files,
            payload.assets,
            id,
            None,
            |m| (&m.id, &m.tool_xml, &m.assets),
            |m, id| m.id = id,
            Some(|m, xml| crate::mjcf_compose::validate_tool_manifest(m, xml).map(|_| ())),
        )
    };
    upload(state, permit_slot, Kind::Tool, payload.id, write).await
}
