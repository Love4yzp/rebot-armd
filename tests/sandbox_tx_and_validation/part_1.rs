use std::collections::BTreeMap;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use axum::body::Body;
use axum::http::{Request, StatusCode};
use axum::routing::{get, post};
use serde_json::{json, Value};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpListener;
use tower::ServiceExt;

use armd::api::create_router_with_sandbox;
use armd::api::sandbox::{normalize_robot_id, ActivationTxState, SandboxState, SimTxTimeouts};
use armd::mjcf_compose::{
    compose_mjcf, compute_pack_digest, FALLBACK_BASE_XML, MAX_PACK_BODIES, MAX_PACK_GEOMS,
    MAX_XML_BYTES, MAX_XML_ELEMENTS,
};
use armd::{ArmConfig, ArmSupervisor, OperatorAuth};

static SIM_ENV_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());
static UPLOAD_LOCK: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

async fn read_http_request(sock: &mut tokio::net::TcpStream) -> Option<(String, Value)> {
    let mut raw = Vec::new();
    let mut buf = [0u8; 4096];
    let head_end = loop {
        if let Some(pos) = raw.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos;
        }
        let n = sock.read(&mut buf).await.ok()?;
        if n == 0 {
            return None;
        }
        raw.extend_from_slice(&buf[..n]);
    };
    let head_str = String::from_utf8_lossy(&raw[..head_end]).to_string();
    let first_line = head_str.lines().next().unwrap_or("").to_string();
    let content_len: usize = head_str
        .lines()
        .find_map(|l| {
            let (k, v) = l.split_once(':')?;
            k.trim().eq_ignore_ascii_case("content-length").then(|| v.trim().parse().ok())?
        })
        .unwrap_or(0);
    let body_start = head_end + 4;
    while raw.len() < body_start + content_len {
        let n = sock.read(&mut buf).await.ok()?;
        if n == 0 {
            break;
        }
        raw.extend_from_slice(&buf[..n]);
    }
    let body_bytes = &raw[body_start..(body_start + content_len).min(raw.len())];
    let parsed = serde_json::from_slice(body_bytes).unwrap_or(Value::Null);
    Some((first_line, parsed))
}

fn app_for(config: ArmConfig, state: Arc<SandboxState>) -> axum::Router {
    let supervisor = Arc::new(ArmSupervisor::new(config));
    create_router_with_sandbox(supervisor, OperatorAuth::disabled(), state)
}

async fn send_json(
    app: &axum::Router,
    method: &str,
    uri: &str,
    body: Option<Value>,
) -> (StatusCode, Value) {
    let mut builder = Request::builder().method(method).uri(uri);
    let body = match body {
        Some(v) => {
            builder = builder.header("Content-Type", "application/json");
            Body::from(serde_json::to_vec(&v).unwrap())
        }
        None => Body::empty(),
    };
    let res = app.clone().oneshot(builder.body(body).unwrap()).await.unwrap();
    let status = res.status();
    let bytes = axum::body::to_bytes(res.into_body(), usize::MAX).await.unwrap();
    let parsed = serde_json::from_slice(&bytes).unwrap_or(Value::Null);
    (status, parsed)
}

fn b64_encode(data: &[u8]) -> String {
    const CHARS: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len() * 4 / 3 + 4);
    for chunk in data.chunks(3) {
        let b0 = chunk[0];
        let b1 = if chunk.len() > 1 { chunk[1] } else { 0 };
        let b2 = if chunk.len() > 2 { chunk[2] } else { 0 };
        out.push(CHARS[(b0 >> 2) as usize] as char);
        out.push(CHARS[(((b0 & 0x03) << 4) | (b1 >> 4)) as usize] as char);
        if chunk.len() > 1 {
            out.push(CHARS[(((b1 & 0x0F) << 2) | (b2 >> 6)) as usize] as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(CHARS[(b2 & 0x3F) as usize] as char);
        } else {
            out.push('=');
        }
    }
    out
}

fn make_binary_stl(tris: &[([f32; 3], [[f32; 3]; 3])]) -> Vec<u8> {
    let mut out = vec![0u8; 80];
    out.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for (n, verts) in tris {
        for &f in n {
            out.extend_from_slice(&f.to_le_bytes());
        }
        for v in verts {
            for &f in v {
                out.extend_from_slice(&f.to_le_bytes());
            }
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

fn valid_asymmetric_stl() -> Vec<u8> {
    make_binary_stl(&[
        (
            [0.0, 0.0, 1.0],
            [[0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [0.0, 0.03, 0.02]],
        ),
        (
            [0.0, -1.0, 0.0],
            [[0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [0.02, 0.0, 0.04]],
        ),
    ])
}

fn write_disk_scene(dir: &Path, id: &str, world_xml: &str, extra_files: &[(&str, &[u8])]) {
    std::fs::create_dir_all(dir).unwrap();
    let scene_json = json!({
        "id": id,
        "name": format!("Scene {id}"),
        "version": "1.0.0",
        "world_xml": "world.xml",
        "robots": ["b601dm"],
        "assets": []
    });
    std::fs::write(
        dir.join("scene.json"),
        serde_json::to_string_pretty(&scene_json).unwrap(),
    )
    .unwrap();
    std::fs::write(dir.join("world.xml"), world_xml).unwrap();
    for (rel, bytes) in extra_files {
        let p = dir.join(rel);
        if let Some(parent) = p.parent() {
            std::fs::create_dir_all(parent).unwrap();
        }
        std::fs::write(p, bytes).unwrap();
    }
}

fn write_disk_tool(dir: &Path, id: &str, tool_xml: &str, extra_files: &[(&str, &[u8])]) {
    std::fs::create_dir_all(dir).unwrap();
    let tool_json = json!({
        "id": id,
        "name": format!("Tool {id}"),
        "kind": "gripper",
        "version": "1.0.0",
        "tool_xml": "tool.xml",
        "robots": ["b601dm"],
        "tcp_offset": [0.0, 0.0, 0.0],
        "assets": []
    });
    std::fs::write(
        dir.join("tool.json"),
        serde_json::to_string_pretty(&tool_json).unwrap(),
    )
    .unwrap();
    std::fs::write(dir.join("tool.xml"), tool_xml).unwrap();
    for (rel, bytes) in extra_files {
        let p = dir.join(rel);
        if let Some(parent) = p.parent() {
            std::fs::create_dir_all(parent).unwrap();
        }
        std::fs::write(p, bytes).unwrap();
    }
}

async fn assert_boundary2_rejected(state: &SandboxState, app: &axum::Router, scene_id: &str) {
    assert!(
        state.resolve_scene_checked(scene_id).is_err(),
        "{scene_id}: resolve_scene_checked must reject"
    );
    let (st, _) = send_json(app, "GET", &format!("/api/v1/sandbox/scenes/{scene_id}"), None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{scene_id}: get_scene must reject");
}

#[tokio::test]
async fn sandbox_validation_rejects_forbidden_xml_paths_urdf_meshes_on_boundary1_and_boundary2() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let deep_xml = {
        let mut s = String::from("<mujoco><worldbody>");
        for i in 0..33 {
            s.push_str(&format!("<body name=\"b{i}\">"));
        }
        for _ in 0..33 {
            s.push_str("</body>");
        }
        s.push_str("</worldbody></mujoco>");
        s
    };
    let oversized_xml = format!(
        "<mujoco><worldbody><!-- {} --></worldbody></mujoco>",
        "a".repeat(MAX_XML_BYTES)
    );

    let xml_cases: Vec<(&str, String)> = vec![
        (
            "doctype",
            r#"<!DOCTYPE mujoco><mujoco><worldbody/></mujoco>"#.into(),
        ),
        (
            "entity",
            r#"<!DOCTYPE foo [ <!ENTITY xxe "evil"> ]><mujoco><worldbody/></mujoco>"#.into(),
        ),
        (
            "include",
            r#"<mujoco><include file="other.xml"/><worldbody/></mujoco>"#.into(),
        ),
        (
            "plugin",
            r#"<mujoco><extension><plugin plugin="evil"/></extension><worldbody/></mujoco>"#.into(),
        ),
        (
            "custom",
            r#"<mujoco><custom><numeric name="x" size="1"/></custom><worldbody/></mujoco>"#.into(),
        ),
        (
            "dotdot_file",
            r#"<mujoco><asset><mesh file="../escape.stl"/></asset><worldbody/></mujoco>"#.into(),
        ),
        (
            "abs_file",
            r#"<mujoco><asset><mesh file="/etc/passwd"/></asset><worldbody/></mujoco>"#.into(),
        ),
        (
            "dotdot_meshdir",
            r#"<mujoco><compiler meshdir="../meshes"/><worldbody/></mujoco>"#.into(),
        ),
        (
            "abs_texturedir",
            r#"<mujoco><compiler texturedir="/tmp/tex"/><worldbody/></mujoco>"#.into(),
        ),
        (
            "dotdot_assetdir",
            r#"<mujoco><compiler assetdir="sub/../../etc"/><worldbody/></mujoco>"#.into(),
        ),
        (
            "dangling_mesh",
            r#"<mujoco><asset><mesh file="meshes/missing.stl"/></asset><worldbody/></mujoco>"#.into(),
        ),
        ("xml_depth_over_32", deep_xml),
        ("xml_over_512k", oversized_xml),
    ];

    for (name, xml) in &xml_cases {
        let id = format!("bad_{name}");
        let (st, body) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": id,
                "scene_json": {"id": id, "name": name, "world_xml": "world.xml"},
                "world_xml": xml
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "Boundary 1 ({name}): {body}");
        assert_eq!(body["code"], "INVALID_PACK", "Boundary 1 ({name}): {body}");

        let disk_id = format!("disk_{name}");
        write_disk_scene(&tmp.path().join("scenes").join(&disk_id), &disk_id, xml, &[]);
        assert_boundary2_rejected(&state, &app, &disk_id).await;
        let (st2, body2) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "wasm", "scene": disk_id, "tool": "default"})),
        )
        .await;
        assert_eq!(st2, StatusCode::BAD_REQUEST, "Boundary 2 activate ({name}): {body2}");
    }

    // Also test Boundary 1 & 2 tool XML rejection (e.g. <plugin> and dangling <mesh>)
    let (st, body) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/tools",
        Some(json!({
            "id": "bad_tool_plugin",
            "tool_json": {"id": "bad_tool_plugin", "name": "Bad", "kind": "gripper", "tool_xml": "tool.xml"},
            "tool_xml": r#"<mujoco><plugin plugin="evil"/><worldbody/></mujoco>"#
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{body}");
    assert_eq!(body["code"], "INVALID_PACK", "{body}");

    write_disk_tool(
        &tmp.path().join("tools/disk_bad_tool"),
        "disk_bad_tool",
        r#"<mujoco><asset><mesh file="missing.stl"/></asset><worldbody/></mujoco>"#,
        &[],
    );
    assert!(state.resolve_tool_checked("disk_bad_tool").is_err());

    // URDF rejection -> 400 UNSUPPORTED_FORMAT on both Boundary 1 and Boundary 2
    let (st, body) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "urdf_scene",
            "scene_json": {"id": "urdf_scene", "name": "URDF", "world_xml": "world.xml"},
            "world_xml": r#"<mujoco><worldbody/></mujoco>"#,
            "assets": {"robot.urdf": "<robot name=\"x\"/>"}
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{body}");
    assert_eq!(body["code"], "UNSUPPORTED_FORMAT", "{body}");

    write_disk_scene(
        &tmp.path().join("scenes/disk_urdf_scene"),
        "disk_urdf_scene",
        r#"<mujoco><worldbody/></mujoco>"#,
        &[("extra.urdf", b"<robot name=\"x\"/>")],
    );
    let err = state.resolve_scene_checked("disk_urdf_scene").unwrap_err();
    assert_eq!(err.0, StatusCode::BAD_REQUEST);
    assert_eq!(err.1 .0["code"], "UNSUPPORTED_FORMAT");
}

#[tokio::test]
async fn sandbox_validation_rejects_bad_stl_obj_and_vertex_budgets_on_both_boundaries() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    // 1. Truncated binary STL (header says 2 tris, body only has 1)
    let mut truncated_stl = make_binary_stl(&[(
        [0.0, 0.0, 1.0],
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
    )]);
    truncated_stl[80..84].copy_from_slice(&2u32.to_le_bytes());

    // 2. NaN binary STL
    let nan_stl = make_binary_stl(&[(
        [0.0, 0.0, 1.0],
        [[f32::NAN, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
    )]);

    // 3. Vertex budget > 150_000 (50_001 triangles => 150_003 vertices)
    let over_budget_tris = vec![
        (
            [0.0, 0.0, 1.0],
            [[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]],
        );
        50_001
    ];
    let over_budget_stl = make_binary_stl(&over_budget_tris);

    // 4. ASCII STL missing endsolid
    let bad_ascii_stl = b"solid part\n  facet normal 0 0 1\n    outer loop\n      vertex 0 0 0\n      vertex 1 0 0\n      vertex 0 1 0\n    endloop\n  endfacet\n".to_vec();

    // 5. OBJ with mtllib
    let mtllib_obj = b"mtllib evil.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n".to_vec();

    let mesh_cases: Vec<(&str, &str, Vec<u8>)> = vec![
        ("truncated_stl", "meshes/part.stl", truncated_stl),
        ("nan_stl", "meshes/part.stl", nan_stl),
        ("over_budget_stl", "meshes/part.stl", over_budget_stl),
        ("bad_ascii_stl", "meshes/part.stl", bad_ascii_stl),
        ("mtllib_obj", "meshes/part.obj", mtllib_obj),
    ];

    for (name, rel, bytes) in mesh_cases {
        let xml = format!(r#"<mujoco><asset><mesh name="p" file="{rel}"/></asset><worldbody/></mujoco>"#);
        let id = format!("mesh_{name}");
        let mut assets = serde_json::Map::new();
        assets.insert(
            rel.to_string(),
            json!({ "encoding": "base64", "data": b64_encode(&bytes) }),
        );
        let (st, body) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/scenes",
            Some(json!({
                "id": id,
                "scene_json": {"id": id, "name": name, "world_xml": "world.xml"},
                "world_xml": xml,
                "assets": Value::Object(assets)
            })),
        )
        .await;
        assert_eq!(st, StatusCode::BAD_REQUEST, "Boundary 1 ({name}): {body}");
        assert_eq!(body["code"], "INVALID_PACK", "Boundary 1 ({name}): {body}");

        let disk_id = format!("disk_mesh_{name}");
        write_disk_scene(
            &tmp.path().join("scenes").join(&disk_id),
            &disk_id,
            &xml,
            &[(rel, &bytes)],
        );
        assert_boundary2_rejected(&state, &app, &disk_id).await;
        let (st2, body2) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "wasm", "scene": disk_id, "tool": "default"})),
        )
        .await;
        assert_eq!(st2, StatusCode::BAD_REQUEST, "Boundary 2 ({name}): {body2}");
    }

    // Also test > 16 mesh files
    let mut many_assets = serde_json::Map::new();
    let mut disk_extras: Vec<(String, Vec<u8>)> = Vec::new();
    let tiny_stl = valid_asymmetric_stl();
    for i in 0..17 {
        let rel = format!("meshes/m{i}.stl");
        many_assets.insert(
            rel.clone(),
            json!({ "encoding": "base64", "data": b64_encode(&tiny_stl) }),
        );
        disk_extras.push((rel, tiny_stl.clone()));
    }
    let (st, body) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "too_many_meshes",
            "scene_json": {"id": "too_many_meshes", "name": "Too Many", "world_xml": "world.xml"},
            "world_xml": "<mujoco><worldbody/></mujoco>",
            "assets": Value::Object(many_assets)
        })),
    )
    .await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{body}");
    assert_eq!(body["code"], "INVALID_PACK", "{body}");
}

#[tokio::test]
async fn sandbox_valid_asymmetric_stl_upload_and_activate_passes_both_boundaries_with_deterministic_digest() {
    let _guard = UPLOAD_LOCK.lock().await;
    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl_bytes = valid_asymmetric_stl();
    let world_xml = r#"<mujoco model="asym_world"><compiler meshdir="meshes"/><asset><mesh name="asym" file="asym.stl"/></asset><worldbody><body name="part" pos="0.25 0 0.02"><freejoint/><geom type="mesh" mesh="asym"/></body></worldbody></mujoco>"#;

    let (st, up) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "asym_scene",
            "scene_json": {"id": "asym_scene", "name": "Asym Scene", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": world_xml,
            "assets": {
                "meshes/asym.stl": { "encoding": "base64", "data": b64_encode(&stl_bytes) }
            }
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{up}");
    let upload_digest = up["pack_digest"].as_str().unwrap().to_string();
    assert_eq!(upload_digest.len(), 64);
    assert_eq!(up["sha256"], upload_digest);

    // Verify Boundary 2 activate + bundle
    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "asym_scene", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{act}");
    assert_eq!(act["scene_digest"], upload_digest);

    // Also compute expected digest directly from files on disk
    let dir = tmp.path().join("scenes/asym_scene");
    let mut map = BTreeMap::new();
    for rel in ["scene.json", "world.xml", "meshes/asym.stl"] {
        map.insert(rel, std::fs::read(dir.join(rel)).unwrap());
    }
    let expected_digest = compute_pack_digest(map.iter().map(|(k, v)| (*k, v.as_slice())));
    assert_eq!(upload_digest, expected_digest);

    let (st, bundle) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::OK, "{bundle}");
    assert!(bundle["composed_xml"].as_str().unwrap().contains("asym.stl"));

    // Post-activation tampering on disk (Boundary 2!) must be rejected by get_bundle!
    std::fs::write(dir.join("meshes/asym.stl"), b"solid tampered_no_endsolid").unwrap();
    let (st, err) = send_json(&app, "GET", "/api/v1/sandbox/bundle", None).await;
    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "INVALID_PACK", "{err}");
}

#[tokio::test]
async fn sandbox_two_phase_prepare_commit_happy_path() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let _up_guard = UPLOAD_LOCK.lock().await;
    let seen: Arc<Mutex<Vec<(String, Value)>>> = Arc::new(Mutex::new(Vec::new()));
    let seen_p = seen.clone();
    let seen_c = seen.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(body): axum::Json<Value>| {
                let seen_p = seen_p.clone();
                async move {
                    seen_p.lock().unwrap().push(("prepare".into(), body.clone()));
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": body["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(body): axum::Json<Value>| {
                let seen_c = seen_c.clone();
                async move {
                    seen_c.lock().unwrap().push(("commit".into(), body.clone()));
                    let sd = seen_c.lock().unwrap().first().map(|p| p.1["scene_digest"].clone()).unwrap_or(Value::Null);
                    axum::Json(json!({
                        "ok": true,
                        "state": "COMMITTED",
                        "tx_id": body["tx_id"],
                        "robot": "b601dm",
                        "scene_digest": sd,
                        "tool_digest": Value::Null
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let stl = valid_asymmetric_stl();
    let (st, up) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/scenes",
        Some(json!({
            "id": "custom_sim_scene",
            "scene_json": {"id": "custom_sim_scene", "name": "Custom Sim", "world_xml": "world.xml", "robots": ["b601dm"]},
            "world_xml": r#"<mujoco><asset><mesh name="m" file="m.stl"/></asset><worldbody/></mujoco>"#,
            "assets": {"m.stl": {"encoding": "base64", "data": b64_encode(&stl)}}
        })),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{up}");
    let scene_digest = up["pack_digest"].as_str().unwrap().to_string();

    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "custom_sim_scene", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{act}");
    assert_eq!(act["mode"], "sim");
    assert_eq!(act["active_scene"], "custom_sim_scene");
    assert_eq!(act["active_tool"], "suction");
    assert_eq!(act["scene_digest"], scene_digest);
    let tx_id = act["tx_id"].as_str().unwrap().to_string();

    {
        let calls = seen.lock().unwrap();
        assert_eq!(calls.len(), 2);
        assert_eq!(calls[0].0, "prepare");
        assert_eq!(calls[0].1["tx_id"], tx_id);
        assert_eq!(calls[0].1["scene"], "custom_sim_scene");
        assert_eq!(calls[0].1["tool"], "suction");
        assert_eq!(calls[0].1["robot"], "b601dm");
        assert_eq!(calls[0].1["scene_digest"], scene_digest);
        assert!(calls[0].1["tool_digest"].is_null(), "B1: preset suction tool without disk dir must send null tool_digest");
        assert!(calls[0].1["scene_dir"].as_str().unwrap().contains("custom_sim_scene"));
        assert_eq!(calls[1].0, "commit");
        assert_eq!(calls[1].1["tx_id"], tx_id);
        assert_eq!(calls[1].1["phase"], "all");
    }

    let tx_state = state.tx_state.read().await.clone();
    assert!(matches!(tx_state, ActivationTxState::Committed { .. }));
}

#[tokio::test]
async fn sandbox_prepare_rejected_robot_incompatible_calls_abort_and_preserves_active_state() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let aborted_txs: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let aborted_c = aborted_txs.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(|| async {
                (
                    StatusCode::BAD_REQUEST,
                    axum::Json(json!({"error": "robot mismatch on sim", "code": "ROBOT_INCOMPATIBLE"})),
                )
            }),
        )
        .route(
            "/sim/scene/abort",
            post(move |axum::Json(body): axum::Json<Value>| {
                let aborted_c = aborted_c.clone();
                async move {
                    if let Some(tx) = body["tx_id"].as_str() {
                        aborted_c.lock().unwrap().push(tx.to_string());
                    }
                    axum::Json(json!({"ok": true, "state": "ABORTED"}))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{err}");
    let tx_id = err["tx_id"].as_str().unwrap().to_string();
    assert_eq!(aborted_txs.lock().unwrap().as_slice(), &[tx_id]);

    let st_after = state.active.read().await;
    assert_eq!(st_after.mode, "none");
    assert_eq!(st_after.active_scene, "default");
}

#[tokio::test]
async fn sandbox_legacy_fallback_checks_sim_state_robot_before_calling_sim_scene() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let legacy_scene_called = Arc::new(Mutex::new(false));
    let called_c = legacy_scene_called.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/state",
            get(|| async { axum::Json(json!({"robot": "so-arm101"})) }),
        )
        .route(
            "/sim/scene",
            post(move || {
                let called_c = called_c.clone();
                async move {
                    *called_c.lock().unwrap() = true;
                    axum::Json(json!({"ok": true}))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state);

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::BAD_REQUEST, "{err}");
    assert_eq!(err["code"], "ROBOT_INCOMPATIBLE", "{err}");
    assert!(
        !*legacy_scene_called.lock().unwrap(),
        "legacy POST /sim/scene must NOT be called when GET /sim/state reports mismatched robot"
    );
}

#[tokio::test]
async fn sandbox_commit_degraded_split_auto_converges_via_camera_only() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let phases_c = phases.clone();
    let last_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let lp_p = last_prep.clone();
    let lp_c = last_prep.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let lp_p = lp_p.clone();
                async move {
                    *lp_p.lock().unwrap() = Some(b.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let phases_c = phases_c.clone();
                let lp_c = lp_c.clone();
                async move {
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    phases_c.lock().unwrap().push(phase.clone());
                    let prep = lp_c.lock().unwrap().clone().unwrap_or(Value::Null);
                    if phase == "all" {
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "error": "camera swap failed",
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "robot": "b601dm",
                                "tx_id": b["tx_id"],
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })),
                        )
                    } else {
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "COMMITTED",
                                "tx_id": b["tx_id"],
                                "robot": "b601dm"
                            })),
                        )
                    }
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, body) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{body}");
    assert_eq!(body["active_scene"], "pcb_suction");
    assert_eq!(body["activation_state"], "COMMITTED");
    assert_eq!(phases.lock().unwrap().as_slice(), &["all", "camera_only"]);
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::Committed { .. }));
}

#[tokio::test]
async fn sandbox_commit_degraded_split_falls_back_to_rollback_physics_cleanly() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let phases: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let phases_c = phases.clone();
    let last_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let lp_p = last_prep.clone();
    let lp_c = last_prep.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let lp_p = lp_p.clone();
                async move {
                    *lp_p.lock().unwrap() = Some(b.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let phases_c = phases_c.clone();
                let lp_c = lp_c.clone();
                async move {
                    let phase = b["phase"].as_str().unwrap_or("").to_string();
                    phases_c.lock().unwrap().push(phase.clone());
                    let prep = lp_c.lock().unwrap().clone().unwrap_or(Value::Null);
                    match phase.as_str() {
                        "all" | "camera_only" => (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "robot": "b601dm",
                                "tx_id": b["tx_id"],
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })),
                        ),
                        "rollback_physics" => (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "ABORTED",
                                "tx_id": b["tx_id"],
                                "restored_tx_id": "prev-tx-committed-001"
                            })),
                        ),
                        _ => (StatusCode::BAD_REQUEST, axum::Json(json!({"error": "bad phase"}))),
                    }
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let empty_builtins = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf())
            .with_builtin_roots(vec![empty_builtins.path().to_path_buf()]),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, err) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::BAD_GATEWAY, "{err}");
    assert_eq!(err["code"], "SIM_CAMERA_COMMIT_FAILED", "{err}");
    assert_eq!(
        phases.lock().unwrap().as_slice(),
        &["all", "camera_only", "rollback_physics"]
    );
    assert_eq!(state.active.read().await.active_scene, "default");
    assert_eq!(state.active.read().await.mode, "none");
    match state.tx_state.read().await.clone() {
        ActivationTxState::Committed { tx_id, .. } => {
            assert_eq!(tx_id, "prev-tx-committed-001", "M4: rollback_physics must record restored_tx_id");
        }
        other => panic!("expected Committed(restored_tx_id), got {other:?}"),
    };
}

#[tokio::test]
async fn sandbox_degraded_split_blocks_new_activate_exposes_state_and_recovers_via_endpoint() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let allow_recovery = Arc::new(Mutex::new(false));
    let allow_c = allow_recovery.clone();
    let seen_digests: Arc<Mutex<(Value, Value)>> = Arc::new(Mutex::new((Value::Null, Value::Null)));
    let sd_p = seen_digests.clone();
    let sd_c = seen_digests.clone();

    let seen_prep: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let sp_p = seen_prep.clone();
    let sp_c = seen_prep.clone();
    let sp_s = seen_prep.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let sd_p = sd_p.clone();
                let sp_p = sp_p.clone();
                async move {
                    *sd_p.lock().unwrap() = (b["scene_digest"].clone(), b["tool_digest"].clone());
                    *sp_p.lock().unwrap() = Some(b.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(move |axum::Json(b): axum::Json<Value>| {
                let allow_c = allow_c.clone();
                let sd_c = sd_c.clone();
                let sp_c = sp_c.clone();
                async move {
                    if *allow_c.lock().unwrap() {
                        let (sd, td) = sd_c.lock().unwrap().clone();
                        (
                            StatusCode::OK,
                            axum::Json(json!({
                                "ok": true,
                                "state": "COMMITTED",
                                "tx_id": b["tx_id"],
                                "robot": "b601dm",
                                "scene_digest": sd,
                                "tool_digest": td
                            })),
                        )
                    } else {
                        let prep = sp_c.lock().unwrap().clone().unwrap_or(Value::Null);
                        (
                            StatusCode::SERVICE_UNAVAILABLE,
                            axum::Json(json!({
                                "code": "SIM_ACTIVATION_DEGRADED",
                                "state": "DEGRADED_SPLIT",
                                "robot": "b601dm",
                                "tx_id": b["tx_id"],
                                "scene": prep["scene"],
                                "tool": prep["tool"],
                                "scene_digest": prep["scene_digest"],
                                "tool_digest": prep["tool_digest"]
                            })),
                        )
                    }
                }
            }),
        )
        .route(
            "/sim/state",
            get(move || {
                let sp_s = sp_s.clone();
                async move {
                    let prep = sp_s.lock().unwrap().clone().unwrap_or(Value::Null);
                    axum::Json(json!({
                        "activation_state": "DEGRADED_SPLIT",
                        "robot": "b601dm",
                        "tx_id": prep["tx_id"],
                        "scene": prep["scene"],
                        "tool": prep["tool"],
                        "scene_digest": prep["scene_digest"],
                        "tool_digest": prep["tool_digest"]
                    }))
                }
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    // Use OperatorAuth with PIN to also verify recover-split is operator-gated in api::mod router!
    let supervisor = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()));
    let auth = OperatorAuth::enforced("1234", 1800);
    let app = create_router_with_sandbox(supervisor, auth.clone(), state.clone());

    let (token, _) = auth.unlock("1234").unwrap();

    // 1. Activate -> stuck in DEGRADED_SPLIT (503)
    let req = Request::builder()
        .method("POST")
        .uri("/api/v1/sandbox/activate")
        .header("Content-Type", "application/json")
        .header("Authorization", format!("Bearer {token}"))
        .body(Body::from(
            serde_json::to_vec(&json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})).unwrap(),
        ))
        .unwrap();
    let res = app.clone().oneshot(req).await.unwrap();
    assert_eq!(res.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body: Value =
        serde_json::from_slice(&axum::body::to_bytes(res.into_body(), usize::MAX).await.unwrap()).unwrap();
    assert_eq!(body["code"], "SIM_ACTIVATION_DEGRADED", "{body}");
    assert_eq!(body["state"], "DEGRADED_SPLIT", "{body}");
    let degraded_tx = body["tx_id"].as_str().unwrap().to_string();

    // 2. GET /api/v1/sandbox/state reports DEGRADED_SPLIT
    let (st, sbody) = send_json(&app, "GET", "/api/v1/sandbox/state", None).await;
    assert_eq!(st, StatusCode::OK, "{sbody}");
    assert_eq!(sbody["activation_state"], "DEGRADED_SPLIT", "{sbody}");
    assert_eq!(sbody["degraded"], true, "{sbody}");
    assert_eq!(sbody["degraded_tx_id"], degraded_tx, "{sbody}");

    // 3. Subsequent conflicting activate returns 503 SIM_ACTIVATION_DEGRADED
    let req2 = Request::builder()
        .method("POST")
        .uri("/api/v1/sandbox/activate")
        .header("Content-Type", "application/json")
        .header("Authorization", format!("Bearer {token}"))
        .body(Body::from(
            serde_json::to_vec(&json!({"mode": "wasm", "scene": "default", "tool": "default"})).unwrap(),
        ))
        .unwrap();
    let res2 = app.clone().oneshot(req2).await.unwrap();
    assert_eq!(res2.status(), StatusCode::SERVICE_UNAVAILABLE);
    let body2: Value =
        serde_json::from_slice(&axum::body::to_bytes(res2.into_body(), usize::MAX).await.unwrap()).unwrap();
    assert_eq!(body2["code"], "SIM_ACTIVATION_DEGRADED", "{body2}");

    // 4. recover-split without operator token is rejected (401/403)
    let unauth_req = Request::builder()
        .method("POST")
        .uri("/api/v1/sandbox/recover-split")
        .header("Content-Type", "application/json")
        .body(Body::from(r#"{"action":"replay_camera"}"#))
        .unwrap();
    let unauth_res = app.clone().oneshot(unauth_req).await.unwrap();
    assert!(
        unauth_res.status() == StatusCode::UNAUTHORIZED || unauth_res.status() == StatusCode::FORBIDDEN,
        "recover-split must require operator auth, got {}",
        unauth_res.status()
    );

    // 5. Enable recovery on sim and call /api/v1/sandbox/recover-split -> converges cleanly!
    *allow_recovery.lock().unwrap() = true;
    let rec_req = Request::builder()
        .method("POST")
        .uri("/api/v1/sandbox/recover-split")
        .header("Content-Type", "application/json")
        .header("Authorization", format!("Bearer {token}"))
        .body(Body::from(r#"{"action":"replay_camera"}"#))
        .unwrap();
    let rec_res = app.clone().oneshot(rec_req).await.unwrap();
    let rec_status = rec_res.status();
    let rec_body: Value =
        serde_json::from_slice(&axum::body::to_bytes(rec_res.into_body(), usize::MAX).await.unwrap()).unwrap();

    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(rec_status, StatusCode::OK, "{rec_body}");
    assert_eq!(rec_body["state"], "COMMITTED", "{rec_body}");
    assert_eq!(rec_body["active_scene"], "pcb_suction", "{rec_body}");
    assert_eq!(state.active.read().await.active_scene, "pcb_suction");
    assert_eq!(state.active.read().await.mode, "sim");

    let (st, sbody2) = send_json(&app, "GET", "/api/v1/sandbox/state", None).await;
    assert_eq!(st, StatusCode::OK);
    assert_eq!(sbody2["degraded"], false);
    assert_eq!(sbody2["activation_state"], "COMMITTED");
}

#[tokio::test]
async fn sandbox_lost_commit_ack_reconciles_via_sim_state_to_committed() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let committed_tx: Arc<Mutex<Option<(String, Value, Value, Value, Value)>>> = Arc::new(Mutex::new(None));
    let committed_tx_c = committed_tx.clone();
    let prep_meta: Arc<Mutex<Option<(Value, Value, Value, Value)>>> = Arc::new(Mutex::new(None));
    let prep_meta_c = prep_meta.clone();

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();

    // Raw TCP mock server that responds to prepare, drops connection on commit ACK,
    // and answers GET /sim/state with COMMITTED for that tx_id + scene/tool/digests.
    let server = tokio::spawn(async move {
        loop {
            let Ok((mut sock, _)) = listener.accept().await else {
                break;
            };
            let committed_tx_c = committed_tx_c.clone();
            let prep_meta_c = prep_meta_c.clone();
            tokio::spawn(async move {
                let Some((first_line, parsed)) = read_http_request(&mut sock).await else {
                    return;
                };

                if first_line.starts_with("POST /sim/scene/prepare ") {
                    *prep_meta_c.lock().unwrap() = Some((
                        parsed["scene"].clone(),
                        parsed["tool"].clone(),
                        parsed["scene_digest"].clone(),
                        parsed["tool_digest"].clone(),
                    ));
                    let resp_body = json!({
                        "ok": true,
                        "state": "PREPARED",
                        "tx_id": parsed["tx_id"],
                        "robot": "b601dm"
                    })
                    .to_string();
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        resp_body.len(),
                        resp_body
                    );
                    let _ = sock.write_all(resp.as_bytes()).await;
                } else if first_line.starts_with("POST /sim/scene/commit ") {
                    // Sim committed, then dropped TCP connection before sending HTTP response (lost ACK)!
                    if let Some(tx) = parsed["tx_id"].as_str() {
                        let (sc, tl, sd, td) = prep_meta_c
                            .lock()
                            .unwrap()
                            .clone()
                            .unwrap_or((Value::Null, Value::Null, Value::Null, Value::Null));
                        *committed_tx_c.lock().unwrap() = Some((tx.to_string(), sc, tl, sd, td));
                    }
                    drop(sock);
                } else if first_line.starts_with("GET /sim/state ") {
                    let (tx, sc, tl, sd, td) = committed_tx_c
                        .lock()
                        .unwrap()
                        .clone()
                        .unwrap_or((String::new(), Value::Null, Value::Null, Value::Null, Value::Null));
                    let resp_body = json!({
                        "tx_id": tx,
                        "activation_state": "COMMITTED",
                        "robot": "b601dm",
                        "scene": sc,
                        "tool": tl,
                        "scene_digest": sd,
                        "tool_digest": td
                    })
                    .to_string();
                    let resp = format!(
                        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
                        resp_body.len(),
                        resp_body
                    );
                    let _ = sock.write_all(resp.as_bytes()).await;
                }
            });
        }
    });

    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let state = Arc::new(
        SandboxState::new(tmp.path().to_path_buf()).with_sim_timeouts(SimTxTimeouts {
            prepare: Duration::from_millis(500),
            commit: Duration::from_millis(500),
            abort: Duration::from_millis(200),
            reconcile: Duration::from_millis(500),
        }),
    );
    let app = app_for(ArmConfig::rebot_dm(), state.clone());

    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{act}");
    assert_eq!(act["active_scene"], "pcb_suction");
    assert_eq!(act["activation_state"], "COMMITTED");
    assert_eq!(state.active.read().await.active_scene, "pcb_suction");
    assert_eq!(state.active.read().await.mode, "sim");
    assert!(matches!(*state.tx_state.read().await, ActivationTxState::Committed { .. }));
}

#[tokio::test]
async fn sandbox_pack_digest_matches_python_length_prefixed_vector() {
    // Matches Python rebot_sim.pack.compute_pack_digest:
    // rel.encode("utf-8") + b"\x00" + len(data).to_bytes(8, "little") + data
    let expected = "1dae3c1afa949a5be15f903a1ab6a50b9100e12e310d6007f3d5b719f3ab65c2";

    let digest = compute_pack_digest([
        ("world.xml", b"<mujoco><worldbody/></mujoco>".as_slice()),
        ("meshes/part.stl", b"solid p\nendsolid p\n".as_slice()),
        ("scene.json", br#"{"id":"vec_scene"}"#.as_slice()),
    ]);
    assert_eq!(digest, expected);

    // Also verify Boundary 2 disk reload + activate produces the exact same digest
    let tmp = tempfile::tempdir().unwrap();
    let dir = tmp.path().join("scenes/vec_scene");
    std::fs::create_dir_all(dir.join("meshes")).unwrap();
    std::fs::write(dir.join("scene.json"), br#"{"id":"vec_scene"}"#).unwrap();
    std::fs::write(dir.join("world.xml"), b"<mujoco><worldbody/></mujoco>").unwrap();
    std::fs::write(dir.join("meshes/part.stl"), b"solid p\nendsolid p\n").unwrap();

    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state);
    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "wasm", "scene": "vec_scene", "tool": "default"})),
    )
    .await;
    assert_eq!(st, StatusCode::OK, "{act}");
    assert_eq!(act["scene_digest"], expected);
}

#[tokio::test]
async fn sandbox_b1_default_preset_sends_null_digests_to_prepare() {
    let _env_guard = SIM_ENV_LOCK.lock().await;
    let seen_prepare: Arc<Mutex<Option<Value>>> = Arc::new(Mutex::new(None));
    let seen_p = seen_prepare.clone();

    let mock_sim = axum::Router::new()
        .route(
            "/sim/scene/prepare",
            post(move |axum::Json(b): axum::Json<Value>| {
                let seen_p = seen_p.clone();
                async move {
                    *seen_p.lock().unwrap() = Some(b.clone());
                    axum::Json(json!({"ok": true, "state": "PREPARED", "tx_id": b["tx_id"], "robot": "b601dm"}))
                }
            }),
        )
        .route(
            "/sim/scene/commit",
            post(|axum::Json(b): axum::Json<Value>| async move {
                axum::Json(json!({
                    "ok": true,
                    "state": "COMMITTED",
                    "tx_id": b["tx_id"],
                    "robot": "b601dm",
                    "scene_digest": Value::Null,
                    "tool_digest": Value::Null
                }))
            }),
        );

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let port = listener.local_addr().unwrap().port();
    let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
    std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

    let tmp = tempfile::tempdir().unwrap();
    let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
    let app = app_for(ArmConfig::rebot_dm(), state);

    let (st, act) = send_json(
        &app,
        "POST",
        "/api/v1/sandbox/activate",
        Some(json!({"mode": "sim", "scene": "default", "tool": "default"})),
    )
    .await;
    std::env::remove_var("ARMD_SIM_URL");
    server.abort();

    assert_eq!(st, StatusCode::OK, "{act}");
    let prep = seen_prepare.lock().unwrap().clone().unwrap();
    assert!(prep["scene_digest"].is_null(), "default scene must send null digest: {prep}");
    assert!(prep["tool_digest"].is_null(), "default tool must send null digest: {prep}");
}

#[tokio::test]
async fn sandbox_b2_legacy_404_rejects_missing_or_failing_sim_state_without_calling_sim_scene() {
    let _env_guard = SIM_ENV_LOCK.lock().await;

    for (label, state_resp, expected_status, expected_code) in [
        ("missing_robot", (StatusCode::OK, r#"{"ok":true}"#), StatusCode::BAD_REQUEST, Some("ROBOT_INCOMPATIBLE")),
        ("invalid_json", (StatusCode::OK, "not-json"), StatusCode::BAD_GATEWAY, Some("SIM_STATE_INVALID")),
        ("not_found", (StatusCode::NOT_FOUND, "missing"), StatusCode::BAD_GATEWAY, Some("SIM_STATE_UNAVAILABLE")),
    ] {
        let scene_called = Arc::new(Mutex::new(false));
        let called_c = scene_called.clone();
        let mock_sim = axum::Router::new()
            .route(
                "/sim/state",
                get(move || async move { (state_resp.0, state_resp.1) }),
            )
            .route(
                "/sim/scene",
                post(move || {
                    let called_c = called_c.clone();
                    async move {
                        *called_c.lock().unwrap() = true;
                        axum::Json(json!({"ok": true}))
                    }
                }),
            );
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = tokio::spawn(async move { axum::serve(listener, mock_sim).await.unwrap() });
        std::env::set_var("ARMD_SIM_URL", format!("http://127.0.0.1:{port}"));

        let tmp = tempfile::tempdir().unwrap();
        let state = Arc::new(SandboxState::new(tmp.path().to_path_buf()));
        let app = app_for(ArmConfig::rebot_dm(), state);

        let (st, err) = send_json(
            &app,
            "POST",
            "/api/v1/sandbox/activate",
            Some(json!({"mode": "sim", "scene": "pcb_suction", "tool": "suction"})),
        )
        .await;
        std::env::remove_var("ARMD_SIM_URL");
        server.abort();

        assert_eq!(st, expected_status, "{label}: {err}");
        if let Some(code) = expected_code {
            assert_eq!(err["code"], code, "{label}: {err}");
        }
        assert!(!*scene_called.lock().unwrap(), "{label}: POST /sim/scene must not be called");
    }
}
