use super::*;
use crate::collision::CollisionPolicy;

const INSPECT: [f64; 6] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0];

fn call(request: Value) -> Value {
    serde_json::from_str(&dispatch_json(&request.to_string())).unwrap()
}

fn ok(request: Value) -> Value {
    let result = call(request);
    assert_eq!(result["ok"], true, "{result}");
    result
}

fn init() -> Value {
    ok(json!({"op":"init_profile", "robot":"b601dm"}))
}

fn init_config(mut config: ArmConfig) -> Value {
    config.validate().unwrap();
    ENGINE.with(|e| {
        let mut eng = e.borrow_mut();
        eng.profile_keepouts = config
            .workspace
            .as_ref()
            .map(|w| w.keepout_boxes.clone())
            .unwrap_or_default();
        eng.config = config;
        eng.generation += 1;
        eng.invalidate_paths();
        eng.reset_guards();
    });
    json!({"ok": true})
}

fn xyz(value: &Value) -> [f64; 3] {
    serde_json::from_value(value["xyz"].clone()).unwrap()
}

fn pose(tcp: bool) -> Value {
    ok(json!({"op":"fk_pose", "q_motor":INSPECT, "include_tool_tcp":tcp}))
}

fn plan_to(target: [f64; 3], tcp: bool) -> Value {
    call(json!({"op":"plan_cartesian", "q0_motor":INSPECT, "j7":0.0,
        "goal":{"xyz":target,"rpy":null,"mat":null}, "include_tool_tcp":tcp}))
}

fn assert_code(result: Value, code: &str) {
    assert_eq!(result["ok"], false, "{result}");
    assert_eq!(result["code"], code, "{result}");
}

#[test]
fn version_and_default_j6_profile_contract() {
    let version = ok(json!({"op":"version"}));
    assert_eq!(version["armd_version"], env!("CARGO_PKG_VERSION"));
    assert_eq!(version["core_version"], 1);
    let result = init();
    assert_eq!(result["profile"]["dof"], 7);
    assert_eq!(result["profile"]["arm_dof"], 6);
    assert_eq!(result["profile"]["action_speed_max"]["linear_mps"], 0.15);
    let offset = result["profile"]["model_offsets_rad"][5].as_f64().unwrap();
    assert_eq!(offset, 0.0, "official convention: URDF J6 = joint J6");
    let result = ok(json!({"op":"init_profile","robot":null}));
    assert_eq!(result["profile"]["model_offsets_rad"][5], offset);
}

#[test]
fn so101_initializes_from_embedded_profile_and_urdf() {
    let result = ok(json!({"op":"init_profile","robot":"so-arm101"}));
    assert_eq!(result["profile"]["dof"], 6);
    assert_eq!(result["profile"]["arm_dof"], 5);
    let position = ok(json!({"op":"fk_pose","q_motor":[0.0,-0.2,0.5,0.5,0.0,0.0]}));
    assert!(xyz(&position).iter().all(|x| x.is_finite()));
    // Index 5, rather than index 6, is this profile's gripper.
    for _ in 0..20 {
        let result = ok(json!({"op":"step_guards","dt_s":0.1,"torqued":true,
            "q_cmd":[0.0,0.0,0.0,0.0,0.0,10.0],"q_meas":[0.0,0.0,0.0,0.0,0.0,0.0],
            "torques_nm":[0.0,0.0,0.0,0.0,0.0,0.0],"collision_enabled":false}));
        assert_eq!(result["following_error"], false);
    }
}

#[test]
fn fk_plan_sample_roundtrip_preserves_motor_offset_and_tool_tcp() {
    init();
    let flange = pose(false);
    let offset = [0.03, 0.02, 0.01];
    let envelope =
        ok(json!({"op":"set_tool_envelope","tcp_offset":offset,"extra_check_points_end_m":[]}));
    let same =
        ok(json!({"op":"set_tool_envelope","tcp_offset":offset,"extra_check_points_end_m":[]}));
    assert_eq!(envelope["workspace_revision"], same["workspace_revision"]);
    let tcp = pose(true);
    let rotation: Mat3 = serde_json::from_value(flange["rot_mat"].clone()).unwrap();
    let expected = k::add(&xyz(&flange), &k::mat_vec(&rotation, &offset));
    assert!(k::norm(&k::sub(&xyz(&tcp), &expected)) < 1e-12);
    let mut target = xyz(&tcp);
    target[0] += 0.02;
    let plan = ok(json!({"op":"plan_cartesian","q0_motor":INSPECT,"j7":0.0,
        "goal":{"xyz":target,"mat":tcp["rot_mat"]},"include_tool_tcp":true,"auto_yaw":true}));
    let start = ok(json!({"op":"sample_path","path_id":plan["path_id"],"t_s":0.0}));
    assert_eq!(start["done"], false);
    let start_q: [f32; 7] = serde_json::from_value(start["q_motor"].clone()).unwrap();
    for j in 0..6 {
        assert!((f64::from(start_q[j]) - INSPECT[j]).abs() < 1e-6);
    }
    let duration = plan["duration_s"].as_f64().unwrap();
    let middle = ok(json!({"op":"sample_path","path_id":plan["path_id"],"t_s":duration/2.0}));
    assert!((middle["progress"].as_f64().unwrap() - 0.5).abs() < 1e-12);
    let last = ok(json!({"op":"sample_path","path_id":plan["path_id"],"t_s":duration}));
    assert_eq!(last["done"], true);
    assert_eq!(last["progress"], 1.0);
    let q: [f32; 7] = serde_json::from_value(last["q_motor"].clone()).unwrap();
    let q6: [f64; 6] = std::array::from_fn(|j| f64::from(q[j]));
    let reached = ok(json!({"op":"fk_pose","q_motor":q6,"include_tool_tcp":true}));
    assert!(
        k::norm(&k::sub(&xyz(&reached), &target)) < 1e-3,
        "{reached} target={target:?}"
    );
    let reached_flange = ok(json!({"op":"fk_pose","q_motor":q6}));
    assert!(k::norm(&k::sub(&xyz(&reached_flange), &target)) > 0.03);
}

#[test]
fn carried_pcb_corner_enters_divider_wall() {
    init();
    let start = pose(false);
    let mut target = xyz(&start);
    target[0] += 0.03;
    let r: Mat3 = serde_json::from_value(start["rot_mat"].clone()).unwrap();
    let corner = [0.0f32, 0.20, 0.0];
    let center = k::add(&target, &k::mat_vec(&r, &corner.map(f64::from)));
    let min = center.map(|v| (v - 0.004) as f32);
    let max = center.map(|v| (v + 0.004) as f32);
    ok(json!({"op":"set_keepout","boxes":[{"name":"divider_wall","min_m":min,"max_m":max}]}));
    let bare = plan_to(target, false);
    assert_eq!(bare["ok"], true, "bare gripper must clear the wall: {bare}");
    ok(
        json!({"op":"set_tool_envelope","tcp_offset":[0.0,0.0,0.0],"extra_check_points_end_m":[corner]}),
    );
    let carrying = plan_to(target, false);
    assert_code(carrying.clone(), "WORKSPACE_VIOLATION");
    assert!(carrying["message"]
        .as_str()
        .unwrap()
        .contains("divider_wall"));
    ok(
        json!({"op":"set_tool_envelope","tcp_offset":[0.0,0.0,0.0],"extra_check_points_end_m":[]}),
    );
    assert_eq!(plan_to(target, false)["ok"], true);
}

#[test]
fn planning_reports_unreachable_floor_keepout_and_speed_errors() {
    init();
    let start = xyz(&pose(false));
    let unreachable = [start[0] + 0.5, start[1], start[2]];
    assert_code(plan_to(unreachable, false), "IK_UNREACHABLE");
    let floor = plan_to([start[0], start[1], -0.02], false);
    assert_code(floor.clone(), "WORKSPACE_VIOLATION");
    assert!(floor["message"].as_str().unwrap().contains("floor"));
    assert_code(
        call(json!({"op":"plan_cartesian","q0_motor":INSPECT,"j7":0.0,
        "goal":{"xyz":start},"speed_mps":0.151})),
        "INVALID_COMMAND",
    );
    assert_code(
        call(json!({"op":"plan_cartesian","q0_motor":INSPECT,"j7":0.0,
        "goal":{"xyz":start},"speed_mps":0.1,"speed_scale":2.0})),
        "INVALID_COMMAND",
    );
    let center = [start[0] + 0.025, start[1], start[2]];
    ok(json!({"op":"set_keepout","boxes":[{"name":"divider_wall",
        "min_m":center.map(|x| x-0.004),"max_m":center.map(|x| x+0.004)}]}));
    let wall = plan_to([start[0] + 0.05, start[1], start[2]], false);
    assert_code(wall.clone(), "WORKSPACE_VIOLATION");
    assert!(wall["message"].as_str().unwrap().contains("divider_wall"));
}

#[test]
fn keepout_union_revision_and_stale_paths() {
    let mut config = ArmConfig::rebot_dm();
    config
        .workspace
        .as_mut()
        .unwrap()
        .keepout_boxes
        .push(KeepoutBox {
            name: "profile_box".into(),
            min_m: [-0.59, -0.59, 0.01],
            max_m: [-0.58, -0.58, 0.02],
        });
    init_config(config);
    let target = xyz(&pose(false));
    let plan = plan_to(target, false);
    assert_eq!(plan["ok"], true, "{plan}");
    let added = ok(json!({"op":"set_keepout","boxes":[{"name":"runtime_box",
        "min_m":[-0.57,-0.57,0.01],"max_m":[-0.56,-0.56,0.02]}]}));
    assert!(
        added["workspace_revision"].as_u64().unwrap()
            > plan["workspace_revision"].as_u64().unwrap()
    );
    assert_eq!(added["effective_boxes"].as_array().unwrap().len(), 2);
    let cleared = ok(json!({"op":"set_keepout","boxes":[]}));
    assert_eq!(cleared["effective_boxes"].as_array().unwrap().len(), 1);
    assert_eq!(cleared["effective_boxes"][0]["name"], "profile_box");
    assert_code(
        call(json!({"op":"sample_path","path_id":plan["path_id"],"t_s":0.0})),
        "PLAN_STALE",
    );
    let fresh = plan_to(target, false);
    assert_eq!(fresh["ok"], true, "{fresh}");
    init();
    assert_code(
        call(json!({"op":"sample_path","path_id":fresh["path_id"],"t_s":0.0})),
        "PLAN_STALE",
    );
}

#[test]
fn guard_simulated_persistence_latches_and_excludes_gripper() {
    let profile = init();
    let dt = profile["profile"]["following_error"]["persistence_ms"]
        .as_f64()
        .unwrap()
        / 1000.0
        / 5.0;
    let mut q_cmd = [0.0f32; 7];
    q_cmd[6] = 10.0;
    let request = |q: [f32; 7], torqued| {
        json!({"op":"step_guards","dt_s":dt,"torqued":torqued,
        "q_cmd":q,"q_meas":[0.0,0.0,0.0,0.0,0.0,0.0,0.0],
        "torques_nm":[0.0,0.0,0.0,0.0,0.0,0.0,0.0],"collision_enabled":false})
    };
    for _ in 0..10 {
        assert_eq!(ok(request(q_cmd, true))["following_error"], false);
    }
    q_cmd[0] = 1.0;
    for _ in 0..10 {
        assert_eq!(ok(request(q_cmd, false))["following_error"], false);
    }
    for _ in 0..4 {
        assert_eq!(ok(request(q_cmd, true))["following_error"], false);
    }
    let fault = ok(request(q_cmd, true));
    assert_eq!(fault["following_error"], true);
    assert_eq!(fault["code"], "FOLLOWING_ERROR");
    assert_eq!(
        ok(request([0.0; 7], true))["following_error"],
        true,
        "fault stays latched"
    );
    ok(json!({"op":"reset_guards"}));
    assert_eq!(ok(request([0.0; 7], true))["following_error"], false);
}

#[test]
fn collision_uses_gravity_residual_resume_and_escalation() {
    let mut config = ArmConfig::rebot_dm();
    let policy = CollisionPolicy {
        enabled: true,
        thresholds_nm: [1.0; 6],
        persist_ticks: 2,
        resume_after_s: 0.2,
        max_auto_resumes: 1,
        ..Default::default()
    };
    config.collision = Some(policy);
    config.torque_guard = None;
    let measured: [f32; 7] =
        std::array::from_fn(|j| if j < 6 { INSPECT[j] as f32 } else { 0.0 });
    let gravity = config.arm_model.gravity_torques(&measured).unwrap();
    let quiet: [f32; 7] = std::array::from_fn(|j| gravity[j]);
    let mut contact = quiet;
    contact[0] += 2.0;
    init_config(config);
    let step = |tau: [f32; 7]| {
        json!({"op":"step_guards","dt_s":0.1,"torqued":true,
        "q_cmd":measured,"q_meas":measured,"torques_nm":tau,"collision_enabled":true})
    };
    for _ in 0..5 {
        assert_eq!(ok(step(quiet))["collision"], false);
    }
    assert_eq!(ok(step(contact))["collision"], false);
    assert_eq!(ok(step(contact))["collision_hold"], true);
    assert_eq!(ok(step(quiet))["collision_hold"], true);
    assert_eq!(ok(step(quiet))["collision_hold"], false);
    ok(step(contact));
    let fault = ok(step(contact));
    assert_eq!(fault["collision_fault"], true);
    assert_eq!(fault["code"], "COLLISION");
    assert_eq!(ok(step(quiet))["collision_fault"], true);
}

#[test]
fn collision_rest_exemption_tracks_proximal_chain_in_wasm() {
    let mut config = ArmConfig::rebot_dm();
    config.collision = Some(CollisionPolicy {
        enabled: true,
        thresholds_nm: [1.0; 6],
        persist_ticks: 3,
        ..Default::default()
    });
    config.torque_guard = None;
    init_config(config.clone());

    // A J1-only move leaves J2/J3 on their stops. Injecting a large J3
    // residual at the changed pose must remain exempt.
    let mut q = [0.0f32; 7];
    q[0] = 0.158;
    let step = |q: [f32; 7]| {
        let gravity = config.arm_model.gravity_torques(&q).unwrap();
        let mut torques: [f32; 7] = std::array::from_fn(|j| gravity[j]);
        torques[2] += 7.0;
        json!({"op":"step_guards","dt_s":0.01,"torqued":true,
            "q_cmd":q,"q_meas":q,"torques_nm":torques,"collision_enabled":true})
    };
    for _ in 0..8 {
        let result = ok(step(q));
        assert_eq!(result["collision_fault"], false);
        assert_eq!(result["collision_hold"], false);
    }

    // Lift J2 while J3 remains at home. Recompute gravity at the changed
    // pose, then verify the configured persistence count exactly.
    q[1] = -0.2;
    for _ in 1..config.collision.unwrap().persist_ticks {
        let result = ok(step(q));
        assert_eq!(result["collision_fault"], false);
        assert_eq!(result["collision_hold"], false);
    }
    let tripped = ok(step(q));
    assert_eq!(tripped["collision_fault"], false, "{tripped}");
    assert_eq!(tripped["collision_hold"], true, "{tripped}");
    assert_eq!(tripped["collision"], true, "{tripped}");
}

#[test]
fn compose_pcb_scene_and_suction_without_io() {
    let result = ok(
        json!({"op":"compose_mjcf", "base_xml":crate::mjcf_compose::FALLBACK_BASE_XML,
        "scene_world_xml":crate::mjcf_compose::PRESET_PCB_SUCTION_XML,"tool_preset":"suction"}),
    );
    let xml = result["xml"].as_str().unwrap();
    let doc = roxmltree::Document::parse(xml).unwrap();
    assert!(doc
        .descendants()
        .any(|n| n.attribute("name") == Some("divider_wall")));
    assert!(doc
        .descendants()
        .any(|n| n.attribute("name") == Some("m7_suction")));
    assert!(!doc
        .descendants()
        .any(|n| n.attribute("name") == Some("finger_left")));
    let expected_tool = crate::mjcf_compose::builtin_tool_preset("suction").unwrap();
    let direct = crate::mjcf_compose::compose_mjcf(
        crate::mjcf_compose::FALLBACK_BASE_XML,
        Some(crate::mjcf_compose::PRESET_PCB_SUCTION_XML),
        Some(&expected_tool.0),
        Some(expected_tool.1),
    )
    .unwrap();
    assert_eq!(xml, direct);
}

#[test]
fn invalid_requests_do_not_mutate_state_or_silently_coerce_values() {
    init();
    let original = pose(false);
    assert_code(
        call(json!({"op":"init_profile","robot":"unknown"})),
        "INVALID_COMMAND",
    );
    assert_eq!(pose(false), original);
    assert_code(
        call(json!({"op":"fk_pose","q_motor":["bad",0,0,0,0,0]})),
        "INVALID_COMMAND",
    );
    assert_code(
        call(json!({"op":"fk_pose","q_motor":INSPECT,"include_tool_tcp":"yes"})),
        "INVALID_COMMAND",
    );
    assert_code(
        call(json!({"op":"compose_mjcf","tool_preset":"missing"})),
        "INVALID_COMMAND",
    );
    assert_code(
        call(json!({"op":"compose_mjcf","tool_manifest":{"invalid":true}})),
        "INVALID_COMMAND",
    );
    assert_code(
        call(json!({"op":"set_tool_envelope","tcp_offset":[0.2,0.0,0.0],
        "extra_check_points_end_m":(0..30).map(|i| [0.0,0.3,i as f32 * 0.01]).collect::<Vec<_>>()})),
        "INVALID_COMMAND",
    );
    assert_eq!(pose(true), original, "invalid envelope must not update TCP");
    let target = xyz(&original);
    assert_code(
        call(json!({"op":"plan_cartesian","q0_motor":INSPECT,"j7":0.0,
        "goal":{"xyz":target,"mat":[[1,0,0],[0,2,0],[0,0,1]]}})),
        "INVALID_COMMAND",
    );
    let plan = plan_to(target, false);
    assert_code(
        call(json!({"op":"sample_path","path_id":plan["path_id"],"t_s":-1})),
        "INVALID_COMMAND",
    );
}
#[test]
fn custom_envelope_baseline_and_failed_keepout_are_atomic() {
    let mut config = ArmConfig::rebot_dm();
    let base = vec![[0.01, 0.02, 0.03]];
    config.workspace.as_mut().unwrap().check_points_end_m = base.clone();
    config.workspace.as_mut().unwrap().keepout_boxes = (0..16)
        .map(|i| KeepoutBox {
            name: format!("profile_{i}"),
            min_m: [-0.59, -0.59, 0.01],
            max_m: [-0.58, -0.58, 0.02],
        })
        .collect();
    init_config(config);
    let before = ENGINE.with(|e| e.borrow().workspace_revision);
    assert_code(
        call(json!({"op":"set_keepout","boxes":[{"name":"one_too_many",
        "min_m":[-0.57,-0.57,0.01],"max_m":[-0.56,-0.56,0.02]}]})),
        "INVALID_COMMAND",
    );
    ENGINE.with(|e| {
        let engine = e.borrow();
        assert_eq!(engine.workspace_revision, before);
        assert_eq!(
            engine
                .config
                .workspace
                .as_ref()
                .unwrap()
                .keepout_boxes
                .len(),
            16
        );
    });
    ok(json!({"op":"set_tool_envelope","tcp_offset":[0.03,0.0,0.0],
        "extra_check_points_end_m":[[0.02,0.03,0.04]]}));
    ENGINE.with(|e| {
        let engine = e.borrow();
        let points = &engine.config.workspace.as_ref().unwrap().check_points_end_m;
        assert_eq!(points, &vec![base[0], [0.03, 0.0, 0.0], [0.02, 0.03, 0.04]]);
    });
    ok(
        json!({"op":"set_tool_envelope","tcp_offset":[0.0,0.0,0.0],"extra_check_points_end_m":[]}),
    );
    ENGINE.with(|e| {
        assert_eq!(
            e.borrow()
                .config
                .workspace
                .as_ref()
                .unwrap()
                .check_points_end_m,
            base
        )
    });
}

#[test]
fn bounded_path_cache_evicts_old_ids_and_tool_changes_invalidate() {
    init();
    let target = xyz(&pose(false));
    let oldest = plan_to(target, false);
    assert_eq!(oldest["ok"], true);
    for _ in 0..MAX_PATHS {
        assert_eq!(plan_to(target, false)["ok"], true);
    }
    ENGINE.with(|e| assert_eq!(e.borrow().paths.len(), MAX_PATHS));
    assert_code(
        call(json!({"op":"sample_path","path_id":oldest["path_id"],"t_s":0.0})),
        "PLAN_STALE",
    );
    let newest = plan_to(target, false);
    ok(
        json!({"op":"set_tool_envelope","tcp_offset":[0.01,0.0,0.0],"extra_check_points_end_m":[]}),
    );
    assert_code(
        call(json!({"op":"sample_path","path_id":newest["path_id"],"t_s":0.0})),
        "PLAN_STALE",
    );
}

#[test]
fn torque_hold_uses_measured_release_and_simulated_persistence() {
    let mut config = ArmConfig::rebot_dm();
    config.torque_guard = Some(crate::torque_guard::TorqueGuardPolicy {
        enabled: true,
        ratio: 0.85,
        persist_ms: 100,
        joints: [true; 6],
    });
    let threshold = config.torque_guard.unwrap().thresholds(&config)[0].unwrap();
    init_config(config);
    let step = |q: f32, torque: f32, torqued: bool| {
        json!({"op":"step_guards","dt_s":0.05,"torqued":torqued,
        "q_cmd":[q,0.0,0.0,0.0,0.0,0.0,0.0],"q_meas":[q,0.0,0.0,0.0,0.0,0.0,0.0],
        "torques_nm":[torque,0.0,0.0,0.0,0.0,0.0,0.0],"collision_enabled":false})
    };
    assert_eq!(ok(step(0.0, threshold, true))["torque_hold"], false);
    assert_eq!(ok(step(0.0, threshold, true))["torque_hold"], true);
    assert_eq!(ok(step(0.0, 0.0, true))["torque_hold"], true);
    assert_eq!(ok(step(0.1, 0.0, true))["torque_hold"], false);
    assert_eq!(ok(step(0.1, threshold, false))["torque_hold"], false);
}

#[cfg(not(target_arch = "wasm32"))]
#[test]
fn native_plan_input_parity_includes_profile_speed_and_power_caps() {
    let mut config = ArmConfig::rebot_dm();
    config.planned_max_velocity = Some(0.2);
    config.speed_cap = Some(crate::model::SpeedCap {
        linear_mps: Some(0.02),
        angular_rps: Some(0.2),
        joint_velocity_scale: Some(0.5),
    });
    init_config(config.clone());
    let mut native = crate::supervisor::SupervisorInner::new(config);
    native.lease_enabled = false;
    let stamp = native.current_admission_stamp();
    let admitted = native.check_admission(stamp).unwrap();
    crate::supervisor::SupervisorInner::enable_torque(admitted).unwrap();
    let positions: Vec<f32> = INSPECT.into_iter().map(|v| v as f32).chain([0.0]).collect();
    native.commanded_positions = positions.clone();
    native.measured_positions = positions.clone();
    native.target_positions = positions;
    let input = native.plan_input().unwrap();
    let mut goal = input.arm.fk(&input.q0);
    goal.p[0] += 0.02;
    let path = motion::plan_cartesian_ex(&input, goal, Speed::default(), false).unwrap();
    // Use the same f32 observation promoted to f64 as the native snapshot.
    let response = ok(
        json!({"op":"plan_cartesian","q0_motor":input.q0,"j7":input.j7,
        "goal":{"xyz":goal.p,"mat":goal.r}}),
    );
    assert!((response["duration_s"].as_f64().unwrap() - path.duration).abs() < 1e-9);
    assert_eq!(response["power_scale"], path.power_scale);
    let last: [f32; 7] = serde_json::from_value(response["last_q"].clone()).unwrap();
    assert_eq!(last, path.last());
}

#[test]
fn four_layer_envelope_and_tcp_only_floor_and_payload_lifecycle() {
    // Start with permanent tool envelope points + nonzero tcp_offset via apply_tool_overlay.
    let base_cfg = ArmConfig::rebot_dm();
    let base_count = base_cfg.workspace.as_ref().unwrap().check_points_end_m.len();
    let pack: crate::tool::ToolPackConfig = serde_json::from_value(json!({
        "id": "perm_tool",
        "kind": "gripper",
        "robots": ["b601dm"],
        "tcp_offset": [0.05, 0.0, 0.0],
        "armd": {
            "extra_check_points_end_m": [[0.02, 0.04, 0.01]]
        }
    }))
    .unwrap();
    let config = crate::tool::apply_tool_overlay(&base_cfg, &pack).unwrap();
    assert_eq!(
        config.workspace.as_ref().unwrap().check_points_end_m.len(),
        base_count + 2
    );
    init_config(config);

    // Attach a transient payload, then detach it (`extra_check_points_end_m: []`);
    // permanent tool check points AND tcp_offset must remain intact!
    let payload_pt = [0.0, 0.15, 0.0];
    let attached = ok(json!({
        "op": "set_tool_envelope",
        "extra_check_points_end_m": [payload_pt]
    }));
    assert_eq!(attached["ok"], true);
    ENGINE.with(|e| {
        let eng = e.borrow();
        assert_eq!(eng.config.tcp_offset, [0.05, 0.0, 0.0]);
        assert_eq!(
            eng.config.permanent_tool_check_points_end_m,
            vec![[0.02, 0.04, 0.01]]
        );
        assert_eq!(eng.config.transient_payload_check_points_end_m, vec![payload_pt]);
        assert_eq!(
            eng.config.workspace.as_ref().unwrap().check_points_end_m.len(),
            base_count + 3
        );
    });
    let detached = ok(json!({
        "op": "set_tool_envelope",
        "extra_check_points_end_m": []
    }));
    assert_eq!(detached["ok"], true);
    ENGINE.with(|e| {
        let eng = e.borrow();
        assert_eq!(eng.config.tcp_offset, [0.05, 0.0, 0.0]);
        assert_eq!(
            eng.config.permanent_tool_check_points_end_m,
            vec![[0.02, 0.04, 0.01]]
        );
        assert!(eng.config.transient_payload_check_points_end_m.is_empty());
        assert_eq!(
            eng.config.workspace.as_ref().unwrap().check_points_end_m.len(),
            base_count + 2
        );
    });

    // TCP-offset-only floor rejection: bare base check_points clear floor_z, while
    // tcp_offset extending downward breaks floor_z even with extra_check_points_end_m = [].
    let mut bare_cfg = ArmConfig::rebot_dm();
    // Keep only origin in base check points so ONLY tcp_offset extends downward.
    bare_cfg.workspace.as_mut().unwrap().check_points_end_m = vec![[0.0, 0.0, 0.0]];
    bare_cfg.base_check_points_end_m = vec![[0.0, 0.0, 0.0]];
    let end_pose = bare_cfg.arm_model.fk(&INSPECT);
    // Set floor_z just 1 cm below end_link, while tcp_offset puts TCP 3 cm below end_link.
    let r = end_pose.r;
    let down_in_end = k::mat_vec(&k::transpose(&r), &[0.0, 0.0, -0.04]);
    bare_cfg.workspace.as_mut().unwrap().floor_z_m = (end_pose.p[2] - 0.01) as f32;
    bare_cfg.tcp_offset = down_in_end;
    bare_cfg.rebuild_effective_check_points().unwrap();
    let robot_id = bare_cfg
        .profile_id
        .as_deref()
        .and_then(crate::tool::normalize_robot_id)
        .unwrap_or("unknown");
    let (max_w, grasp_h) = crate::tool::baseline_grasp_limits(&bare_cfg);
    bare_cfg.active_tool = crate::tool::ActiveToolInfo {
        schema_version: 1,
        id: "tcp_only_test".into(),
        is_stock: false,
        kind: "gripper".into(),
        tcp_offset_m: bare_cfg.tcp_offset,
        config_digest: crate::tool::compute_tool_config_digest(
            robot_id,
            "tcp_only_test",
            "gripper",
            bare_cfg.tcp_offset,
            &bare_cfg.permanent_tool_check_points_end_m,
            bare_cfg.physical_contact_end_m,
            bare_cfg.contact_opening_m,
            None,
            bare_cfg.gripper_policy.as_ref(),
            max_w,
            grasp_h,
            None,
        ),
        pack_digest: None,
        commissioning_required: false,
    };
    init_config(bare_cfg);

    let tcp_start = pose(true);
    let mut target = xyz(&tcp_start);
    target[0] += 0.01;
    let rej = plan_to(target, true);
    assert_code(rej.clone(), "WORKSPACE_VIOLATION");
    assert!(rej["message"].as_str().unwrap().contains("floor"), "{rej}");
}

#[test]
fn resolve_tool_config_returns_canonical_digest_and_rejects_omitted_tcp_offset() {
    let res = ok(json!({
        "op": "resolve_tool_config",
        "robot_id": "b601dm",
        "manifest": {
            "id": "soft_finray_gripper",
            "kind": "gripper",
            "robots": ["b601dm"],
            "tcp_offset": [0.0288, 0.0, 0.0],
            "armd": {
                "extra_check_points_end_m": [
                    [0.032,  0.082,  0.022],
                    [0.032,  0.082, -0.022],
                    [0.032, -0.082,  0.022],
                    [0.032, -0.082, -0.022],
                    [0.032,  0.000,  0.022],
                    [0.032,  0.000, -0.022],
                    [0.000,  0.082,  0.022],
                    [0.000,  0.082, -0.022],
                    [0.000, -0.082,  0.022],
                    [0.000, -0.082, -0.022]
                ],
                "physical_contact_end_m": [0.0288, 0.0, 0.0],
                "contact_opening_m": 0.0036,
                "dynamics": { "mass_delta_kg": 0.035, "com_moment_delta_nm": 0.018 },
                "gripper_policy": {
                    "jaw_opening_nominal": [[-5.7, 0.0886], [0.0, 0.0036]],
                    "holding_gap_rad": 0.30,
                    "holding_torque_nm": 0.0667,
                    "contact_torque_nm": 0.6,
                    "squeeze_rad": 0.15,
                    "max_close_torque_nm": 1.0
                },
                "grasp": { "max_grasp_width_m": 0.075, "grasp_height_m": 0.015, "edge_to_low_m": null }
            }
        }
    }));
    assert_eq!(res["id"], "soft_finray_gripper");
    assert_eq!(res["robot_id"], "b601dm");
    assert_eq!(res["is_stock"], false);
    assert_eq!(res["kind"], "gripper");
    assert_eq!(res["tcp_offset_m"], json!([0.0288, 0.0, 0.0]));
    assert_eq!(
        res["config_digest"],
        "v1:377d453f74a2016a65bd15dfd2a471fc3c6afe9d3cf9c8f0c494fea024d14360"
    );
    assert!(res["canonical_json"].as_str().unwrap().contains("\"tool_id\":\"soft_finray_gripper\""));

    let stock_so101 = ok(json!({
        "op": "resolve_tool_config",
        "robot_id": "so101",
        "manifest": {"id": "default", "kind": "gripper"}
    }));
    assert_eq!(stock_so101["is_stock"], true);
    assert_eq!(
        stock_so101["config_digest"],
        "v1:4a99263dd305f5bf7e7f0f6a96dc2802b6be9b4255e26b88fcbd53f3112c0ef0"
    );

    let missing_tcp = call(json!({
        "op": "resolve_tool_config",
        "robot_id": "b601dm",
        "manifest": {"id": "no_tcp", "kind": "gripper", "robots": ["b601dm"]}
    }));
    assert_code(missing_tcp.clone(), "INVALID_COMMAND");
    assert!(missing_tcp["message"].as_str().unwrap().contains("tcp_offset"));

    // R2 M3: ComposeMjcf with non-stock manifest + explicit tcp_offset + omitted/whitespace tool_xml
    // still updates base <site name="tcp"> and fails closed when <site name="tcp"> is missing.
    for tool_xml_field in [json!(null), json!(""), json!("   ")] {
        let mut req = json!({
            "op": "compose_mjcf",
            "tool_manifest": {
                "id": "offset_only_tool",
                "kind": "gripper",
                "robots": ["b601dm"],
                "tcp_offset": [0.025, 0.0, 0.0]
            }
        });
        if !tool_xml_field.is_null() {
            req["tool_xml"] = tool_xml_field;
        }
        let out = ok(req);
        let xml = out["xml"].as_str().unwrap();
        let doc = roxmltree::Document::parse(xml).unwrap();
        let tcp_site = doc
            .descendants()
            .find(|n| n.is_element() && n.tag_name().name() == "site" && n.attribute("name") == Some("tcp"))
            .unwrap();
        assert_eq!(tcp_site.attribute("pos"), Some("0.025 0 0"));
    }
    let no_tcp_err = call(json!({
        "op": "compose_mjcf",
        "base_xml": "<mujoco><worldbody><body name=\"end_link\"/></worldbody></mujoco>",
        "tool_manifest": {
            "id": "offset_only_tool",
            "kind": "gripper",
            "robots": ["b601dm"],
            "tcp_offset": [0.025, 0.0, 0.0]
        },
        "tool_xml": ""
    }));
    assert_code(no_tcp_err, "INVALID_COMMAND");

    // R7 M10: switching from stock -> custom_envelope with permanent_tool_check_points_end_m requires explicit tcp_offset,
    // while updating transient payload when already non-stock allows omitting tcp_offset.
    init_config(crate::model::ArmConfig::rebot_dm());
    let err_missing_tcp = call(json!({
        "op": "set_tool_envelope",
        "permanent_tool_check_points_end_m": [[0.03, 0.0, 0.0]]
    }));
    assert_code(err_missing_tcp, "INVALID_COMMAND");

    let _ = ok(json!({
        "op": "set_tool_envelope",
        "tcp_offset": [0.0, 0.0, 0.0],
        "permanent_tool_check_points_end_m": [[0.03, 0.0, 0.0]]
    }));

    let _ = ok(json!({
        "op": "set_tool_envelope",
        "transient_payload_check_points_end_m": [[0.04, 0.0, 0.0]]
    }));
}
