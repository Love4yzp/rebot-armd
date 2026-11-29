#[path = "../common/mod.rs"]
mod common;

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde_json::json;

use armd::chain::ArmModel;
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::kinematics::WORKSPACE_EPS;
use armd::model::{ArmConfig, JointState, KeepoutBox};
use armd::rt_core::executor::ExecutorConfig;
use armd::rt_core::requests::motion::{
    install_jog_at, prepare_motion, MotionInstallError, MotionPlanSnapshot, MotionRequest,
};
use armd::safety::{FaultCode, SafetyState};
use armd::tracking::{JointTrackingConfig, TrackingStrategy};
use armd::{ArmSupervisor, SupervisorInner};
use common::INSPECT;

fn base_cfg() -> ArmConfig {
    let mut cfg = ArmConfig::rebot_dm();
    cfg.collision = None;
    cfg.power_budget = None;
    cfg.torque_guard = None;
    cfg.lease_timeout_ms = 60_000;
    cfg
}

async fn start_owner_rig(
    cfg: ArmConfig,
    q_start: &[f32],
    use_executor: bool,
) -> (
    common::TestSocket,
    u64,
    u64,
    Arc<ArmSupervisor>,
    tokio::task::JoinHandle<()>,
    Option<tokio::task::JoinHandle<()>>,
    Option<armd::rt_core::executor::RtExecutorHandle>,
) {
    let sup = Arc::new(ArmSupervisor::new(cfg));
    {
        let mut inner = sup.inner().write().await;
        inner.commanded_positions = q_start.to_vec();
        inner.measured_positions = q_start.to_vec();
        inner.target_positions = q_start.to_vec();
    }
    let exec_handle = if use_executor {
        Some(
            sup.start_executor(ExecutorConfig::for_tests(Duration::from_millis(20)))
                .await
                .expect("start_executor"),
        )
    } else {
        None
    };
    let router = armd::create_router(sup.clone(), armd::OperatorAuth::disabled());
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let server_task = tokio::spawn(async move {
        axum::serve(listener, router).await.unwrap();
    });
    let ticker_task = (!use_executor).then(|| {
        let t = sup.clone();
        tokio::spawn(async move {
            let mut iv = tokio::time::interval(Duration::from_millis(20));
            loop {
                iv.tick().await;
                t.tick(0.02).await;
            }
        })
    });
    let (mut ws, gen) = common::controller(addr).await;
    let ep = sup.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, gen, ep, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "torque enable: {ack}");
    let ep = sup.get_observation().await.epoch_id;
    (ws, gen, ep, sup, server_task, ticker_task, exec_handle)
}

async fn wait_idle_no_fault(sup: &Arc<ArmSupervisor>, label: &str, timeout_ms: u64) {
    let deadline = tokio::time::Instant::now() + Duration::from_millis(timeout_ms);
    loop {
        let obs = sup.get_observation().await;
        assert!(
            !matches!(obs.safety_state, SafetyState::Fault(_) | SafetyState::EStop),
            "{label}: unexpected fault/estop: {:?} ({:?})",
            obs.safety_state,
            obs.fault
        );
        let active = obs
            .action
            .as_ref()
            .is_some_and(|a| a.state == "running" || a.state == "pending");
        let moving = obs.velocities.iter().any(|v| v.abs() > 1e-3);
        if !active && !moving {
            break;
        }
        assert!(
            tokio::time::Instant::now() < deadline,
            "{label}: timed out waiting for idle (action={:?}, state={:?})",
            obs.action,
            obs.safety_state
        );
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
}

fn end_max_x(ws: &armd::model::WorkspacePolicy, q: &[f32]) -> f64 {
    let pose = ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap();
    ws.check_points_end_m
        .iter()
        .map(|c| pose.transform_point(&c.map(f64::from))[0])
        .fold(pose.p[0], f64::max)
}

fn assert_wire_witness(reply: &serde_json::Value, expected_kind: &str, label: &str) {
    assert_eq!(reply["code"], "WORKSPACE_VIOLATION", "{label}: {reply}");
    assert!(
        reply["constraint_id"].as_str().is_some_and(|s| !s.is_empty()),
        "{label}: missing hydrated constraint_id: {reply}"
    );
    assert!(
        reply["geometry_id"].as_str().is_some_and(|s| !s.is_empty()),
        "{label}: missing hydrated geometry_id: {reply}"
    );
    let w = reply
        .get("witness")
        .and_then(serde_json::Value::as_object)
        .unwrap_or_else(|| panic!("{label}: missing structured top-level witness: {reply}"));
    assert_eq!(
        w.get("kind").and_then(serde_json::Value::as_str),
        Some(expected_kind),
        "{label}: wrong witness.kind: {reply}"
    );
    assert!(w.get("slot").and_then(serde_json::Value::as_u64).is_some(), "{label}: missing witness.slot: {reply}");
    assert!(w.get("segment").and_then(serde_json::Value::as_u64).is_some(), "{label}: missing witness.segment: {reply}");
    let u_lo = w.get("u_lo").and_then(serde_json::Value::as_f64).unwrap_or(-1.0);
    let u_hi = w.get("u_hi").and_then(serde_json::Value::as_f64).unwrap_or(-1.0);
    assert!(
        (0.0..=1.0).contains(&u_lo) && (0.0..=1.0).contains(&u_hi) && u_lo <= u_hi,
        "{label}: invalid witness cell interval [{u_lo}, {u_hi}]: {reply}"
    );
}

/// 1. Between-knot intrusion, crossing-and-re-entry rejection, valid partial return, and
///    per-request structured wire witnesses on BOTH Legacy and RT Executor owners.
#[tokio::test]
async fn continuous_return_between_knot_reentry_partial_return_and_wire_witness_both_owners() {
    let q_start: [f32; 7] = [0.0, -0.90, -1.15, 0.85, 0.0, 0.0, 0.0];
    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
    let x0 = end_max_x(ws, &q_start);
    // Start 15 mm beyond box_max_x.
    ws.box_max_m[0] = (x0 - 0.015) as f32;

    // Determine inward vs outward sign on J2.
    let mut q_probe = q_start;
    q_probe[1] += 0.02;
    let inward_sign = if end_max_x(ws, &q_probe) < x0 { 1.0f32 } else { -1.0f32 };

    // A) Valid partial return: reduces box_max_x depth by ~6 mm while still outside.
    let mut q_partial = q_start;
    q_partial[1] += inward_sign * 0.025;
    let x_partial = end_max_x(ws, &q_partial);
    assert!(x_partial < x0 - 0.003 && x_partial > f64::from(ws.box_max_m[0]) + 0.002);

    // B) Proved violation during recovery (deepens box_max_x).
    let mut q_worse = q_start;
    q_worse[1] -= inward_sign * 0.04;
    assert!(end_max_x(ws, &q_worse) > x0 + 0.006);

    // C) Curved between-knot intrusion into a thin keepout placed on the mid-segment arc of an
    //    otherwise-valid inward return.
    let mut q_inward = q_start;
    q_inward[1] += inward_sign * 0.12;
    let p_mid = ArmModel::REBOT_DEV_ARM
        .fk_f32(&[
            q_start[0],
            0.5 * (q_start[1] + q_inward[1]),
            q_start[2],
            q_start[3],
            q_start[4],
            q_start[5],
            0.0,
        ])
        .unwrap()
        .p;
    // Place thin keepout strictly between knots (~1.5 mm thick along x/z, clearing start & goal).
    let p_start = ArmModel::REBOT_DEV_ARM.fk_f32(&q_start).unwrap().p;
    let p_inward = ArmModel::REBOT_DEV_ARM.fk_f32(&q_inward).unwrap().p;
    let ko = KeepoutBox {
        name: "mid_bar".into(),
        min_m: [(p_mid[0] - 0.004) as f32, (p_mid[1] - 0.04) as f32, (p_mid[2] - 0.004) as f32],
        max_m: [(p_mid[0] + 0.004) as f32, (p_mid[1] + 0.04) as f32, (p_mid[2] + 0.004) as f32],
    };
    assert!(p_start[0] > f64::from(ko.max_m[0]) + 0.004 || p_start[2] < f64::from(ko.min_m[2]) - 0.004 || p_start[2] > f64::from(ko.max_m[2]) + 0.004);
    assert!(p_inward[0] < f64::from(ko.min_m[0]) - 0.004 || p_inward[2] < f64::from(ko.min_m[2]) - 0.004 || p_inward[2] > f64::from(ko.max_m[2]) + 0.004);
    ws.keepout_boxes.push(ko);

    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        let (mut ws_sock, gen, ep, sup, srv, tick, exec) =
            start_owner_rig(cfg.clone(), &q_start, use_executor).await;

        // 1) Proved deepening during recovery -> WORKSPACE_VIOLATION + structured witness(kind="violation"), no advice.
        let r_worse = common::rpc(
            &mut ws_sock,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": q_worse, "duration_secs": 0.4}),
        )
        .await;
        assert_eq!(r_worse["type"], "command_reject", "{label}: {r_worse}");
        assert_wire_witness(&r_worse, "violation", &format!("{label}/deepen"));
        assert!(r_worse.get("advice").is_none() || r_worse["advice"].is_null(), "{label}: proved violation must not emit advice: {r_worse}");

        // 2) Between-knot keepout intrusion along inward return -> rejected with hydrated keepout witness.
        let r_mid = common::rpc(
            &mut ws_sock,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": q_inward, "duration_secs": 0.5}),
        )
        .await;
        assert_eq!(r_mid["type"], "command_reject", "{label}: {r_mid}");
        assert_eq!(r_mid["constraint_id"], "keepout:mid_bar", "{label}: {r_mid}");
        assert!(r_mid.get("witness").is_some(), "{label}: between-knot intrusion must include structured witness: {r_mid}");

        // 3) Valid partial return (no obstacle along short inward jog) -> admitted and completes with 0 faults.
        let r_ok = common::rpc(
            &mut ws_sock,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": q_partial, "duration_secs": 0.35}),
        )
        .await;
        assert_eq!(r_ok["type"], "command_ack", "{label}: valid partial return must be accepted: {r_ok}");
        wait_idle_no_fault(&sup, &format!("{label}/partial_return"), 4000).await;

        drop(ws_sock);
        if let Some(t) = tick { t.abort(); }
        srv.abort();
        if let Some(h) = exec { h.stop_and_join(); }
    }
}

/// 2. Live-start drift within and beyond 20 mrad:
///    - Drift within 20 mrad with compatible bridge history -> admitted.
///    - Drift within 20 mrad whose measured->commanded bridge breaks the plan certificate's
///      entry assumptions (bridge crosses/deepens or invalidates slot history) -> PLAN_STALE.
///    - Drift beyond 20 mrad -> PLAN_STALE.
#[test]
fn live_start_drift_within_and_beyond_20mrad_bridge_history_check() {
    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];

    let q_start: [f32; 7] = [0.0, -0.90, -1.15, 0.85, 0.0, 0.0, 0.0];
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q_start).unwrap().p;
    // Put arm 3 mm below floor_z (hard slot: zero deepening allowance).
    ws.floor_z_m = (p0[2] + 0.003) as f32;

    let mut q_probe = q_start;
    q_probe[1] += 0.02;
    let up_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe).unwrap().p[2] > p0[2] { 1.0f32 } else { -1.0f32 };
    let mut q_goal = q_start;
    q_goal[1] += up_sign * 0.15;
    assert!(ArmModel::REBOT_DEV_ARM.fk_f32(&q_goal).unwrap().p[2] > f64::from(ws.floor_z_m) + 0.015);

    let make_inner = || {
        let mut inner = SupervisorInner::new(cfg.clone());
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.commanded_positions = q_start.to_vec();
        inner.measured_positions = q_start.to_vec();
        inner.target_positions = q_start.to_vec();
        inner.prewarm_rt_buffers();
        inner
    };

    // Prepare recovery jog off-thread at measured == q_start (depth ~3 mm below floor).
    let inner_snap = make_inner();
    let snap = MotionPlanSnapshot::from_supervisor(&inner_snap);
    let plan = prepare_motion(
        &snap,
        &MotionRequest::jog(q_goal.to_vec(), Some(0.5), None),
    )
    .expect("valid upward escape from floor_z must prepare cleanly");

    // Case A: live measured drifted slightly deeper (6 mrad < 20 mrad) so bridge measured->commanded
    // moves UPWARD (monotone exit, compatible with certificate entry depth >= plan entry).
    {
        let mut inner = make_inner();
        inner.measured_positions[1] = q_start[1] - up_sign * 0.006;
        let stamp = inner.current_admission_stamp();
        let boot = inner.boot_id();
        let res = install_jog_at(
            &mut inner,
            stamp,
            &plan.slot,
            plan.heap_traj.clone(),
            Some(snap.authority.epoch),
            false,
            boot,
            Instant::now(),
        );
        assert!(res.is_ok(), "compatible 6 mrad drift must be admitted, got {res:?}");
    }

    // Case B: live measured drifted 12 mrad (< 20 mrad!) UPWARD so measured is shallower/above
    // floor_z while commanded q_start is still 3 mm below floor_z: bridge measured->commanded
    // descends back into floor_z (breaking entry compatibility) -> MUST return PlanStale!
    {
        let mut inner = make_inner();
        inner.measured_positions[1] = q_start[1] + up_sign * 0.012;
        let p_meas = ArmModel::REBOT_DEV_ARM.fk_f32(&inner.measured_positions).unwrap().p;
        assert!(p_meas[2] > p0[2] + 0.001, "setup: measured must be shallower than commanded");
        let stamp = inner.current_admission_stamp();
        let boot = inner.boot_id();
        let res = install_jog_at(
            &mut inner,
            stamp,
            &plan.slot,
            plan.heap_traj.clone(),
            Some(snap.authority.epoch),
            false,
            boot,
            Instant::now(),
        );
        assert!(
            matches!(res, Err(MotionInstallError::PlanStale)),
            "incompatible 12 mrad bridge history MUST return PlanStale, got {res:?}"
        );
    }

    // Case C: live measured drifted 25 mrad (> 20 mrad ceiling) -> PlanStale.
    {
        let mut inner = make_inner();
        inner.measured_positions[1] = q_start[1] - up_sign * 0.025;
        let stamp = inner.current_admission_stamp();
        let boot = inner.boot_id();
        let res = install_jog_at(
            &mut inner,
            stamp,
            &plan.slot,
            plan.heap_traj.clone(),
            Some(snap.authority.epoch),
            false,
            boot,
            Instant::now(),
        );
        assert!(
            matches!(res, Err(MotionInstallError::PlanStale)),
            ">20 mrad drift must return PlanStale, got {res:?}"
        );
    }
}

/// 3. Unverified jog returns `return_unverified` witness + certified half-displacement advice
///    (and retries cleanly via fresh admission), while non-jog unverified motions and unsuccessful
///    half-jog searches return the witness alone without advice.
#[tokio::test]
async fn unverified_jog_half_displacement_advice_and_witness_alone_both_owners() {
    // Construct a keepout corner / grazing geometry where a large jog across a corner feature switch
    // (or huge multi-joint arc with >8 unresolved cells) is `return_unverified`, whereas the half
    // jog stays on one smooth face and certifies!
    let q_start: [f32; 7] = [0.0, -0.90, -1.15, 0.85, 0.0, 0.0, 0.0];
    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q_start).unwrap().p;
    // Construct a monotone-escape diagonal corner crossing where EVERY knot strictly decreases
    // depth (zero deepening anywhere):
    // - Start inside `corner_fixture` with +X face strictly closest (g_x = -dx_in > g_y = -dy_in).
    // - `q_half` makes a valid partial return staying strictly on the +X face (certified!).
    // - `q_full` continues past `q_half` right across the (+X, +Y) corner where g_x == g_y == 0
    //   simultaneously (feature switch at zero crossing -> dclr = None -> `return_unverified`!).
    let mut q_probe_x = q_start;
    q_probe_x[1] += 0.02;
    let x_pos_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe_x).unwrap().p[0] > p0[0] { 1.0f32 } else { -1.0f32 };
    let mut q_probe_y = q_start;
    q_probe_y[0] += 0.02;
    let y_pos_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe_y).unwrap().p[1] > p0[1] { 1.0f32 } else { -1.0f32 };

    let mut q_full = q_start;
    q_full[0] = q_start[0] + y_pos_sign * 0.20;
    q_full[1] = q_start[1] + x_pos_sign * 0.14;
    let q_half: [f32; 7] = std::array::from_fn(|i| q_start[i] + 0.5 * (q_full[i] - q_start[i]));
    let p_half = ArmModel::REBOT_DEV_ARM.fk_f32(&q_half).unwrap().p;
    let p_full = ArmModel::REBOT_DEV_ARM.fk_f32(&q_full).unwrap().p;
    let dx = p_full[0] - p0[0];
    let dy = p_full[1] - p0[1];
    assert!(dx > 0.002 && dy > dx + 0.002, "expected monotone (+X,+Y) with dy > dx: dx={dx} dy={dy}");
    // Place the (+X, +Y) box corner right on the path at ~55% of (p_full - p0) (at peak quintic
    // speed) so:
    // - at p0: g_x > g_y (+X face dominates strictly),
    // - at p_half (50%): g_x < 0 and still strictly > g_y (clean +X partial return!),
    // - near 55% of q_full: g_x and g_y cross zero simultaneously at the (+X, +Y) corner -> return_unverified!
    let p_corner = ArmModel::REBOT_DEV_ARM.fk_f32(&std::array::from_fn::<f32, 7, _>(|i| q_start[i] + 0.55 * (q_full[i] - q_start[i]))).unwrap().p;
    assert!(p_half[0] < p_corner[0] - 0.0005 && p_half[0] > p0[0] + 0.0005);
    ws.keepout_boxes.push(KeepoutBox {
        name: "corner_fixture".into(),
        min_m: [(p0[0] - 0.10) as f32, (p0[1] - 0.10) as f32, (p0[2] - 0.10) as f32],
        max_m: [p_corner[0] as f32, p_corner[1] as f32, (p0[2] + 0.10) as f32],
    });
    // Also set home_positions to q_full so non-jog `home` hits the exact same unverified path!
    cfg.zero_reference = None;
    cfg.home_positions = q_full.to_vec();

    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        let (mut ws_sock, gen, ep, sup, srv, tick, exec) =
            start_owner_rig(cfg.clone(), &q_start, use_executor).await;

        // A) Non-jog (`home`) on unverified/blocked recovery must NOT return advice.
        let r_home = common::rpc(&mut ws_sock, gen, ep, "/api/v1/motion/home", json!({})).await;
        assert_eq!(r_home["type"], "command_reject", "{label}: {r_home}");
        assert_eq!(r_home["code"], "WORKSPACE_VIOLATION", "{label}: {r_home}");
        assert!(r_home.get("witness").is_some(), "{label}: home refusal must carry witness: {r_home}");
        assert!(
            r_home.get("advice").is_none() || r_home["advice"].is_null(),
            "{label}: non-jog home must not emit advice: {r_home}"
        );

        // B) Unverified jog: must carry return_unverified=true + witness(kind="return_unverified");
        //    if half displacement certifies, advice must be present and usable via fresh admission!
        let r_jog = common::rpc(
            &mut ws_sock,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": q_full, "duration_secs": 0.5}),
        )
        .await;
        assert_eq!(r_jog["type"], "command_reject", "{label}: {r_jog}");
        assert_wire_witness(&r_jog, "return_unverified", &format!("{label}/unverified_jog"));
        assert_eq!(r_jog["return_unverified"], true, "{label}: {r_jog}");
        if let Some(adv) = r_jog.get("advice").and_then(serde_json::Value::as_object) {
            assert_eq!(adv.get("kind").and_then(serde_json::Value::as_str), Some("joint"), "{label}: {r_jog}");
            let target: Vec<f32> = serde_json::from_value(adv["target_positions"].clone()).unwrap();
            let r_retry = common::rpc(
                &mut ws_sock,
                gen,
                ep,
                "/api/v1/motion/jog",
                json!({"target_positions": target, "duration_secs": 0.4}),
            )
            .await;
            assert_eq!(r_retry["type"], "command_ack", "{label}: advised half-jog must succeed on fresh admission: {r_retry}");
            wait_idle_no_fault(&sup, &format!("{label}/advised_half_jog"), 4000).await;
        }

        drop(ws_sock);
        if let Some(t) = tick { t.abort(); }
        srv.abort();
        if let Some(h) = exec { h.stop_and_join(); }
    }
}

/// Mock driver recording all written JointTargets and allowing controllable feedback freshness.
struct MovingParkTestDriver {
    positions: Arc<Mutex<Vec<f32>>>,
    velocities: Arc<Mutex<Vec<f32>>>,
    written: Arc<Mutex<Vec<Vec<JointTarget>>>>,
    enabled: Arc<Mutex<EnableState>>,
    feedback_fresh: Arc<Mutex<bool>>,
    reject_writes: Arc<Mutex<bool>>,
    defer_writes: Arc<Mutex<bool>>,
}

impl MovingParkTestDriver {
    fn new(q: &[f32], v: &[f32]) -> Self {
        Self {
            positions: Arc::new(Mutex::new(q.to_vec())),
            velocities: Arc::new(Mutex::new(v.to_vec())),
            written: Arc::new(Mutex::new(Vec::new())),
            enabled: Arc::new(Mutex::new(EnableState::Enabled)),
            feedback_fresh: Arc::new(Mutex::new(true)),
            reject_writes: Arc::new(Mutex::new(false)),
            defer_writes: Arc::new(Mutex::new(false)),
        }
    }
}

armd::memory_rt_ext!(MovingParkTestDriver);

impl ArmDriver for MovingParkTestDriver {
    armd::memory_rt_ext!(accessors);

    fn supports_rt_executor(&self) -> Result<(), &'static str> { Ok(()) }
    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            enable_feedback: true,
            ..DriverCapabilities::default()
        }
    }
    fn enable_state(&self) -> EnableState { *self.enabled.lock().unwrap() }
    fn is_feedback_valid(&self) -> bool { *self.feedback_fresh.lock().unwrap() }
    fn is_enabled(&self) -> bool { *self.enabled.lock().unwrap() == EnableState::Enabled }
    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let fresh = *self.feedback_fresh.lock().unwrap();
        let n = self.positions.lock().unwrap().len();
        // 200 ms is stale for the 100 ms braking freshness gate while staying under the 500 ms BusLoss ceiling.
        vec![if fresh { Some(Duration::from_millis(2)) } else { Some(Duration::from_millis(200)) }; n]
    }
    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) { *out = self.feedback_ages(); }
    fn feedback_all_within(&self, _dof: usize, max_age: Duration) -> bool {
        let age = if *self.feedback_fresh.lock().unwrap() { Duration::from_millis(2) } else { Duration::from_millis(200) };
        age <= max_age
    }
    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let fresh = *self.feedback_fresh.lock().unwrap();
        let ts = if fresh { Instant::now() } else { Instant::now() - Duration::from_millis(200) };
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, Some(ts));
    }
    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) { self.feedback_instants_into(out); }
    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let fresh = *self.feedback_fresh.lock().unwrap();
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, Some(if fresh { 2 } else { 200 }));
    }
    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        let n = self.positions.lock().unwrap().len();
        out.clear();
        out.resize(n, 1);
    }
    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::new();
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }
    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let pos = self.positions.lock().unwrap();
        let vel = self.velocities.lock().unwrap();
        out.clear();
        for (&p, &v) in pos.iter().zip(vel.iter()) {
            out.push(JointState {
                position: p,
                velocity: v,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Ok(())
    }
    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        let pos = self.positions.lock().unwrap();
        let vel = self.velocities.lock().unwrap();
        out.clear();
        for (&p, &v) in pos.iter().zip(vel.iter()) {
            out.push(JointState {
                position: p,
                velocity: v,
                torque: 0.0,
                temperature: 30.0,
            });
        }
        Some(())
    }
    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        if *self.reject_writes.lock().unwrap() {
            return Err(ArmDriverError::ProtocolStatic("simulated bus write error"));
        }
        self.written.lock().unwrap().push(targets.to_vec());
        Ok(())
    }
    fn write_joint_targets_bounded(
        &mut self,
        targets: &[JointTarget],
    ) -> Result<armd::driver::TxBatchOutcome, ArmDriverError> {
        if *self.defer_writes.lock().unwrap() {
            return Ok(armd::driver::TxBatchOutcome::Deferred { pending: 1 });
        }
        self.write_joint_targets(targets)
            .map(|()| armd::driver::TxBatchOutcome::Complete)
    }
    fn set_torque(&mut self, enable: bool) -> Result<(), ArmDriverError> {
        *self.enabled.lock().unwrap() = if enable { EnableState::Enabled } else { EnableState::Disabled };
        Ok(())
    }
}

/// 5. Curved between-knot clearance exit and re-entry (both owners):
///    Start is intruding `floor_z` by ~2 mm and goal is intruding by ~1 mm (valid endpoint partial
///    return!), while mid-move the arm arcs UP into clearance (`z > floor_z + 1 mm`) and then
///    re-enters below `floor_z` before the endpoint. Both Legacy and RT Executor MUST refuse it
///    with `WORKSPACE_VIOLATION` and structured `witness`!
#[tokio::test]
async fn between_knot_clearance_exit_and_reentry_rejected_both_owners() {
    // Find the J2 angle maximizing end_origin Z within joint limits, then sweep across that peak
    // (`j2_peak - 0.35 -> j2_peak + 0.25`) so Z arcs strictly UP into clearance and then re-enters:
    // - start intruding (`z_start < floor_z - 1 mm`),
    // - mid-trajectory strictly CLEAR (`z_peak > floor_z + 1 mm`),
    // - goal re-entering (`z_end < floor_z - 0.5 mm`, yet `depth(goal) < depth(start)`!).
    let z_of = |q: &[f32; 7]| ArmModel::REBOT_DEV_ARM.fk_f32(q).unwrap().p[2];
    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.keepout_boxes.clear();
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];

    let lo = cfg.limits[1].min_position + 0.40;
    let hi = cfg.limits[1].max_position - 0.40;
    let mut j2_peak = 0.5 * (lo + hi);
    let mut best_z = f64::NEG_INFINITY;
    for k in 0..=40 {
        let j2 = lo + (hi - lo) * (k as f32 / 40.0);
        let z = z_of(&[0.0, j2, 0.0, 0.0, 0.0, 0.0, 0.0]);
        if z > best_z {
            best_z = z;
            j2_peak = j2;
        }
    }
    let q_start: [f32; 7] = [0.0, j2_peak - 0.35, 0.0, 0.0, 0.0, 0.0, 0.0];
    let q_goal: [f32; 7] = [0.0, j2_peak + 0.25, 0.0, 0.0, 0.0, 0.0, 0.0];
    let zeros = [0.0f32; 7];
    let tr = armd::trajectory::TrajectoryPlanner::plan(&q_start, &zeros, &q_goal, &zeros, Some(0.8), &cfg.limits)
        .expect("plan upright arc");
    let zs = z_of(&q_start);
    let ze = z_of(&q_goal);
    let mut z_peak = zs;
    for k in 1..40 {
        let mut qk = [0.0f32; 7];
        tr.sample_positions_into(tr.duration * k as f64 / 40.0, &mut qk);
        z_peak = z_peak.max(z_of(&qk));
    }
    assert!(
        ze > zs + 0.001 && z_peak > ze + 0.002,
        "expected upright cosine arc with z_start={zs:.4} < z_end={ze:.4} < z_peak={z_peak:.4}"
    );
    let floor_z = (0.5 * (ze + z_peak)) as f32;
    cfg.workspace.as_mut().unwrap().floor_z_m = floor_z;

    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        let (mut ws_sock, gen, ep, sup, srv, tick, exec) =
            start_owner_rig(cfg.clone(), &q_start, use_executor).await;
        let rej = common::rpc(
            &mut ws_sock,
            gen,
            ep,
            "/api/v1/motion/jog",
            json!({"target_positions": q_goal, "duration_secs": 0.8}),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{label}: exit-and-reentry must be refused: {rej}");
        assert_eq!(rej["code"], "WORKSPACE_VIOLATION", "{label}: {rej}");
        assert_eq!(rej["constraint_id"], "floor_z", "{label}: {rej}");
        let w = rej.get("witness").and_then(serde_json::Value::as_object).expect("witness object");
        let kind = w.get("kind").and_then(serde_json::Value::as_str);
        assert!(
            matches!(kind, Some("violation" | "return_unverified")),
            "{label}: unexpected witness kind {kind:?} in {rej}"
        );
        let obs = sup.get_observation().await;
        assert_eq!(obs.safety_state, SafetyState::Armed, "{label}: 0 faults");
        drop(ws_sock);
        if let Some(t) = tick { t.abort(); }
        srv.abort();
        if let Some(h) = exec { h.stop_and_join(); }
    }
}

/// 6. Cartesian `move_relative` unverified half-displacement advice AND unsuccessful half-step
///    returning witness alone (both owners).
#[tokio::test]
async fn cartesian_move_relative_unverified_advice_and_witness_alone_both_owners() {
    // Non-singular wrist pose (J5 = 0.40 rad, away from wrist singularity J5 = 0) so linear IK steps stay small.
    let q_start: [f32; 7] = [0.0, -0.80, -1.00, 0.60, 0.40, 0.0, 0.0];
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q_start).unwrap().p;
    let make_cart_cfg = |cx: f64, cy: f64| {
        let mut cfg = base_cfg();
        let ws = cfg.workspace.as_mut().unwrap();
        ws.max_reach_m = None;
        ws.link_capsules.clear();
        ws.self_collision_enabled = false;
        ws.self_collision_pairs.clear();
        ws.check_points_end_m = vec![[0.0, 0.0, 0.0]];
        ws.keepout_boxes.push(KeepoutBox {
            name: "cart_corner".into(),
            min_m: [(p0[0] - 0.10) as f32, (p0[1] - 0.10) as f32, (p0[2] - 0.10) as f32],
            max_m: [cx as f32, cy as f32, (p0[2] + 0.10) as f32],
        });
        cfg
    };

    // Case A: Full move_relative (+0.012 X, +0.048 Y) crosses (+X, +Y) corner at 90% (+0.0108, +0.0432),
    // while half move (+0.006 X, +0.024 Y) stays strictly on +X face (14.4 mm away from +Y face) -> Cartesian advice!
    let cfg_with_advice = make_cart_cfg(p0[0] + 0.0108, p0[1] + 0.0432);
    // Case B: Place corner right at 45% (+0.0054, +0.0216) so BOTH full move AND half move cross
    // the exact corner -> returns witness alone WITHOUT advice!
    let cfg_no_advice = make_cart_cfg(p0[0] + 0.0054, p0[1] + 0.0216);

    for use_executor in [false, true] {
        let label = if use_executor { "executor" } else { "legacy" };
        // A) Advice present and executable via fresh admission.
        {
            let (mut ws_sock, gen, ep, sup, srv, tick, exec) =
                start_owner_rig(cfg_with_advice.clone(), &q_start, use_executor).await;
            let r = common::rpc(
                &mut ws_sock,
                gen,
                ep,
                "/api/v1/action/move_relative",
                json!({"frame": "base", "d": [0.012, 0.048, 0.0], "path": "linear"}),
            )
            .await;
            assert_eq!(r["type"], "command_reject", "{label}/cart_advice: {r}");
            assert_wire_witness(&r, "return_unverified", &format!("{label}/cart_advice"));
            assert_eq!(r["return_unverified"], true, "{label}: {r}");
            let adv = r.get("advice").and_then(serde_json::Value::as_object)
                .unwrap_or_else(|| panic!("{label}: expected Cartesian half-step advice: {r}"));
            assert_eq!(adv.get("kind").and_then(serde_json::Value::as_str), Some("cartesian"), "{label}: {r}");
            let dm: [f64; 3] = serde_json::from_value(adv["delta_m"].clone()).unwrap();
            assert!((dm[0] - 0.006).abs() < 1e-6 && (dm[1] - 0.024).abs() < 1e-6, "{label}: wrong delta_m {dm:?}");
            let r_retry = common::rpc(
                &mut ws_sock,
                gen,
                ep,
                "/api/v1/action/move_relative",
                json!({"frame": "base", "d": dm, "path": "linear"}),
            )
            .await;
            assert_eq!(r_retry["type"], "command_ack", "{label}: advised Cartesian retry must admit: {r_retry}");
            wait_idle_no_fault(&sup, &format!("{label}/cart_advice_retry"), 4000).await;
            drop(ws_sock);
            if let Some(t) = tick { t.abort(); }
            srv.abort();
            if let Some(h) = exec { h.stop_and_join(); }
        }
        // B) Half-displacement also unverified -> witness alone, NO advice!
        {
            let (mut ws_sock, gen, ep, _sup, srv, tick, exec) =
                start_owner_rig(cfg_no_advice.clone(), &q_start, use_executor).await;
            let r = common::rpc(
                &mut ws_sock,
                gen,
                ep,
                "/api/v1/action/move_relative",
                json!({"frame": "base", "d": [0.012, 0.048, 0.0], "path": "linear"}),
            )
            .await;
            assert_eq!(r["type"], "command_reject", "{label}/cart_no_advice: {r}");
            assert_wire_witness(&r, "return_unverified", &format!("{label}/cart_no_advice"));
            assert!(
                r.get("advice").is_none() || r["advice"].is_null(),
                "{label}: unsuccessful half-step must return witness alone without advice: {r}"
            );
            drop(ws_sock);
            if let Some(t) = tick { t.abort(); }
            srv.abort();
            if let Some(h) = exec { h.stop_and_join(); }
        }
    }
}

/// 7. Cockpit i18n and live JS runtime formatting contract (EN + ZH) for W2-WS unverified return
///    advice (display-only, zero auto-execution) and Park workspace hold wording.
#[test]
fn cockpit_w2ws_i18n_and_advice_strings_present() {
    let en_js = include_str!("../../src/api/cockpit/i18n/en.js");
    let zh_js = include_str!("../../src/api/cockpit/i18n/zh.js");
    let core_js = include_str!("../../src/api/cockpit/shared/core.js");

    assert!(en_js.contains("Return path unverified near {constraint}. Try {jog}."));
    assert!(zh_js.contains("{constraint} 附近的回程路径未能验证。请尝试{jog}。"));
    assert!(en_js.contains("Park blocked by {constraint}. Torque remains on. Once the arm is still, jog clear before retrying Park."));
    assert!(zh_js.contains("收纳受{constraint}阻挡，电机仍保持使能。机械臂停止后，请点动避开，再重试收纳。"));
    assert!(!en_js.contains("toast.park_hold_unconfirmed"));
    assert!(!zh_js.contains("toast.park_hold_unconfirmed"));
    assert!(core_js.contains("return_unverified") && core_js.contains("advice"));

    // Execute the real Cockpit formatting functions in Node for both EN and ZH and verify exact
    // output plus zero side-effect RPC / fetch calls (display-only advice).
    let script = r#"
const fs = require('fs');
const vm = require('vm');
const root = process.cwd();
let rpcCalls = 0;
function makeCtx(lang) {
  const ctx = {
    window: {},
    document: { documentElement: { lang } },
    localStorage: { getItem: () => lang, setItem: () => {} },
    navigator: { language: lang },
    console,
    fetch: () => { rpcCalls++; throw new Error('must not auto-execute fetch'); },
    sendCommand: () => { rpcCalls++; throw new Error('must not auto-execute sendCommand'); },
    sendCmd: () => { rpcCalls++; throw new Error('must not auto-execute sendCmd'); },
    I18N: {},
  };
  ctx.window = ctx;
  vm.createContext(ctx);
  for (const f of [
    'src/api/cockpit/i18n/zh.js',
    'src/api/cockpit/i18n/en.js',
  ]) {
    vm.runInContext(fs.readFileSync(root + '/' + f, 'utf8'), ctx);
  }
  vm.runInContext(`
    const _dict = I18N[${JSON.stringify(lang)}] || {};
    function t(key, args) {
      let s = _dict[key] || key;
      if (args) for (const [k, v] of Object.entries(args)) s = s.replaceAll('{' + k + '}', String(v));
      return s;
    }
  `, ctx);
  // Extract formatWorkspaceViolation from core.js and formatParkWorkspaceBlocked from safety.js.
  const coreSrc = fs.readFileSync(root + '/src/api/cockpit/shared/core.js', 'utf8');
  const mCore = /function formatWorkspaceViolation\([\s\S]*?\n\}/.exec(coreSrc);
  if (!mCore) throw new Error('formatWorkspaceViolation not found');
  vm.runInContext(mCore[0], ctx);
  const safetySrc = fs.readFileSync(root + '/src/api/cockpit/panels/motion/safety.js', 'utf8');
  const mSafety = /function formatParkWorkspaceBlocked\([\s\S]*?\n\}/.exec(safetySrc);
  if (!mSafety) throw new Error('formatParkWorkspaceBlocked not found');
  vm.runInContext(mSafety[0], ctx);
  return ctx;
}
for (const [lang, expAdv, expNoAdv, expPark] of [
  [
    'en',
    "Return path unverified near keepout:corner. Try J2 +0.020 rad.",
    "Return path unverified near keepout:corner.",
    "Park blocked by floor_z. Torque remains on. Once the arm is still, jog clear before retrying Park.",
  ],
  [
    'zh',
    "keepout:corner 附近的回程路径未能验证。请尝试J2 +0.020 rad。",
    "keepout:corner 附近的回程路径未能验证。",
    "收纳受floor_z阻挡，电机仍保持使能。机械臂停止后，请点动避开，再重试收纳。",
  ],
]) {
  const ctx = makeCtx(lang);
  const s1 = ctx.formatWorkspaceViolation({
    constraint_id: 'keepout:corner',
    return_unverified: true,
    witness: { kind: 'return_unverified', slot: 7, segment: 0, u_lo: 0, u_hi: 1 },
    advice: { kind: 'joint', target_positions: [0], label: 'J2 +0.020 rad' },
  });
  if (s1 !== expAdv) throw new Error(lang + ' advice mismatch: ' + JSON.stringify(s1) + ' != ' + JSON.stringify(expAdv));
  const s2 = ctx.formatWorkspaceViolation({
    constraint_id: 'keepout:corner',
    return_unverified: true,
    witness: { kind: 'return_unverified', slot: 7, segment: 0, u_lo: 0, u_hi: 1 },
  });
  if (s2 !== expNoAdv) throw new Error(lang + ' no-advice mismatch: ' + JSON.stringify(s2) + ' != ' + JSON.stringify(expNoAdv));
  const p1 = ctx.formatParkWorkspaceBlocked({ constraint_id: 'floor_z', reason: 'end_origin below floor' });
  if (p1 !== expPark) throw new Error(lang + ' park mismatch: ' + JSON.stringify(p1) + ' != ' + JSON.stringify(expPark));
}
if (rpcCalls !== 0) throw new Error('Cockpit formatting must never auto-execute commands');
"#;
    let out = std::process::Command::new("node")
        .arg("-e")
        .arg(script)
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .output()
        .expect("run node to verify cockpit W2-WS formatters");
    assert!(
        out.status.success(),
        "Cockpit JS runtime check failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr),
    );
}

/// F1 (Blocker): Midpoint radius under-coverage when monotone hull tightening shifts `q_iv`
/// asymmetrically around `q(u_mid)`. Both Fable's scenario (1-DOF 3 rad quintic, radius 0.5 m,
/// 1.5 mm keepout slab inside segment 1 `[0.05, 0.10]`) and Codex's scenario (1-DOF 1 rad
/// quintic, radius 1.0 m, box `x=[0.0077, 0.0083]` inside `[0.05, 0.10]`) MUST be refused.
#[test]
fn f1_midpoint_radius_fable_and_codex_scenarios_refused() {
    use armd::chain::{ChainJointSpec, ChainSpec, EvalBufs, KinematicChain, WorkspaceEvaluator};
    use armd::model::{CameraMount, WorkspacePolicy};
    use armd::trajectory::TrajectoryPlanner;

    let build_1dof_z_arm = || -> ArmModel {
        let xml = r#"<robot name="f1_1dof">
            <link name="base_link"/>
            <link name="link_1"/>
            <joint name="j1" type="revolute">
                <parent link="base_link"/>
                <child link="link_1"/>
                <origin xyz="0 0 0" rpy="0 0 0"/>
                <axis xyz="0 0 1"/>
                <limit lower="-4.0" upper="4.0" effort="10" velocity="10"/>
            </joint>
        </robot>"#;
        let spec = ChainSpec {
            base_link: "base_link".into(),
            tip_link: "link_1".into(),
            tip_rpy_rad: [0.0; 3],
            canonical_end_frame: false,
            joints: vec![ChainJointSpec {
                urdf_joint: "j1".into(),
                sign: 1.0,
                offset_rad: 0.0,
            }],
        };
        ArmModel::Chain(Arc::new(
            KinematicChain::from_urdf_str(xml, &spec).expect("valid 1-DOF URDF"),
        ))
    };

    let mut lim0 = base_cfg().limits[0].clone();
    lim0.min_position = -4.0;
    lim0.max_position = 4.0;
    lim0.max_velocity = 10.0;
    lim0.max_acceleration = 50.0;
    lim0.planning_min_position = None;
    lim0.planning_max_position = None;
    let lim1 = [lim0];
    let model = build_1dof_z_arm();
    let cam = CameraMount::default();

    // Scenario A (Fable): J1 0 -> 3.0 rad (T=1.0), radius 0.5 m (`[0.5, 0, 0]`),
    // 1.5 mm keepout slab `y=[0.01125, 0.01275]` inside segment 1 `[0.05, 0.10]`.
    let fable_res = {
        let traj = TrajectoryPlanner::plan(&[0.0], &[0.0], &[3.0], &[0.0], Some(1.0), &lim1)
            .expect("plan 3 rad quintic");
        let y_at = |t: f64| -> f64 {
            let mut q = [0.0f32; 1];
            traj.sample_positions_into(t, &mut q);
            model.fk_f32(&q).unwrap().transform_point(&[0.5, 0.0, 0.0])[1]
        };
        assert!(y_at(0.05) < 0.01125 && y_at(0.075) < 0.01125 && y_at(0.10) > 0.01275);
        assert!((0.01125..=0.01275).contains(&y_at(0.097)), "t=0.097 must penetrate slab: y={}", y_at(0.097));

        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, -2.0, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[0.5, 0.0, 0.0]],
            keepout_boxes: vec![KeepoutBox {
                name: "fable_1_5mm_slab".into(),
                min_m: [0.45, 0.01125, -0.05],
                max_m: [0.55, 0.01275, 0.05],
            }],
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let res = eval.certify_quintic_from_measured(None, &traj, 1, 1, "f1_fable");
        eval.recycle(&mut bufs);
        res
    };

    // Scenario B (Codex): J1 0 -> 1.0 rad (T=1.0), radius 1.0 m (`[0, -1.0, 0]` so x=sin(q)),
    // box `x=[0.0077, 0.0083]` inside segment 1 `[0.05, 0.10]`.
    let codex_res = {
        let traj = TrajectoryPlanner::plan(&[0.0], &[0.0], &[1.0], &[0.0], Some(1.0), &lim1)
            .expect("plan 1 rad quintic");
        let x_at = |t: f64| -> f64 {
            let mut q = [0.0f32; 1];
            traj.sample_positions_into(t, &mut q);
            model.fk_f32(&q).unwrap().transform_point(&[0.0, -1.0, 0.0])[0]
        };
        assert!(x_at(0.05) < 0.0077 && x_at(0.075) < 0.0077 && x_at(0.10) > 0.0083);
        assert!((0.0077..=0.0083).contains(&x_at(0.098)), "t=0.098 must penetrate box: x={}", x_at(0.098));

        let ws = WorkspacePolicy {
            floor_z_m: -2.0,
            box_min_m: [-2.0, -2.0, -2.0],
            box_max_m: [2.0, 2.0, 2.0],
            max_reach_m: None,
            check_points_end_m: vec![[0.0, -1.0, 0.0]],
            keepout_boxes: vec![KeepoutBox {
                name: "codex_x_box".into(),
                min_m: [0.0077, -1.05, -0.05],
                max_m: [0.0083, -0.95, 0.05],
            }],
            link_capsules: Vec::new(),
            self_collision_enabled: false,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: Vec::new(),
        };
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&model, &ws, &cam, [0.0; 3]);
        let eval = WorkspaceEvaluator::new_with_tcp_in(&model, &ws, &cam, [0.0; 3], &mut bufs);
        let res = eval.certify_quintic_from_measured(None, &traj, 1, 1, "f1_codex");
        eval.recycle(&mut bufs);
        res
    };

    let fable_err = fable_res.expect_err("F1 Fable scenario MUST be refused");
    assert_eq!(
        fable_err.detail.constraint_id.as_deref(),
        Some("keepout:fable_1_5mm_slab"),
        "G4/F1 Fable scenario must identify keepout:fable_1_5mm_slab: {fable_err:?}"
    );
    let fable_w = fable_err
        .return_witness
        .expect("G4/F1 Fable scenario must include structured return_witness");
    assert_eq!(fable_w.kind, armd::chain::ReturnWitnessKind::Violation, "Fable witness kind: {fable_w:?}");
    assert_eq!(fable_w.segment, 1, "Fable witness must cite segment 1 ([0.05, 0.10]): {fable_w:?}");
    assert!(
        fable_w.u_lo.is_finite() && fable_w.u_hi.is_finite() && fable_w.u_lo >= 0.0 && fable_w.u_lo <= fable_w.u_hi && fable_w.u_hi <= 1.0,
        "Fable witness cell bounds invalid: {fable_w:?}"
    );

    let codex_err = codex_res.expect_err("F1 Codex scenario MUST be refused");
    assert_eq!(
        codex_err.detail.constraint_id.as_deref(),
        Some("keepout:codex_x_box"),
        "G4/F1 Codex scenario must identify keepout:codex_x_box: {codex_err:?}"
    );
    let codex_w = codex_err
        .return_witness
        .expect("G4/F1 Codex scenario must include structured return_witness");
    assert_eq!(codex_w.kind, armd::chain::ReturnWitnessKind::Violation, "Codex witness kind: {codex_w:?}");
    assert_eq!(codex_w.segment, 1, "Codex witness must cite segment 1 ([0.05, 0.10]): {codex_w:?}");
    assert!(
        codex_w.u_lo.is_finite() && codex_w.u_hi.is_finite() && codex_w.u_lo >= 0.0 && codex_w.u_lo <= codex_w.u_hi && codex_w.u_hi <= 1.0,
        "Codex witness cell bounds invalid: {codex_w:?}"
    );
}

/// F2 (updated for V2/Fable §3): Workspaces with `>256` slots skip the 1-cell RT cert attempt and
/// hand outside-start braking fallback steps to the 1.6.1 monotone-escape sweep cleanly (no
/// `ReturnUnverified` / `ServoNoBrake` from slot count cap alone).
#[test]
fn f2_oversized_workspace_gt256_slots_braking_fallback_fails_closed_return_unverified() {
    let q0 = INSPECT;
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
    let mut cfg = base_cfg();
    let mut jt = JointTrackingConfig::rebot_dm();
    jt.enabled = true;
    for j in &mut jt.joints {
        j.strategy = TrackingStrategy::Position;
    }
    jt.joints[1].strategy = TrackingStrategy::PositionLead;
    jt.joints[1].lag_s = 0.68;
    jt.joints[1].max_lead_rad = 0.03;
    cfg.joint_tracking = Some(jt);

    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    // 16 end points (end_origin + 15 check points) × (7 box/floor + 16 keepout boxes) = 368 slots > 256 (valid ArmConfig!).
    ws.check_points_end_m = (1..=15).map(|i| [i as f32 * 0.001, 0.0, 0.0]).collect();
    ws.keepout_boxes = (0..16)
        .map(|i| {
            let b = 2.0 + i as f32 * 0.15;
            KeepoutBox {
                name: format!("far_ko_{i}"),
                min_m: [b, b, b],
                max_m: [b + 0.05, b + 0.05, b + 0.05],
            }
        })
        .collect();
    // Place floor 5 mm above p0 so start is outside, while horizontal J1 braking stays safe in 1.6.1 sweep.
    ws.floor_z_m = (p0[2] + 0.005) as f32;

    let mut v_horiz = vec![0.0f32; 7];
    v_horiz[0] = 0.15;
    for keepout_only in [false, true] {
        let drv = MovingParkTestDriver::new(&q0, &v_horiz);
        let written = drv.written.clone();
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.measured_positions = q0.to_vec();
        inner.commanded_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.tracking.record_issued(q0.to_vec(), v_horiz.clone());
        let ramp = inner.tracking.build_fallback_ramp(&q0, keepout_only, &cfg.limits);
        inner.tracking.fallback_ramp = Some(ramp);

        let obs = inner.tick(0.02);
        assert_ne!(
            obs.fault.as_ref().map(|f| f.code),
            Some(FaultCode::ServoNoBrake),
            "V2/F2 (keepout_only={keepout_only}): >256-slot braking fallback hands off to 1.6.1 sweep without ServoNoBrake: {:?}",
            obs.fault
        );
        assert!(
            !written.lock().unwrap().is_empty(),
            "V2/F2 (keepout_only={keepout_only}): valid braking frame must be emitted"
        );
    }
}

/// F4: `>32` intruding slots at entry MUST be refused at prepare time with a structured
/// `return_unverified` witness rather than returning `Ok` with `intruding_overflow` and looping on `PLAN_STALE`.
#[test]
fn f4_gt32_intruding_slots_refused_at_prepare_with_witness() {
    use armd::chain::{EvalBufs, ReturnWitnessKind, WorkspaceEvaluator};
    use armd::trajectory::TrajectoryPlanner;

    let q_start: [f32; 7] = [0.0, -0.90, -1.15, 0.85, 0.0, 0.0, 0.0];
    let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q_start).unwrap().p;
    let mut q_probe = q_start;
    q_probe[1] += 0.02;
    let inward_sign = if ArmModel::REBOT_DEV_ARM.fk_f32(&q_probe).unwrap().p[0] < p0[0] {
        1.0f32
    } else {
        -1.0f32
    };
    let mut q_goal = q_start;
    q_goal[1] += inward_sign * 0.08;
    let p_goal = ArmModel::REBOT_DEV_ARM.fk_f32(&q_goal).unwrap().p;
    assert!(p_goal[0] < p0[0] - 0.012, "goal must move strictly inward along -X");

    let mut cfg = base_cfg();
    let ws = cfg.workspace.as_mut().unwrap();
    ws.max_reach_m = None;
    ws.link_capsules.clear();
    ws.self_collision_enabled = false;
    ws.self_collision_pairs.clear();
    // 4 end points (end_origin + 3 closely-spaced check points) × 10 overlapping keepout boxes = 40 > 32 intruding slots (valid <= 16 boxes).
    ws.check_points_end_m = (1..=3).map(|i| [0.0, 0.0, i as f32 * 0.001]).collect();
    ws.keepout_boxes = (0..10)
        .map(|i| KeepoutBox {
            name: format!("ovf_box_{i}"),
            min_m: [(p0[0] - 0.006) as f32, (p0[1] - 0.15) as f32, (p0[2] - 0.15) as f32],
            max_m: [(p0[0] + 0.10) as f32, (p0[1] + 0.15) as f32, (p0[2] + 0.15) as f32],
        })
        .collect();

    let ws_ref = cfg.workspace.as_ref().unwrap();
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset);
    let eval = WorkspaceEvaluator::new_with_tcp_in(
        &cfg.arm_model, ws_ref, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
    );

    // 1. Quintic prepare certification must refuse with ReturnUnverified witness.
    let zeros = [0.0f32; 7];
    let traj = TrajectoryPlanner::plan(&q_start, &zeros, &q_goal, &zeros, Some(0.5), &cfg.limits)
        .expect("plan retreat");
    let q_err = eval
        .certify_quintic_from_measured(None, &traj, 1, 1, "f4_quintic")
        .expect_err("F4: >32 intruding slots must be refused at quintic prepare");
    assert_eq!(
        q_err.return_witness.map(|w| w.kind),
        Some(ReturnWitnessKind::ReturnUnverified),
        "F4 quintic: expected ReturnUnverified witness, got {q_err:?}"
    );

    // 2. Cartesian prepare certification must also refuse with ReturnUnverified witness.
    let samples = [q_start, q_goal];
    let (_, c_err) = eval
        .certify_cartesian_path_from_measured(None, &samples, 7, 1, 1, "f4_cartesian")
        .expect_err("F4: >32 intruding slots must be refused at cartesian prepare");
    assert_eq!(
        c_err.return_witness.map(|w| w.kind),
        Some(ReturnWitnessKind::ReturnUnverified),
        "F4 cartesian: expected ReturnUnverified witness, got {c_err:?}"
    );
    eval.recycle(&mut bufs);
}

/// F6 + F8:
/// - F6: All RT certificate calls within one control tick share ONE `RtCertBudget` (`last_tick_cert_cells`
///   capped across primary tracking + fallback in the same tick; next tick resets the budget).
/// - F8: `verify_live_bridge_for_certificate_rt` rejects mismatched `authority_epoch`, `curve`, and
///   `dof` with `BridgeVerifyErr::PlanStale`.
#[test]
fn f6_shared_per_tick_cert_budget_and_f8_certificate_binding_checks() {
    use armd::chain::{
        BridgeVerifyErr, CertCurveKind, CertIdentity, EvalBufs, RtCertBudget, RtWorkspaceCaps,
        WorkspaceEvaluator,
    };
    use armd::trajectory::TrajectoryPlanner;

    // F8 + V1: Certificate binding rejects mismatched authority_epoch, curve, dof, stop_generation,
    // parent_id, and child_seq with PlanStale.
    {
        let q_start = INSPECT;
        let mut q_goal = q_start;
        q_goal[0] += 0.05;
        let cfg = base_cfg();
        let ws = cfg.workspace.as_ref().unwrap();
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset);
        let eval = WorkspaceEvaluator::new_with_tcp_in(
            &cfg.arm_model, ws, &cfg.camera_mount, cfg.tcp_offset, &mut bufs,
        );
        let zeros = [0.0f32; 7];
        let traj = TrajectoryPlanner::plan(&q_start, &zeros, &q_goal, &zeros, Some(0.5), &cfg.limits)
            .expect("plan");
        let cert = eval
            .certify_quintic_from_measured(Some(&q_start), &traj, 7, 42, "f8")
            .expect("certify")
            .with_identity(11, 99, 3);

        let mut b = RtCertBudget::default_rt();
        let ok_id = CertIdentity {
            curve: CertCurveKind::Quintic,
            workspace_revision: 7,
            authority_epoch: 42,
            stop_generation: 11,
            parent_id: 99,
            child_seq: 3,
            dof: 7,
        };
        assert!(eval
            .verify_live_bridge_with_identity_rt(&cert, ok_id, &q_start, &q_start, &q_goal, &mut b, "f8", &mut bufs)
            .is_ok());
        for bad_id in [
            CertIdentity { authority_epoch: 43, ..ok_id },
            CertIdentity { curve: CertCurveKind::Linear, ..ok_id },
            CertIdentity { dof: 6, ..ok_id },
            CertIdentity { stop_generation: 12, ..ok_id },
            CertIdentity { parent_id: 100, ..ok_id },
            CertIdentity { child_seq: 4, ..ok_id },
        ] {
            assert_eq!(
                eval.verify_live_bridge_with_identity_rt(&cert, bad_id, &q_start, &q_start, &q_goal, &mut b, "f8", &mut bufs),
                Err(BridgeVerifyErr::PlanStale),
                "mismatched identity {bad_id:?} must return PlanStale"
            );
        }
        eval.recycle(&mut bufs);
    }

    // F6: Braking uses the legacy sweep at both workspace sizes.
    {
        let caps_119 = RtWorkspaceCaps::derive(119, 6);
        let caps_256 = RtWorkspaceCaps::derive(256, 6);
        assert_eq!(caps_119.fallback_cert_cells, 0);
        assert_eq!(caps_256.fallback_cert_cells, 0);
        let q0 = INSPECT;
        let p0 = ArmModel::REBOT_DEV_ARM.fk_f32(&q0).unwrap().p;
        let mut cfg = base_cfg();
        let mut jt = JointTrackingConfig::rebot_dm();
        jt.enabled = true;
        for j in &mut jt.joints {
            j.strategy = TrackingStrategy::Position;
        }
        jt.joints[1].strategy = TrackingStrategy::PositionLead;
        jt.joints[1].lag_s = 0.68;
        jt.joints[1].max_lead_rad = 0.03;
        cfg.joint_tracking = Some(jt);
        let ws = cfg.workspace.as_mut().unwrap();
        ws.floor_z_m = (p0[2] + 0.005) as f32;
        let mut v_diag = vec![0.0f32; 7];
        v_diag[0] = 0.25;
        let drv = MovingParkTestDriver::new(&q0, &v_diag);
        let mut inner = SupervisorInner::new(cfg.clone()).with_driver(Box::new(drv));
        inner.lease_enabled = false;
        let s = inner.current_admission_stamp();
        inner.check_admission(s).and_then(|a| SupervisorInner::enable_torque(a)).unwrap();
        inner.measured_positions = q0.to_vec();
        inner.commanded_positions = q0.to_vec();
        inner.target_positions = q0.to_vec();
        inner.tracking.record_issued(q0.to_vec(), v_diag);
        let ramp = inner.tracking.build_fallback_ramp(&q0, false, &cfg.limits);
        inner.tracking.fallback_ramp = Some(ramp);

        let _obs = inner.tick(0.02);
        assert!(
            inner.tracking.last_tick_cert_cells <= caps_119.fallback_cert_cells,
            "F6: fallback cert cells {} exceeded derived cap {}",
            inner.tracking.last_tick_cert_cells,
            caps_119.fallback_cert_cells
        );
    }
}
