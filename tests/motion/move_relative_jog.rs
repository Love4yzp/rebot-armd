//! `move_relative` `jog: true`: the action ends when the path ends, without the settle phase
//! (cockpit SO-ARM101 translate stick, chunked jog).
#[path = "../common/mod.rs"]
mod common;

use std::sync::Arc;
use std::time::{Duration, Instant};
use serde_json::{json, Value};

use armd::model::ArmConfig;
use armd::motion::{JointPath, PathTrajectory, StepCtx, StepStatus, SETTLE_MAX_S};

const DT: f64 = 0.02;
const INSPECT: [f32; 7] = [0.0, -1.167, -1.565, 1.435, 0.0, 0.0, 0.0];

fn path(duration: f64) -> JointPath {
    let n = 20;
    let q = (0..=n)
        .map(|k| {
            let mut q = INSPECT;
            q[0] += 0.05 * k as f32 / n as f32;
            q
        })
        .collect();
    let s = (0..=n).map(|k| k as f64 / n as f64).collect();
    JointPath { dof: 7, arm_dof: 6, q, s, duration, power_scale: 1.0 }
}

/// Steps `traj` with the measured position trailing the command by a constant 0.06 rad on J3
/// (gravity droop under a low P gain, SO-ARM101 real arm); returns (elapsed s, final status).
fn run_with_j3_offset(mut traj: PathTrajectory) -> (f64, StepStatus) {
    let mut commanded = INSPECT.to_vec();
    let zeros = [0.0f32; 7];
    let mut t = 0.0;
    for _ in 0..1000 {
        let mut measured = commanded.clone();
        measured[2] += 0.06;
        let ctx = StepCtx {
            dt: DT, time_scale: 1.0, measured: &measured, measured_velocities: &zeros, commanded: &commanded,
            commanded_velocities: &zeros, torques: &zeros, loads: &zeros, feedback_fresh: true, torque_feedback: false,
            load_feedback: false, gripper_stalled: false, gripper_stall_sign: 1.0, gripper_force_capped: false,
        };
        let out = traj.step(&ctx);
        t += DT;
        commanded = out.positions;
        if out.status != StepStatus::Running {
            return (t, out.status);
        }
    }
    panic!("path still running after {t} s");
}

#[test]
fn jog_path_ends_at_the_path_end_despite_a_steady_j3_offset() {
    let duration = 0.3;
    let (t, status) = run_with_j3_offset(PathTrajectory::new(path(duration)).with_jog(true));
    assert_eq!(status, StepStatus::Done { settled: None, holding: None, gripper_gap_rad: None });
    assert!(t <= duration + DT + 1e-9, "ends within duration + 1 tick: {t}");
}

#[test]
fn default_path_still_waits_for_settle() {
    // Settle semantics unchanged without jog: 0.06 rad > SETTLE_POS_RAD, so it times out unsettled.
    let duration = 0.3;
    let (t, status) = run_with_j3_offset(PathTrajectory::new(path(duration)));
    assert_eq!(status, StepStatus::Done { settled: Some(false), holding: None, gripper_gap_rad: None });
    assert!(t >= duration + SETTLE_MAX_S - 1e-9, "settle timeout: {t}");
}

struct Rig { ws: common::TestSocket, generation: u64, epoch: u64, supervisor: Arc<armd::ArmSupervisor> }

async fn rig() -> Rig {
    let (addr, supervisor) = common::spawn_server(ArmConfig::rebot_dm()).await;
    let ticker = supervisor.clone();
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(20));
        loop { interval.tick().await; ticker.tick(DT).await; }
    });
    let (mut ws, generation) = common::controller(addr).await;
    let epoch = supervisor.get_observation().await.epoch_id;
    let ack = common::rpc(&mut ws, generation, epoch, "/api/v1/torque", json!({"enable": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    {
        let mut inner = supervisor.inner().write().await;
        inner.commanded_positions = INSPECT.to_vec();
        inner.measured_positions = INSPECT.to_vec();
        inner.target_positions = INSPECT.to_vec();
    }
    let epoch = supervisor.get_observation().await.epoch_id;
    Rig { ws, generation, epoch, supervisor }
}

async fn wait_done(rig: &mut Rig, id: u64, max_s: f64) -> Value {
    let deadline = Instant::now() + Duration::from_secs_f64(max_s);
    let mut last_hb = Instant::now();
    loop {
        assert!(Instant::now() < deadline, "action {id} not finished");
        if last_hb.elapsed() > Duration::from_millis(200) {
            common::send(&mut rig.ws, json!({"type":"heartbeat", "generation":rig.generation, "epoch_id":rig.epoch})).await;
            last_hb = Instant::now();
        }
        common::drain(&mut rig.ws, 5).await;
        let obs = rig.supervisor.get_observation().await;
        if let Some(a) = obs.action.as_ref().filter(|a| a.id == id && a.state != "running") {
            return serde_json::to_value(a).unwrap();
        }
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[tokio::test]
async fn ws_move_relative_jog_runs_without_settle_and_validates_the_flag() {
    let mut rig = rig().await;
    let schema = serde_json::to_value(rig.supervisor.get_schema().await).unwrap();
    assert_eq!(schema["capabilities"]["move_relative_jog"], true);

    for (body, why) in [
        (json!({"frame": "base", "d": [0.01, 0.0, 0.0], "jog": 1}), "not a boolean"),
        (json!({"frame": "base", "d": [0.01, 0.0, 0.0], "jog": true, "precise": true}), "with precise"),
        (json!({"frame": "base", "d": [0.01, 0.0, 0.0], "jog": true, "approach": "same_side"}), "with same_side"),
        (json!({"frame": "base", "d": [0.01, 0.0, 0.0], "jog": true, "path": "joint"}), "with path joint"),
    ] {
        let reply = common::rpc(&mut rig.ws, rig.generation, rig.epoch, "/api/v1/action/move_relative", body).await;
        assert_eq!(reply["code"], "INVALID_COMMAND", "{why}: {reply}");
    }
    let reply = common::rpc(&mut rig.ws, rig.generation, rig.epoch, "/api/v1/action/move_to",
        json!({"position": [0.25, 0.0, 0.2], "orientation": null, "jog": true})).await;
    assert_eq!(reply["code"], "INVALID_COMMAND", "move_to jog: {reply}");
    assert!(rig.supervisor.get_observation().await.action.is_none(), "no motion");

    let ack = common::rpc(&mut rig.ws, rig.generation, rig.epoch, "/api/v1/action/move_relative",
        json!({"frame": "base", "d": [0.02, 0.0, 0.0], "speed": {"linear": 0.09}, "jog": true})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let id = ack["action_id"].as_u64().unwrap();
    {
        let inner = rig.supervisor.inner().read().await;
        let jog = inner.active_trajectory.as_ref().is_some_and(|a| matches!(&a.reference, armd::motion::Reference::Path(p) if p.is_jog()));
        assert!(jog, "installed path carries jog");
    }
    let a = wait_done(&mut rig, id, 4.0).await;
    assert_eq!((a["state"].as_str(), a["kind"].as_str()), (Some("done"), Some("move_relative")), "{a}");
    assert!(a["settled"].is_null(), "jog skips settle: {a}");

    // Default move_relative keeps the settle phase.
    let ack = common::rpc(&mut rig.ws, rig.generation, rig.epoch, "/api/v1/action/move_relative",
        json!({"frame": "base", "d": [-0.02, 0.0, 0.0], "speed": {"linear": 0.09}})).await;
    assert_eq!(ack["type"], "command_ack", "{ack}");
    let a = wait_done(&mut rig, ack["action_id"].as_u64().unwrap(), 6.0).await;
    assert_eq!((a["state"].as_str(), a["settled"].as_bool()), (Some("done"), Some(true)), "{a}");
}
