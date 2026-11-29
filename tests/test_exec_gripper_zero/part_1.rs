#[path = "../common/mod.rs"]
mod common;

#[global_allocator]
static ALLOC: armd::diagnostics::alloc::TimedAlloc = armd::diagnostics::alloc::TimedAlloc;

use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use futures_util::StreamExt;
use serde_json::{json, Value};
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;
use tokio_tungstenite::tungstenite::client::IntoClientRequest;
use tokio_tungstenite::tungstenite::http::header::AUTHORIZATION;

use armd::api::create_router_with_auth;
use armd::auth::OperatorAuth;
use armd::diagnostics::alloc::AllocCounts;
use armd::driver::{
    ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget, TorqueOutcome,
    TorqueProgress,
};
use armd::model::{ArmConfig, JointState};
use armd::rt_core::config_iface::{ConfigDomain, HoldState};
use armd::rt_core::executor::{ExecutorConfig, PersistTestHooks, RtOwner};
use armd::rt_core::ops::PlanSlot;
use armd::rt_core::requests::config::{ConfigReply, ConfigRequest};
use armd::supervisor::{HeldObject as SupHeldObject, OWNER_EXECUTOR};
use armd::ArmSupervisor;
use common::{send, ws_reply, TestSocket, INSPECT};

static NEXT_REQ_ID: AtomicU64 = AtomicU64::new(100);

fn next_req_id() -> u64 {
    NEXT_REQ_ID.fetch_add(1, Ordering::Relaxed)
}

async fn connect_ws(addr: SocketAddr, bearer: Option<&str>) -> TestSocket {
    let mut req = format!("ws://{addr}/api/v1/ws").into_client_request().unwrap();
    if let Some(tok) = bearer {
        req.headers_mut().insert(
            AUTHORIZATION,
            format!("Bearer {tok}").parse().unwrap(),
        );
    }
    let (ws, _) = connect_async(req).await.unwrap();
    ws
}

async fn acquire_lease(ws: &mut TestSocket, client_id: &str, force: bool) -> u64 {
    let reply = ws_reply(
        ws,
        json!({"type": "acquire_lease", "client_id": client_id, "force": force, "seq": 1}),
        &["lease_granted"],
    )
    .await;
    reply["generation"].as_u64().unwrap()
}

async fn send_cmd(
    ws: &mut TestSocket,
    generation: u64,
    epoch: u64,
    path: &str,
    body: Value,
) -> Value {
    let req_id = next_req_id();
    ws_reply(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": generation,
            "epoch_id": epoch,
            "path": path,
            "body": body,
        }),
        &["command_ack", "command_reject"],
    )
    .await
}

/// Sends a WS command, verifies `command_ack` arrives strictly BEFORE the action's terminal,
/// and returns `(ack, action_terminal, full_terminal_obs)`.
async fn run_cmd_to_terminal(
    ws: &mut TestSocket,
    generation: u64,
    epoch: u64,
    path: &str,
    body: Value,
    timeout: Duration,
) -> (Value, Value, Value) {
    let req_id = next_req_id();
    send(
        ws,
        json!({
            "type": "command",
            "request_id": req_id,
            "generation": generation,
            "epoch_id": epoch,
            "path": path,
            "body": body,
        }),
    )
    .await;

    let mut ack: Option<Value> = None;
    let mut ack_action_id: Option<u64> = None;
    let mut early_terminals: Vec<u64> = Vec::new();

    let (term_action, term_obs) = tokio::time::timeout(timeout, async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("type").is_some() {
                if v["request_id"].as_u64() == Some(req_id) {
                    assert_eq!(
                        v["type"],
                        json!("command_ack"),
                        "expected command_ack on {path}, got {v}"
                    );
                    let aid = v["action_id"].as_u64().expect("command_ack missing action_id");
                    assert!(
                        !early_terminals.contains(&aid),
                        "terminal for action {aid} arrived before command_ack"
                    );
                    ack_action_id = Some(aid);
                    ack = Some(v);
                }
            } else if let Some(a) = v.get("action").filter(|a| !a.is_null()) {
                if a["state"] != "running" {
                    if let Some(id) = a["id"].as_u64() {
                        if ack_action_id == Some(id) {
                            return (a.clone(), v);
                        }
                        if ack_action_id.is_none() {
                            early_terminals.push(id);
                        }
                    }
                }
            }
        }
    })
    .await
    .unwrap_or_else(|_| panic!("timed out waiting for terminal on {path}"));

    (ack.unwrap(), term_action, term_obs)
}

async fn wait_terminal_for_id(ws: &mut TestSocket, action_id: u64, timeout: Duration) -> Value {
    tokio::time::timeout(timeout, async {
        loop {
            let text = ws.next().await.unwrap().unwrap().into_text().unwrap();
            let v: Value = serde_json::from_str(&text).unwrap();
            if v.get("type").is_none() {
                if let Some(a) = v.get("action").filter(|a| !a.is_null()) {
                    if a["id"].as_u64() == Some(action_id) && a["state"] != "running" {
                        return a.clone();
                    }
                }
            }
        }
    })
    .await
    .unwrap_or_else(|_| panic!("timed out waiting for terminal of action {action_id}"))
}

struct DualRig {
    owner: RtOwner,
    sup: Arc<ArmSupervisor>,
    addr: SocketAddr,
    _dir: tempfile::TempDir,
    calib_path: PathBuf,
    ticker: Option<tokio::task::JoinHandle<()>>,
    server: tokio::task::JoinHandle<()>,
}

impl DualRig {
    async fn start(
        owner: RtOwner,
        auth: OperatorAuth,
        configure_cfg: impl FnOnce(&mut ArmConfig),
        configure_inner: impl FnOnce(&mut armd::SupervisorInner),
        hooks: PersistTestHooks,
    ) -> Self {
        Self::start_with_calib(owner, auth, configure_cfg, configure_inner, hooks, None).await
    }

    /// As [`Self::start`], with `initial_calib` written to `gripper_calib.json` before it loads.
    async fn start_with_calib(
        owner: RtOwner,
        auth: OperatorAuth,
        configure_cfg: impl FnOnce(&mut ArmConfig),
        configure_inner: impl FnOnce(&mut armd::SupervisorInner),
        hooks: PersistTestHooks,
        initial_calib: Option<&str>,
    ) -> Self {
        let dir = tempfile::tempdir().unwrap();
        let calib_path = dir.path().join("gripper_calib.json");
        if let Some(text) = initial_calib {
            std::fs::write(&calib_path, text).unwrap();
        }

        let mut cfg = ArmConfig::rebot_dm();
        cfg.collision = None;
        cfg.lease_timeout_ms = 60_000;
        configure_cfg(&mut cfg);

        let sup = Arc::new(ArmSupervisor::new(cfg));
        sup.set_operator_auth_enforced(auth.is_enforced()).await;
        armd::gripper_calib::load_into(&sup, &calib_path).await;
        {
            let mut inner = sup.inner().write().await;
            let mut q = INSPECT;
            q[6] = -0.15;
            inner.measured_positions = q.to_vec();
            inner.commanded_positions = q.to_vec();
            inner.target_positions = q.to_vec();
            configure_inner(&mut inner);
        }

        let ticker = match owner {
            RtOwner::Executor => {
                let mut ecfg = ExecutorConfig::for_tests(Duration::from_millis(5));
                ecfg.alloc_timing = true;
                let _handle = sup
                    .start_executor_with_hooks(ecfg, hooks)
                    .await
                    .expect("start RT executor");
                let dl = Instant::now() + Duration::from_secs(3);
                while sup
                    .hub()
                    .latest()
                    .is_none_or(|s| s.rt.owner.boot.is_zero())
                {
                    assert!(Instant::now() < dl, "executor did not publish initial snapshot");
                    tokio::time::sleep(Duration::from_millis(5)).await;
                }
                assert_eq!(sup.owner_mode(), OWNER_EXECUTOR);
                None
            }
            RtOwner::Legacy => {
                let tick_sup = Arc::clone(&sup);
                Some(tokio::spawn(async move {
                    let mut iv = tokio::time::interval(Duration::from_millis(20));
                    loop {
                        iv.tick().await;
                        tick_sup.tick(0.02).await;
                    }
                }))
            }
        };

        let router = create_router_with_auth(Arc::clone(&sup), auth);
        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();
        let server = tokio::spawn(async move {
            let _ = axum::serve(listener, router).await;
        });

        // Wait until at least one control tick has ingested feedback (needed when a driver is attached).
        let fb_dl = Instant::now() + Duration::from_secs(2);
        while !sup.get_observation().await.feedback_valid {
            assert!(Instant::now() < fb_dl, "{owner:?}: feedback never became valid");
            tokio::time::sleep(Duration::from_millis(5)).await;
        }

        Self {
            owner,
            sup,
            addr,
            _dir: dir,
            calib_path,
            ticker,
            server,
        }
    }

    async fn wait_zero_check_ctx_empty(&self, label: &str) {
        if let Some(h) = self.sup.executor_handle() {
            let dl = Instant::now() + Duration::from_secs(2);
            while h.zero_check_context_count() != 0 {
                if Instant::now() >= dl {
                    panic!(
                        "{label}: expected zero_check_context_count == 0, got {}",
                        h.zero_check_context_count()
                    );
                }
                tokio::time::sleep(Duration::from_millis(10)).await;
            }
        }
    }

    fn assert_zero_rt_allocs(&self, label: &str) {
        if let Some(h) = self.sup.executor_handle() {
            assert_eq!(
                h.stats().total_allocs(),
                AllocCounts::ZERO,
                "{label}: armd-control performed heap operations: {:?}",
                h.stats().total_allocs()
            );
        }
    }

    async fn shutdown(self) {
        if let Some(t) = self.ticker {
            t.abort();
        }
        self.server.abort();
        if self.owner == RtOwner::Executor {
            if let Some(h) = self.sup.executor_handle() {
                h.stop_and_join();
            }
        }
    }
}

/// Controllable RT-capable mock driver for torque cap, stall, timeout, and cancellation tests.
#[derive(Clone)]
struct ZeroCheckDriver {
    state: Arc<Mutex<ZeroCheckDriverState>>,
}

struct ZeroCheckDriverState {
    q: [f32; 7],
    rx_at: [Option<Instant>; 7],
    seqs: [u64; 7],
    torqued: bool,
    /// When `Some(stop_q)`, clamps J7 at `stop_q` and reports `stall_torque_nm` once commanded pushes past it.
    stall_stop_q: Option<f32>,
    stall_torque_nm: f32,
    /// When `true`, J7 slowly moves at 0.01 rad/tick toward open without ever stalling -> triggers `GRIPPER_TIMEOUT`.
    never_stall_creep: bool,
    /// Maximum observed absolute commanded J7 velocity step (rad/s) during seek.
    max_j7_step_rad: f32,
    last_written_j7: Option<f32>,
    /// History of written J7 targets after recording is enabled.
    recorded_j7_targets: Vec<f32>,
    /// Write instants matching `recorded_j7_targets`.
    recorded_j7_at: Vec<Instant>,
    record_targets: bool,
    /// When `Some((age, cached_q))`, holds J7 feedback stale by `age` and reports `cached_q`
    /// without advancing `rx_at[6]`, testing E-stop freshness preservation.
    stale_j7: Option<(Duration, f32)>,
    /// Joint temperature reported for J7 (°C).
    j7_temperature_c: f32,
    /// When `true`, ages all joint feedback timestamps by 2s to trigger `BusLossFallback`.
    bus_loss_stale: bool,
}

impl ZeroCheckDriver {
    fn new(start_j7: f32) -> Self {
        let mut q = INSPECT;
        q[6] = start_j7;
        let now = Instant::now();
        Self {
            state: Arc::new(Mutex::new(ZeroCheckDriverState {
                q,
                rx_at: [Some(now); 7],
                seqs: [1; 7],
                torqued: false,
                stall_stop_q: None,
                stall_torque_nm: 0.45,
                never_stall_creep: false,
                max_j7_step_rad: 0.0,
                last_written_j7: None,
                recorded_j7_targets: Vec::with_capacity(512),
                recorded_j7_at: Vec::with_capacity(512),
                record_targets: false,
                stale_j7: None,
                j7_temperature_c: 30.0,
                bus_loss_stale: false,
            })),
        }
    }
}

armd::memory_rt_ext!(ZeroCheckDriver);

impl ArmDriver for ZeroCheckDriver {
    armd::memory_rt_ext!(accessors);

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: true,
            temperature_feedback: true,
            torque_feedforward: false,
            enable_feedback: true,
            load_feedback: false,
        }
    }

    fn enable_state(&self) -> EnableState {
        if self.state.lock().unwrap().torqued {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn is_enabled(&self) -> bool {
        self.state.lock().unwrap().torqued
    }

    fn feedback_ages(&self) -> Vec<Option<Duration>> {
        let s = self.state.lock().unwrap();
        let n = Instant::now();
        s.rx_at.iter().map(|t| t.map(|t| n.saturating_duration_since(t))).collect()
    }

    fn feedback_instants(&self) -> Vec<Option<Instant>> {
        self.state.lock().unwrap().rx_at.to_vec()
    }

    fn feedback_seqs(&self) -> Vec<u64> {
        self.state.lock().unwrap().seqs.to_vec()
    }

    fn feedback_receive_instants(&self) -> Vec<Option<Instant>> {
        self.state.lock().unwrap().rx_at.to_vec()
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        let s = self.state.lock().unwrap();
        let n = Instant::now();
        out.clear();
        for t in &s.rx_at {
            out.push(t.map(|t| n.saturating_duration_since(t)));
        }
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        let s = self.state.lock().unwrap();
        let n = Instant::now();
        dof == 7 && s.rx_at.iter().all(|t| t.is_some_and(|t| n.saturating_duration_since(t) <= max_age))
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        let s = self.state.lock().unwrap();
        let n = Instant::now();
        out.clear();
        for t in &s.rx_at {
            out.push(t.map(|t| n.saturating_duration_since(t).as_millis() as u64));
        }
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let s = self.state.lock().unwrap();
        out.clear();
        out.extend_from_slice(&s.rx_at);
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        let s = self.state.lock().unwrap();
        out.clear();
        out.extend_from_slice(&s.seqs);
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        let s = self.state.lock().unwrap();
        out.clear();
        out.extend_from_slice(&s.rx_at);
    }

    fn fresh_joint_positions_into(
        &self,
        indices: &[usize],
        max_age: Duration,
        out: &mut [f32],
    ) -> bool {
        if out.len() < indices.len() {
            return false;
        }
        let s = self.state.lock().unwrap();
        let now = Instant::now();
        for (slot, &i) in out.iter_mut().zip(indices.iter()) {
            let Some(&p) = s.q.get(i) else { return false };
            let Some(ts) = s.rx_at.get(i).and_then(|t| *t) else {
                return false;
            };
            if now.saturating_duration_since(ts) > max_age {
                return false;
            }
            *slot = p;
        }
        true
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut out = Vec::with_capacity(7);
        self.read_joint_states_into(&mut out)?;
        Ok(out)
    }

    fn read_joint_states_into(&mut self, out: &mut Vec<JointState>) -> Result<(), ArmDriverError> {
        let mut s = self.state.lock().unwrap();
        let now = Instant::now();
        let j7_torque = if let Some(stop_q) = s.stall_stop_q {
            if s.last_written_j7.is_some_and(|t| t >= stop_q - 1e-4) && (s.q[6] - stop_q).abs() <= 0.02 {
                s.stall_torque_nm
            } else {
                0.02
            }
        } else {
            0.02
        };
        out.clear();
        for i in 0..7 {
            if s.bus_loss_stale {
                s.rx_at[i] = Some(now - Duration::from_secs(2));
            } else if i == 6 {
                if let Some((age, cached_q)) = s.stale_j7 {
                    s.rx_at[6] = Some(now - age);
                    s.q[6] = cached_q;
                } else {
                    s.rx_at[6] = Some(now);
                    s.seqs[6] += 1;
                }
            } else {
                s.rx_at[i] = Some(now);
                s.seqs[i] += 1;
            }
            out.push(JointState {
                position: s.q[i],
                velocity: 0.0,
                torque: if i == 6 { j7_torque } else { 0.0 },
                temperature: if i == 6 { s.j7_temperature_c } else { 30.0 },
            });
        }
        Ok(())
    }

    fn read_joint_states_budgeted(
        &mut self,
        out: &mut Vec<JointState>,
        _deadline: Instant,
        _max_frames: u16,
    ) -> Result<(u16, bool), ArmDriverError> {
        self.read_joint_states_into(out)?;
        Ok((7, false))
    }

    fn read_cached_joint_states_into(&self, out: &mut Vec<JointState>) -> Option<()> {
        let s = self.state.lock().unwrap();
        let j7_torque = if let Some(stop_q) = s.stall_stop_q {
            if s.last_written_j7.is_some_and(|t| t >= stop_q - 1e-4) && (s.q[6] - stop_q).abs() <= 0.02 {
                s.stall_torque_nm
            } else {
                0.02
            }
        } else {
            0.02
        };
        out.clear();
        for i in 0..7 {
            out.push(JointState {
                position: s.q[i],
                velocity: 0.0,
                torque: if i == 6 { j7_torque } else { 0.0 },
                temperature: 30.0,
            });
        }
        Some(())
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        let mut s = self.state.lock().unwrap();
        for (i, t) in targets.iter().enumerate().take(6) {
            s.q[i] = t.position;
        }
        if let Some(t7) = targets.get(6) {
            if let Some(prev) = s.last_written_j7 {
                let step = (t7.position - prev).abs();
                if step > s.max_j7_step_rad {
                    s.max_j7_step_rad = step;
                }
            }
            s.last_written_j7 = Some(t7.position);
            if s.record_targets && s.recorded_j7_targets.len() < s.recorded_j7_targets.capacity() {
                s.recorded_j7_targets.push(t7.position);
                s.recorded_j7_at.push(Instant::now());
            }
            if let Some((_, cached_q)) = s.stale_j7 {
                s.q[6] = cached_q;
            } else if s.never_stall_creep {
                // Oscillate above the stillness-stall threshold without reaching target or
                // making net closing progress -> triggers `GRIPPER_TIMEOUT` right at `timeout_s`.
                s.q[6] = if s.seqs[6].is_multiple_of(2) { -0.08 } else { -0.02 };
            } else if let Some(stop_q) = s.stall_stop_q {
                s.q[6] = t7.position.min(stop_q);
            } else {
                s.q[6] = t7.position;
            }
        }
        Ok(())
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.state.lock().unwrap().torqued = enabled;
        Ok(())
    }

    fn begin_torque_budgeted(
        &mut self,
        enabled: bool,
        _max_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        self.state.lock().unwrap().torqued = enabled;
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }

    fn poll_torque_budgeted(
        &mut self,
        _deadline: Instant,
        _max_frames: u16,
    ) -> Result<TorqueProgress, ArmDriverError> {
        Ok(TorqueProgress::Done(TorqueOutcome::Confirmed))
    }
}

// ---------------------------------------------------------------------------
// 1. Dual-owner WS parity: store_offset=false (pass & fail threshold)
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_pass_and_fail_no_store() {
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        // Case A: stall at +0.05 rad -> pass=true (threshold 0.10)
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            PersistTestHooks::default(),
        )
        .await;
        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-pass", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        let (ack, term, obs) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": false}),
            Duration::from_secs(6),
        )
        .await;
        assert_eq!(ack["status"], "accepted", "{owner:?}: {ack}");
        assert_eq!(term["kind"], "gripper_zero_check", "{owner:?}: {term}");
        assert_eq!(term["state"], "done", "{owner:?}: {term}");
        assert!(term.get("code").is_none_or(Value::is_null), "{owner:?}: {term}");
        assert!(
            (term["stop_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {term}"
        );
        assert!(
            (term["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {term}"
        );
        assert_eq!(term["pass"], json!(true), "{owner:?}: {term}");
        assert!(
            term.get("durability_confirmed").is_none_or(Value::is_null),
            "{owner:?}: {term}"
        );
        assert_eq!(obs["gripper_zero"]["state"], "checked", "{owner:?}: {obs}");
        assert!(
            (obs["gripper_zero"]["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {obs}"
        );
        assert!(!rig.calib_path.exists(), "{owner:?}: store_offset=false must not write file");
        rig.wait_zero_check_ctx_empty("pass_no_store").await;
        rig.assert_zero_rt_allocs("pass_no_store");
        rig.shutdown().await;

        // Case B: stall at -0.30 rad -> pass=false (threshold 0.10)
        let rig2 = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.measured_positions[6] = -0.50;
                inner.commanded_positions[6] = -0.50;
                inner.target_positions[6] = -0.50;
                inner.set_mock_gripper_stall_offset(Some(-0.30));
            },
            PersistTestHooks::default(),
        )
        .await;
        let mut ws2 = connect_ws(rig2.addr, None).await;
        let gen2 = acquire_lease(&mut ws2, "c-fail", false).await;
        let epoch2 = rig2.sup.get_observation().await.epoch_id;
        let ack_t2 = send_cmd(&mut ws2, gen2, epoch2, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t2["type"], "command_ack", "{owner:?}: {ack_t2}");
        let epoch2 = rig2.sup.get_observation().await.epoch_id;

        let (_, term2, _) = run_cmd_to_terminal(
            &mut ws2,
            gen2,
            epoch2,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": false}),
            Duration::from_secs(6),
        )
        .await;
        assert_eq!(term2["state"], "done", "{owner:?}: {term2}");
        assert!(
            (term2["stop_rad"].as_f64().unwrap() - (-0.30)).abs() < 1e-2,
            "{owner:?}: {term2}"
        );
        assert!(
            (term2["offset_rad"].as_f64().unwrap() - (-0.30)).abs() < 1e-2,
            "{owner:?}: {term2}"
        );
        assert_eq!(term2["pass"], json!(false), "{owner:?}: {term2}");
        assert!(!rig2.calib_path.exists());
        rig2.wait_zero_check_ctx_empty("fail_no_store").await;
        rig2.assert_zero_rt_allocs("fail_no_store");
        rig2.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 2. Dual-owner WS parity: store_offset=true persists, shifts policy, bumps rev, refreshes prep_env
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_store_offset_persists_shifts_and_refreshes_prep_env() {
    let client = reqwest::Client::new();
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.05));
            },
            PersistTestHooks::default(),
        )
        .await;

        let cal_before: Value = client
            .get(format!("http://{}/api/v1/gripper/calibration", rig.addr))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let rev_before = cal_before["revision"].as_u64().unwrap();

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-store", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": true}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "done", "{owner:?}: {term}");
        assert_eq!(term["pass"], json!(true), "{owner:?}: {term}");
        assert!(
            (term["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {term}"
        );
        assert_eq!(term["durability_confirmed"], json!(true), "{owner:?}: {term}");
        assert!(
            term.get("durability_warning").is_none_or(Value::is_null),
            "{owner:?}: {term}"
        );

        assert!(rig.calib_path.exists(), "{owner:?}: gripper_calib.json must be written");
        assert!(
            !armd::gripper_calib::pending_path_for(&rig.calib_path).exists(),
            "{owner:?}: no candidate may remain after a successful store"
        );
        let on_disk: Value =
            serde_json::from_str(&std::fs::read_to_string(&rig.calib_path).unwrap()).unwrap();
        assert!(
            (on_disk["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {on_disk}"
        );

        // Wait briefly for PublishedConfig / prep_env update on Executor.
        let dl = Instant::now() + Duration::from_secs(2);
        let cal_after = loop {
            let v: Value = client
                .get(format!("http://{}/api/v1/gripper/calibration", rig.addr))
                .send()
                .await
                .unwrap()
                .json()
                .await
                .unwrap();
            if v["revision"].as_u64() == Some(rev_before + 1) {
                break v;
            }
            assert!(
                Instant::now() < dl,
                "{owner:?}: GET /api/v1/gripper/calibration revision did not bump: {v}"
            );
            tokio::time::sleep(Duration::from_millis(10)).await;
        };
        assert!(
            (cal_after["offset_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {cal_after}"
        );
        assert!(
            (cal_after["policy"]["closed_rad"].as_f64().unwrap() - 0.05).abs() < 1e-2,
            "{owner:?}: {cal_after}"
        );
        assert!(
            (cal_after["policy"]["open_rad"].as_f64().unwrap() - (-5.65)).abs() < 1e-2,
            "{owner:?}: {cal_after}"
        );

        // Second check immediately after persist proves prep_env & session slot are fresh.
        let epoch2 = rig.sup.get_observation().await.epoch_id;
        let (_, term2, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch2,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": false}),
            Duration::from_secs(6),
        )
        .await;
        assert_eq!(term2["state"], "done", "{owner:?}: second check failed: {term2}");

        rig.wait_zero_check_ctx_empty("store_offset").await;
        rig.assert_zero_rt_allocs("store_offset");
        rig.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 3. Dual-owner WS parity: |offset_rad| > 0.5 refuses store without error
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_large_offset_refuses_store() {
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.measured_positions[6] = -0.80;
                inner.commanded_positions[6] = -0.80;
                inner.target_positions[6] = -0.80;
                inner.set_mock_gripper_stall_offset(Some(-0.60));
            },
            PersistTestHooks::default(),
        )
        .await;
        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-large", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": true}),
            Duration::from_secs(6),
        )
        .await;
        assert_eq!(term["state"], "done", "{owner:?}: {term}");
        assert_eq!(term["pass"], json!(false), "{owner:?}: {term}");
        assert!(
            (term["offset_rad"].as_f64().unwrap() - (-0.60)).abs() < 1e-2,
            "{owner:?}: {term}"
        );
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert!(!rig.calib_path.exists(), "{owner:?}: |offset| > 0.5 must not persist");
        rig.wait_zero_check_ctx_empty("large_offset").await;
        rig.assert_zero_rt_allocs("large_offset");
        rig.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 4. Dual-owner conditional operator auth parity (WS + REST)
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_conditional_operator_auth_ws_and_rest_parity() {
    let client = reqwest::Client::new();
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        let auth = OperatorAuth::enforced("123456", 1800);
        let rig = DualRig::start(
            owner,
            auth,
            |_| {},
            |inner| {
                inner.set_mock_gripper_stall_offset(Some(0.04));
            },
            PersistTestHooks::default(),
        )
        .await;
        let base = format!("http://{}", rig.addr);

        // REST Program with store_offset=true -> 403 OPERATOR_REQUIRED
        let r_prog_store = client
            .post(format!("{base}/api/v1/action/gripper_zero_check"))
            .json(&json!({"store_offset": true}))
            .send()
            .await
            .unwrap();
        assert_eq!(r_prog_store.status(), 403, "{owner:?}");
        let r_prog_store_body: Value = r_prog_store.json().await.unwrap();
        assert_eq!(r_prog_store_body["code"], "OPERATOR_REQUIRED", "{owner:?}: {r_prog_store_body}");

        // REST Program with store_offset=false -> 409 LEASE_REQUIRED (never 503 EXECUTOR_ROUTING_PENDING)
        let r_prog_check = client
            .post(format!("{base}/api/v1/action/gripper_zero_check"))
            .json(&json!({"store_offset": false}))
            .send()
            .await
            .unwrap();
        assert_eq!(r_prog_check.status(), 409, "{owner:?}");
        let r_prog_check_body: Value = r_prog_check.json().await.unwrap();
        assert!(
            matches!(r_prog_check_body["code"].as_str(), Some("LEASE_REQUIRED" | "LEASE_ACTIVE")),
            "{owner:?}: {r_prog_check_body}"
        );

        // Unlock operator session
        let unlock: Value = client
            .post(format!("{base}/api/v1/auth/unlock"))
            .json(&json!({"pin": "123456"}))
            .send()
            .await
            .unwrap()
            .json()
            .await
            .unwrap();
        let token = unlock["token"].as_str().unwrap().to_string();

        // REST Operator with store_offset=true -> 409 LEASE_REQUIRED (passes auth, hits lease gate)
        let r_op_store = client
            .post(format!("{base}/api/v1/action/gripper_zero_check"))
            .header(AUTHORIZATION.as_str(), format!("Bearer {token}"))
            .json(&json!({"store_offset": true}))
            .send()
            .await
            .unwrap();
        assert_eq!(r_op_store.status(), 409, "{owner:?}");

        // WS Program client: denied store_offset=true, allowed store_offset=false
        let mut ws_prog = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws_prog, "prog-cli", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws_prog, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        let rej = send_cmd(
            &mut ws_prog,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true}),
        )
        .await;
        assert_eq!(rej["type"], "command_reject", "{owner:?}: {rej}");
        assert_eq!(rej["status"], 403, "{owner:?}: {rej}");
        assert_eq!(rej["code"], "OPERATOR_REQUIRED", "{owner:?}: {rej}");

        let (_, term_prog, _) = run_cmd_to_terminal(
            &mut ws_prog,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": false}),
            Duration::from_secs(6),
        )
        .await;
        assert_eq!(term_prog["state"], "done", "{owner:?}: {term_prog}");
        assert!(!rig.calib_path.exists(), "{owner:?}");
        drop(ws_prog);

        // WS Operator client: allowed store_offset=true and persists
        let mut ws_op = connect_ws(rig.addr, Some(&token)).await;
        let gen_op = acquire_lease(&mut ws_op, "op-cli", true).await;
        let epoch_op = rig.sup.get_observation().await.epoch_id;
        let (_, term_op, _) = run_cmd_to_terminal(
            &mut ws_op,
            gen_op,
            epoch_op,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": true, "threshold_rad": 0.10}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term_op["state"], "done", "{owner:?}: {term_op}");
        assert_eq!(term_op["durability_confirmed"], json!(true), "{owner:?}: {term_op}");
        assert!(rig.calib_path.exists(), "{owner:?}");

        rig.wait_zero_check_ctx_empty("conditional_auth").await;
        rig.assert_zero_rt_allocs("conditional_auth");
        rig.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 5. Dual-owner refusals parity
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_refusals_parity() {
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        // (a) NOT_ARMED, INVALID_COMMAND, LEASE_LOST, EPOCH_MISMATCH, OBJECT_HELD
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |_| {},
            PersistTestHooks::default(),
        )
        .await;
        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-refuse", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;

        // NOT_ARMED before torque enable
        let r_not_armed = send_cmd(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({}),
        )
        .await;
        assert_eq!(r_not_armed["type"], "command_reject", "{owner:?}: {r_not_armed}");
        assert_eq!(r_not_armed["code"], "NOT_ARMED", "{owner:?}: {r_not_armed}");

        // Enable torque
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        // INVALID_COMMAND: non-positive threshold_rad & non-object body
        for bad_body in [json!({"threshold_rad": 0.0}), json!({"threshold_rad": -0.2}), json!("bad")] {
            let r = send_cmd(&mut ws, gen, epoch, "/api/v1/action/gripper_zero_check", bad_body).await;
            assert_eq!(r["type"], "command_reject", "{owner:?}: {r}");
            assert_eq!(r["code"], "INVALID_COMMAND", "{owner:?}: {r}");
        }

        // LEASE_LOST: wrong generation
        let r_lease = send_cmd(
            &mut ws,
            gen + 99,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({}),
        )
        .await;
        assert_eq!(r_lease["type"], "command_reject", "{owner:?}: {r_lease}");
        assert_eq!(r_lease["code"], "LEASE_LOST", "{owner:?}: {r_lease}");

        // EPOCH_MISMATCH: wrong epoch
        let r_epoch = send_cmd(
            &mut ws,
            gen,
            epoch + 99,
            "/api/v1/action/gripper_zero_check",
            json!({}),
        )
        .await;
        assert_eq!(r_epoch["type"], "command_reject", "{owner:?}: {r_epoch}");
        assert_eq!(r_epoch["code"], "EPOCH_MISMATCH", "{owner:?}: {r_epoch}");

        rig.wait_zero_check_ctx_empty("refusals_a").await;
        rig.assert_zero_rt_allocs("refusals_a");
        rig.shutdown().await;

        // (b) OBJECT_HELD
        let rig_held = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            |inner| {
                inner.held = Some(SupHeldObject {
                    label: "cube".into(),
                    spill_safe: false,
                });
            },
            PersistTestHooks::default(),
        )
        .await;
        let mut ws_h = connect_ws(rig_held.addr, None).await;
        let gen_h = acquire_lease(&mut ws_h, "c-held", false).await;
        let ep_h = rig_held.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws_h, gen_h, ep_h, "/api/v1/torque", json!({"enable": true})).await;
        let ep_h = rig_held.sup.get_observation().await.epoch_id;
        let r_held = send_cmd(
            &mut ws_h,
            gen_h,
            ep_h,
            "/api/v1/action/gripper_zero_check",
            json!({}),
        )
        .await;
        assert_eq!(r_held["type"], "command_reject", "{owner:?}: {r_held}");
        assert_eq!(r_held["status"], 409, "{owner:?}: {r_held}");
        assert_eq!(r_held["code"], "OBJECT_HELD", "{owner:?}: {r_held}");
        rig_held.assert_zero_rt_allocs("refusals_held");
        rig_held.shutdown().await;

        // (c) UNSUPPORTED (zero_check_supported == false)
        let rig_unsup = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |cfg| {
                if let Some(p) = cfg.gripper_policy.as_mut() {
                    p.zero_check_supported = false;
                }
            },
            |_| {},
            PersistTestHooks::default(),
        )
        .await;
        let mut ws_u = connect_ws(rig_unsup.addr, None).await;
        let gen_u = acquire_lease(&mut ws_u, "c-unsup", false).await;
        let ep_u = rig_unsup.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws_u, gen_u, ep_u, "/api/v1/torque", json!({"enable": true})).await;
        let ep_u = rig_unsup.sup.get_observation().await.epoch_id;
        let r_unsup = send_cmd(
            &mut ws_u,
            gen_u,
            ep_u,
            "/api/v1/action/gripper_zero_check",
            json!({}),
        )
        .await;
        assert_eq!(r_unsup["type"], "command_reject", "{owner:?}: {r_unsup}");
        assert_eq!(r_unsup["code"], "UNSUPPORTED", "{owner:?}: {r_unsup}");
        rig_unsup.assert_zero_rt_allocs("refusals_unsup");
        rig_unsup.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 6. Dual-owner motion safety: torque cap, speed limit, and GRIPPER_TIMEOUT
// ---------------------------------------------------------------------------

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_timeout_and_torque_cap_speed_limit_parity() {
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        // (a) Torque-triggered stall + speed limit verification on RT driver
        let drv = ZeroCheckDriver::new(-0.30);
        drv.state.lock().unwrap().stall_stop_q = Some(0.03);
        let drv_clone = drv.clone();
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            move |inner| {
                inner.measured_positions[6] = -0.30;
                inner.commanded_positions[6] = -0.30;
                inner.target_positions[6] = -0.30;
                inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv_clone)));
            },
            PersistTestHooks::default(),
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-drv", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;
        {
            let mut s = drv.state.lock().unwrap();
            s.recorded_j7_targets.clear();
            s.recorded_j7_at.clear();
            s.max_j7_step_rad = 0.0;
            s.record_targets = true;
        }

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": false}),
            Duration::from_secs(8),
        )
        .await;
        assert_eq!(term["state"], "done", "{owner:?}: {term}");
        assert!(
            (term["stop_rad"].as_f64().unwrap() - 0.03).abs() < 0.03,
            "{owner:?}: torque stall stop_rad mismatch: {term}"
        );
        assert_eq!(term["pass"], json!(true), "{owner:?}: {term}");
        // Seek speed is 0.3 rad/s (`start_gripper_zero_check`, wire velocity ceiling). Legacy ticks
        // with a fixed dt of 20 ms: every write steps at most 0.3 * 0.02 = 0.006 rad. The executor
        // runs a 5 ms period with monotonic-clock dt: a write steps at most 0.3 rad/s times the
        // time since the previous write, plus one period of clock skew.
        const SEEK_SPEED_RAD_S: f64 = 0.3;
        let nominal_dt_s = match owner {
            RtOwner::Legacy => 0.02,
            RtOwner::Executor => 0.005,
        };
        {
            let s = drv.state.lock().unwrap();
            let (t, at) = (&s.recorded_j7_targets, &s.recorded_j7_at);
            assert_eq!(t.len(), at.len());
            // Closing segment: up to the first retreat write (stall back-off, not seek motion).
            let end = (1..t.len()).find(|&i| t[i] < t[i - 1]).unwrap_or(t.len());
            assert!(end >= 10, "{owner:?}: too few seek writes recorded ({end})");
            for i in 1..end {
                let dq = f64::from(t[i] - t[i - 1]);
                let step_ceiling = match owner {
                    RtOwner::Legacy => SEEK_SPEED_RAD_S * nominal_dt_s,
                    RtOwner::Executor => {
                        SEEK_SPEED_RAD_S * (at[i].duration_since(at[i - 1]).as_secs_f64() + nominal_dt_s)
                    }
                } + 1e-5;
                assert!(
                    dq <= step_ceiling,
                    "{owner:?}: write {i} seek step {dq:.5} rad exceeds ceiling {step_ceiling:.5} rad"
                );
                // Position advances in step with elapsed time: never ahead of 0.3 rad/s.
                let elapsed = at[i].duration_since(at[0]).as_secs_f64();
                let advance = f64::from(t[i] - t[0]);
                assert!(
                    advance <= SEEK_SPEED_RAD_S * (elapsed + nominal_dt_s) * 1.05 + 1e-4,
                    "{owner:?}: write {i} advanced {advance:.4} rad in {elapsed:.3} s (> 0.3 rad/s)"
                );
            }
            let elapsed = at[end - 1].duration_since(at[0]).as_secs_f64();
            let rate = f64::from(t[end - 1] - t[0]) / elapsed;
            assert!(
                (0.8 * SEEK_SPEED_RAD_S..=1.05 * SEEK_SPEED_RAD_S).contains(&rate),
                "{owner:?}: mean seek rate {rate:.3} rad/s not in step with 0.3 rad/s"
            );
        }
        rig.assert_zero_rt_allocs("torque_cap_speed_limit");
        rig.shutdown().await;

        // (b) GRIPPER_TIMEOUT (short travel from -0.05 -> timeout_s ~ 3.0s; session child_deadline must NOT preempt it)
        let drv_to = ZeroCheckDriver::new(-0.05);
        drv_to.state.lock().unwrap().never_stall_creep = true;
        let drv_to_clone = drv_to.clone();
        let rig_to = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            move |inner| {
                inner.measured_positions[6] = -0.05;
                inner.commanded_positions[6] = -0.05;
                inner.target_positions[6] = -0.05;
                inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv_to_clone)));
            },
            PersistTestHooks::default(),
        )
        .await;
        let mut ws_to = connect_ws(rig_to.addr, None).await;
        let gen_to = acquire_lease(&mut ws_to, "c-to", false).await;
        let ep_to = rig_to.sup.get_observation().await.epoch_id;
        let _ = send_cmd(&mut ws_to, gen_to, ep_to, "/api/v1/torque", json!({"enable": true})).await;
        let ep_to = rig_to.sup.get_observation().await.epoch_id;

        let (_, term_to, _) = run_cmd_to_terminal(
            &mut ws_to,
            gen_to,
            ep_to,
            "/api/v1/action/gripper_zero_check",
            json!({"store_offset": false}),
            Duration::from_secs(12),
        )
        .await;
        assert_eq!(term_to["state"], "failed", "{owner:?}: {term_to}");
        assert_eq!(term_to["code"], "GRIPPER_TIMEOUT", "{owner:?}: {term_to}");
        rig_to.assert_zero_rt_allocs("gripper_timeout");
        rig_to.shutdown().await;
    }
}

// ---------------------------------------------------------------------------
// 6b. Obstructed seek: current contract (legacy parity) accepts the obstruction stall as zero
// ---------------------------------------------------------------------------

/// Pins the 1.6.1 contract: an obstruction that stalls the seek before the jaw stop ends the
/// check as `done` with the obstruction position as `stop_rad` / `offset_rad` (here inside
/// `threshold_rad`, so `pass=true`). Both owners must agree.
/// See the `FOLLOW-UP:` note at the completion site in `SupervisorInner::finish_action`.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dual_owner_zero_check_obstructed_seek_stall_accepted_parity() {
    // Obstruction 0.08 rad before the jaw stop: inside `threshold_rad`, so it also passes.
    const OBSTRUCTION_Q: f32 = -0.08;
    let mut results: Vec<(RtOwner, Value)> = Vec::new();
    for owner in [RtOwner::Legacy, RtOwner::Executor] {
        let drv = ZeroCheckDriver::new(-0.30);
        drv.state.lock().unwrap().stall_stop_q = Some(OBSTRUCTION_Q);
        let drv_clone = drv.clone();
        let rig = DualRig::start(
            owner,
            OperatorAuth::disabled(),
            |_| {},
            move |inner| {
                inner.measured_positions[6] = -0.30;
                inner.commanded_positions[6] = -0.30;
                inner.target_positions[6] = -0.30;
                inner.driver = Some(armd::supervisor_lock::DriverSlot::legacy(Box::new(drv_clone)));
            },
            PersistTestHooks::default(),
        )
        .await;

        let mut ws = connect_ws(rig.addr, None).await;
        let gen = acquire_lease(&mut ws, "c-obstruct", false).await;
        let epoch = rig.sup.get_observation().await.epoch_id;
        let ack_t = send_cmd(&mut ws, gen, epoch, "/api/v1/torque", json!({"enable": true})).await;
        assert_eq!(ack_t["type"], "command_ack", "{owner:?}: {ack_t}");
        let epoch = rig.sup.get_observation().await.epoch_id;

        let (_, term, _) = run_cmd_to_terminal(
            &mut ws,
            gen,
            epoch,
            "/api/v1/action/gripper_zero_check",
            json!({"threshold_rad": 0.10, "store_offset": false}),
            Duration::from_secs(8),
        )
        .await;
        // Current contract: the obstruction stall is accepted (not CALIBRATION_OBSTRUCTED).
        assert_eq!(term["state"], "done", "{owner:?}: {term}");
        assert!(term["code"].is_null(), "{owner:?}: {term}");
        assert!(
            (term["stop_rad"].as_f64().unwrap() - f64::from(OBSTRUCTION_Q)).abs() < 0.03,
            "{owner:?}: stop_rad must be the obstruction position: {term}"
        );
        assert!(
            (term["offset_rad"].as_f64().unwrap() - f64::from(OBSTRUCTION_Q)).abs() < 0.03,
            "{owner:?}: {term}"
        );
        assert_eq!(term["pass"], json!(true), "{owner:?}: {term}");
        rig.wait_zero_check_ctx_empty("obstructed_seek").await;
        rig.assert_zero_rt_allocs("obstructed_seek");
        rig.shutdown().await;
        results.push((owner, term));
    }
    let (_, legacy) = &results[0];
    let (_, exec) = &results[1];
    for key in ["state", "code", "pass"] {
        assert_eq!(legacy[key], exec[key], "{key}: legacy {legacy} vs executor {exec}");
    }
    for key in ["stop_rad", "offset_rad"] {
        let (l, e) = (legacy[key].as_f64().unwrap(), exec[key].as_f64().unwrap());
        assert!((l - e).abs() < 0.01, "{key}: legacy {l} vs executor {e}");
    }
}
