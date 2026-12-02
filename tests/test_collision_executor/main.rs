use std::future::pending;
use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use armd::collision::CollisionPolicy;
use armd::diagnostics::alloc::{AllocCounts, TimedAlloc};
use armd::driver::{ArmDriver, ArmDriverError, DriverCapabilities, EnableState, JointTarget};
use armd::model::JointState;
use armd::rt_core::executor::{ExecutorClock, ExecutorConfig, PersistTestHooks};
use armd::{create_router, ArmConfig, ArmSupervisor, OperatorAuth};
use axum::serve::Listener;
use futures_util::{SinkExt, StreamExt};
use serde_json::{json, Value};
use tokio::io::DuplexStream;
use tokio_tungstenite::{client_async, tungstenite::Message, WebSocketStream};

#[path = "../common/mod.rs"]
mod common;

#[global_allocator]
static ALLOCATOR: TimedAlloc = TimedAlloc;

const PERIOD: Duration = Duration::from_millis(10);
const ACTION_DURATION_S: f64 = 2.0;
const RESIDUAL_NM: f32 = 12.0;

/// Ideal servo with fresh feedback on each poll and an optional contact on J1.
struct CollisionDriver {
    reports_torque: bool,
    contact: Arc<AtomicBool>,
    positions: [f32; 7],
    cached: [JointState; 7],
    enabled: bool,
    sampled_at: Instant,
    sample_seq: u64,
}

impl CollisionDriver {
    fn new(reports_torque: bool, contact: Arc<AtomicBool>) -> Self {
        Self {
            reports_torque,
            contact,
            positions: common::INSPECT,
            cached: [JointState::default(); 7],
            enabled: false,
            sampled_at: Instant::now(),
            sample_seq: 0,
        }
    }
}

armd::memory_rt_ext!(CollisionDriver);

impl ArmDriver for CollisionDriver {
    armd::memory_rt_ext!(accessors);

    fn capabilities(&self) -> DriverCapabilities {
        DriverCapabilities {
            velocity_feedback: true,
            torque_feedback: self.reports_torque,
            temperature_feedback: true,
            enable_feedback: true,
            ..DriverCapabilities::default()
        }
    }

    fn supports_rt_executor(&self) -> Result<(), &'static str> {
        Ok(())
    }

    fn enable_state(&self) -> EnableState {
        if self.enabled {
            EnableState::Enabled
        } else {
            EnableState::Disabled
        }
    }

    fn is_feedback_valid(&self) -> bool {
        true
    }

    fn set_torque(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        self.enabled = enabled;
        Ok(())
    }

    fn write_joint_targets(&mut self, targets: &[JointTarget]) -> Result<(), ArmDriverError> {
        for (position, target) in self.positions.iter_mut().zip(targets) {
            *position = target.position;
        }
        Ok(())
    }

    fn read_joint_states(&mut self) -> Result<Vec<JointState>, ArmDriverError> {
        let mut states = Vec::with_capacity(self.positions.len());
        self.read_joint_states_into(&mut states)?;
        Ok(states)
    }

    fn read_joint_states_into(
        &mut self,
        states: &mut Vec<JointState>,
    ) -> Result<(), ArmDriverError> {
        self.sampled_at = Instant::now();
        self.sample_seq += 1;
        let q = std::array::from_fn(|i| self.positions[i]);
        let gravity = armd::compute_gravity_torques(&q).unwrap();
        let contact = self.contact.load(Ordering::Acquire);
        for (i, position) in self.positions.iter().copied().enumerate() {
            let torque = if self.reports_torque {
                gravity.get(i).copied().unwrap_or_default()
                    + if i == 0 && contact { RESIDUAL_NM } else { 0.0 }
            } else {
                0.0
            };
            self.cached[i] = JointState {
                position,
                velocity: 0.0,
                torque,
                temperature: 30.0,
            };
        }
        states.clear();
        states.extend_from_slice(&self.cached);
        Ok(())
    }

    fn read_cached_joint_states_into(&self, states: &mut Vec<JointState>) -> Option<()> {
        (self.sample_seq > 0).then(|| {
            states.clear();
            states.extend_from_slice(&self.cached);
        })
    }

    fn feedback_all_within(&self, dof: usize, max_age: Duration) -> bool {
        dof == self.positions.len() && self.sampled_at.elapsed() <= max_age
    }

    fn feedback_ages_into(&self, out: &mut Vec<Option<Duration>>) {
        out.clear();
        out.resize(self.positions.len(), Some(self.sampled_at.elapsed()));
    }

    fn feedback_age_ms_into(&self, out: &mut Vec<Option<u64>>) {
        out.clear();
        out.resize(
            self.positions.len(),
            Some(self.sampled_at.elapsed().as_millis() as u64),
        );
    }

    fn feedback_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        out.clear();
        out.resize(self.positions.len(), Some(self.sampled_at));
    }

    fn feedback_receive_instants_into(&self, out: &mut Vec<Option<Instant>>) {
        self.feedback_instants_into(out);
    }

    fn feedback_seqs_into(&self, out: &mut Vec<u64>) {
        out.clear();
        out.resize(self.positions.len(), self.sample_seq);
    }
}

/// Drives Axum's HTTP upgrade and the real WS handler over an in-memory byte stream.
struct TestListener(Option<DuplexStream>);

impl Listener for TestListener {
    type Io = DuplexStream;
    type Addr = ();

    async fn accept(&mut self) -> (Self::Io, Self::Addr) {
        match self.0.take() {
            Some(stream) => (stream, ()),
            None => pending().await,
        }
    }

    fn local_addr(&self) -> io::Result<()> {
        Ok(())
    }
}

async fn ws_reply(ws: &mut WebSocketStream<DuplexStream>, request: Value, types: &[&str]) -> Value {
    ws.send(Message::Text(request.to_string().into()))
        .await
        .unwrap();
    tokio::time::timeout(Duration::from_secs(3), async {
        loop {
            let frame = ws.next().await.unwrap().unwrap();
            let reply: Value = serde_json::from_str(frame.to_text().unwrap()).unwrap();
            if reply["type"]
                .as_str()
                .is_some_and(|kind| types.contains(&kind))
            {
                return reply;
            }
        }
    })
    .await
    .expect("timed out waiting for collision WS reply")
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cold_executor_collision_ws_checks_driver_capability_and_matches_legacy() {
    for (executor, reports_torque) in [(true, true), (true, false), (false, true), (false, false)] {
        let driver = CollisionDriver::new(reports_torque, Arc::new(AtomicBool::new(false)));
        let sup = Arc::new(ArmSupervisor::new(ArmConfig::rebot_dm()).with_driver(Box::new(driver)));
        // Start the executor before any legacy ticks. The legacy owner normally captures
        // config after it has polled the driver, so tick it before the comparison.
        let handle = if executor {
            Some(
                sup.start_executor(ExecutorConfig::for_tests(PERIOD))
                    .await
                    .unwrap(),
            )
        } else {
            sup.tick(PERIOD.as_secs_f64()).await;
            None
        };
        let before = sup.published_config().await.unwrap().collision_revision;
        let app = create_router(sup.clone(), OperatorAuth::disabled());
        let (client, server) = tokio::io::duplex(16 * 1024);
        let server =
            tokio::spawn(
                async move { axum::serve(TestListener(Some(server)), app).await.unwrap() },
            );
        let (mut ws, _) = client_async("ws://armd.test/api/v1/ws", client)
            .await
            .unwrap();
        let lease = ws_reply(
            &mut ws,
            json!({"type": "acquire_lease", "client_id": "collision-test"}),
            &["lease_granted", "lease_rejected"],
        )
        .await;
        assert_eq!(lease["type"], "lease_granted", "{lease}");
        let generation = lease["generation"].as_u64().unwrap();
        let epoch = sup.get_observation().await.epoch_id;
        let reply = ws_reply(
            &mut ws,
            json!({
                "type": "command",
                "request_id": 1,
                "generation": generation,
                "epoch_id": epoch,
                "path": "/api/v1/safety/collision",
                "body": {"enabled": true}
            }),
            &["command_ack", "command_reject"],
        )
        .await;

        drop(ws);
        server.abort();
        if let Some(handle) = handle {
            handle.stop_and_join();
        }

        if reports_torque {
            assert_eq!(reply["type"], "command_ack", "executor={executor}: {reply}");
            assert_eq!(reply["collision"]["enabled"], true, "{reply}");
            assert_eq!(reply["collision"]["available"], true, "{reply}");
            assert_eq!(reply["collision"]["revision"], before + 1, "{reply}");
        } else {
            assert_eq!(
                reply["type"], "command_reject",
                "executor={executor}: {reply}"
            );
            assert_eq!(reply["code"], "UNSUPPORTED", "{reply}");
        }
    }
}

/// Allows exactly the requested number of releases, then parks the executor.
struct ReleaseClock {
    started_at: Instant,
    state: Mutex<(u64, u64)>,
    advanced: Condvar,
}

impl ReleaseClock {
    fn new() -> Self {
        Self {
            started_at: Instant::now(),
            state: Mutex::new((0, 0)),
            advanced: Condvar::new(),
        }
    }

    async fn run_releases(&self, count: u64, stats: &armd::rt_core::executor::ExecutorStats) {
        let expected = stats.completed_releases.load(Ordering::Acquire) + count;
        self.allow_releases(count);
        tokio::time::timeout(Duration::from_secs(3), async {
            while stats.completed_releases.load(Ordering::Acquire) < expected {
                tokio::time::sleep(Duration::from_millis(1)).await;
            }
        })
        .await
        .expect("executor did not complete the requested releases");
    }

    fn allow_releases(&self, count: u64) {
        self.state.lock().unwrap().1 += count * PERIOD.as_nanos() as u64;
        self.advanced.notify_all();
    }
}

impl ExecutorClock for ReleaseClock {
    fn now(&self) -> Instant {
        self.started_at + Duration::from_nanos(self.now_ns())
    }

    fn now_ns(&self) -> u64 {
        self.state.lock().unwrap().0
    }

    fn sleep_until_ns(&self, target: u64, stop: &AtomicBool) -> bool {
        let mut state = self.state.lock().unwrap();
        if state.0 >= target {
            return false;
        }
        while state.1 < target && !stop.load(Ordering::Acquire) {
            state = self.advanced.wait(state).unwrap();
        }
        state.0 = target;
        true
    }

    fn sleep(&self, duration: Duration, _stop: &AtomicBool) {
        self.state.lock().unwrap().0 += duration.as_nanos() as u64;
    }

    fn wake(&self) {
        let _state = self.state.lock().unwrap();
        self.advanced.notify_all();
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn executor_collision_trip_during_jog_does_not_allocate_or_free() {
    use armd::diagnostics::blackbox::{self, BlackBox, Sink};
    use armd::driver::rt_contract::testing::{PostReadySetup, arm_executor_stepped};
    use std::sync::atomic::AtomicU64;

    struct Discard;
    impl Sink for Discard {
        fn write_line(&mut self, _: &[u8], _: bool) -> std::io::Result<()> {
            Ok(())
        }
    }

    let contact = Arc::new(AtomicBool::new(false));
    let driver = CollisionDriver::new(true, contact.clone());
    let config = ArmConfig {
        collision: Some(CollisionPolicy {
            enabled: true,
            persist_ticks: 2,
            ..CollisionPolicy::default()
        }),
        ..ArmConfig::rebot_dm()
    };
    let sup = ArmSupervisor::new(config).with_driver(Box::new(driver));
    {
        let mut inner = sup.inner().write().await;
        inner.lease_enabled = false;
        inner.commanded_positions.copy_from_slice(&common::INSPECT);
        inner.measured_positions.copy_from_slice(&common::INSPECT);
    }
    let action_id = Arc::new(AtomicU64::new(0));
    let writer_action_id = Arc::clone(&action_id);
    let setup = PostReadySetup::new(move |inner, _| {
        let id = inner.test_start_zero_heap_jog_rt(0.1, ACTION_DURATION_S);
        writer_action_id.store(id, Ordering::Release);
    });

    let clock = Arc::new(ReleaseClock::new());
    let mut config = ExecutorConfig::for_tests(PERIOD);
    config.alloc_timing = true;
    let handle = sup
        .start_executor_with_hooks(
            config,
            PersistTestHooks {
                clock: Some(clock.clone()),
                after_release_fixture_setup: Some(setup.hook()),
                ..Default::default()
            },
        )
        .await
        .unwrap();
    let recorder = blackbox::spawn_recorder(&sup, BlackBox::start(Discard, 1, std::time::Instant::now()).unwrap()).unwrap();
    arm_executor_stepped(&handle, || clock.allow_releases(1)).await;
    setup.request();

    clock.run_releases(4, handle.stats()).await;
    assert!(setup.applied());
    let action_id = action_id.load(Ordering::Acquire);
    let running = sup.hub().latest().unwrap();
    assert!(running
        .obs
        .action
        .as_ref()
        .is_some_and(|a| a.id == action_id && a.is_running()));
    assert!(!running.obs.collision.as_ref().unwrap().active);
    drop(running);

    contact.store(true, Ordering::Release);
    clock.run_releases(1, handle.stats()).await;
    assert!(
        !sup.hub()
            .latest()
            .unwrap()
            .obs
            .collision
            .as_ref()
            .unwrap()
            .active
    );
    let before_trip = handle.stats().total_allocs();
    clock.run_releases(1, handle.stats()).await;
    let trip_allocs = handle.stats().total_allocs().delta_since(before_trip);
    let tripped = sup.hub().latest().unwrap();
    handle.stop_and_join();
    recorder.abort();

    let action = tripped.obs.action.as_ref().unwrap();
    assert_eq!(
        (action.id, action.state.as_str(), action.code.as_deref()),
        (action_id, "failed", Some("COLLISION"))
    );
    assert_eq!(
        action.message.as_deref(),
        Some("Collision on joint 1: residual 12.00 N·m above threshold 6.00 N·m"),
    );
    let hold = tripped.obs.collision.as_ref().unwrap();
    assert!(hold.active);
    assert_eq!(hold.joint, Some(1));
    assert_eq!(hold.trips_in_window, 1);
    assert_eq!(
        trip_allocs,
        AllocCounts::ZERO,
        "collision trip release heap operations"
    );
}
