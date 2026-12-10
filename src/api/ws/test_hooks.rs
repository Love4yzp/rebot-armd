use super::*;
use std::collections::HashSet;

/// Runs the real managed Park worker without opening a WebSocket.
#[doc(hidden)]
pub async fn run_test_managed_park_worker(
    supervisor: Arc<ArmSupervisor>,
    client: crate::rt_core::broker::ClientId,
    request: crate::rt_core::broker::RequestId,
    action: crate::rt_core::broker::ActionId,
    deadline: Instant,
) {
    park_continuation::run(
        supervisor,
        Arc::new(AtomicBool::new(false)),
        client,
        request,
        action,
        deadline,
    )
    .await;
}

/// Test hook: pause (ms) between stamping a delayed command ack with the current epoch and
/// enqueueing it. 0 (no pause) outside tests.
pub static TEST_ACK_STAMP_DELAY_MS: AtomicU64 = AtomicU64::new(0);

/// Test hook: pause (ms) after `acquire_lease` releases the owner lock and before enqueueing
/// `lease_granted` onto `ordinary_out_tx`, allowing heartbeat-triggered `lease_lost` to race ahead.
pub static TEST_LEASE_GRANTED_DELAY_MS: AtomicU64 = AtomicU64::new(0);

/// Test hook: pause (ms) after a deferred action install (`complete_pending_plan` /
/// `complete_pending_replay` / `complete_macro_check`) releases the owner lock and before
/// enqueueing its `command_ack` onto `ordinary_out_tx`, allowing a concurrent Stop/terminal to
/// race against the ACK gate. 0 (no pause) outside tests.
#[doc(hidden)]
pub static TEST_DEFERRED_ACK_DELAY_MS: AtomicU64 = AtomicU64::new(0);

pub(super) static TEST_WS_WRITE_HOOKS_ACTIVE: AtomicBool = AtomicBool::new(false);
pub(super) static TEST_WS_WRITE_PAUSED_CONNS: LazyLock<Mutex<HashMap<String, usize>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));
pub(super) static TEST_WS_WRITE_STALL_ONCE_CONNS: LazyLock<Mutex<HashSet<String>>> =
    LazyLock::new(|| Mutex::new(HashSet::new()));
pub(super) static TEST_WS_WRITE_TRACE_CONNS: LazyLock<Mutex<HashMap<String, Vec<String>>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));
pub(super) static TEST_WS_WRITE_TIMEOUT_CONNS: LazyLock<Mutex<HashMap<String, Duration>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));
pub(super) static TEST_WS_WRITE_UNPAUSE: LazyLock<tokio::sync::Notify> = LazyLock::new(tokio::sync::Notify::new);

pub(super) static TEST_WS_WORKER_BEFORE_LOCK_ACTIVE: AtomicBool = AtomicBool::new(false);
pub(super) static TEST_WS_WORKER_BEFORE_LOCK_CONNS: LazyLock<Mutex<HashMap<String, usize>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));
pub(super) static TEST_WS_WORKER_BEFORE_LOCK_UNPAUSE: LazyLock<tokio::sync::Notify> =
    LazyLock::new(tokio::sync::Notify::new);

pub(super) static TEST_WS_BLOCKING_PLAN_ACTIVE: AtomicBool = AtomicBool::new(false);
pub(super) static TEST_WS_BLOCKING_PLAN_STATE: LazyLock<(Mutex<HashMap<String, usize>>, std::sync::Condvar)> =
    LazyLock::new(|| (Mutex::new(HashMap::new()), std::sync::Condvar::new()));
pub(super) static TEST_WS_CONN_BY_SUP: LazyLock<Mutex<HashMap<usize, String>>> =
    LazyLock::new(|| Mutex::new(HashMap::new()));

/// Test hook: active WS connection handle (`"connection:N"`) registered for `sup`, so parallel
/// single-process tests can key blocking-plan pause hooks without colliding on `"connection:1"`.
pub fn test_ws_connection_id_for_supervisor(sup: &Arc<ArmSupervisor>) -> Option<String> {
    TEST_WS_CONN_BY_SUP.lock().unwrap_or_else(|e| e.into_inner()).get(&(Arc::as_ptr(sup) as usize)).cloned()
}

/// Test hook: pause or unpause `spawn_blocking` planners for a specific connection ID so tests
/// can disconnect deterministically mid-planning and then release a late blocking result.
pub fn set_test_ws_blocking_plan_paused(connection_id: &str, paused: bool) {
    let (lock, cvar) = &*TEST_WS_BLOCKING_PLAN_STATE;
    {
        let mut map = lock.lock().unwrap_or_else(|e| e.into_inner());
        if paused { map.entry(connection_id.to_owned()).or_insert(0); } else { map.remove(connection_id); }
        TEST_WS_BLOCKING_PLAN_ACTIVE.store(!map.is_empty(), Ordering::Release);
    }
    if !paused { cvar.notify_all(); }
}

/// Test hook: number of `spawn_blocking` planner threads currently paused for `connection_id`.
pub fn test_ws_blocking_plan_blocked_count(connection_id: &str) -> usize {
    TEST_WS_BLOCKING_PLAN_STATE.0.lock().unwrap_or_else(|e| e.into_inner()).get(connection_id).copied().unwrap_or(0)
}

pub(super) fn maybe_pause_blocking_plan(connection_id: &str) {
    if !TEST_WS_BLOCKING_PLAN_ACTIVE.load(Ordering::Acquire) { return; }
    let (lock, cvar) = &*TEST_WS_BLOCKING_PLAN_STATE;
    let mut map = lock.lock().unwrap_or_else(|e| e.into_inner());
    if !map.contains_key(connection_id) { return; }
    if let Some(c) = map.get_mut(connection_id) { *c += 1; }
    while map.contains_key(connection_id) { map = cvar.wait(map).unwrap_or_else(|e| e.into_inner()); }
    if let Some(c) = map.get_mut(connection_id) { *c = c.saturating_sub(1); }
}

/// Test hook: pause or unpause the ordinary worker right after popping a frame and before
/// acquiring `supervisor.inner().write()` for a specific connection ID.
pub fn set_test_ws_worker_before_lock_paused(connection_id: &str, paused: bool) {
    {
        let mut map = TEST_WS_WORKER_BEFORE_LOCK_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        if paused {
            map.entry(connection_id.to_owned()).or_insert(0);
        } else {
            map.remove(connection_id);
        }
        TEST_WS_WORKER_BEFORE_LOCK_ACTIVE.store(!map.is_empty(), Ordering::Release);
    }
    if !paused {
        TEST_WS_WORKER_BEFORE_LOCK_UNPAUSE.notify_waiters();
    }
}

/// Test hook: number of ordinary workers currently paused before acquiring `inner.write()` for `connection_id`.
pub fn test_ws_worker_before_lock_blocked_count(connection_id: &str) -> usize {
    TEST_WS_WORKER_BEFORE_LOCK_CONNS
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .get(connection_id)
        .copied()
        .unwrap_or(0)
}

pub(super) async fn maybe_pause_worker_before_lock(connection_id: &str) {
    if !TEST_WS_WORKER_BEFORE_LOCK_ACTIVE.load(Ordering::Acquire) {
        return;
    }
    let is_paused = || {
        TEST_WS_WORKER_BEFORE_LOCK_CONNS
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .contains_key(connection_id)
    };
    if !is_paused() {
        return;
    }
    struct WorkerBlockedGuard(String);
    impl Drop for WorkerBlockedGuard {
        fn drop(&mut self) {
            let mut map = TEST_WS_WORKER_BEFORE_LOCK_CONNS.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(c) = map.get_mut(&self.0) {
                *c = c.saturating_sub(1);
            }
        }
    }
    {
        let mut map = TEST_WS_WORKER_BEFORE_LOCK_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(c) = map.get_mut(connection_id) {
            *c += 1;
        }
    }
    let _guard = WorkerBlockedGuard(connection_id.to_owned());
    while is_paused() {
        let notified = TEST_WS_WORKER_BEFORE_LOCK_UNPAUSE.notified();
        if !is_paused() {
            break;
        }
        notified.await;
    }
}

pub(super) fn refresh_write_hooks_active() {
    let paused = !TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner()).is_empty();
    let stall_once = !TEST_WS_WRITE_STALL_ONCE_CONNS.lock().unwrap_or_else(|e| e.into_inner()).is_empty();
    let traced = !TEST_WS_WRITE_TRACE_CONNS.lock().unwrap_or_else(|e| e.into_inner()).is_empty();
    let timed = !TEST_WS_WRITE_TIMEOUT_CONNS.lock().unwrap_or_else(|e| e.into_inner()).is_empty();
    TEST_WS_WRITE_HOOKS_ACTIVE.store(paused || stall_once || traced || timed, Ordering::Release);
}

/// Test hook: stall ONLY the next outbound WebSocket write on `connection_id` until its
/// bounded timeout abandons it; subsequent writes proceed normally.
#[doc(hidden)]
pub fn set_test_ws_write_stall_once(connection_id: &str, enabled: bool) {
    {
        let mut set = TEST_WS_WRITE_STALL_ONCE_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        if enabled {
            set.insert(connection_id.to_owned());
        } else {
            set.remove(connection_id);
        }
    }
    refresh_write_hooks_active();
}

/// Test hook: record attempted outbound WebSocket frame kinds (`text:<type>`, `close:<reason>`)
/// for `connection_id` in exact attempt order.
#[doc(hidden)]
pub fn enable_test_ws_write_trace(connection_id: &str) {
    {
        let mut map = TEST_WS_WRITE_TRACE_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        map.insert(connection_id.to_owned(), Vec::new());
    }
    refresh_write_hooks_active();
}

/// Test hook: take and stop recording attempted outbound frame labels for `connection_id`.
#[doc(hidden)]
pub fn take_test_ws_write_trace(connection_id: &str) -> Vec<String> {
    let trace = {
        let mut map = TEST_WS_WRITE_TRACE_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        map.remove(connection_id).unwrap_or_default()
    };
    refresh_write_hooks_active();
    trace
}

pub(super) fn record_test_ws_write_attempt(connection_id: &str, msg: &Message) {
    let mut map = TEST_WS_WRITE_TRACE_CONNS.lock().unwrap_or_else(|e| e.into_inner());
    let Some(log) = map.get_mut(connection_id) else { return; };
    let label = match msg {
        Message::Text(txt) => {
            let ty = serde_json::from_str::<Value>(txt)
                .ok()
                .and_then(|v| v.get("type").and_then(Value::as_str).map(str::to_owned))
                .unwrap_or_else(|| "observation".to_owned());
            format!("text:{ty}")
        }
        Message::Close(Some(cf)) => format!("close:{}", cf.reason),
        Message::Close(None) => "close:".to_owned(),
        _ => "other".to_owned(),
    };
    log.push(label);
}

/// Test hook: pause or unpause outbound WebSocket writes for a single connection ID.
pub fn set_test_ws_write_paused(connection_id: &str, paused: bool) {
    {
        let mut map = TEST_WS_WRITE_PAUSED_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        if paused {
            map.entry(connection_id.to_owned()).or_insert(0);
        } else {
            map.remove(connection_id);
        }
    }
    refresh_write_hooks_active();
    if !paused {
        TEST_WS_WRITE_UNPAUSE.notify_waiters();
    }
}

/// Test hook: override the bounded per-write timeout for a single connection ID.
pub fn set_test_ws_write_timeout(connection_id: &str, timeout: Option<Duration>) {
    {
        let mut map = TEST_WS_WRITE_TIMEOUT_CONNS.lock().unwrap_or_else(|e| e.into_inner());
        match timeout {
            Some(dur) => { map.insert(connection_id.to_owned(), dur); }
            None => { map.remove(connection_id); }
        }
    }
    refresh_write_hooks_active();
}

/// Test hook: number of writer tasks currently blocked in a simulated write stall for `connection_id`.
pub fn test_ws_writer_blocked_count(connection_id: &str) -> usize {
    TEST_WS_WRITE_PAUSED_CONNS
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .get(connection_id)
        .copied()
        .unwrap_or(0)
}

pub(super) async fn test_ack_stamp_delay() {
    let ms = TEST_ACK_STAMP_DELAY_MS.load(Ordering::Relaxed);
    if ms > 0 { tokio::time::sleep(Duration::from_millis(ms)).await; }
}

/// Test hook (fix7 7): runs right before a prepared WS action is submitted to the RT broker (after
/// every off-RT check), so a test can move the camera epoch between submission and installation.
static TEST_WS_BEFORE_ACTION_SUBMIT: Mutex<Option<Arc<dyn Fn() + Send + Sync>>> = Mutex::new(None);

pub fn set_test_ws_before_action_submit(hook: Option<Arc<dyn Fn() + Send + Sync>>) {
    *TEST_WS_BEFORE_ACTION_SUBMIT.lock().unwrap_or_else(|e| e.into_inner()) = hook;
}

pub(super) fn maybe_before_action_submit() {
    let hook = TEST_WS_BEFORE_ACTION_SUBMIT.lock().unwrap_or_else(|e| e.into_inner()).clone();
    if let Some(h) = hook { h(); }
}

