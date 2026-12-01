//! Pre-reserved off-thread maintenance request/reply channel and operations.

use super::*;

/// Errors returned by owner-routed maintenance and shutdown operations.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum OwnerError {
    #[error("maintenance queue full")]
    QueueFull,
    #[error("RT executor stopped")]
    Stopped,
    #[error("shutdown has not been confirmed by the RT owner")]
    ShutdownNotConfirmed,
    #[error("RT owner maintenance or shutdown operation timed out")]
    TimedOut,
    #[error("unexpected maintenance reply")]
    Protocol,
}

impl From<OwnerError> for ArmError {
    fn from(e: OwnerError) -> Self {
        let code = match e {
            OwnerError::QueueFull => "MAINTENANCE_BUSY",
            OwnerError::Stopped => "EXECUTOR_STOPPED",
            OwnerError::ShutdownNotConfirmed => "SHUTDOWN_NOT_CONFIRMED",
            OwnerError::TimedOut => "SHUTDOWN_TIMED_OUT",
            OwnerError::Protocol => "INTERNAL",
        };
        ArmError::Rejected { status: 503, code: code.into(), message: e.to_string() }
    }
}

/// Immutable tool/follower/path identity for gripper baseline persistence, captured once before
/// transferring `SupervisorInner` onto `armd-control` so baseline maintenance never clones strings
/// or paths on the control thread.
#[derive(Debug, Clone)]
pub struct BaselineIdentity {
    pub tool_id: String,
    pub tool_config_digest: String,
    pub follower: Option<String>,
    pub path: Option<std::path::PathBuf>,
}

/// Payload returned by [`MaintenanceOp::TakeBaselinePending`] without allocating or freeing on
/// `armd-control`.
pub struct BaselineTakeReply {
    pub moves: Vec<crate::gripper_baseline::MoveRecord>,
    pub current: Option<crate::gripper_baseline::BaselineData>,
    /// `(closed_rad, open_rad, initial_max_nm, calibration_initial_max_nm)` when a gripper policy exists.
    pub policy: Option<(f32, f32, f32, f32)>,
    pub generation: u64,
    pub dirty: bool,
}

/// Bounded maintenance and shutdown operations routed through the single RT owner.
#[allow(clippy::large_enum_variant)] // inline FreeTorqueBaseline keeps RT baseline store zero-alloc
pub enum MaintenanceOp {
    RequestShutdown { deadline: Instant },
    CommitShutdown { token: u64 },
    ShutdownReady,
    PlanningSnapshot,
    Observation,
    ClearFault { expected_epoch: Option<u64> },
    LeaseClearFault {
        connection: super::requests::lease::ConnectionHandle,
        lease_generation: u64,
        supplied_epoch: Option<u64>,
        request_id_valid: bool,
        body_error: Option<&'static str>,
        mit_recovery: bool,
        mit_recovery_started_at: Option<Instant>,
        auth_policy: super::requests::lease::OwnerAuthPolicy,
        operator: crate::auth::OperatorGrant,
    },
    LeaseTorquePreflight {
        connection: super::requests::lease::ConnectionHandle,
        lease_generation: u64,
        supplied_epoch: Option<u64>,
        request_id_valid: bool,
        body_error: Option<&'static str>,
        auth_policy: super::requests::lease::OwnerAuthPolicy,
        operator: crate::auth::OperatorGrant,
    },
    SetJointZeroOffsets {
        offsets: Vec<f32>,
    },
    SetMotorZero { joint: usize },
    TakeBaselinePending {
        fresh_pending: Vec<crate::gripper_baseline::MoveRecord>,
        fresh_samples: Vec<crate::gripper_baseline::MoveSamples>,
    },
    StoreBaseline {
        baseline: crate::gripper_baseline::FreeTorqueBaseline,
        expected_generation: u64,
    },
    MarkBaselineDirty,
    AcknowledgeBaselineWrite { generation: u64 },
    BaselineGeneration,
    TakeCalibrationStroke {
        action: u64,
        child_seq: u32,
        fresh_samples: Vec<crate::gripper_baseline::MoveSamples>,
    },
    StageCalibrationBaseline {
        action: u64,
        candidate: Box<crate::gripper_calib::executor::CalibrationCandidate>,
    },
    Config(Box<super::requests::config::ConfigExchange>),
    RecorderStart {
        op_id: u64,
        max_frames: usize,
        bound_action_id: u64,
    },
    RecorderStop {
        op_id: u64,
        session_id: super::session::SessionId,
        save: bool,
        reason: &'static str,
        require_alive_action_id: u64,
    },
    #[doc(hidden)]
    ProbeOwnedPayload { payload: Box<dyn Any + Send> },
}

/// Reply payload of one [`MaintenanceOp`].
#[allow(clippy::large_enum_variant)] // bounded stack refusal keeps RT ClearFault and baseline zero-alloc
pub enum MaintenanceResult {
    ShutdownRequested(bool),
    ShutdownCommitted(bool),
    ShutdownReady(bool),
    TimedOut,
    PlanningSnapshot(PlanningSnapshot),
    Observation(Box<ArmObservation>),
    FaultCleared(Result<SafetyState, ClearFaultError>),
    LeaseFaultCleared(super::requests::lease::LeaseClearFaultOutcome),
    LeaseTorquePreflight(Result<u64, super::requests::lease::TorquePreflightError>),
    JointZeroOffsetsSet(Result<(), &'static str>),
    MotorZeroSet(Result<(), &'static str>),
    BaselineTaken(BaselineTakeReply),
    BaselineStored(bool),
    BaselineDirtyMarked,
    BaselineWriteAcknowledged(bool),
    BaselineGeneration(u64),
    CalibrationStrokeTaken(Result<Option<crate::gripper_calib::executor::CalibrationStroke>, &'static str>),
    CalibrationBaselineStaged(Result<(), &'static str>),
    StoppedWithCalibrationStroke(crate::gripper_calib::executor::CalibrationStroke),
    Config(Box<super::requests::config::ConfigExchange>),
    StoppedWithConfig(Box<super::requests::config::ConfigExchange>),
    RecorderStarted(Result<super::recorder::RecorderStartAck, super::recorder::RecorderStartError>),
    RecorderStopped(Result<super::recorder::RecorderStopFence, super::recorder::RecorderStopError>),
    ProbeReturned,
    Stopped,
}

pub(super) struct MaintRequest {
    pub(super) id: u64,
    pub(super) op: MaintenanceOp,
    pub(super) caller_deadline: Option<Instant>,
    pub(super) planning_storage: Option<PlanningSnapshot>,
}

impl MaintRequest {
    pub(super) fn new(id: u64, op: MaintenanceOp) -> Self {
        Self::with_deadline(id, op, None)
    }

    fn with_deadline(id: u64, op: MaintenanceOp, caller_deadline: Option<Instant>) -> Self {
        // Executor admission bounds DOF to MAX_DOF and topology is fixed while it owns the arm.
        let planning_storage = matches!(op, MaintenanceOp::PlanningSnapshot).then(|| {
            PlanningSnapshot::with_joint_capacity(Instant::now(), super::mailbox::MAX_DOF)
        });
        Self { id, op, caller_deadline, planning_storage }
    }
}

pub(super) struct MaintReply {
    pub(super) id: u64,
    pub(super) result: MaintenanceResult,
    pub(super) returned_offsets: Option<Vec<f32>>,
    pub(super) returned_probe: Option<Box<dyn Any + Send>>,
    pub(super) returned_driver_config_error: Option<String>,
    pub(super) returned_pending: Option<Vec<crate::gripper_baseline::MoveRecord>>,
    pub(super) returned_samples: Option<Vec<crate::gripper_baseline::MoveSamples>>,
    pub(super) returned_baseline: Option<crate::gripper_baseline::FreeTorqueBaseline>,
    pub(super) returned_planning: Option<PlanningSnapshot>,
}

impl MaintReply {
    pub(super) fn without_payload(id: u64, result: MaintenanceResult) -> Self {
        Self {
            id,
            result,
            returned_offsets: None,
            returned_probe: None,
            returned_driver_config_error: None,
            returned_pending: None,
            returned_samples: None,
            returned_baseline: None,
            returned_planning: None,
        }
    }
}

pub(super) enum MaintWaiter {
    Sync(mpsc::SyncSender<Result<MaintenanceResult, OwnerError>>),
    Async(tokio::sync::oneshot::Sender<Result<MaintenanceResult, OwnerError>>),
}

impl MaintWaiter {
    pub(super) fn deliver(self, r: Result<MaintenanceResult, OwnerError>) {
        match self {
            Self::Sync(tx) => { let _ = tx.send(r); }
            Self::Async(tx) => { let _ = tx.send(r); }
        }
    }
}

pub(super) struct MaintClientInner {
    pub(super) req_tx: Producer<MaintRequest>,
    pub(super) rep_rx: Consumer<MaintReply>,
    pub(super) in_flight: usize,
    pub(super) next_id: u64,
    pub(super) closed: bool,
    pub(super) waiters: HashMap<u64, MaintWaiter>,
    pub(super) exited: Arc<AtomicBool>,
    pub(super) hub: Arc<StateHub>,
}

impl MaintClientInner {
    pub(super) fn pop_all_replies(&mut self) {
        while let Ok(reply) = self.rep_rx.pop() {
            if reply.id != 0 {
                self.in_flight = self.in_flight.saturating_sub(1);
            }
            // Explicitly drop returned payloads here on the off-RT caller/dispatcher thread.
            drop(reply.returned_offsets);
            drop(reply.returned_probe);
            drop(reply.returned_driver_config_error);
            drop(reply.returned_pending);
            drop(reply.returned_samples);
            drop(reply.returned_baseline);
            drop(reply.returned_planning);
            if let Some(waiter) = self.waiters.remove(&reply.id) {
                let res = match reply.result {
                    MaintenanceResult::Stopped | MaintenanceResult::StoppedWithConfig(_)
                    | MaintenanceResult::StoppedWithCalibrationStroke(_) => {
                        Err(OwnerError::Stopped)
                    }
                    MaintenanceResult::TimedOut => Err(OwnerError::TimedOut),
                    MaintenanceResult::Observation(mut obs) => {
                        self.hub.attach_policy_diag(&mut obs);
                        self.hub.attach_action_diag(&mut obs);
                        Ok(MaintenanceResult::Observation(obs))
                    }
                    other => Ok(other),
                };
                waiter.deliver(res);
            }
        }
    }

    pub(super) fn drain_replies_with_hook(&mut self, mut between_pop_and_exit_check: impl FnMut()) {
        self.pop_all_replies();
        between_pop_and_exit_check();
        if self.exited.load(Ordering::Acquire) {
            // Drain once more after observing `exited` (Release -> Acquire): any reply pushed
            // immediately before thread exit (e.g. `CommitShutdown(true)`) is guaranteed visible
            // now and must not be lost to `fail_remaining`.
            self.pop_all_replies();
            self.fail_remaining(OwnerError::Stopped);
        }
    }

    pub(super) fn drain_replies(&mut self) {
        self.drain_replies_with_hook(|| {});
    }

    pub(super) fn fail_remaining(&mut self, err: OwnerError) {
        let remaining = std::mem::take(&mut self.waiters);
        for (_, w) in remaining {
            w.deliver(Err(err.clone()));
        }
    }
}

/// Off-thread client for the pre-reserved 1-to-1 maintenance channel.
pub(crate) struct MaintClient {
    pub(super) inner: super::rt_gate::RtGuardedMutex<MaintClientInner>,
}

// Keep one reply credit available for the owner's retired sample pool at teardown.
const MAINT_REQUEST_LIMIT: usize = MAINT_QUEUE_CAPACITY - 1;

impl MaintClient {
    pub(super) fn new(
        req_tx: Producer<MaintRequest>,
        rep_rx: Consumer<MaintReply>,
        exited: Arc<AtomicBool>,
        hub: Arc<StateHub>,
    ) -> Self {
        Self {
            inner: super::rt_gate::RtGuardedMutex::new("MaintClient::inner", MaintClientInner {
                req_tx,
                rep_rx,
                in_flight: 0,
                next_id: 1,
                closed: false,
                waiters: HashMap::new(),
                exited,
                hub,
            }),
        }
    }

    pub(crate) fn drain_replies(&self) {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).drain_replies();
    }

    pub(super) fn close(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.closed = true;
        g.drain_replies();
    }

    pub(super) fn finish_stopped(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.closed = true;
        g.drain_replies();
        g.fail_remaining(OwnerError::Stopped);
    }

    pub(super) fn call_sync(&self, op: MaintenanceOp) -> Result<MaintenanceResult, OwnerError> {
        self.call_sync_maybe_until(op, None)
    }

    pub(super) fn call_sync_until(
        &self,
        op: MaintenanceOp,
        deadline: Instant,
    ) -> Result<MaintenanceResult, OwnerError> {
        self.call_sync_maybe_until(op, Some(deadline))
    }

    pub(super) fn call_sync_maybe_until(
        &self,
        op: MaintenanceOp,
        deadline: Option<Instant>,
    ) -> Result<MaintenanceResult, OwnerError> {
        if deadline.is_some_and(|dl| Instant::now() >= dl) {
            drop(op);
            return Err(OwnerError::TimedOut);
        }
        let (tx, rx) = mpsc::sync_channel(1);
        let id = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.drain_replies();
            if g.closed || g.exited.load(Ordering::Acquire) || g.req_tx.is_abandoned() {
                drop(op);
                return Err(OwnerError::Stopped);
            }
            if g.in_flight >= MAINT_REQUEST_LIMIT || g.req_tx.is_full() {
                drop(op);
                return Err(OwnerError::QueueFull);
            }
            let id = g.next_id;
            g.next_id += 1;
            if g.req_tx.push(MaintRequest::with_deadline(id, op, deadline)).is_err() {
                return Err(OwnerError::QueueFull);
            }
            g.in_flight += 1;
            g.waiters.insert(id, MaintWaiter::Sync(tx));
            id
        };
        loop {
            let wait = match deadline {
                Some(dl) => {
                    let rem = dl.saturating_duration_since(Instant::now());
                    if rem.is_zero() {
                        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
                        g.drain_replies();
                        if let Ok(res) = rx.try_recv() {
                            return res;
                        }
                        g.waiters.remove(&id);
                        return Err(OwnerError::TimedOut);
                    }
                    rem.min(Duration::from_millis(2))
                }
                None => Duration::from_millis(2),
            };
            match rx.recv_timeout(wait) {
                Ok(res) => return res,
                Err(mpsc::RecvTimeoutError::Timeout) => {
                    self.drain_replies();
                }
                Err(mpsc::RecvTimeoutError::Disconnected) => return Err(OwnerError::Stopped),
            }
        }
    }

    pub(super) async fn call_async(&self, op: MaintenanceOp) -> Result<MaintenanceResult, OwnerError> {
        self.call_async_maybe_until(op, None).await
    }

    pub(super) async fn call_async_until(
        &self,
        op: MaintenanceOp,
        deadline: Instant,
    ) -> Result<MaintenanceResult, OwnerError> {
        self.call_async_maybe_until(op, Some(deadline)).await
    }

    pub(super) async fn call_async_maybe_until(
        &self,
        op: MaintenanceOp,
        deadline: Option<Instant>,
    ) -> Result<MaintenanceResult, OwnerError> {
        if deadline.is_some_and(|dl| Instant::now() >= dl) {
            drop(op);
            return Err(OwnerError::TimedOut);
        }
        let (tx, mut rx) = tokio::sync::oneshot::channel();
        let id = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.drain_replies();
            if g.closed || g.exited.load(Ordering::Acquire) || g.req_tx.is_abandoned() {
                drop(op);
                return Err(OwnerError::Stopped);
            }
            if g.in_flight >= MAINT_REQUEST_LIMIT || g.req_tx.is_full() {
                drop(op);
                return Err(OwnerError::QueueFull);
            }
            let id = g.next_id;
            g.next_id += 1;
            if g.req_tx.push(MaintRequest::with_deadline(id, op, deadline)).is_err() {
                return Err(OwnerError::QueueFull);
            }
            g.in_flight += 1;
            g.waiters.insert(id, MaintWaiter::Async(tx));
            id
        };
        loop {
            let wait = match deadline {
                Some(dl) => {
                    let rem = dl.saturating_duration_since(Instant::now());
                    if rem.is_zero() {
                        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
                        g.drain_replies();
                        if let Ok(res) = rx.try_recv() {
                            return res;
                        }
                        g.waiters.remove(&id);
                        return Err(OwnerError::TimedOut);
                    }
                    rem.min(Duration::from_millis(2))
                }
                None => Duration::from_millis(2),
            };
            match tokio::time::timeout(wait, &mut rx).await {
                Ok(Ok(res)) => return res,
                Ok(Err(_)) => return Err(OwnerError::Stopped),
                Err(_) => self.drain_replies(),
            }
        }
    }

    pub(super) async fn call_try_async(
        &self,
        op: MaintenanceOp,
    ) -> Result<MaintenanceResult, (MaintenanceOp, OwnerError)> {
        let (tx, mut rx) = tokio::sync::oneshot::channel();
        {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.drain_replies();
            if g.closed || g.exited.load(Ordering::Acquire) || g.req_tx.is_abandoned() {
                return Err((op, OwnerError::Stopped));
            }
            if g.in_flight >= MAINT_REQUEST_LIMIT || g.req_tx.is_full() {
                return Err((op, OwnerError::QueueFull));
            }
            let id = g.next_id;
            g.next_id += 1;
            if let Err(rtrb::PushError::Full(req)) = g.req_tx.push(MaintRequest::new(id, op)) {
                return Err((req.op, OwnerError::QueueFull));
            }
            g.in_flight += 1;
            g.waiters.insert(id, MaintWaiter::Async(tx));
        }
        loop {
            match tokio::time::timeout(Duration::from_millis(2), &mut rx).await {
                Ok(Ok(Ok(res))) => return Ok(res),
                Ok(Ok(Err(e))) => return Err((MaintenanceOp::ShutdownReady, e)),
                Ok(Err(_)) => return Err((MaintenanceOp::ShutdownReady, OwnerError::Stopped)),
                Err(_) => self.drain_replies(),
            }
        }
    }
}
