//! Lossless safety interlock for external end-effectors (`BoundedRetention` + `watchdog_park`).
//!
//! Driven by level-triggered reads of [`crate::rt_core::publish::StateHub::latest`] and atomic
//! `estop_state` (NEVER the lossy `telemetry_tx` broadcast channel), implementing:
//! - `ActiveToolSafeOutput::BoundedRetention { max_retention_us: 30_000_000 }` on E-Stop / Fault
//!   while holding (prevents mid-air payload drops; explicit operator vent always overrides);
//! - Retention during `watchdog_park` / lease timeout while the arm is still torqued/moving,
//!   followed by active `release(All, 800ms)` vacuum-break once disarmed/settled (never followed
//!   by `emergency_cut`, which would shut the vent valve prematurely);
//! - Immediate `emergency_cut()` when entering E-Stop / Fault while NOT holding.

use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use tokio::sync::Notify;
use tracing::{info, warn};

use crate::model::ToolIoObservation;
use crate::safety::SafetyState;
use crate::supervisor::ArmSupervisor;

use super::authority::{verify_dispatch_authority, ToolIoAuthority, ToolIoCommandError, ToolIoDispatchKind};
use super::{
    release_and_wait_vent, EndEffectorError, EndEffectorHandle, EndEffectorLinkState,
    EndEffectorZone, DEFAULT_VENT_MS,
};

/// Default E-Stop / Fault bounded retention window (30 s), matching
/// `ActiveToolSafeOutput::BoundedRetention { max_retention_us: 30_000_000 }`.
pub const DEFAULT_ESTOP_RETENTION: Duration = Duration::from_secs(30);
/// Upper bound for holding vacuum while waiting for `watchdog_park` to settle and disarm.
pub const DEFAULT_PARK_RETENTION_MAX: Duration = Duration::from_secs(60);
/// Level-triggered safety interlock poll period (20 Hz, off-RT).
const INTERLOCK_POLL_INTERVAL: Duration = Duration::from_millis(50);

/// Coherent off-RT view of the arm safety, stop, macro, and lease state read from `StateHub` +
/// lock-free supervisor atomics.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ArmSafetyView {
    pub e_stop_latched: bool,
    pub is_fault: bool,
    /// Arm is held by the 1.6.3 SAFE-HOLD route (e.g. `StartupEnergized` or detached SAFE-HOLD).
    pub in_safe_hold: bool,
    /// Whether motion lease enforcement is enabled on the supervisor.
    pub lease_enabled: bool,
    pub lease_active: bool,
    /// Active lease generation (`0` when no lease is held, fenced, or expired).
    pub lease_generation: u64,
    /// Monotonic safety/E-stop epoch observed at sampling time.
    pub epoch: u64,
    /// Monotonic stop generation observed at sampling time.
    pub stop_generation: u64,
    /// Currently running macro action ID, if any (`None` when idle or cancelled).
    pub active_macro_id: Option<u64>,
    pub is_torqued: bool,
    /// Arm joints are within the resting-pose position tolerances (position only).
    pub at_rest: bool,
}

impl ArmSafetyView {
    /// Read a lossless snapshot from `ArmSupervisor` (never uses lossy `telemetry_tx`).
    pub fn sample_from(supervisor: &ArmSupervisor) -> Self {
        let e_stop_latched = supervisor
            .e_stop_latched
            .load(std::sync::atomic::Ordering::Acquire);
        let route_safe_hold = supervisor.safety_route().is_some();
        let mirror_gen = supervisor.lease_generation();
        let fenced_gen = supervisor.atomic_fenced_lease_gen();
        let atomic_epoch = supervisor.estop_epoch();
        let atomic_stop_gen = supervisor.stop_generation();
        if let Some(snap) = supervisor.hub().latest() {
            let now = Instant::now();
            let is_fault = matches!(snap.obs.safety_state, SafetyState::Fault(_));
            let obs_safe_hold = snap
                .obs
                .safe_hold
                .as_ref()
                .is_some_and(|sh| sh.reason != crate::model::SafeHoldReason::None);
            // Use `is_lease_active_at(now)` so expired leases drop immediately, honour lock-free
            // disconnect fences (`fenced_gen >= mirror_gen`), and notice freshly-acquired or
            // released leases before the next tick publishes.
            let lease_active = if mirror_gen == 0 || fenced_gen >= mirror_gen {
                false
            } else if mirror_gen > snap.owner.lease_generation {
                true
            } else {
                snap.owner.is_lease_active_at(now) && mirror_gen == snap.owner.lease_generation
            };
            let lease_generation = if lease_active { mirror_gen } else { 0 };
            let epoch = atomic_epoch.max(snap.owner.epoch);
            let stop_generation = atomic_stop_gen.max(snap.rt.stop_generation);
            let active_macro_id = if snap.rt.owner.macro_state.alive {
                Some(snap.rt.owner.macro_state.active_id)
            } else {
                None
            };
            Self {
                e_stop_latched: e_stop_latched || snap.owner.e_stop_latched,
                is_fault,
                in_safe_hold: route_safe_hold || obs_safe_hold,
                lease_enabled: snap.owner.lease_enabled,
                lease_active,
                lease_generation,
                epoch,
                stop_generation,
                active_macro_id,
                is_torqued: snap.owner.is_torqued,
                at_rest: supervisor.is_at_rest_position_from(&snap),
            }
        } else {
            let (legacy_fault, legacy_epoch, legacy_torqued, legacy_lease_enabled, legacy_macro_id) =
                if supervisor.owner_mode() == crate::supervisor::OWNER_LEGACY {
                    supervisor
                        .inner()
                        .try_read()
                        .ok()
                        .filter(|inner| !inner.detached)
                        .map_or((false, atomic_epoch, false, true, None), |inner| {
                            (
                                matches!(inner.safety.state(), SafetyState::Fault(_)),
                                atomic_epoch.max(inner.safety.epoch_id()),
                                inner.is_torqued,
                                inner.lease_enabled,
                                inner.macro_run.as_ref().map(|m| m.id),
                            )
                        })
                } else {
                    (false, atomic_epoch, false, true, None)
                };
            let lease_active = mirror_gen != 0 && fenced_gen < mirror_gen;
            Self {
                e_stop_latched,
                is_fault: legacy_fault,
                in_safe_hold: route_safe_hold,
                lease_enabled: legacy_lease_enabled,
                lease_active,
                lease_generation: if lease_active { mirror_gen } else { 0 },
                epoch: legacy_epoch,
                stop_generation: atomic_stop_gen,
                active_macro_id: legacy_macro_id,
                is_torqued: legacy_torqued,
                at_rest: false,
            }
        }
    }

    #[inline]
    pub fn is_estop_or_fault(self) -> bool {
        self.e_stop_latched || self.is_fault || self.in_safe_hold
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SafetyMode {
    Normal,
    EStopRetention { deadline: Instant },
    ParkRetention { deadline: Instant },
    Released,
}

const ALL_ZONES_MASK: u32 = 0b11;

fn zone_mask(zone: EndEffectorZone) -> u32 {
    match zone {
        EndEffectorZone::All => ALL_ZONES_MASK,
        EndEffectorZone::Zone(z) if (1..=32).contains(&z) => 1u32 << (z - 1),
        EndEffectorZone::Zone(_) => 0,
    }
}

fn mask_to_zone(mask: u32) -> EndEffectorZone {
    match mask {
        0b01 => EndEffectorZone::Zone(1),
        0b10 => EndEffectorZone::Zone(2),
        _ => EndEffectorZone::All,
    }
}

#[derive(Debug)]
struct SafetyInner {
    mode: SafetyMode,
    /// Zones commanded ON and not explicitly released; preserved across link drops as
    /// unknown/holding so disconnects never collapse into idle or latch Released.
    commanded_mask: u32,
    /// Zones explicitly released during the current safety episode so releasing one zone
    /// leaves other holding zones under retention + keepalive (B6).
    released_mask: u32,
    idle_estop_cut_sent: bool,
    /// Tracks previous `view.is_torqued` to detect the `true -> false` falling edge when an
    /// operator clicks Unload / Park while keeping the browser tab (and lease) open.
    was_torqued: bool,
}

impl Default for SafetyInner {
    fn default() -> Self {
        Self {
            mode: SafetyMode::Normal,
            commanded_mask: 0,
            released_mask: 0,
            idle_estop_cut_sent: false,
            was_torqued: false,
        }
    }
}

/// Configuration for [`ToolIoRuntime`] safety interlock windows.
#[derive(Debug, Clone, Copy)]
pub struct ToolIoSafetyConfig {
    pub estop_retention: Duration,
    pub park_retention_max: Duration,
    pub vent_ms: u32,
}

impl Default for ToolIoSafetyConfig {
    fn default() -> Self {
        Self {
            estop_retention: DEFAULT_ESTOP_RETENTION,
            park_retention_max: DEFAULT_PARK_RETENTION_MAX,
            vent_ms: DEFAULT_VENT_MS,
        }
    }
}

/// Action decided by pure state-machine step, executed off-lock.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum InterlockAction {
    None,
    /// Stop pump immediately (only when NOT holding on E-Stop/Fault).
    EmergencyCutIdle,
    /// Release vacuum with vent pulse and wait `vent_ms` (park settled or retention expired).
    ReleaseAndWaitVent {
        zone: EndEffectorZone,
        vent_ms: u32,
        reason: &'static str,
    },
}

/// Runtime owner wrapping an [`EndEffectorHandle`] together with its safety retention state.
pub struct ToolIoRuntime {
    ee: EndEffectorHandle,
    cfg: ToolIoSafetyConfig,
    safety: Mutex<SafetyInner>,
    stop_notify: Notify,
    // Serialize decisions with commands so an already-decided idle cut cannot follow a vent.
    commands: tokio::sync::Mutex<()>,
}

impl ToolIoRuntime {
    pub fn new(ee: EndEffectorHandle, cfg: ToolIoSafetyConfig) -> Arc<Self> {
        Arc::new(Self {
            ee,
            cfg,
            safety: Mutex::new(SafetyInner::default()),
            stop_notify: Notify::new(),
            commands: tokio::sync::Mutex::new(()),
        })
    }

    pub fn handle(&self) -> &EndEffectorHandle {
        &self.ee
    }

    pub fn config(&self) -> ToolIoSafetyConfig {
        self.cfg
    }

    /// True while safety interlock is holding vacuum under `EStopRetention` or `ParkRetention`.
    pub fn is_retention_active(&self) -> bool {
        let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
        matches!(
            guard.mode,
            SafetyMode::EStopRetention { .. } | SafetyMode::ParkRetention { .. }
        )
    }

    /// Gate for the lease-free `/api/v1/tool/io/release` escape hatch (operator-auth on REST).
    ///
    /// Permitted during E-Stop/Fault, during bounded (disarmed / E-Stop) retention, or when no
    /// lease is held AND the arm is disarmed. Refused while the arm is still torqued without a
    /// lease (e.g. `watchdog_park` carrying the payload under `ParkRetention`) and during normal
    /// leased operation, so a workpiece is never dropped mid-move by a lease-free request.
    pub fn allow_lease_free_release(&self, view: ArmSafetyView) -> bool {
        if view.is_estop_or_fault() {
            return true;
        }
        let estop_retention = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            matches!(guard.mode, SafetyMode::EStopRetention { .. })
        };
        estop_retention || (!view.lease_active && !view.is_torqued)
    }

    /// Spawn the off-RT level-triggered safety interlock task linked to `supervisor`.
    pub fn spawn_interlock(self: &Arc<Self>, supervisor: Arc<ArmSupervisor>) {
        let rt = Arc::clone(self);
        tokio::spawn(async move {
            let mut ticker = tokio::time::interval(INTERLOCK_POLL_INTERVAL);
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                tokio::select! {
                    _ = rt.stop_notify.notified() => break,
                    _ = ticker.tick() => {
                        rt.step_interlock_from(&supervisor).await;
                    }
                }
            }
        });
    }

    /// Project the current adapter + safety retention state into [`ToolIoObservation`].
    pub fn observation(&self) -> ToolIoObservation {
        let st = self.ee.state();
        let now = Instant::now();
        let (retention_active, retention_remaining_s) = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            match guard.mode {
                SafetyMode::EStopRetention { deadline } => {
                    let rem = deadline.saturating_duration_since(now).as_secs_f64();
                    (true, Some((rem * 10.0).round() / 10.0))
                }
                SafetyMode::ParkRetention { .. } => (true, None),
                SafetyMode::Normal | SafetyMode::Released => (false, None),
            }
        };

        let link = match st.link {
            EndEffectorLinkState::Disconnected => "disconnected",
            EndEffectorLinkState::Connecting => "connecting",
            EndEffectorLinkState::Ready => "ready",
            EndEffectorLinkState::ControlBusy => "control_busy",
            EndEffectorLinkState::Preempted => "preempted",
        };

        ToolIoObservation {
            kind: st.kind,
            link: link.to_string(),
            vacuum: st.vacuum,
            vacuum_engaged: st.vacuum_engaged,
            actuating_mask: st.actuating_mask,
            venting_mask: st.venting_mask,
            engaged_mask: st.engaged_mask,
            retention_active,
            retention_remaining_s,
            last_error: st.last_error,
            vendor_diag: st.vendor_diag,
        }
    }

    /// Test-only unguarded engage (production callers MUST use [`Self::engage_authorized`]).
    #[cfg(any(test, feature = "testing"))]
    pub async fn engage(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.engage_locked(zone, hold_ms).await
    }

    /// Authoritative engage: verifies `authority` against live safety, stop generation, epoch,
    /// disconnect fences, lease generation, and macro liveness AFTER acquiring `commands`.
    pub async fn engage_authorized(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::Engage,
            || Ok(()),
        )?;
        self.engage_locked(zone, hold_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn engage_locked(
        &self,
        zone: EndEffectorZone,
        hold_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let mask = zone_mask(zone);
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Normal;
            guard.released_mask &= !mask;
            guard.idle_estop_cut_sent = false;
        }
        self.ee.set_keepalive_enabled(true);
        let res = self.ee.engage(zone, hold_ms).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask |= mask;
        }
        res
    }

    /// Test-only unguarded release (production callers MUST use [`Self::release_authorized`]).
    #[cfg(any(test, feature = "testing"))]
    pub async fn release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.release_locked(zone, vent_ms).await
    }

    /// Authoritative standard release (vent pulse without waiting for full vent completion).
    pub async fn release_authorized(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::Release,
            || Ok(()),
        )?;
        self.release_locked(zone, vent_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn release_locked(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let ms = vent_ms.unwrap_or(self.cfg.vent_ms).max(1);
        let res = self.ee.release(zone, Some(ms)).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zone_mask(zone);
        }
        res
    }

    /// Test-only unguarded explicit release (production callers MUST use
    /// [`Self::explicit_release_authorized`]).
    #[cfg(any(test, feature = "testing"))]
    pub async fn explicit_release(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.explicit_release_locked(zone, vent_ms).await
    }

    /// Authoritative operator escape hatch: after acquiring `commands`, rechecks operator auth,
    /// closed connection fence, `allow_lease_free_release`, safety epoch, and lease ownership.
    pub async fn explicit_release_authorized<F>(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
        recheck_auth: F,
    ) -> Result<(), ToolIoCommandError>
    where
        F: FnOnce() -> Result<(), &'static str>,
    {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::Release,
            recheck_auth,
        )?;
        self.explicit_release_locked(zone, vent_ms)
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn explicit_release_locked(
        &self,
        zone: EndEffectorZone,
        vent_ms: Option<u32>,
    ) -> Result<(), EndEffectorError> {
        let zmask = zone_mask(zone);
        let ms = vent_ms.unwrap_or(self.cfg.vent_ms).max(1);
        if zone == EndEffectorZone::All {
            {
                let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
                guard.mode = SafetyMode::Released;
                guard.commanded_mask = 0;
                guard.released_mask = ALL_ZONES_MASK;
            }
            self.ee.set_keepalive_enabled(false);
            return match self.ee.release(EndEffectorZone::All, Some(ms)).await {
                Ok(()) => Ok(()),
                Err(e) => {
                    warn!("Explicit suction release failed ({e}); issuing emergency_cut fallback");
                    self.ee.emergency_cut().await
                }
            };
        }

        // Single-zone escape release (B6): never fall back to whole-tool emergency_cut on failure,
        // and only latch whole-tool Released / disable keepalive once no other zone remains holding.
        self.ee.release(zone, Some(ms)).await?;
        let state = self.ee.state();
        let remaining_mask = {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zmask;
            guard.released_mask |= zmask;
            let live_mask = if state.link == EndEffectorLinkState::Ready {
                state.actuating_mask
            } else {
                state.actuating_mask | guard.commanded_mask
            };
            let remaining = live_mask & !guard.released_mask;
            if remaining == 0 {
                guard.mode = SafetyMode::Released;
            }
            remaining
        };
        self.ee.set_keepalive_enabled(remaining_mask != 0);
        Ok(())
    }

    /// Failure cleanup samples current safety & lease state synchronously under `commands`:
    /// the 20 Hz interlock may not yet have entered retention when a macro aborts on E-Stop,
    /// Fault, SAFE-HOLD, lease loss (`watchdog_park`), or off-rest protective disarm.
    pub async fn cleanup_after_failure(&self, supervisor: &ArmSupervisor, vent_ms: u32) {
        let _command = self.commands.lock().await;
        let view = ArmSafetyView::sample_from(supervisor);
        let lease_lost = view.lease_enabled && !view.lease_active;
        if view.is_estop_or_fault() || lease_lost || !view.is_torqued {
            if !view.is_torqued && !view.at_rest && self.ee.state().is_holding_output() {
                let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
                guard.was_torqued = true;
            }
            self.apply_interlock(view, Instant::now()).await;
            if self.is_retention_active() || !self.ee.state().is_holding_output() {
                return;
            }
        }
        if self.is_retention_active() || !self.ee.state().is_holding_output() {
            return;
        }
        if let Err(e) = self.release_all_and_wait_vent_locked(vent_ms).await {
            warn!("Suction failure cleanup release failed: {e}");
        }
    }

    /// Complete a whole-tool vent during verified-rest daemon shutdown or SAFE-HOLD teardown.
    pub async fn release_all_and_wait_vent_for_teardown(
        &self,
        vent_ms: u32,
    ) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.release_all_and_wait_vent_locked(vent_ms).await
    }

    /// Authoritative zone release waiting the full physical `vent_ms` before returning.
    pub async fn release_zone_and_wait_vent_authorized(
        &self,
        zone: EndEffectorZone,
        vent_ms: u32,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::Release,
            || Ok(()),
        )?;
        if zone == EndEffectorZone::All {
            return self
                .release_all_and_wait_vent_locked(vent_ms)
                .await
                .map_err(ToolIoCommandError::EndEffector);
        }
        let res = release_and_wait_vent(self.ee.as_ref(), zone, vent_ms.max(1)).await;
        if res.is_ok() {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.commanded_mask &= !zone_mask(zone);
        }
        res.map_err(ToolIoCommandError::EndEffector)
    }

    async fn release_all_and_wait_vent_locked(&self, vent_ms: u32) -> Result<(), EndEffectorError> {
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Released;
            guard.commanded_mask = 0;
            guard.released_mask = ALL_ZONES_MASK;
        }
        self.ee.set_keepalive_enabled(false);
        release_and_wait_vent(self.ee.as_ref(), EndEffectorZone::All, vent_ms.max(1)).await
    }

    /// Test-only unguarded pump cut (production callers MUST use [`Self::emergency_cut_authorized`]).
    #[cfg(any(test, feature = "testing"))]
    pub async fn emergency_cut(&self) -> Result<(), EndEffectorError> {
        let _command = self.commands.lock().await;
        self.emergency_cut_locked().await
    }

    /// Authoritative immediate pump cut (no vent pulse).
    pub async fn emergency_cut_authorized(
        &self,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::EmergencyCut,
            || Ok(()),
        )?;
        self.emergency_cut_locked()
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    async fn emergency_cut_locked(&self) -> Result<(), EndEffectorError> {
        {
            let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            guard.mode = SafetyMode::Released;
            guard.commanded_mask = 0;
            guard.released_mask = ALL_ZONES_MASK;
        }
        self.ee.set_keepalive_enabled(false);
        self.ee.emergency_cut().await
    }

    /// Test-only unguarded takeover (production callers MUST use [`Self::takeover_authorized`]).
    #[cfg(any(test, feature = "testing"))]
    pub async fn takeover(&self) -> Result<(), EndEffectorError> {
        self.ee.takeover().await
    }

    /// Authoritative control reclaim (`&force=1`) after `Preempted` or `ControlBusy`.
    pub async fn takeover_authorized(
        &self,
        authority: ToolIoAuthority,
        supervisor: &ArmSupervisor,
    ) -> Result<(), ToolIoCommandError> {
        let _command = self.commands.lock().await;
        let live = ArmSafetyView::sample_from(supervisor);
        verify_dispatch_authority(
            self,
            supervisor,
            live,
            authority,
            ToolIoDispatchKind::Takeover,
            || Ok(()),
        )?;
        self.ee
            .takeover()
            .await
            .map_err(ToolIoCommandError::EndEffector)
    }

    /// Stop the background safety interlock task and cleanly shut down the underlying adapter.
    pub async fn shutdown(&self) {
        self.stop_notify.notify_waiters();
        self.ee.shutdown().await;
    }

    /// Sample live safety state AFTER acquiring the command mutex so interlock actions never run
    /// on a pre-wait stale snapshot.
    pub async fn step_interlock_from(&self, supervisor: &ArmSupervisor) {
        let _command = self.commands.lock().await;
        let view = ArmSafetyView::sample_from(supervisor);
        self.apply_interlock(view, Instant::now()).await;
    }

    /// Execute one deterministic interlock transition step (used by unit tests with synthetic views).
    pub async fn step_interlock(&self, view: ArmSafetyView, now: Instant) {
        let _command = self.commands.lock().await;
        self.apply_interlock(view, now).await;
    }

    async fn apply_interlock(&self, view: ArmSafetyView, now: Instant) {
        let state = self.ee.state();
        let link_ready = state.link == EndEffectorLinkState::Ready;
        let (commanded_mask, released_mask) = {
            let guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
            (guard.commanded_mask, guard.released_mask)
        };
        let raw_mask = if link_ready {
            state.actuating_mask
        } else {
            state.actuating_mask | commanded_mask
        };
        let active_holding_mask = raw_mask & !released_mask;
        let holding = active_holding_mask != 0 || (state.vacuum && released_mask == 0);
        // An acknowledged drop may still be venting. Leave its physical pulse intact,
        // including a normal release immediately followed by a safety stop.
        if !holding && state.venting_mask != 0 { return; }
        let (action, keepalive_target) =
            self.evaluate_transition(view, holding, active_holding_mask, link_ready, now);
        self.ee.set_keepalive_enabled(keepalive_target);

        match action {
            InterlockAction::None => {}
            InterlockAction::EmergencyCutIdle => {
                if let Err(e) = self.ee.emergency_cut().await {
                    warn!("Tool I/O idle E-Stop emergency_cut failed: {e}");
                }
            }
            InterlockAction::ReleaseAndWaitVent { zone, vent_ms, reason } => {
                info!("Tool I/O safety interlock releasing vacuum ({reason}, zone={zone:?}, vent={vent_ms} ms)");
                {
                    let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
                    guard.commanded_mask = 0;
                    guard.released_mask = ALL_ZONES_MASK;
                }
                if let Err(e) = release_and_wait_vent(self.ee.as_ref(), zone, vent_ms).await {
                    warn!("Tool I/O safety release failed ({reason}: {e}); falling back to emergency_cut");
                    let _ = self.ee.emergency_cut().await;
                }
            }
        }
    }

    fn evaluate_transition(
        &self,
        view: ArmSafetyView,
        holding: bool,
        active_holding_mask: u32,
        link_ready: bool,
        now: Instant,
    ) -> (InterlockAction, bool) {
        let mut guard = self.safety.lock().unwrap_or_else(|e| e.into_inner());
        let prev_torqued = guard.was_torqued;
        guard.was_torqued = view.is_torqued;
        let release_zone = mask_to_zone(active_holding_mask);

        if view.is_estop_or_fault() {
            // Released already guarantees pump-off (or a pending release). Do not close
            // its vent on the next poll; a fresh engage resets this latch.
            if guard.mode == SafetyMode::Released {
                return (InterlockAction::None, false);
            }
            if !holding {
                // Never latch Released or fire an OOB HTTP stop solely because the link dropped.
                if !link_ready {
                    return (InterlockAction::None, true);
                }
                guard.mode = SafetyMode::Released;
                let action = if !guard.idle_estop_cut_sent {
                    guard.idle_estop_cut_sent = true;
                    InterlockAction::EmergencyCutIdle
                } else {
                    InterlockAction::None
                };
                return (action, false);
            }

            // Holding while in E-Stop / Fault -> BoundedRetention (default 30 s).
            guard.idle_estop_cut_sent = false;
            match guard.mode {
                SafetyMode::EStopRetention { deadline } => {
                    if now >= deadline {
                        guard.mode = SafetyMode::Released;
                        (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason: "estop_bounded_retention_expired",
                            },
                            false,
                        )
                    } else {
                        (InterlockAction::None, true)
                    }
                }
                SafetyMode::Released => (InterlockAction::None, false),
                SafetyMode::Normal | SafetyMode::ParkRetention { .. } => {
                    let deadline = now + self.cfg.estop_retention;
                    guard.mode = SafetyMode::EStopRetention { deadline };
                    info!(
                        "Entering BoundedRetention ({:.1} s) for active suction during E-Stop/Fault",
                        self.cfg.estop_retention.as_secs_f64()
                    );
                    (InterlockAction::None, true)
                }
            }
        } else {
            // Clear of E-Stop and Fault.
            guard.idle_estop_cut_sent = false;

            // Arm disarmed while holding. Vent only once the arm sits at the rest pose (controlled
            // Unload / Park stow). A torque-off away from rest (protective disable or enable
            // rollback without a latched Fault) enters BoundedRetention instead of dropping the
            // payload immediately. Disarmed bench testing with a lease (no falling edge, not in
            // retention) is unaffected.
            if !view.is_torqued && holding && guard.mode != SafetyMode::Released {
                let in_hold = matches!(guard.mode, SafetyMode::EStopRetention { .. });
                if prev_torqued || in_hold || !view.lease_active {
                    let reason = if view.lease_active { "unload_disarmed_release" } else { "park_disarmed_release" };
                    if view.at_rest {
                        guard.mode = SafetyMode::Released;
                        return (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason,
                            },
                            false,
                        );
                    }
                    return match guard.mode {
                        SafetyMode::EStopRetention { deadline } if now >= deadline => {
                            guard.mode = SafetyMode::Released;
                            (
                                InterlockAction::ReleaseAndWaitVent {
                                    zone: release_zone,
                                    vent_ms: self.cfg.vent_ms,
                                    reason: "disarmed_off_rest_retention_expired",
                                },
                                false,
                            )
                        }
                        SafetyMode::EStopRetention { .. } => (InterlockAction::None, true),
                        _ => {
                            guard.mode = SafetyMode::EStopRetention { deadline: now + self.cfg.estop_retention };
                            warn!(
                                "Arm disarmed away from rest while holding suction; BoundedRetention ({:.1} s)",
                                self.cfg.estop_retention.as_secs_f64()
                            );
                            (InterlockAction::None, true)
                        }
                    };
                }
            }

            if view.lease_active {
                if !holding || guard.mode != SafetyMode::Released {
                    guard.mode = SafetyMode::Normal;
                    if !holding {
                        guard.released_mask = 0;
                    }
                }
                return (InterlockAction::None, guard.mode != SafetyMode::Released);
            }

            // No active lease (browser closed / lease timeout / watchdog_park / unload).
            if !holding {
                guard.mode = SafetyMode::Normal;
                guard.released_mask = 0;
                return (InterlockAction::None, true);
            }

            if !view.is_torqued {
                // Disarmed + holding was handled above; only `Released` reaches here.
                return (InterlockAction::None, false);
            }

            // Arm is still torqued (e.g. moving during watchdog_park): retain vacuum so payload
            // is NOT dropped mid-air, bounded by `park_retention_max`.
            match guard.mode {
                SafetyMode::ParkRetention { deadline } => {
                    if now >= deadline {
                        guard.mode = SafetyMode::Released;
                        (
                            InterlockAction::ReleaseAndWaitVent {
                                zone: release_zone,
                                vent_ms: self.cfg.vent_ms,
                                reason: "park_retention_max_expired",
                            },
                            false,
                        )
                    } else {
                        (InterlockAction::None, true)
                    }
                }
                SafetyMode::Released => (InterlockAction::None, false),
                SafetyMode::Normal | SafetyMode::EStopRetention { .. } => {
                    guard.mode = SafetyMode::ParkRetention {
                        deadline: now + self.cfg.park_retention_max,
                    };
                    (InterlockAction::None, true)
                }
            }
        }
    }
}

#[cfg(test)]
#[path = "safety_tests.rs"]
mod tests;
