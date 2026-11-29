//! Control tick entry wrappers, budget synchronization, and driver tick I/O helpers.

#[allow(unused_imports)]
use super::*;

impl SupervisorInner {
    pub(super) fn tick_control_inner(
        &mut self,
        dt: f64,
        release_deadline: Option<Instant>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> f64 {
        let opened = self.begin_driver_release_accounting();
        let timestamp = self.tick_control_output(dt, release_deadline, now_fn);
        if opened {
            self.end_driver_release_accounting();
        }
        timestamp
    }


    /// One control tick and its observation ([`Self::tick_control`], then
    /// [`Self::current_observation`] at the tick's timestamp).
    pub fn tick(&mut self, dt: f64) -> ArmObservation {
        let timestamp = self.tick_control(dt);
        let mut obs = ArmObservation::blank();
        self.fill_observation(timestamp, &mut obs);
        obs
    }

    /// [`Self::tick`] bounded by an explicit control release deadline (`now`, `release_deadline`)
    /// so TX start-cutoffs never run past `release_deadline - publish_margin`.
    pub fn tick_with_release_deadline(
        &mut self,
        dt: f64,
        now: Instant,
        release_deadline: Instant,
    ) -> ArmObservation {
        let timestamp = self.tick_control_with_deadline(dt, now, release_deadline);
        let mut obs = ArmObservation::blank();
        self.fill_observation(timestamp, &mut obs);
        obs
    }

    /// Effective per-release budgeted TX attempt cap used to initialize [`crate::rt_core::budget::ReleaseBudget`].
    pub(crate) fn release_tx_budget_limit(&self) -> u16 {
        let cfg_max = self
            .config
            .damiao_tx_budget()
            .max_frames
            .min(u16::MAX as usize) as u16;
        self.driver
            .as_ref()
            .and_then(|d| {
                d.try_with_ref_recover(|drv| drv.tx().tx_budget_max_frames())
                    .flatten()
            })
            .unwrap_or(cfg_max)
    }

    /// Snapshots the driver's current `(rx_frames, tx_attempts)` consumed in this control release
    /// and monotonically tightens the driver's remaining RX/TX caps from `budget`.
    ///
    /// Returns `Some((0, 0))` when no driver is attached, `Some(before)` when the snapshot and
    /// cap tightening succeeded, and `None` if the driver lock was contended/unavailable (callers
    /// must then run under the most conservative cap and `charge_driver_budget_after` must not
    /// post-charge cumulative driver counters).
    #[inline]
    pub(crate) fn sync_driver_budget_before(
        &mut self,
        budget: &crate::rt_core::budget::ReleaseBudget,
    ) -> Option<(u16, u16)> {
        let Some(d) = self.driver.as_mut() else {
            return Some((0, 0));
        };
        let rx_rem = budget.rx_remaining();
        let tx_rem = budget.tx_remaining();
        let apply = |drv: &mut dyn ArmDriver| {
            let before = drv.tx().release_budget_consumed();
            drv.tx_mut().sync_release_budget_limits(rx_rem, tx_rem);
            before
        };
        d.try_with_mut(apply).ok()
    }

    /// Charges the driver's newly consumed `(rx_frames, tx_attempts)` since `before` into `budget`.
    ///
    /// When `before` is `None` (pre-snapshot failed under contention), cumulative driver counters
    /// are NEVER read or charged so earlier-in-release usage cannot be double-charged; only the
    /// explicit incremental `(reported_rx, rx_exhausted)` and `reported_tx` from this step apply.
    #[inline]
    pub(crate) fn charge_driver_budget_after(
        &self,
        budget: &mut crate::rt_core::budget::ReleaseBudget,
        before: Option<(u16, u16)>,
        reported_rx: u16,
        rx_exhausted: bool,
        reported_tx: u16,
    ) {
        let (rx_delta, tx_delta) = match before {
            Some(before) => {
                let after = self
                    .driver
                    .as_ref()
                    .and_then(|d| d.try_with_ref_recover(|drv| drv.tx().release_budget_consumed()))
                    .unwrap_or(before);
                (
                    after.0.saturating_sub(before.0).max(reported_rx),
                    after.1.saturating_sub(before.1).max(reported_tx),
                )
            }
            None => (reported_rx, reported_tx),
        };
        if rx_delta > 0 || rx_exhausted {
            budget.charge_rx(rx_delta, rx_exhausted);
        }
        if tx_delta > 0 {
            budget.charge_tx(tx_delta);
        }
    }

    /// Arms conservative in-borrow `(rx=0, tx=0)` cap installation and incremental accounting when
    /// a pre-snapshot failed under contention (`before.is_none()`).
    #[inline]
    pub(crate) fn arm_conservative_cap_if_contended(&mut self, before: Option<(u16, u16)>) {
        self.pending_conservative_tx_cap = before.is_none();
        self.conservative_step_rx_delta = 0;
        self.conservative_step_tx_delta = 0;
    }

    /// Disarms conservative in-borrow capping and returns the incremental `(rx, tx)` deltas
    /// accumulated during any driver borrow that ran after a contended pre-snapshot.
    #[inline]
    pub(crate) fn take_conservative_step_deltas(&mut self) -> (u16, u16) {
        self.pending_conservative_tx_cap = false;
        let out = (
            self.conservative_step_rx_delta,
            self.conservative_step_tx_delta,
        );
        self.conservative_step_rx_delta = 0;
        self.conservative_step_tx_delta = 0;
        out
    }

    /// One control tick without building the observation; returns the tick's observation
    /// timestamp (the recording sample's). The control loop fills its published sample with
    /// [`Self::fill_observation`] at this timestamp.
    pub fn tick_control(&mut self, dt: f64) -> f64 {
        let mut sys_now = Instant::now;
        self.tick_control_inner(dt, None, &mut sys_now)
    }

    /// [`Self::tick_control`] bounded by an explicit control release deadline (`now`,
    /// `release_deadline`) so TX start-cutoffs never run past `release_deadline - publish_margin`.
    pub fn tick_control_with_deadline(&mut self, dt: f64, now: Instant, release_deadline: Instant) -> f64 {
        let mut fixed_now = move || now;
        self.tick_control_inner(dt, Some(release_deadline), &mut fixed_now)
    }

    /// [`Self::tick_control`] bounded by `release_deadline` with a live monotonic clock sampler
    /// `now_fn` so pre-step and transmit-point macro deadline checks always take fresh clock reads.
    pub fn tick_control_with_clock(
        &mut self,
        dt: f64,
        now_fn: &mut dyn FnMut() -> Instant,
        release_deadline: Instant,
    ) -> f64 {
        self.tick_control_inner(dt, Some(release_deadline), now_fn)
    }

    /// Legacy [`Self::tick_control`] with an injected clock sampler (for deterministic tests of
    /// mid-tick deadline checks without release-deadline capping).
    #[doc(hidden)]
    pub fn tick_control_legacy_with_clock(
        &mut self,
        dt: f64,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> f64 {
        self.tick_control_inner(dt, None, now_fn)
    }

    /// Zero-lock immutable borrow in `DriverSlot::Exclusive`; non-blocking `try_with_ref` in
    /// `DriverSlot::Legacy` to check `supports_rt_executor()` without invoking it during
    /// `install_driver` (preserves handover-preflight stall test semantics).
    #[inline]
    pub(crate) fn driver_supports_rt_executor_nonblocking(&self) -> bool {
        self.driver.as_ref().is_some_and(|d| {
            d.try_with_ref(|drv| drv.supports_rt_executor().is_ok())
                .unwrap_or(false)
        })
    }

    /// Zero-lock immutable borrow in `DriverSlot::Exclusive`; non-blocking `try_read` when
    /// `rt_executor_owned` or `nonblocking_driver_release` in `DriverSlot::Legacy`; blocking
    /// `read` on ordinary legacy releases.
    #[inline]
    pub(crate) fn read_driver_for_tick(
        &self,
    ) -> Option<crate::supervisor_lock::DriverReadGuard<'_>> {
        let d = self.driver.as_ref()?;
        if self.rt_executor_owned || self.nonblocking_driver_release {
            d.try_read()
        } else {
            d.read()
        }
    }

    /// Zero-lock mutable borrow in `DriverSlot::Exclusive`; non-blocking `try_write` when
    /// `rt_executor_owned` or `nonblocking_driver_release` in `DriverSlot::Legacy`; blocking
    /// `write` on ordinary legacy releases.
    #[inline]
    pub(crate) fn write_driver_for_tick(
        &mut self,
    ) -> Option<crate::supervisor_lock::DriverWriteGuard<'_>> {
        let d = self.driver.as_mut()?;
        if self.rt_executor_owned || self.nonblocking_driver_release {
            d.try_write()
        } else {
            d.write()
        }
    }

    /// Computes the single per-tick TX cutoff ONCE in the owner:
    ///   `effective_cutoff = min(control-release deadline, active action/macro parent & child deadlines)`
    /// translated into the driver clock domain using conservative driver-clock-first,
    /// live-owner-clock-second sampling. Rejects expired release cutoffs BEFORE staging any driver
    /// deadline. Safety/stopped holds are never clipped by an action deadline.
    #[inline(never)]
    pub(super) fn install_effective_tx_cutoff(
        &mut self,
        release_deadline: Option<Instant>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> (DriverTxCapOutcome, Option<EffectiveTxCutoff>) {
        if self.driver.is_none() {
            return (DriverTxCapOutcome::NotInstalled, None);
        }
        let margin = self.tx_release_publish_margin();
        let period = Duration::from_secs_f64(1.0 / f64::from(self.config.control_frequency_hz.max(1)));
        let is_stopped = self.safety.state().is_stopped()
            || self.enable_lifecycle == driver_transitions::EnableLifecycle::FailedHold;
        #[allow(unused_mut)]
        let mut fail_closed_action_dl = false;
        let owner_dl = if is_stopped {
            None
        } else {
            #[allow(unused_mut)]
            let mut dl = self.active_action_deadline();
            #[cfg(feature = "policy-runtime")]
            if self.watchdog_park.is_none() && !self.pending_normal_unload {
                if let Some(run) = self
                    .policy_run
                    .as_ref()
                    .filter(|r| r.mode == crate::policy_runtime::PolicyMode::Live)
                {
                    if let Some(run_dl) = run.deadline {
                        dl = Some(dl.map_or(run_dl, |cur| cur.min(run_dl)));
                    }
                    if self.lease_enabled {
                        // Include absolute lease expiry (fail-closed to immediate expiry if lease
                        // is missing or mismatched) so a policy target can never transmit after expiry.
                        if let Some(l) = self
                            .active_lease
                            .as_ref()
                            .filter(|l| l.generation == run.lease_generation)
                        {
                            let lease_exp = l.acquired_at + self.lease_timeout;
                            dl = Some(dl.map_or(lease_exp, |cur| cur.min(lease_exp)));
                        } else {
                            fail_closed_action_dl = true;
                        }
                    }
                }
            }
            dl
        };
        let use_try = self.rt_executor_owned || self.nonblocking_driver_release;
        let Some(d) = self.driver.as_mut() else {
            return (DriverTxCapOutcome::NotInstalled, None);
        };
        let apply = |drv: &mut dyn ArmDriver| {
            // Sample driver clock FIRST, then live owner clock inside the driver boundary, and
            // refuse expired release cutoffs BEFORE staging any driver deadline.
            let (drv_now, owner_now, drv_release_cap) = match release_deadline {
                Some(rd) => {
                    let Some(owner_cap) = rd.checked_sub(margin) else {
                        return (DriverTxCapOutcome::Expired, None);
                    };
                    match translate_driver_cutoff_conservative(drv, owner_cap, now_fn) {
                        Ok(translated) => translated,
                        Err(_) => return (DriverTxCapOutcome::Expired, None),
                    }
                }
                None => {
                    let drv_now = drv.clock_now();
                    let owner_now = now_fn();
                    let span = period.saturating_sub(margin);
                    (drv_now, owner_now, drv_now + span)
                }
            };
            let drv_action_cutoff = if fail_closed_action_dl {
                Some(drv_now)
            } else {
                owner_dl.map(|dl| drv_now + dl.saturating_duration_since(owner_now))
            };
            // When the action cutoff is already expired (`drv_action_cutoff == Some(drv_now)`),
            // stage ONLY the live `drv_release_cap` on the driver (preserving the hold/J7-freeze
            // exception without staging an expired deadline), while motion output checks
            // `drv_action_cutoff <= drv_anchor` and returns `ActionDeadlineRefused` with 0 TX.
            let drv_effective = match drv_action_cutoff {
                Some(ac) if ac > drv_now => drv_release_cap.min(ac),
                _ => drv_release_cap,
            };
            drv.set_tx_release_deadline(Some(drv_effective));
            (
                DriverTxCapOutcome::Installed,
                Some(EffectiveTxCutoff {
                    drv_release_cap,
                    drv_action_cutoff,
                    owner_anchor: owner_now,
                    drv_anchor: drv_now,
                }),
            )
        };
        if use_try {
            d.try_with_mut(apply)
                .unwrap_or((DriverTxCapOutcome::NotInstalled, None))
        } else {
            d.with_mut(apply)
                .unwrap_or((DriverTxCapOutcome::NotInstalled, None))
        }
    }

    /// True when legacy ticked hardware commissioning may run on this release (disarmed,
    /// no active torque transition or pending disable, not detached/shutting down, legacy driver).
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn legacy_commissioning_eligible(&self) -> bool {
        !self.detached
            && !self.shutdown_committed
            && !self.is_torqued
            && !self.disable_pending
            && self.torque_transition.is_none()
            && self.commissioning.is_running()
            && self
                .driver
                .as_ref()
                .is_some_and(|d| d.as_legacy_lock().is_some())
    }
}
