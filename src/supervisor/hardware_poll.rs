//! Budgeted Step-2 hardware polling and RX drain helpers.

#[allow(unused_imports)]
use super::*;

impl SupervisorInner {

    /// Shared Step-2 hardware poll implementation for [`crate::rt_core::ops::CoreOps::poll_hardware`]
    /// and [`crate::rt_core::ops::CoreOps::poll_hardware_for_release`].
    pub(crate) fn poll_hardware_with_release_deadline(
        &mut self,
        budget: &crate::rt_core::ops::ServiceBudget,
        release_deadline: Option<Instant>,
    ) -> crate::rt_core::ops::HardwarePoll {
        let entry_wall = Instant::now();
        let mut live_now = || budget.now + Instant::now().saturating_duration_since(entry_wall);
        self.poll_hardware_with_release_deadline_with_clock(budget, release_deadline, &mut live_now)
    }

    pub(crate) fn poll_hardware_with_release_deadline_with_clock(
        &mut self,
        budget: &crate::rt_core::ops::ServiceBudget,
        release_deadline: Option<Instant>,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        let mut ledger = crate::rt_core::budget::ReleaseBudget::new(
            self.control_release_seq.wrapping_add(1).max(1),
            budget.now,
            release_deadline.unwrap_or(budget.deadline),
            budget.max_rx_frames,
            self.release_tx_budget_limit(),
        );
        self.poll_hardware_with_budget_inner(&mut ledger, Some(budget.deadline), release_deadline.is_some(), now_fn)
    }

    /// Ledger-threaded Step-2 hardware poll owned by [`crate::rt_core::ops::ReleaseEngine`].
    pub(crate) fn poll_hardware_with_budget_and_clock(
        &mut self,
        budget: &mut crate::rt_core::budget::ReleaseBudget,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        self.poll_hardware_with_budget_inner(budget, None, true, now_fn)
    }

    pub(super) fn poll_hardware_with_budget_inner(
        &mut self,
        budget: &mut crate::rt_core::budget::ReleaseBudget,
        rx_deadline_override: Option<Instant>,
        install_tx_cap: bool,
        now_fn: &mut dyn FnMut() -> Instant,
    ) -> crate::rt_core::ops::HardwarePoll {
        self.control_release_seq = self.control_release_seq.wrapping_add(1).max(1);
        self.control_release_seq_atomic
            .store(self.control_release_seq, Ordering::Release);
        // Notify the driver of the new control release BEFORE transition polling so Step 2
        // transition polls, Step 2 RX recovery/refresh, Step 3 commits, and Step 5 output all
        // share a single per-release TX budget and per-motor control-frame coalescing mask.
        if let Some(d) = self.driver.as_mut() {
            let seq = self.control_release_seq;
            let _ = d.try_with_mut(|drv| drv.begin_control_release(seq));
        }
        #[cfg(not(target_arch = "wasm32"))]
        self.torque_shadow
            .enqueue_at(
                now_fn(),
                crate::torque::shadow::ShadowInputKind::Release {
                    release_seq: self.control_release_seq,
                    live_intent: self.shadow_live_intent(),
                    live_is_torqued: self.is_torqued,
                    live_stopped: self.safety.state().is_stopped(),
                },
            );
        let was_thermal_active = self.thermal_protection_active();
        // Install the release publish-margin TX cap BEFORE enable-transition polling, background
        // disable polling, and RX feedback intake so every TX in Step 2 obeys the same cutoff.
        // If the release cutoff has already expired, stage ZERO driver deadline and skip budgeted
        // Step-2 TX/poll work cleanly (`budget_exhausted = true`).
        let cap_outcome = if install_tx_cap {
            self.install_driver_tx_release_cap_with_clock(budget.deadline(), now_fn)
        } else {
            DriverTxCapOutcome::NotInstalled
        };
        let applied_step2_tx_cap = cap_outcome == DriverTxCapOutcome::Installed;
        let release_cap_expired = cap_outcome == DriverTxCapOutcome::Expired;
        let mut park_wake = None;
        let mut park_state_changed = false;
        let make_sb = |b: &crate::rt_core::budget::ReleaseBudget, now: Instant| {
            let mut sb = b.poll_service_budget(now);
            if let Some(dl) = rx_deadline_override {
                sb.deadline = sb.deadline.min(dl);
            }
            sb
        };
        let step_now = now_fn();
        let (rx_frames, rx_exhausted) = if release_cap_expired {
            // Release TX cutoff already expired: skip budgeted Step-2 TX transitions without
            // staging an expired driver deadline, and still read RX feedback so `bus_feedback_fresh`
            // remains accurate.
            let before_rx = self.sync_driver_budget_before(budget);
            let mut sb = make_sb(budget, step_now);
            if before_rx.is_none() {
                sb.max_rx_frames = 0;
            }
            let mut rx = self.poll_hardware_rx_with_clock(Some(&sb), None, None, now_fn);
            rx.budget_exhausted = true;
            self.charge_driver_budget_after(budget, before_rx, rx.rx_frames, true, 0);
            rx.rx_frames = budget.rx_used();
            let rx_frames = rx.rx_frames;
            self.pending_rx_poll = rx;
            (rx_frames, true)
        } else {
            let mut sb_t = make_sb(budget, step_now);
            let rx_zero_before_t = sb_t.max_rx_frames == 0;
            if rx_zero_before_t {
                budget.mark_rx_exhausted();
            }
            let transition_rx = if sb_t.now > sb_t.deadline {
                if self.torque_transition.is_some() || self.disable_pending {
                    Some((0, true))
                } else {
                    None
                }
            } else {
                // Zero remaining RX skips reading inside the driver (`max_rx_frames == 0`),
                // but MUST still run TX-capable transition work (inline watchdog holds and
                // protective disable retries).
                let before_t = self.sync_driver_budget_before(budget);
                if before_t.is_none() {
                    sb_t.max_rx_frames = 0;
                }
                self.arm_conservative_cap_if_contended(before_t);
                let trans = self.service_torque_transition_with_clock(&sb_t, now_fn);
                let t_rx = if let Some(tp) = trans {
                    if tp.broker_owned {
                        self.core.begin_transition(tp.progress);
                    } else {
                        match tp.progress {
                            Ok(crate::rt_core::ops::TorqueProgress::Pending { wake }) => park_wake = Some(wake),
                            Ok(crate::rt_core::ops::TorqueProgress::Done) | Err(_) => park_state_changed = true,
                        }
                    }
                    tp.rx
                } else {
                    self.service_background_disable_with_clock(&sb_t, now_fn)
                };
                let (cons_rx, cons_tx) = self.take_conservative_step_deltas();
                if let Some((tf, tex)) = t_rx {
                    self.charge_driver_budget_after(
                        budget,
                        before_t,
                        tf.max(cons_rx),
                        tex || rx_zero_before_t,
                        cons_tx,
                    );
                } else {
                    self.charge_driver_budget_after(
                        budget,
                        before_t,
                        cons_rx,
                        rx_zero_before_t,
                        cons_tx,
                    );
                }
                if rx_zero_before_t && (self.torque_transition.is_some() || self.disable_pending || t_rx.is_some()) {
                    Some((t_rx.map_or(0, |(f, _)| f), true))
                } else {
                    t_rx
                }
            };
            let before_rx = self.sync_driver_budget_before(budget);
            let mut sb_rx = make_sb(budget, now_fn());
            if before_rx.is_none() {
                sb_rx.max_rx_frames = 0;
            }
            // `sb_rx.max_rx_frames` already reflects `budget.rx_remaining()` after Phase 2a,
            // so pass `(0, exhausted)` to avoid double-subtracting transition RX frames.
            let rx_marker = transition_rx.map(|(_, ex)| (0u16, ex));
            let mut rx = self.poll_hardware_rx_with_clock(Some(&sb_rx), rx_marker, None, now_fn);
            if applied_step2_tx_cap {
                self.clear_driver_tx_release_cap();
            }
            self.charge_driver_budget_after(budget, before_rx, rx.rx_frames, rx.budget_exhausted, 0);
            rx.rx_frames = budget.rx_used();
            rx.budget_exhausted |= budget.rx_exhausted();
            let rx_frames = rx.rx_frames;
            let rx_exhausted = rx.budget_exhausted;
            self.pending_rx_poll = rx;
            (rx_frames, rx_exhausted)
        };
        // Run thermal protection BEFORE consuming background disable confirmation and before
        // Step 2b maintenance (`ClearFault`/`RequestShutdown`) or Step 3 command admission so an
        // over-temperature sample arriving on the same poll as confirmed disable or enabling
        // cannot suppress `ThermalTrip`.
        self.check_thermal_protection_inner(was_thermal_active, true);
        let _ = self.confirm_background_disable_if_ready();
        let budget_exhausted =
            release_cap_expired || budget.deadline_exceeded(step_now) || rx_exhausted || budget.rx_exhausted();
        let Some(driver) = self.driver.as_ref() else {
            self.rt_j7_pf_gate = None;
            return crate::rt_core::ops::HardwarePoll {
                driverless: true,
                rx_frames,
                budget_exhausted,
                torque: self.core.poll_transition(),
                park_wake,
                park_state_changed,
                ..crate::rt_core::ops::HardwarePoll::default()
            };
        };
        let is_pf = self
            .config
            .damiao_gripper
            .as_ref()
            .is_some_and(|g| g.mode == crate::model::DamiaoGripperMode::PosForce);
        let (poll, pf_gate) = driver
            .try_with_ref_recover(|d| {
                d.feedback_ages_into(&mut self.scratch.ages);
                let oldest = self
                    .scratch
                    .ages
                    .iter()
                    .copied()
                    .try_fold(Duration::ZERO, |m, a| a.map(|a| m.max(a)));
                let gate = if is_pf {
                    let stale = !d.pos_force().pos_force_feedback_fresh();
                    let freeze_pos = self.config.gripper_index().and_then(|g| {
                        let raw = d
                            .pos_force().pos_force_last_fresh_position()
                            .or_else(|| self.measured_positions.get(g).copied().filter(|p| p.is_finite()))
                            .or_else(|| self.commanded_positions.get(g).copied().filter(|p| p.is_finite()))?;
                        Some(
                            self.config
                                .limits
                                .get(g)
                                .map_or(raw, |l| raw.clamp(l.min_position, l.max_position)),
                        )
                    });
                    J7PosForceGate { stale, freeze_pos }
                } else {
                    J7PosForceGate::default()
                };
                let torque_poll = self.core.poll_transition();
                let urgent_wake = if torque_poll.is_some() || park_wake.is_some() {
                    let owner_now = now_fn();
                    let drv_now = d.clock_now();
                    d.tx().next_watchdog_hold_wake()
                        .map(|w| owner_now + w.saturating_duration_since(drv_now))
                } else {
                    None
                };
                let poll = crate::rt_core::ops::HardwarePoll {
                    driverless: false,
                    feedback_valid: d.is_feedback_valid(),
                    enable_state: Some(d.enable_state()),
                    oldest_feedback_age: oldest,
                    rx_frames,
                    budget_exhausted,
                    torque: torque_poll,
                    park_wake,
                    park_state_changed,
                    urgent_wake,
                };
                (poll, gate)
            })
            .unwrap_or_else(|| {
                let gate = if is_pf {
                    let freeze_pos = self.config.gripper_index().and_then(|g| {
                        let raw = self
                            .measured_positions
                            .get(g)
                            .copied()
                            .filter(|p| p.is_finite())
                            .or_else(|| self.commanded_positions.get(g).copied().filter(|p| p.is_finite()))?;
                        Some(
                            self.config
                                .limits
                                .get(g)
                                .map_or(raw, |l| raw.clamp(l.min_position, l.max_position)),
                        )
                    });
                    J7PosForceGate { stale: true, freeze_pos }
                } else {
                    J7PosForceGate::default()
                };
                let poll = crate::rt_core::ops::HardwarePoll {
                    driverless: false,
                    feedback_valid: false,
                    enable_state: Some(EnableState::Unknown),
                    oldest_feedback_age: None,
                    rx_frames,
                    budget_exhausted,
                    torque: self.core.poll_transition(),
                    park_wake,
                    park_state_changed,
                    urgent_wake: None,
                };
                (poll, gate)
            });
        self.rt_j7_pf_gate = Some(pf_gate);
        poll
    }
}
