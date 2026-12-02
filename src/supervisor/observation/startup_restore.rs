//! Startup Damiao RAM TIMEOUT reconciliation and cold-boot disarm proof.

use super::*;
use crate::rt_core::writer_monitor::{Phase, WriterProgress};

/// Re-verifies at the end of startup TIMEOUT restore that every axis still answers a fresh
/// post-restore read-only `0xCC` status poll with `state == 0` and causal disarm proof (`M1`).
fn reverify_startup_disarm_proof(drv: &mut dyn ArmDriver, deadline: Option<Instant>) -> bool {
    let proof_window = Instant::now() + crate::driver::SHUTDOWN_DISARM_PROOF_WINDOW;
    let dl = deadline.map_or(proof_window, |deadline| deadline.min(proof_window));
    drv.probe_hardware_disarmed_until(dl)
        && drv.is_hardware_disarmed_confirmed()
        && drv.enable_state() == EnableState::Disabled
}

fn restore_startup_timeout_joints(
    config: &ArmConfig,
    drv: &mut dyn ArmDriver,
    targets: &[(usize, u32)],
    check: &dyn Fn() -> Result<(), crate::driver::ArmDriverError>,
    report: &mut crate::driver::StartupTimeoutRestoreReport,
    progress: Option<&WriterProgress>,
) {
    for &(j, counts) in targets {
        if let Some(progress) = progress {
            progress.enter(Phase::Restore);
        }
        let jname = config.joint_names.get(j).cloned().unwrap_or_else(|| format!("J{}", j + 1));
        let result = check().and_then(|()| drv.reconcile_startup_timeout(j, counts, &mut || check()));
        let write = match result {
            Ok(crate::driver::StartupTimeoutOutcome::Written(write)) => write,
            Ok(crate::driver::StartupTimeoutOutcome::AlreadyMatches) => continue,
            Ok(crate::driver::StartupTimeoutOutcome::DeliveryUncertain { motor_id, error }) => {
                tracing::warn!(
                    "Startup TIMEOUT restore stopped at {jname} (J{}, CAN ID 0x{motor_id:X}): RAM write delivery uncertain: {error}",
                    j + 1
                );
                report.uncertain.push((j, error.to_string()));
                report.interrupted = true;
                break;
            }
            Err(error) => {
                let msg = error.to_string();
                tracing::warn!(
                    "Startup TIMEOUT restore stopped before {jname} (J{}): {msg}. Enable re-verifies TIMEOUT",
                    j + 1
                );
                if report.written.is_empty() {
                    report.skipped_reason = Some(msg.clone());
                }
                report.failed.push((j, msg));
                report.interrupted = true;
                break;
            }
        };
        let crate::driver::StartupTimeoutSubmission {
            motor_id, before, ack, readback, interrupted,
        } = write;
        if let Some(old) = before.filter(|&old| old != 0) {
            tracing::warn!(
                "Startup TIMEOUT restore: {jname} (J{}, CAN ID 0x{motor_id:X}) reported {old}. Submitted RAM overwrite to {counts}",
                j + 1
            );
            report.overwritten.push((j, counts, old));
        }
        if ack != Some(counts) || readback != Some(counts) {
            tracing::warn!(
                ?ack, ?readback,
                "Startup TIMEOUT restore: {jname} (J{}, CAN ID 0x{motor_id:X}) advisory ACK/readback; enable re-verifies TIMEOUT",
                j + 1
            );
        }
        let old = before.map_or_else(|| "unknown".to_owned(), |v| v.to_string());
        tracing::info!(
            ?ack, ?readback,
            "Startup TIMEOUT restore: {jname} (J{}, CAN ID 0x{motor_id:X}): TIMEOUT {old} -> {counts} counts (RAM write submitted)",
            j + 1
        );
        report.written.push(crate::driver::StartupTimeoutJointWrite {
            joint: j,
            joint_name: jname,
            motor_id,
            counts,
            before,
            ack,
            readback,
        });
        if let Some(error) = interrupted {
            tracing::warn!("Startup TIMEOUT restore stopped after submitting write to J{}: {error}", j + 1);
            report.failed.push((j, error.to_string()));
            report.interrupted = true;
            break;
        }
    }
}

impl SupervisorInner {
    /// Reconcile Damiao RAM TIMEOUT with the profile before starting the control owner.
    /// Each write requires fresh whole-arm rest and disarm evidence. Startup ACK and readback
    /// are advisory. The enable handshake verifies TIMEOUT before energizing the arm.
    pub fn startup_restore_motor_timeout(&mut self) -> crate::driver::StartupTimeoutRestoreReport {
        self.startup_restore_motor_timeout_until(None, &|| false, None)
    }

    pub(crate) fn startup_restore_motor_timeout_until(
        &mut self,
        deadline: Option<Instant>,
        cancelled: &dyn Fn() -> bool,
        progress: Option<&WriterProgress>,
    ) -> crate::driver::StartupTimeoutRestoreReport {
        let mut report = crate::driver::StartupTimeoutRestoreReport::default();
        let Some(expected_list) = self.config.expected_timeout_counts.as_ref() else {
            return report;
        };
        let gripper_idx = self.config.gripper_index();
        let targets: Vec<(usize, u32)> = expected_list
            .iter()
            .enumerate()
            .filter_map(|(j, &opt)| {
                let counts = opt?;
                (Some(j) != gripper_idx
                    && j < self.config.dof
                    && (1..=crate::mit::MAX_TIMEOUT_COUNTS).contains(&counts))
                .then_some((j, counts))
            })
            .collect();
        if targets.is_empty() {
            return report;
        }
        if self.is_torqued
            || self.estop_pending()
            || self.e_stop_latched.load(Ordering::SeqCst)
            || self.safety.state().is_stopped()
        {
            let msg = "arm is torqued or in a stopped safety state at startup".to_string();
            tracing::warn!("Startup TIMEOUT restore skipped: {msg}");
            report.skipped_reason = Some(msg);
            return report;
        }
        let Some(slot) = self.driver.as_mut() else {
            return report;
        };
        let config = &self.config;
        let estop_state = &self.estop_state;
        let estop_latched = &self.e_stop_latched;
        let applied = self.applied_estop_count;
        let fault_lane = &self.internal_fault_lane;
        let check = || {
            let (requested, latched) = estop_state.snapshot();
            if requested != applied || latched || estop_latched.load(Ordering::SeqCst)
                || crate::rt_core::safe_hold::mutations_fenced(fault_lane)
            {
                return Err(crate::driver::ArmDriverError::EstopInhibited);
            }
            if cancelled() || deadline.is_some_and(|end| Instant::now() >= end) {
                return Err(crate::driver::ArmDriverError::ProtocolStatic("startup TIMEOUT restore deadline expired"));
            }
            Ok(())
        };
        let mut disarmed_confirmed = false;
        let mut feedback = None;
        let run_res = slot.with_mut(|drv| {
            if drv.commissioning_ext().is_none() {
                return;
            }
            if let Some(end) = deadline {
                // Install the cutoff at the TX chokepoint, including between Damiao's
                // internal identity and TIMEOUT reads. Driver clocks can differ from wall time.
                let (_, _, cutoff) = match translate_driver_cutoff_conservative(drv, end, &mut Instant::now) {
                    Ok(clocks) => clocks,
                    Err(_) => {
                        report.skipped_reason = Some("startup TIMEOUT restore deadline expired".into());
                        report.interrupted = true;
                        return;
                    }
                };
                drv.set_tx_release_deadline(Some(cutoff));
            }
            let restore = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                restore_startup_timeout_joints(config, drv, &targets, &check, &mut report, progress);
            }));
            if deadline.is_some() {
                drv.set_tx_release_deadline(None);
            }
            if let Err(panic) = restore {
                std::panic::resume_unwind(panic);
            }
            // Cold-boot proof requires a fresh all-axis read-only probe after commissioning.
            if check().is_ok() {
                if let Some(progress) = progress {
                    progress.enter(Phase::DisarmProof);
                }
                disarmed_confirmed = reverify_startup_disarm_proof(drv, deadline);
                if check().is_ok() {
                    if let Some(progress) = progress {
                        progress.enter(Phase::Probe);
                    }
                    if let Ok(states) = drv.read_joint_states() {
                        let loads = drv.joint_loads_snapshot();
                        if !states.is_empty()
                            && drv.is_feedback_valid()
                            && Self::states_valid(&states, drv.capabilities(), config.dof, loads.as_deref())
                        {
                            feedback = Some((states, loads));
                        }
                    }
                }
                disarmed_confirmed &= check().is_ok()
                    && drv.is_hardware_disarmed_confirmed()
                    && drv.enable_state() == EnableState::Disabled;
            }
            #[cfg(not(target_arch = "wasm32"))]
            {
                self.torque_shadow.drain_from_driver(drv);
                self.torque_shadow.flush_deferred_steps();
            }
        });
        if let Some((states, loads)) = feedback {
            self.sync_driver_feedback(&states, loads.as_deref());
            for (i, state) in states.iter().enumerate().take(self.config.dof) {
                if state.position.is_finite() {
                    self.commanded_positions[i] = state.position;
                    self.target_positions[i] = state.position;
                }
            }
        }
        if run_res.is_some() {
            let mut ages = std::mem::take(&mut self.scratch.ages);
            let mut bounds = std::mem::take(&mut self.scratch.fb.bounds);
            if let Some(snapshot) = self.driver.as_ref().and_then(|slot| slot.with_ref(|drv| {
                super::driver_transitions::OwnerDriverSnapshot::capture_from_driver(
                    drv, self.config.dof, self.feedback_numeric_valid, &self.measured_positions,
                    &mut ages, &mut bounds,
                )
            })) {
                self.owner_driver_snapshot = snapshot;
            }
            self.scratch.ages = ages;
            self.scratch.fb.bounds = bounds;
        }
        if run_res.is_none() {
            let msg = "driver mutex poisoned during startup TIMEOUT restore".to_string();
            tracing::warn!("Startup TIMEOUT restore skipped: {msg}");
            report.skipped_reason = Some(msg);
            return report;
        }
        report.disarmed_confirmed = disarmed_confirmed;
        if report.interrupted {
            self.record_startup_timeout_restore_interruption();
        }
        if disarmed_confirmed {
            self.record_cold_boot_disarm_proof();
        }
        report
    }
}

impl ArmSupervisor {
    /// Startup-only reconciliation of the Damiao RAM `RID_TIMEOUT` register.
    /// Must run after bus mount and BEFORE starting the legacy or RT executor control owner.
    pub async fn startup_restore_motor_timeout(&self) -> crate::driver::StartupTimeoutRestoreReport {
        let mut inner = self.inner.clone().write_owned().await;
        if self.check_legacy_under_guard(&inner).is_err() {
            return crate::driver::StartupTimeoutRestoreReport {
                skipped_reason: Some("control owner already started".into()),
                ..Default::default()
            };
        }
        tokio::task::spawn_blocking(move || inner.startup_restore_motor_timeout())
            .await
            .unwrap_or_else(|e| crate::driver::StartupTimeoutRestoreReport {
                skipped_reason: Some(format!("startup restore task panicked: {e}")),
                ..Default::default()
            })
    }
}
