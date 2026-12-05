//! Blocking Feetech torque transition for legacy callers.

use super::*;

impl<T: Transport> FeetechArmDriver<T> {
    pub(super) fn require_rt_for_qualification_write(&self) -> Result<(), ArmDriverError> {
        // Only RT enable can prove a qualified servo is safe to energize.
        if self.feetech_qualification {
            return Err(ArmDriverError::ProtocolStatic(
                "FEETECH_QUALIFICATION_REQUIRES_RT_OWNER",
            ));
        }
        Ok(())
    }

    pub(super) fn set_torque_legacy(&mut self, enabled: bool) -> Result<(), ArmDriverError> {
        if enabled {
            self.require_rt_for_qualification_write()?;
        }
        self.assert_clock_matches_transport();
        self.invalidate_partial_pos_rx();
        let ids = self.servo_ids.clone();
        if enabled {
            self.pending_disable = None;
            self.disable_dispatched_mask = 0;
            self.check_hardware_status()?;
            if self.is_aborted() {
                return Err(ArmDriverError::HardwareFault("Aborted by emergency stop".into()));
            }
            if !self.config.calibrated {
                return Err(ArmDriverError::HardwareFault(
                    "Feetech arm is uncalibrated: calibrate servos and set feetech.calibrated=true".into(),
                ));
            }
            if !self.is_feedback_valid() {
                if self.last_feedback_instant.iter().any(Option::is_some) {
                    return Err(ArmDriverError::HardwareFault(
                        "Stale joint feedback (>250ms); refusing to enable torque with unverified/stale goal positions".into(),
                    ));
                }
                return Err(ArmDriverError::HardwareFault(
                    "No valid joint feedback received (<250ms); refusing to enable torque with unverified/stale goal positions".into(),
                ));
            }
            let default_calib = feetech::FeetechJointCalib::default();
            for (i, &raw) in self.cached_raw_steps.iter().enumerate() {
                let calib = self.config.joints.get(i).unwrap_or(&default_calib);
                let range = self.effective_ranges.get(i).copied().unwrap_or_else(|| calib.effective_range_steps());
                let pos_rad = calib.steps_to_rad(raw);
                calib.checked_rad_to_steps_in_range(pos_rad, range).map_err(|e| {
                    ArmDriverError::HardwareFault(format!(
                        "Joint {} (ID {}) raw position {} outside calibrated range: {}",
                        i, self.servo_ids[i], raw, e
                    ))
                })?;
            }

            // Pre-seed measured goal positions for every servo that is not currently reporting enabled.
            let mut positions_to_write = Vec::new();
            for (i, s) in self.cached_states.iter().enumerate() {
                if self.reported_enable.get(i).copied().flatten() == Some(1) {
                    continue;
                }
                let calib = self.config.joints.get(i).unwrap_or(&default_calib);
                let range = self.effective_ranges.get(i).copied().unwrap_or_else(|| calib.effective_range_steps());
                let raw_steps = calib.checked_rad_to_steps_in_range(s.position, range)
                    .map_err(|e| ArmDriverError::Protocol(e.to_string()))?;
                positions_to_write.push((self.servo_ids[i], raw_steps));
            }
            if !positions_to_write.is_empty() {
                self.discard_pending_rx_for_request()?;
                let sync_pkt = feetech::build_sync_write_positions(&positions_to_write)
                    .map_err(|e| ArmDriverError::Protocol(e.to_string()))?;
                self.line.legacy_write_all(&sync_pkt)?;
                self.line.transport_mut().flush()?;
                self.drain_tx_echo(&sync_pkt)?;
            }

            let start_stamp = self.current_stop_stamp();
            let mut write_err = None;
            for (idx, &id) in ids.iter().enumerate() {
                if let Err(e) = self.strict_stop_check(Some(start_stamp)) {
                    write_err = Some(e);
                    break;
                }
                // Invalidate this servo's reported enable telemetry and rest-pose window BEFORE
                // the write reaches the transport.
                self.reported_enable[idx] = None;
                self.last_enable_confirmed[idx] = None;
                self.invalidate_rest_axis(idx);
                if let Err(e) = self.discard_pending_rx_for_request() {
                    write_err = Some(e);
                    break;
                }
                let pkt = feetech::build_set_torque(id, true);
                let blocked_by_release = self.line.is_in_release();
                if let Err(e) = self.line.legacy_write_all(&pkt) {
                    #[cfg(not(target_arch = "wasm32"))]
                    if self.shadow_staging.is_enabled() && idx < crate::torque::MAX_CHANNELS {
                        let now = self.clock_now();
                        let mut outcomes = [crate::torque::MotorWriteOutcome::NotTargeted;
                            crate::torque::MAX_CHANNELS];
                        // `legacy_write_all` loops `Transport::write` and discards partial progress
                        // on error: only the pre-write `release.is_some()` guard proves zero bytes
                        // reached the wire; every other error must record `Unknown` so the shadow
                        // comparator marks the interval unverifiable.
                        outcomes[idx] = if blocked_by_release {
                            crate::torque::MotorWriteOutcome::Deferred
                        } else {
                            crate::torque::MotorWriteOutcome::Unknown
                        };
                        self.shadow_staging.push(
                            crate::torque::shadow::ShadowDriverObs::WriteResult {
                                device: 0,
                                kind: crate::torque::WriteKind::Enable,
                                write_done: now,
                                now,
                                target_mask: crate::torque::ChannelMask::bit(idx as u8),
                                outcomes,
                                ambiguous_gap: !blocked_by_release,
                            },
                        );
                    }
                    write_err = Some(e.into());
                    break;
                }
                self.torque_enable_commanded = true;
                if let Err(e) = self.strict_stop_check(Some(start_stamp)) {
                    #[cfg(not(target_arch = "wasm32"))]
                    if self.shadow_staging.is_enabled() && idx < crate::torque::MAX_CHANNELS {
                        let now = self.clock_now();
                        let mut outcomes = [crate::torque::MotorWriteOutcome::NotTargeted;
                            crate::torque::MAX_CHANNELS];
                        outcomes[idx] = crate::torque::MotorWriteOutcome::Unknown;
                        self.shadow_staging.push(
                            crate::torque::shadow::ShadowDriverObs::WriteResult {
                                device: 0,
                                kind: crate::torque::WriteKind::Enable,
                                write_done: now,
                                now,
                                target_mask: crate::torque::ChannelMask::bit(idx as u8),
                                outcomes,
                                ambiguous_gap: true,
                            },
                        );
                    }
                    write_err = Some(e);
                    break;
                }
                if let Err(e) = self.line.transport_mut().flush() {
                    #[cfg(not(target_arch = "wasm32"))]
                    if self.shadow_staging.is_enabled() && idx < crate::torque::MAX_CHANNELS {
                        let now = self.clock_now();
                        let mut outcomes = [crate::torque::MotorWriteOutcome::NotTargeted;
                            crate::torque::MAX_CHANNELS];
                        outcomes[idx] = crate::torque::MotorWriteOutcome::Unknown;
                        self.shadow_staging.push(
                            crate::torque::shadow::ShadowDriverObs::WriteResult {
                                device: 0,
                                kind: crate::torque::WriteKind::Enable,
                                write_done: now,
                                now,
                                target_mask: crate::torque::ChannelMask::bit(idx as u8),
                                outcomes,
                                ambiguous_gap: true,
                            },
                        );
                    }
                    write_err = Some(e.into());
                    break;
                }
                #[cfg(not(target_arch = "wasm32"))]
                if self.shadow_staging.is_enabled() && idx < crate::torque::MAX_CHANNELS {
                    let now = self.clock_now();
                    let mut outcomes = [crate::torque::MotorWriteOutcome::NotTargeted;
                        crate::torque::MAX_CHANNELS];
                    outcomes[idx] = crate::torque::MotorWriteOutcome::Sent;
                    self.shadow_staging
                        .push(crate::torque::shadow::ShadowDriverObs::WriteResult {
                            device: 0,
                            kind: crate::torque::WriteKind::Enable,
                            write_done: now,
                            now,
                            target_mask: crate::torque::ChannelMask::bit(idx as u8),
                            outcomes,
                            ambiguous_gap: false,
                        });
                }
                if let Err(e) = self.drain_tx_echo(&pkt) {
                    write_err = Some(e);
                    break;
                }
            }

            self.strict_stop_check(Some(start_stamp))?;

            let (_, one_count, _, _, first_error) =
                self.read_torque_enable_once_budgeted(&ids, Some(start_stamp), None, None)?;
            let all_enabled = write_err.is_none() && one_count == ids.len();

            if all_enabled && one_count == ids.len() {
                self.last_enable_poll = Some(self.clock_now());
                Ok(())
            } else {
                // No local rollback on Feetech enable failure: return the failure so the
                // supervisor enters FailedHold and holds every joint.
                if let Some(e) = write_err {
                    Err(ArmDriverError::HardwareFault(e.to_string()))
                } else if let Some((_, error_code)) = first_error {
                    Err(ArmDriverError::HardwareFault(error_code.to_string()))
                } else {
                    Err(ArmDriverError::HardwareFault("FEETECH_ENABLE_UNCONFIRMED".to_string()))
                }
            }
        } else {
            let started_at = self.clock_now();
            self.disable_torque(DisableKind::DisableRequested { started_at })
        }
    }
}
