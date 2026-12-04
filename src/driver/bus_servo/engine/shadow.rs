use std::time::Instant;

use super::FeetechArmDriver;
use crate::driver::bus_servo::feetech::line_types::{TxClass, TxRefusal};
use crate::driver::{PendingDisableShadowBatch, ShadowExt};
use crate::transport::Transport;

impl<T: Transport> FeetechArmDriver<T> {
    #[inline]
    pub(in crate::driver::bus_servo) fn flush_rt_line_quarantines_up_to(
        &mut self,
        up_to: Option<Instant>,
    ) {
        let enabled = self.shadow_staging.is_enabled();
        let staging = &mut self.shadow_staging;
        let dropped = self.line.drain_quarantines_up_to(up_to, |at| {
            if enabled {
                staging.push(crate::torque::shadow::ShadowDriverObs::SerialTimeout {
                    device: 0,
                    now: at,
                });
            }
        });
        if enabled && dropped > 0 {
            staging.record_dropped(dropped);
        }
    }

    #[inline]
    pub(in crate::driver::bus_servo) fn stage_rt_goal_write(
        &mut self,
        class: TxClass,
        mask: u64,
        at: Instant,
        proven: bool,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let wk = match class {
            TxClass::TorqueOn => crate::torque::WriteKind::Enable,
            TxClass::Hold => crate::torque::WriteKind::Hold,
            TxClass::Motion => crate::torque::WriteKind::Motion,
            _ => return,
        };
        let n = self.servo_ids.len().min(crate::torque::MAX_CHANNELS);
        let mut target_mask = crate::torque::ChannelMask::EMPTY;
        let mut outcomes =
            [crate::torque::MotorWriteOutcome::NotTargeted; crate::torque::MAX_CHANNELS];
        let outcome = if proven {
            crate::torque::MotorWriteOutcome::Sent
        } else {
            crate::torque::MotorWriteOutcome::Ambiguous
        };
        for axis in 0..n {
            if mask & (1u64 << axis) != 0 {
                target_mask.insert(axis as u8);
                outcomes[axis] = outcome;
            }
        }
        if target_mask.is_empty() {
            return;
        }
        self.shadow_staging
            .push(crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind: wk,
                write_done: at,
                now: at,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            });
    }

    #[inline]
    pub(in crate::driver::bus_servo) fn stage_rt_goal_not_sent(
        &mut self,
        class: TxClass,
        mask: u64,
        reason: TxRefusal,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let wk = match class {
            TxClass::TorqueOn => crate::torque::WriteKind::Enable,
            TxClass::Hold => crate::torque::WriteKind::Hold,
            TxClass::Motion => crate::torque::WriteKind::Motion,
            _ => return,
        };
        let n = self.servo_ids.len().min(crate::torque::MAX_CHANNELS);
        let mut target_mask = crate::torque::ChannelMask::EMPTY;
        let outcome = match reason {
            TxRefusal::Fence => crate::torque::MotorWriteOutcome::RejectedStale,
            TxRefusal::Io(_) => crate::torque::MotorWriteOutcome::Failed,
            _ => crate::torque::MotorWriteOutcome::Deferred,
        };
        let mut outcomes =
            [crate::torque::MotorWriteOutcome::NotTargeted; crate::torque::MAX_CHANNELS];
        for axis in 0..n {
            if mask & (1u64 << axis) != 0 {
                target_mask.insert(axis as u8);
                outcomes[axis] = outcome;
            }
        }
        if target_mask.is_empty() {
            return;
        }
        let now = self.clock_now();
        self.shadow_staging.push_dedup_refusal(
            wk,
            target_mask,
            outcome,
            crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind: wk,
                write_done: now,
                now,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            },
        );
    }

    #[inline]
    pub(in crate::driver::bus_servo) fn stage_rt_disable_dispatch(
        &mut self,
        protective: bool,
        job_mask: u64,
        sent_mask: u64,
        at: Instant,
        proven: bool,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let wk = if protective {
            crate::torque::WriteKind::DisableProtective
        } else {
            crate::torque::WriteKind::DisableRequested
        };
        let n = self.servo_ids.len().min(crate::torque::MAX_CHANNELS);
        let combined = job_mask | sent_mask;
        let mut target_mask = crate::torque::ChannelMask::EMPTY;
        let mut outcomes =
            [crate::torque::MotorWriteOutcome::NotTargeted; crate::torque::MAX_CHANNELS];
        let sent_outcome = if proven {
            crate::torque::MotorWriteOutcome::Sent
        } else {
            crate::torque::MotorWriteOutcome::Ambiguous
        };
        for axis in 0..n {
            let bit = 1u64 << axis;
            if combined & bit != 0 {
                target_mask.insert(axis as u8);
                outcomes[axis] = if sent_mask & bit != 0 {
                    sent_outcome
                } else {
                    crate::torque::MotorWriteOutcome::Deferred
                };
            }
        }
        if target_mask.is_empty() {
            return;
        }
        self.shadow_staging
            .push(crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind: wk,
                write_done: at,
                now: at,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            });
    }

    #[inline]
    pub(in crate::driver::bus_servo) fn stage_rt_disable_not_sent(
        &mut self,
        protective: bool,
        mask: u64,
        deferred: bool,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let wk = if protective {
            crate::torque::WriteKind::DisableProtective
        } else {
            crate::torque::WriteKind::DisableRequested
        };
        let n = self.servo_ids.len().min(crate::torque::MAX_CHANNELS);
        let outcome = if deferred {
            crate::torque::MotorWriteOutcome::Deferred
        } else {
            crate::torque::MotorWriteOutcome::RejectedStale
        };
        let mut target_mask = crate::torque::ChannelMask::EMPTY;
        let mut outcomes =
            [crate::torque::MotorWriteOutcome::NotTargeted; crate::torque::MAX_CHANNELS];
        for axis in 0..n {
            if mask & (1u64 << axis) != 0 {
                target_mask.insert(axis as u8);
                outcomes[axis] = outcome;
            }
        }
        if target_mask.is_empty() {
            return;
        }
        let now = self.clock_now();
        self.shadow_staging.push_dedup_refusal(
            wk,
            target_mask,
            outcome,
            crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind: wk,
                write_done: now,
                now,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            },
        );
    }
}

impl<T: Transport> ShadowExt for FeetechArmDriver<T> {
    fn shadow_vendor_kind(&self) -> crate::torque::VendorKind {
        crate::torque::VendorKind::Feetech
    }

    fn set_shadow_enabled(&mut self, enabled: bool) {
        self.shadow_staging.set_enabled(enabled);
    }

    fn drain_shadow_observations(
        &mut self,
        out: &mut [Option<crate::torque::shadow::ShadowDriverObs>],
    ) -> (usize, u64) {
        self.flush_rt_line_quarantines_up_to(None);
        if self.pending_disable_shadow.is_some() {
            let now = self.clock_now();
            PendingDisableShadowBatch::flush_into(
                &mut self.pending_disable_shadow,
                &mut self.shadow_staging,
                now,
            );
        }
        self.shadow_staging.drain_into(out)
    }
}
