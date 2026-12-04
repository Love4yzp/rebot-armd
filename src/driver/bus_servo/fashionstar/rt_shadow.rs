//! Zero-allocation RT shadow observation staging helpers for [`FashionStarArmDriver`].

use std::time::Instant;

use super::FashionStarArmDriver;
use crate::torque::{ChannelMask, MotorWriteOutcome, WriteKind, MAX_CHANNELS};
use crate::transport::Transport;

impl<T: Transport> FashionStarArmDriver<T> {
    #[inline]
    pub(super) fn stage_rt_write_batch(
        &mut self,
        kind: WriteKind,
        target_mask: ChannelMask,
        outcomes: [MotorWriteOutcome; MAX_CHANNELS],
        write_done: Option<Instant>,
    ) {
        if !self.shadow_staging.is_enabled() || target_mask.is_empty() {
            return;
        }
        let now = write_done.unwrap_or_else(|| self.now());
        self.shadow_staging
            .push(crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind,
                write_done: now,
                now,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            });
    }

    #[inline]
    pub(super) fn stage_rt_mask_split(
        &mut self,
        kind: WriteKind,
        sent_mask: u64,
        deferred_mask: u64,
        failed_mask: u64,
        write_done: Option<Instant>,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let n = self.servo_ids.len().min(MAX_CHANNELS);
        let combined = sent_mask | deferred_mask | failed_mask;
        let mut target_mask = ChannelMask::EMPTY;
        let mut outcomes = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
        for axis in 0..n {
            let bit = 1u64 << axis;
            if combined & bit == 0 {
                continue;
            }
            target_mask.insert(axis as u8);
            outcomes[axis] = if sent_mask & bit != 0 {
                MotorWriteOutcome::Sent
            } else if failed_mask & bit != 0 {
                MotorWriteOutcome::Failed
            } else {
                MotorWriteOutcome::Deferred
            };
        }
        if target_mask.is_empty() {
            return;
        }
        let now = write_done.unwrap_or_else(|| self.now());
        if sent_mask == 0 && failed_mask == 0 {
            self.shadow_staging.push_dedup_refusal(
                kind,
                target_mask,
                MotorWriteOutcome::Deferred,
                crate::torque::shadow::ShadowDriverObs::WriteResult {
                    device: 0,
                    kind,
                    write_done: now,
                    now,
                    target_mask,
                    outcomes,
                    ambiguous_gap: false,
                },
            );
        } else {
            self.stage_rt_write_batch(kind, target_mask, outcomes, Some(now));
        }
    }

    #[inline]
    pub(super) fn stage_rt_uniform_refusal(
        &mut self,
        kind: WriteKind,
        mask: u64,
        outcome: MotorWriteOutcome,
    ) {
        if !self.shadow_staging.is_enabled() {
            return;
        }
        let n = self.servo_ids.len().min(MAX_CHANNELS);
        let mut target_mask = ChannelMask::EMPTY;
        let mut outcomes = [MotorWriteOutcome::NotTargeted; MAX_CHANNELS];
        for axis in 0..n {
            if mask & (1u64 << axis) != 0 {
                target_mask.insert(axis as u8);
                outcomes[axis] = outcome;
            }
        }
        if target_mask.is_empty() {
            return;
        }
        let now = self.now();
        self.shadow_staging.push_dedup_refusal(
            kind,
            target_mask,
            outcome,
            crate::torque::shadow::ShadowDriverObs::WriteResult {
                device: 0,
                kind,
                write_done: now,
                now,
                target_mask,
                outcomes,
                ambiguous_gap: false,
            },
        );
    }

    #[inline]
    pub(super) fn stage_rt_causal_sample(
        &mut self,
        axis: usize,
        issued: Instant,
        at: Instant,
        position: f32,
        quiet: bool,
        settled: bool,
    ) {
        if !self.shadow_staging.is_enabled() || axis >= MAX_CHANNELS {
            return;
        }
        let decode_now = at;
        let sample_id = self.shadow_staging.next_sample_id();
        let stamp = if at > decode_now {
            crate::torque::shadow::RxStampKind::Future
        } else {
            crate::torque::shadow::RxStampKind::Valid {
                rx_at: at,
                drift_ns: 0,
                live_post_settle: quiet && settled && !self.rx_needs_post_motion_flush,
            }
        };
        let correlated_after_write_done = if quiet && settled {
            self.last_motion_write_at[axis]
        } else {
            None
        };
        self.shadow_staging
            .push(crate::torque::shadow::ShadowDriverObs::CausalSample {
                channel: axis as u8,
                sample_id,
                stamp,
                decode_now,
                position_rad: position,
                velocity_rad_s: None,
                temperature_c: None,
                reported_enabled: None,
                correlated_after_write_done,
                poll_issued: Some(issued),
                provenance: crate::torque::shadow::EvidenceProvenance::HardwareCausal,
            });
    }
}
