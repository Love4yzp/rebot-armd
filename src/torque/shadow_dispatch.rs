//! Gap 5 (Revision 2): Attempt-scoped enable/write dispatch attribution contract (zero alloc, zero lock on RT).
//!
//! Rules:
//! 1. A shadow dispatch record is `Sent` ONLY when the driver proves the frame left in THIS
//!    attempt (`cur_attempt_id` stamped at attempt start before any early return, masks reset at
//!    attempt start), emitted strictly ONCE per `(kind, attempt, axis)` across multi-tick
//!    `Pending -> Pending -> Done` progressions.
//! 2. Everything else — early rejection before reset (stale `attempt_id`), driver without attempt
//!    proof (`attempt_id == 0`), short/unproven writes (`cur_unproven`), and legacy RS/FS paths —
//!    records `MotorWriteOutcome::Unknown` for the affected axes, and the comparator marks that
//!    interval unverifiable instead of comparing.
//! 3. Single source of truth (no double counting): a driver either stages its own write results
//!    (`stages_own_write_results() == true`, e.g. `SimArmDriver`, legacy `FeetechArmDriver`) OR
//!    exposes post-call enable masks (`stages_own_write_results() == false`), never both
//!    (`debug_assert!` enforced).

use serde::{Deserialize, Serialize};

use crate::driver::{ArmDriverError, TorqueProgress};
use crate::torque::shadow_tap::map_driver_err_to_outcome;
use crate::torque::{Event, MotorWriteOutcome};

/// Whether a dispatch or refusal observation attributes individual axes or an all-axis batch.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DispatchAttribution {
    /// Each set bit in `target_mask` is individually attributed to that axis.
    #[default]
    PerAxis,
    /// Batch-level attribution: either the driver only exposes an all-axis batch (e.g. Feetech,
    /// Sim UDP datagram) or a zero-progress / unknown-outcome observation covers the whole batch.
    Batch,
}

/// Whether a post-call enable progress tap follows a `begin_*` (`Start`) or `poll_*` (`Poll`) call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProgressTapPhase {
    Start,
    Poll,
}

/// Per-tap attempt state tracking enable dispatch progress across multi-tick `Pending -> Done`
/// progressions and detecting stale masks from prior attempts (zero alloc, `Copy`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EnableTapState {
    pub seen_mask: u64,
    pub active_attempt_id: u64,
    pub last_seen_attempt_id: u64,
}

/// One planned write observation emitted by [`plan_enable_progress_tap`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnableTapWrite {
    pub target_mask: u64,
    pub sent_mask: u64,
    pub unsent_outcome: MotorWriteOutcome,
    pub attribution: DispatchAttribution,
}

/// Fixed-size zero-allocation plan of 0..=3 write observations for a single enable start/poll tap.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EnableTapPlan {
    pub writes: [Option<EnableTapWrite>; 3],
}

impl EnableTapPlan {
    #[inline]
    pub fn iter(&self) -> impl Iterator<Item = EnableTapWrite> + '_ {
        self.writes.iter().copied().flatten()
    }
}

/// Returns `true` when `rec` carries an `Event::WriteResult` with at least one targeted axis
/// classified as [`MotorWriteOutcome::Unknown`], requiring the comparator to mark the interval
/// unverifiable instead of comparing.
#[inline]
pub fn record_has_unknown_write_outcome(rec: &crate::torque::shadow::ShadowRecord) -> bool {
    let Some(Event::WriteResult(wr)) = rec.event else {
        return false;
    };
    for c in wr.target_mask.iter() {
        if wr.outcomes[c as usize] == MotorWriteOutcome::Unknown {
            return true;
        }
    }
    false
}

/// Compute the exact write observation(s) for one post-call `WriteKind::Enable` progress tap
/// under the Revision 2 contract:
///
/// - `stages_own == true`: driver stages its own `WriteResult` at send and MUST NOT expose
///   post-call enable masks or attempt id (`debug_assert!`).
/// - `stages_own == false`: `Sent` is emitted ONLY when `cur_attempt_id` proves this attempt
///   started fresh:
///   - `ProgressTapPhase::Start`: requires a nonzero `cur_attempt_id` strictly distinct from
///     `last_seen_attempt_id` (which is updated as soon as any start begins, even while `Pending`).
///   - `ProgressTapPhase::Poll`: requires a nonzero `cur_attempt_id` matching `active_attempt_id`.
///   Missing/stale attempt ids and unproven/short writes record [`MotorWriteOutcome::Unknown`]
///   (never `Sent`), causing the comparator to mark the interval unverifiable instead of comparing.
#[allow(clippy::too_many_arguments)]
pub fn plan_enable_progress_tap(
    state: &mut EnableTapState,
    phase: ProgressTapPhase,
    cur_attempt_id: u64,
    cur_proven: u64,
    cur_unproven: u64,
    full_mask: u64,
    driver_attr: DispatchAttribution,
    stages_own: bool,
    res: &Result<TorqueProgress, ArmDriverError>,
) -> EnableTapPlan {
    if stages_own {
        debug_assert_eq!(
            cur_proven | cur_unproven | cur_attempt_id,
            0,
            "driver with stages_own_write_results()==true must not also expose post-call enable masks or attempt id"
        );
        let already_dispatched =
            phase == ProgressTapPhase::Poll && (state.seen_mask & full_mask) != 0;
        state.seen_mask = 0;
        state.active_attempt_id = 0;
        return match res {
            Ok(_) => EnableTapPlan::default(),
            Err(err) => {
                if already_dispatched {
                    EnableTapPlan::default()
                } else {
                    EnableTapPlan {
                        writes: [
                            Some(EnableTapWrite {
                                target_mask: full_mask,
                                sent_mask: 0,
                                unsent_outcome: map_driver_err_to_outcome(err),
                                attribution: DispatchAttribution::Batch,
                            }),
                            None,
                            None,
                        ],
                    }
                }
            }
        };
    }

    let attempt_fresh = match phase {
        ProgressTapPhase::Start => {
            cur_attempt_id != 0 && cur_attempt_id != state.last_seen_attempt_id
        }
        ProgressTapPhase::Poll => {
            cur_attempt_id != 0 && cur_attempt_id == state.active_attempt_id
        }
    };

    if !attempt_fresh {
        // Stale attempt id (early rejection before reset, including while a prior partial enable
        // is still pending) or driver lacking attempt-scoped proof: never trust stale masks as
        // `Sent`; record `Unknown` so comparator marks interval unverifiable.
        if !matches!(res, Ok(TorqueProgress::Pending { .. })) {
            state.active_attempt_id = 0;
            state.seen_mask = 0;
        }
        return if full_mask == 0 {
            EnableTapPlan::default()
        } else {
            EnableTapPlan {
                writes: [
                    Some(EnableTapWrite {
                        target_mask: full_mask,
                        sent_mask: 0,
                        unsent_outcome: MotorWriteOutcome::Unknown,
                        attribution: DispatchAttribution::Batch,
                    }),
                    None,
                    None,
                ],
            }
        };
    }

    let prev_seen = match phase {
        ProgressTapPhase::Start => 0,
        ProgressTapPhase::Poll => state.seen_mask & full_mask,
    };
    let cur_sent = cur_proven & full_mask;
    let cur_unk = (cur_unproven & !cur_sent) & full_mask;
    let new_sent = cur_sent & !prev_seen;
    let new_unk = cur_unk & !prev_seen;

    let mut writes = [None; 3];
    let mut idx = 0usize;
    if new_sent != 0 {
        writes[idx] = Some(EnableTapWrite {
            target_mask: new_sent,
            sent_mask: new_sent,
            unsent_outcome: MotorWriteOutcome::NotTargeted,
            attribution: driver_attr,
        });
        idx += 1;
    }
    if new_unk != 0 {
        writes[idx] = Some(EnableTapWrite {
            target_mask: new_unk,
            sent_mask: 0,
            unsent_outcome: MotorWriteOutcome::Unknown,
            attribution: driver_attr,
        });
        idx += 1;
    }

    state.last_seen_attempt_id = cur_attempt_id;
    match res {
        Ok(TorqueProgress::Pending { .. }) => {
            state.active_attempt_id = cur_attempt_id;
            state.seen_mask = prev_seen | new_sent | new_unk;
            EnableTapPlan { writes }
        }
        Ok(TorqueProgress::Done(_)) => {
            // Never fabricate `Sent` for axes that were not actually transmitted on wire.
            state.active_attempt_id = 0;
            state.seen_mask = 0;
            EnableTapPlan { writes }
        }
        Err(err) => {
            let dispatched = prev_seen | cur_sent | cur_unk;
            let unsent = full_mask & !dispatched;
            state.active_attempt_id = 0;
            state.seen_mask = 0;
            if unsent != 0 && idx < writes.len() {
                let (tgt, attr) = if dispatched != 0 && driver_attr == DispatchAttribution::PerAxis
                {
                    (1u64 << unsent.trailing_zeros(), DispatchAttribution::PerAxis)
                } else {
                    (unsent, DispatchAttribution::Batch)
                };
                writes[idx] = Some(EnableTapWrite {
                    target_mask: tgt,
                    sent_mask: 0,
                    unsent_outcome: map_driver_err_to_outcome(err),
                    attribution: attr,
                });
            }
            EnableTapPlan { writes }
        }
    }
}

/// For drivers that stage their own `WriteResult` at send (`stages_own_write_results() == true`),
/// synthesize one pre-send refusal write ONLY when the driver returned `Err` before staging any
/// `WriteResult` (`drained_writes == 0`) AND the transition had not already dispatched on wire.
#[inline]
pub fn plan_staged_driver_early_error(
    drained_writes: usize,
    already_dispatched: bool,
    full_mask: u64,
    res: &Result<TorqueProgress, ArmDriverError>,
) -> Option<EnableTapWrite> {
    if drained_writes > 0 || already_dispatched || full_mask == 0 {
        return None;
    }
    let Err(err) = res else {
        return None;
    };
    Some(EnableTapWrite {
        target_mask: full_mask,
        sent_mask: 0,
        unsent_outcome: map_driver_err_to_outcome(err),
        attribution: DispatchAttribution::Batch,
    })
}
