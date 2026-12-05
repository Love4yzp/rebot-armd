//! Gap 5: Per-family enable/write dispatch attribution contract (zero alloc, zero lock on RT).
//!
//! Rules:
//! 1. Dispatch evidence is emitted strictly ONCE per `(kind, attempt, axis)` across multi-tick
//!    `Pending -> Pending -> Done` progressions; ACK/confirmation is recorded separately.
//! 2. Drivers that stage their own `WriteResult` at send (`stages_own_write_results() == true`,
//!    e.g. `SimArmDriver`) are never double-counted by the post-call tap, while early pre-send
//!    errors before staging still produce one refusal record.
//! 3. Zero-progress refusals (where `enable_dispatched_mask() == 0`) and batch-only families
//!    (e.g. Feetech all-axis batch) record `DispatchAttribution::Batch` explicitly rather than
//!    guessing a single refused axis.
//! 4. Post-dispatch poll errors (all axes already dispatched) never fabricate a pre-send refusal.

use serde::{Deserialize, Serialize};

use crate::driver::{ArmDriverError, TorqueProgress};
use crate::torque::shadow_tap::map_driver_err_to_outcome;
use crate::torque::MotorWriteOutcome;

/// Whether a dispatch or refusal observation attributes individual axes or an all-axis batch.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DispatchAttribution {
    /// Each set bit in `target_mask` is individually attributed to that axis.
    #[default]
    PerAxis,
    /// Batch-level attribution: either the driver only exposes an all-axis batch (e.g. Feetech,
    /// Sim UDP datagram) or a zero-progress refusal cannot identify a single refused axis.
    Batch,
}

/// One planned write observation emitted by [`plan_enable_progress_tap`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EnableTapWrite {
    pub target_mask: u64,
    pub sent_mask: u64,
    pub unsent_outcome: MotorWriteOutcome,
    pub attribution: DispatchAttribution,
}

/// Fixed-size zero-allocation plan of 0..=2 write observations for a single enable start/poll tap.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct EnableTapPlan {
    pub writes: [Option<EnableTapWrite>; 2],
}

impl EnableTapPlan {
    #[inline]
    pub fn iter(&self) -> impl Iterator<Item = EnableTapWrite> + '_ {
        self.writes.iter().copied().flatten()
    }
}

/// Compute the exact write observation(s) for one post-call `WriteKind::Enable` progress tap.
///
/// Updates `*seen_mask` in place so each dispatched axis is emitted at most once across the
/// enable attempt, and resets `*seen_mask = 0` on terminal `Done` or `Err`.
pub fn plan_enable_progress_tap(
    seen_mask: &mut u64,
    cur_en: u64,
    full_mask: u64,
    driver_attr: DispatchAttribution,
    stages_own: bool,
    res: &Result<TorqueProgress, ArmDriverError>,
) -> EnableTapPlan {
    if stages_own {
        let already_dispatched = (cur_en & full_mask) != 0 || (*seen_mask & full_mask) != 0;
        *seen_mask = 0;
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
                        ],
                    }
                }
            }
        };
    }

    let prev_seen = *seen_mask & full_mask;
    let cur = cur_en & full_mask;
    let new_en = cur & !prev_seen;

    match res {
        Ok(TorqueProgress::Pending { .. }) => {
            *seen_mask = prev_seen | new_en;
            if new_en != 0 {
                EnableTapPlan {
                    writes: [
                        Some(EnableTapWrite {
                            target_mask: new_en,
                            sent_mask: new_en,
                            unsent_outcome: MotorWriteOutcome::NotTargeted,
                            attribution: driver_attr,
                        }),
                        None,
                    ],
                }
            } else {
                EnableTapPlan::default()
            }
        }
        Ok(TorqueProgress::Done(_)) => {
            let remaining = full_mask & !prev_seen;
            *seen_mask = 0;
            if remaining != 0 {
                EnableTapPlan {
                    writes: [
                        Some(EnableTapWrite {
                            target_mask: remaining,
                            sent_mask: remaining,
                            unsent_outcome: MotorWriteOutcome::NotTargeted,
                            attribution: driver_attr,
                        }),
                        None,
                    ],
                }
            } else {
                EnableTapPlan::default()
            }
        }
        Err(err) => {
            let dispatched = prev_seen | cur;
            let unsent = full_mask & !dispatched;
            *seen_mask = 0;
            let mut writes = [None; 2];
            let mut idx = 0usize;
            if new_en != 0 {
                writes[idx] = Some(EnableTapWrite {
                    target_mask: new_en,
                    sent_mask: new_en,
                    unsent_outcome: MotorWriteOutcome::NotTargeted,
                    attribution: driver_attr,
                });
                idx += 1;
            }
            if unsent != 0 {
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
