//! P-F1 proof suite: per-connection executor macro & prepared-action replies.
//!
//! Covers:
//! 1. Mock WS replay on `OWNER_EXECUTOR`: success (prepared + macro + handover + observer),
//!    reject (validation/lease/epoch/record/unmigrated jog), cancel, and stop.
//! 2. Races: disconnect/reconnect + slot reuse, per-connection capacity saturation without HOL
//!    blocking, concurrent multi-thread pump, callback re-entry + deferred shutdown, ACK
//!    abandonment wire redaction, and broker malformed-reply recovery.
//! 3. `DamiaoArmDriver<FakeBus>` stop case over live WS on `OWNER_EXECUTOR`.
//! 4. Strictly zero RT allocator operations (`TimedAlloc`) from admission through RT execution,
//!    terminal delivery, retirement, connection close, and slot reuse.

include!("part_1.rs");
include!("part_2.rs");
