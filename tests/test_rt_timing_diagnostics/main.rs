//! Stage 3 PR Q1: timing diagnostics in `GET /api/v1/diagnostics/tick` and `analyze.py` tests.
//!
//! Verifies:
//! 1. Exact raw-ns boundary classification (`> 1 ms`, `> 5 ms`, `> 10 ms`), `TickStats` fallback,
//!    and `WakeLatenessGuard` unwind safety.
//! 2. Real HTTP `GET /api/v1/diagnostics/tick` under a scripted clock with injected wake lateness
//!    and skips for BOTH owners:
//!    - Legacy owner (`run_periodic_with_clock` + `attach_legacy_loop_stats`)
//!    - Executor owner (`start_executor_with_hooks` with `alloc_timing = true`, proving 0 heap ops
//!      on `armd-control` and verifying `diag_dropped > 0` while cumulative counters stay exact).
//! 3. `scripts/rt_qual/analyze.py` consumes the real Q1 fields, omits closed gaps, handles
//!    `diag_dropped > 0` as `INCOMPLETE` (or `FAIL` on an observed breach), and preserves full
//!    backward compatibility with older JSON lacking Q1 fields.

include!("part_1.rs");
include!("part_2.rs");
include!("part_3.rs");
include!("part_4.rs");
