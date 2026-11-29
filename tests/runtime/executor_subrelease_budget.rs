//! SG2002 timing simulation and regression tests for executor sub-release wake budget guarding.
//!
//! Verifies:
//! 1. Sub-release wakes (sleep + poll) run only if the release can complete before
//!    `release_deadline - margin` (default `margin = 4 ms` on 50 Hz / 20 ms SG2002 releases,
//!    configurable via `ExecutorConfig::sub_release_margin`, `ReleaseFixture::sub_release_margin`,
//!    and `ARMD_SUB_RELEASE_MARGIN_MS`).
//! 2. At most `MAX_SERVICE_WAKES == 1` sub-release wake runs per release.
//! 3. Stale Step-2 `urgent_wake` is refreshed after Step 5 control/hold TX so already-refreshed
//!    motors never trigger a spurious Window-2 sleep + rest-gate probe pass.
//! 4. Across 20 enable -> hold -> immediate rest-disable cycles and J1 motion with stops:
//!    - max release <= 16 ms;
//!    - 0 skipped releases;
//!    - arm watchdog gap <= 40 ms with 0 expiries (`TIMEOUT = 2000`);
//!    - every transition (FRESHEN, readback, enable confirm, multi-tick rest-disable) completes
//!      within its deadline.
//! 5. Positive control: without the sub-release guard, the exact same SG2002 transition workload
//!    reproduces a > 20 ms release overrun and skipped release.

include!("executor_subrelease_budget_part_1.rs");
include!("executor_subrelease_budget_part_2.rs");
