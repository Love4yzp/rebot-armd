use std::time::{Duration, Instant};

/// Default hardware feedback freshness bound (250 ms).
pub const FEEDBACK_MAX_AGE: Duration = Duration::from_millis(250);

#[inline]
pub(crate) fn age(at: Option<Instant>, since: impl FnOnce(Instant) -> Duration) -> Option<Duration> {
    at.map(since)
}

#[inline]
pub(crate) fn whole_ms(age: Duration) -> u64 {
    age.as_millis().min(u64::MAX as u128) as u64
}

pub(crate) fn all_within(
    times: &[Option<Instant>],
    dof: usize,
    limit: Duration,
    since: impl Fn(Instant) -> Duration,
) -> bool {
    times.len() == dof && times.iter().all(|&at| age(at, &since).is_some_and(|a| a <= limit))
}
