//! Lets a fixture advance the actual executor one release at a time.

use armd::rt_core::executor::ExecutorClock;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

pub struct ScriptedClock {
    base: Instant,
    state: Mutex<ClockState>,
    cv: Condvar,
}

struct ClockState {
    now_ns: u64,
    limit_ns: u64,
    waiting_for_ns: Option<u64>,
}

impl ScriptedClock {
    pub fn new() -> Arc<Self> {
        Arc::new(Self {
            base: Instant::now(),
            state: Mutex::new(ClockState {
                now_ns: 0,
                limit_ns: 0,
                waiting_for_ns: None,
            }),
            cv: Condvar::new(),
        })
    }

    /// Releases the next tick when the test expects the writer to leave the periodic loop.
    #[allow(dead_code)]
    pub fn advance(&self, period_ns: u64) {
        self.state.lock().unwrap().limit_ns += period_ns;
        self.cv.notify_all();
    }

    /// Move the clock between release boundaries without waking the executor.
    #[allow(dead_code)]
    pub fn elapse_while_parked(&self, elapsed: Duration) {
        let mut state = self.state.lock().unwrap();
        let next = state.waiting_for_ns.expect("executor parked between releases");
        let now = state.now_ns + u64::try_from(elapsed.as_nanos()).unwrap();
        assert!(now < next);
        state.now_ns = now;
    }

    #[allow(dead_code)]
    pub fn run_steps(&self, period_ns: u64, steps: u64) {
        self.run_steps_until(period_ns, steps, || false);
    }

    /// Wait for a release to finish or for its operation to stop the control loop.
    #[allow(dead_code)]
    pub fn run_steps_until(&self, period_ns: u64, steps: u64, finished: impl Fn() -> bool) {
        let mut s = self.state.lock().unwrap();
        let target = s.limit_ns + period_ns * steps;
        s.limit_ns = target;
        self.wait_for_park(s, target + period_ns, Duration::from_secs(5), finished);
    }

    /// Grant the entire release, including intra-release transition wakeups.
    #[allow(dead_code)]
    pub fn run_full_releases(&self, period_ns: u64, steps: u64) {
        self.run_full_releases_until(period_ns, steps, || false);
    }

    #[allow(dead_code)]
    pub fn run_full_releases_until(
        &self,
        period_ns: u64,
        steps: u64,
        finished: impl Fn() -> bool,
    ) {
        let mut s = self.state.lock().unwrap();
        let next = (s.limit_ns / period_ns + steps + 1) * period_ns;
        s.limit_ns = next - 1;
        self.wait_for_park(s, next, Duration::from_secs(5), finished);
    }

    /// Advance up to an absolute deadline, then wait for the next scheduled sleep.
    #[allow(dead_code)]
    pub fn advance_and_park(&self, limit_ns: u64, next_ns: u64, timeout: Duration) {
        let mut s = self.state.lock().unwrap();
        s.limit_ns = s.limit_ns.max(limit_ns);
        self.wait_for_park(s, next_ns, timeout, || false);
    }

    fn wait_for_park(
        &self,
        mut s: std::sync::MutexGuard<'_, ClockState>,
        expect_park: u64,
        timeout: Duration,
        finished: impl Fn() -> bool,
    ) {
        self.cv.notify_all();
        let deadline = Instant::now() + timeout;
        while s.waiting_for_ns != Some(expect_park) && !finished() {
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                let (now, limit, waiting) = (s.now_ns, s.limit_ns, s.waiting_for_ns);
                drop(s); // Cleanup wakes the executor through the same mutex.
                panic!("timed out waiting for park at {expect_park} ns (now={now}, limit={limit}, wait={waiting:?})");
            }
            let (next, _) = self.cv.wait_timeout(s, rem.min(Duration::from_millis(2))).unwrap();
            s = next;
        }
    }
}

impl ExecutorClock for ScriptedClock {
    fn now(&self) -> Instant {
        self.base + Duration::from_nanos(self.state.lock().unwrap().now_ns)
    }

    fn now_ns(&self) -> u64 {
        self.state.lock().unwrap().now_ns
    }

    fn sleep_until_ns(&self, target_ns: u64, stop: &AtomicBool) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.now_ns >= target_ns {
            self.cv.notify_all();
            return false;
        }
        while !stop.load(Ordering::Acquire) && s.now_ns < target_ns && s.limit_ns < target_ns {
            s.waiting_for_ns = Some(target_ns);
            self.cv.notify_all();
            s = self.cv.wait(s).unwrap();
        }
        s.waiting_for_ns = None;
        if !stop.load(Ordering::Acquire) && s.now_ns < target_ns {
            s.now_ns = target_ns;
        }
        self.cv.notify_all();
        true
    }

    fn sleep(&self, dur: Duration, stop: &AtomicBool) {
        if stop.load(Ordering::Acquire) {
            return;
        }
        let mut s = self.state.lock().unwrap();
        s.now_ns = s.now_ns.saturating_add(dur.as_nanos().min(u128::from(u64::MAX)) as u64);
        self.cv.notify_all();
    }

    fn wake(&self) {
        let _g = self.state.lock().unwrap();
        self.cv.notify_all();
    }
}
