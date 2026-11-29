use armd::rt_core::executor::ExecutorClock;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// Pace the real executor thread for the WebSocket exchange, but advance the control
/// clock to the scheduled wake even when the OS wakes the thread late.
pub struct PacedClock {
    base: Instant,
    ns: AtomicU64,
}

impl PacedClock {
    pub fn new() -> Self {
        Self {
            base: Instant::now(),
            ns: AtomicU64::new(0),
        }
    }
}

impl ExecutorClock for PacedClock {
    fn now(&self) -> Instant {
        self.base + Duration::from_nanos(self.now_ns())
    }

    fn now_ns(&self) -> u64 {
        self.ns.load(Ordering::Relaxed)
    }

    fn sleep_until_ns(&self, target: u64, stop: &AtomicBool) -> bool {
        let now = self.now_ns();
        if target <= now || stop.load(Ordering::Acquire) {
            return false;
        }
        self.sleep(Duration::from_nanos(target - now), stop);
        true
    }

    fn sleep(&self, duration: Duration, stop: &AtomicBool) {
        if !stop.load(Ordering::Acquire) {
            std::thread::sleep(duration);
            self.ns
                .fetch_add(duration.as_nanos() as u64, Ordering::Relaxed);
        }
    }
}
