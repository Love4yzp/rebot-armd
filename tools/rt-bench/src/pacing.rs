use std::time::{Duration, Instant};

fn future_deadline(deadline: Instant, now: Instant, period: Duration) -> Instant {
    let Some(late) = now.checked_duration_since(deadline) else {
        return deadline;
    };
    // Skip missed releases and preserve the original period grid. The remainder
    // fits in Duration because it is strictly smaller than the configured period.
    let until = period.as_nanos() - late.as_nanos() % period.as_nanos();
    now + Duration::new(
        (until / 1_000_000_000) as u64,
        (until % 1_000_000_000) as u32,
    )
}

pub(super) fn pace_next(next_release: &mut Instant, period: Duration) -> f64 {
    let now = Instant::now();
    let scheduled = *next_release;
    let deadline = future_deadline(scheduled, now, period);
    std::thread::sleep(deadline - now);
    let woke = Instant::now();
    *next_release = deadline + period;
    // Include skipped periods in the delay from the original scheduled release.
    woke.saturating_duration_since(scheduled).as_secs_f64() * 1e6
}

#[cfg(target_os = "linux")]
pub(super) struct ReleasePriority(libc::sched_attr);

#[cfg(target_os = "linux")]
impl ReleasePriority {
    fn normal() -> libc::sched_attr {
        // sched_getattr avoids the sched_getscheduler syscall used by musl's
        // pthread_getschedparam, which returns ENOSYS on the target device.
        let mut saved: libc::sched_attr = unsafe { std::mem::zeroed() };
        let size = std::mem::size_of::<libc::sched_attr>() as libc::c_uint;
        // SAFETY: PID 0 is the calling thread. saved points to a writable kernel
        // sched_attr buffer of the size supplied to the syscall.
        let rc = unsafe { libc::syscall(libc::SYS_sched_getattr, 0, &mut saved, size, 0) };
        if rc != 0 {
            panic!(
                "read benchmark thread scheduler: {}",
                std::io::Error::last_os_error()
            );
        }
        assert_eq!(
            saved.sched_policy,
            libc::SCHED_OTHER as u32,
            "start rt-bench at normal priority so setup and warmup run outside FIFO"
        );
        // The kernel may report a larger supported struct than our local prefix.
        saved.size = size;
        saved
    }

    pub(super) fn require_normal() {
        Self::normal();
    }

    pub(super) fn raise() -> Self {
        let saved = Self::normal();
        let mut fifo: libc::sched_param = unsafe { std::mem::zeroed() };
        fifo.sched_priority = 79;
        // SAFETY: PID 0 is the calling thread and fifo is initialized.
        if unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &fifo) } != 0 {
            panic!(
                "enable FIFO for benchmark samples: {}",
                std::io::Error::last_os_error()
            );
        }
        Self(saved)
    }
}

#[cfg(target_os = "linux")]
impl Drop for ReleasePriority {
    fn drop(&mut self) {
        // SAFETY: PID 0 is the calling thread and the saved attributes have the
        // layout and size used for sched_getattr on this same thread.
        let rc = unsafe { libc::syscall(libc::SYS_sched_setattr, 0, &self.0, 0) };
        if rc != 0 {
            eprintln!(
                "restore benchmark thread scheduler: {}",
                std::io::Error::last_os_error()
            );
            std::process::exit(1);
        }
    }
}

#[cfg(not(target_os = "linux"))]
pub(super) struct ReleasePriority;

#[cfg(not(target_os = "linux"))]
impl ReleasePriority {
    pub(super) fn require_normal() {
        panic!("--rt-fifo requires Linux");
    }

    pub(super) fn raise() -> Self {
        Self::require_normal();
        unreachable!()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pacing_keeps_the_phase_and_waits_after_overrun() {
        let deadline = Instant::now() + Duration::from_millis(20);
        let period = Duration::from_millis(20);
        assert_eq!(
            future_deadline(deadline, deadline - period, period),
            deadline
        );
        assert_eq!(
            future_deadline(deadline, deadline, period),
            deadline + period
        );
        assert_eq!(
            future_deadline(deadline, deadline + Duration::from_millis(55), period),
            deadline + Duration::from_millis(60)
        );
    }
}
