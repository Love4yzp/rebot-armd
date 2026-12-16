use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::time::{Duration, Instant};

use crate::model::{CanLinkState, CanObservation};

const MAX_SAMPLE_AGE: Duration = Duration::from_millis(1500);
const LINK_STATES: [CanLinkState; 6] = [
    CanLinkState::ErrorActive, CanLinkState::ErrorWarning, CanLinkState::ErrorPassive,
    CanLinkState::BusOff, CanLinkState::Stopped, CanLinkState::Sleeping,
];
// One word publishes the complete sample to RT: state (3 bits), TX error count
// (17 bits), stall (1 bit), and milliseconds since monitor start (43 bits).
const STALL_BIT: u64 = 1 << 20;
const TIME_SHIFT: u32 = 21;

pub struct CanStallMonitor {
    attempts: AtomicU64,
    backpressure: AtomicU64,
    replies: AtomicU64,
    started: Instant,
    observation: AtomicU64,
}

impl Default for CanStallMonitor {
    fn default() -> Self {
        Self {
            attempts: AtomicU64::new(0),
            backpressure: AtomicU64::new(0),
            replies: AtomicU64::new(0),
            started: Instant::now(),
            observation: AtomicU64::new(0),
        }
    }
}

impl CanStallMonitor {
    pub(crate) fn record_attempt(&self, backpressure: bool) {
        self.attempts.fetch_add(1, Relaxed);
        if backpressure {
            self.backpressure.fetch_add(1, Relaxed);
        }
    }

    pub(crate) fn record_reply(&self) {
        self.replies.fetch_add(1, Relaxed);
    }

    pub(crate) fn observation(&self) -> Option<CanObservation> {
        self.observation_at(Instant::now())
    }

    fn observation_at(&self, now: Instant) -> Option<CanObservation> {
        let packed = self.observation.load(Relaxed);
        let sampled_ms = (packed >> TIME_SHIFT).checked_sub(1)?;
        if now.saturating_duration_since(self.started).as_millis().saturating_sub(u128::from(sampled_ms))
            > MAX_SAMPLE_AGE.as_millis()
        {
            return None;
        }
        Some(CanObservation {
            state: LINK_STATES.get((packed as usize & 7).wrapping_sub(1)).copied(),
            tx_error_counter: ((packed >> 3) & 0x1ffff).checked_sub(1).map(|count| count as u16),
            suspected_tx_stall: packed & STALL_BIT != 0,
        })
    }

    #[cfg(any(target_os = "linux", test))]
    fn publish(&self, at: Instant, observation: CanObservation) {
        let state = LINK_STATES.iter().position(|state| Some(*state) == observation.state)
            .map_or(0, |idx| idx as u64 + 1);
        let error = observation.tx_error_counter.map_or(0, |count| u64::from(count) + 1);
        let stall = u64::from(observation.suspected_tx_stall) * STALL_BIT;
        let sampled_ms = at.saturating_duration_since(self.started).as_millis() as u64;
        self.observation.store(((sampled_ms + 1) << TIME_SHIFT) | stall | (error << 3) | state, Relaxed);
    }

    #[cfg(target_os = "linux")]
    pub(super) fn start(iface: String) -> std::sync::Arc<Self> {
        let monitor = std::sync::Arc::new(Self::default());
        let weak = std::sync::Arc::downgrade(&monitor);
        let result = std::thread::Builder::new().name("can-link-stats".into()).spawn(move || {
            let mut windows = Windows::default();
            let packets_path = format!("/sys/class/net/{iface}/statistics/tx_packets");
            while let Some(monitor) = weak.upgrade() {
                let link = read_link(&iface).unwrap_or_default();
                let packets = std::fs::read_to_string(&packets_path).ok().and_then(|s| s.trim().parse().ok());
                windows.sample(&monitor, Instant::now(), packets, parse_link(&link));
                drop(monitor);
                std::thread::sleep(Duration::from_secs(1));
            }
        });
        if let Err(err) = result {
            tracing::warn!(%err, "Could not start CAN link statistics sampler");
        }
        monitor
    }
}

/// `ip -details link show dev <iface>` without the operator credentials armd keeps in its own
/// environment (K92 passes the configured PIN as ARMD_OPERATOR_PIN).
#[cfg(target_os = "linux")]
fn ip_link_command(iface: &str) -> std::process::Command {
    let mut cmd = std::process::Command::new("ip");
    cmd.args(["-details", "link", "show", "dev", iface]);
    for key in crate::auth::OPERATOR_SECRET_ENV {
        cmd.env_remove(key);
    }
    cmd
}

#[cfg(target_os = "linux")]
fn read_link(iface: &str) -> Option<String> {
    use std::process::Stdio;
    let mut child = ip_link_command(iface)
        .stdout(Stdio::piped()).stderr(Stdio::null()).spawn().ok()?;
    let deadline = Instant::now() + Duration::from_millis(200);
    while matches!(child.try_wait(), Ok(None)) && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(5));
    }
    if !matches!(child.try_wait(), Ok(Some(status)) if status.success()) {
        let _ = child.kill();
        let _ = child.wait();
        return None;
    }
    String::from_utf8(child.wait_with_output().ok()?.stdout).ok()
}

#[cfg(any(target_os = "linux", test))]
fn parse_link(details: &str) -> CanObservation {
    let mut words = details.lines().map(str::split_whitespace).find_map(|mut words| {
        (words.next() == Some("can")).then_some(words)
    }).into_iter().flatten();
    let state = words.by_ref().skip_while(|word| *word != "state").nth(1)
        .and_then(crate::model::CanLinkState::parse);
    let tx_error_counter = words.by_ref().skip_while(|word| *word != "(berr-counter").nth(1)
        .filter(|word| *word == "tx").and_then(|_| words.next()).and_then(|word| word.parse().ok());
    CanObservation { state, tx_error_counter, suspected_tx_stall: false }
}

#[cfg(any(target_os = "linux", test))]
#[derive(Default)]
pub(crate) struct Windows {
    previous: Option<(Instant, u64, u64, u64, u64)>,
    consecutive: u8,
}

#[cfg(any(target_os = "linux", test))]
impl Windows {
    pub(crate) fn sample(&mut self, monitor: &CanStallMonitor, at: Instant, packets: Option<u64>, mut link: CanObservation) {
        let current = packets.map(|packets| (at, packets, monitor.attempts.load(Relaxed),
            monitor.backpressure.load(Relaxed), monitor.replies.load(Relaxed)));
        let stalled = current.zip(self.previous).is_some_and(|((at, tx, attempts, blocked, replies), old)| {
            at.duration_since(old.0) <= MAX_SAMPLE_AGE && tx == old.1 && attempts != old.2
                && blocked.wrapping_sub(old.3) >= 2 && replies == old.4
        });
        self.previous = current;
        self.consecutive = if stalled { self.consecutive.saturating_add(1) } else { 0 };
        link.suspected_tx_stall = self.consecutive >= 2;
        monitor.publish(at, link);
    }
}

#[cfg(test)]
#[test]
fn can_stall_parses_linux_link_details() {
    let link = parse_link("can <FD> state ERROR-ACTIVE (berr-counter tx 256 rx 0) restart-ms 100");
    assert_eq!(link.state, Some(crate::model::CanLinkState::ErrorActive));
    assert_eq!(link.tx_error_counter, Some(256));
    assert_eq!(parse_link("can state BUS-OFF restart-ms 100").tx_error_counter, None);
    assert_eq!(parse_link("link/can").state, None);
}


#[cfg(test)]
#[test]
fn can_stall_expires_samples_and_restarts_windows_after_a_gap() {
    let monitor = CanStallMonitor::default();
    let mut windows = Windows::default();
    let at = monitor.started;
    let link = parse_link("can state ERROR-ACTIVE (berr-counter tx 256 rx 0)");
    windows.sample(&monitor, at, Some(9), link);
    for second in [1, 2, 4, 5, 6] {
        let now = at + Duration::from_secs(second);
        if second == 4 {
            assert_eq!(monitor.observation_at(now), None);
        }
        monitor.record_attempt(true);
        monitor.record_attempt(true);
        windows.sample(&monitor, now, Some(9), link);
        assert_eq!(monitor.observation_at(now), Some(CanObservation {
            suspected_tx_stall: matches!(second, 2 | 6), ..link
        }));
    }
}

#[cfg(all(test, target_os = "linux"))]
mod ip_env_tests {
    #[test]
    fn ip_link_command_drops_operator_credentials() {
        let cmd = super::ip_link_command("can0");
        let removed: Vec<_> = cmd.get_envs().filter(|(_, v)| v.is_none()).map(|(k, _)| k.to_owned()).collect();
        for key in crate::auth::OPERATOR_SECRET_ENV {
            assert!(removed.iter().any(|k| k == key), "{key} must be removed from the ip child environment");
        }
    }
}
