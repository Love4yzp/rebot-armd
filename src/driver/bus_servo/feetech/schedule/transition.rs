use super::*;
const GROUPED_LENGTHS: [u8; 6] = [3, 4, 5, 6, 7, 9];
const RETIREMENT: Duration = Duration::from_millis(150);
const TORQUE_FRESH: Duration = Duration::from_millis(100);
const OWNER_PERIOD: Duration = Duration::from_millis(20);
const TRANSITION_REPLY_OFFSET: Duration = Duration::from_micros(15_500);

#[derive(Clone, Copy)]
struct Pair {
    oldest: Instant,
    latest: Option<Instant>,
}

#[derive(Default)]
pub(in crate::driver::bus_servo::feetech) struct TorqueSweep {
    written_on: Option<ReleaseSchedule>,
    membership: [u8; 6],
    count: usize,
    expected_on: bool,
    fence: TxFence,
    retired: [Option<Instant>; GROUPED_LENGTHS.len()],
    evidence: [Option<Pair>; 6],
}
impl TorqueSweep {
    /// Start a new, owner-authorized attempt without releasing any retired wire shape.
    pub(in crate::driver::bus_servo::feetech) fn begin(
        &mut self,
        written_on: ReleaseSchedule,
        ids: &[u8],
        expected_on: bool,
        fence: TxFence,
    ) {
        self.written_on = None;
        if fence.expected_stop_stamp.is_none() || !fence.check_estop_pending || fence.authority_deadline.is_none() { return; }
        self.fence = fence;
        let Some(members) = self.membership.get_mut(..ids.len()) else {
            return;
        };
        members.copy_from_slice(ids);
        self.count = ids.len();
        self.expected_on = expected_on;
        self.written_on = Some(written_on);
        self.evidence.fill(None);
    }

    pub(in crate::driver::bus_servo::feetech) fn retry_ready(
        &self,
        now: Instant,
        expires: Instant,
    ) -> bool {
        self.written_on.is_some_and(|written| {
            now >= written.scheduled_at + FIRST_PROOF_WAIT + TRANSITION_REPLY_OFFSET
                && now < self.fence.authority_deadline.unwrap_or(expires).min(expires)
                && self.retired[..4].iter().enumerate().all(|(step, at)| {
                    at.is_none_or(|at| now + OWNER_PERIOD * (step as u32 + 1) >= at + RETIREMENT)
                })
        })
    }

    fn planned(&self, index: u64, now: Instant) -> Option<(usize, u8)> {
        let written = self.written_on?;
        let step = usize::try_from(index.checked_sub(written.index)?.checked_sub(1)?).ok()?;
        let length = *GROUPED_LENGTHS.get(step)?;
        if self.retired[step].is_some_and(|at| now.saturating_duration_since(at) < RETIREMENT) {
            return None;
        }
        Some((step, length))
    }

    pub(in crate::driver::bus_servo::feetech) fn read<T: Transport>(
        &mut self,
        mut slot: Slot,
        line: &mut Line<T>,
        sources: &FenceSources<'_>,
    ) -> Option<ReadResult> {
        let fence = &self.fence;
        let ids = &self.membership[..self.count];
        if slot.lane != Lane::Transition || ids.is_empty() {
            return None;
        }
        let (step, length) = self.planned(slot.index, line.clock_now())?;
        let start = step % 2 * 3;
        let end = ids.len().min(start + 3);
        let group = ids.get(start..end)?;
        if group.is_empty() {
            return None;
        }
        slot.cutoff = slot.cutoff.min(slot.scheduled_at + TRANSITION_REPLY_OFFSET);
        if let Some(expires) = fence.authority_deadline {
            slot.cutoff = slot.cutoff.min(expires);
        }
        if !slot.intake(line, sources, fence) {
            return None;
        }
        let before = line.usage().1;
        let result = slot.read(
            line,
            ReadSpec::new(TxClass::TorqueRead, REG_TORQUE_ENABLE, length),
            group,
            slot.cutoff,
            sources,
            fence,
        )?;
        if line.usage().1 != before {
            self.retired[step] = Some(result.tx.started_at);
            let complete = result.complete();
            for (offset, &id) in group.iter().enumerate() {
                let slot = &mut self.evidence[start + offset];
                let good = complete
                    && result.frames.as_slice().iter().any(|frame| {
                        frame.id == id
                            && frame.attributed
                            && !frame.late
                            && frame.params[0] == u8::from(self.expected_on)
                            && frame.error == 0
                    });
                let at = result.tx.started_at;
                *slot = match (*slot, good) {
                    (Some(pair), true)
                        if at > pair.latest.unwrap_or(pair.oldest)
                            && at.saturating_duration_since(pair.latest.unwrap_or(pair.oldest))
                                < TORQUE_FRESH =>
                    {
                        Some(Pair {
                            oldest: pair.latest.unwrap_or(pair.oldest),
                            latest: Some(at),
                        })
                    }
                    (_, true) => Some(Pair {
                        oldest: at,
                        latest: None,
                    }),
                    (_, false) => None,
                };
            }
        }
        Some(result)
    }

    pub(in crate::driver::bus_servo::feetech) fn confirmed(&self, now: Instant, sources: &FenceSources<'_>) -> bool {
        self.written_on.is_some()
            && sources.check(TxClass::TorqueRead, &self.fence, now, false)
            && self.evidence.get(..self.count).is_some_and(|proof| {
                !proof.is_empty()
                    && proof.iter().all(|entry| {
                        entry.is_some_and(|pair| {
                            pair.latest.is_some_and(|latest| latest <= now)
                                && now.saturating_duration_since(pair.oldest) < TORQUE_FRESH
                        })
                    })
            })
    }
}
