//! Bisection accounting shared by the linear sweep implementations.

pub const BASE_SWEEP_FK_CAP: usize = 16;
pub const KEEPOUT_SWEEP_FK_CAP: usize = 64;

/// Fixed for an explicit caller budget. A production sweep instead has a shared
/// allowance and may draw from the existing reserve only when braking.
pub(crate) struct SweepBudget {
    low_cap: usize,
    high_cap: usize,
    shared_used: usize,
    reserve_remaining: usize,
    remaining: usize,
    charged: usize,
}

impl SweepBudget {
    pub(crate) fn fixed(remaining: usize, cap: usize) -> Self {
        Self {
            low_cap: cap,
            high_cap: cap,
            shared_used: 0,
            reserve_remaining: 0,
            remaining,
            charged: 0,
        }
    }

    pub(crate) fn release(shared_used: usize, reserve: usize, low_cap: usize) -> Self {
        Self {
            low_cap,
            high_cap: KEEPOUT_SWEEP_FK_CAP,
            shared_used,
            reserve_remaining: reserve,
            remaining: KEEPOUT_SWEEP_FK_CAP,
            charged: 0,
        }
    }

    pub(crate) fn charged(&self) -> usize {
        self.charged
    }

    pub(crate) fn reserve_remaining(&self) -> usize {
        self.reserve_remaining
    }

    pub(crate) fn needs_keepout_witness(&self) -> bool {
        self.low_cap < self.high_cap && self.shared_used >= self.low_cap
    }

    pub(crate) fn cap(&self, keepout_unresolved: bool) -> usize {
        if keepout_unresolved { self.high_cap } else { self.low_cap }
    }

    pub(crate) fn charge(&mut self, keepout_unresolved: bool) -> bool {
        if self.remaining == 0 {
            return false;
        }
        let cap = self.cap(keepout_unresolved);
        if self.low_cap == self.high_cap || self.shared_used < cap {
            self.shared_used += 1;
        } else if self.reserve_remaining > 0 && self.charged < cap {
            self.reserve_remaining -= 1;
        } else {
            return false;
        }
        self.charged += 1;
        self.remaining -= 1;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ordinary_exhaustion_can_use_only_the_braking_reserve() {
        let mut no_braking = SweepBudget::release(BASE_SWEEP_FK_CAP, 0, BASE_SWEEP_FK_CAP);
        assert!(no_braking.needs_keepout_witness());
        assert!(!no_braking.charge(false));
        assert!(no_braking.charge(true));
        assert!(!no_braking.charge(false), "box authority must not carry into the next interval");

        let mut braking = SweepBudget::release(BASE_SWEEP_FK_CAP, 7, BASE_SWEEP_FK_CAP);
        for _ in 0..7 {
            assert!(braking.charge(false));
        }
        assert_eq!(braking.reserve_remaining(), 0);
        assert!(!braking.charge(false));
        assert!(braking.charge(true), "reserve charges must not reduce shared keep-out capacity");
        assert_eq!(braking.charged(), 8);
    }

    #[test]
    fn shared_charges_obey_the_keepout_ceiling_and_fixed_callers_stay_fixed() {
        let mut release = SweepBudget::release(BASE_SWEEP_FK_CAP - 1, 6, BASE_SWEEP_FK_CAP);
        assert!(!release.needs_keepout_witness());
        assert!(release.charge(false));
        assert!(release.needs_keepout_witness());
        for _ in BASE_SWEEP_FK_CAP..KEEPOUT_SWEEP_FK_CAP {
            assert!(release.charge(true));
        }
        for _ in 0..6 {
            assert!(release.charge(true));
        }
        assert!(release.needs_keepout_witness());
        assert_eq!(release.cap(true), KEEPOUT_SWEEP_FK_CAP);
        assert!(!release.charge(true));
        assert!(!release.charge(false));
        assert_eq!(release.charged(), 55);

        let mut fixed = SweepBudget::fixed(1, 3);
        assert!(!fixed.needs_keepout_witness());
        assert!(fixed.charge(false));
        assert!(!fixed.charge(true));
        assert_eq!(fixed.cap(true), 3);
        assert_eq!(fixed.charged(), 1);
    }
}
