//! Bisection accounting shared by the linear sweep implementations.

use super::workspace_certificate::RtCertBudget;

pub const BASE_SWEEP_FK_CAP: usize = 16;
pub const KEEPOUT_SWEEP_FK_CAP: usize = 64;

/// Shared bisection FK cap per release when no active interval needs a keep-out check.
pub const RELEASE_SWEEP_FK_CAP: usize = BASE_SWEEP_FK_CAP;

/// Per-revision RT workspace caps derived from `(total_slots, arm_dof)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtWorkspaceCaps {
    pub total_slots: usize,
    pub arm_dof: usize,
    /// One live-bridge certificate cell at install, regardless of workspace size.
    pub bridge_cells: usize,
    /// Zero certificate cells for lead and servo, which use the legacy sweep.
    pub lead_cert_cells: usize,
    /// Zero certificate cells for braking fallback, which uses the legacy sweep.
    pub fallback_cert_cells: usize,
    /// Shared bisection FK cap without an unresolved keep-out slot.
    pub parity_sweep_fks: usize,
    /// The parity budget available to servo or lead without an unresolved keep-out slot.
    pub lead_sweep_fks: usize,
    /// Additional bisections reserved for braking when lead uses the shared pool.
    pub fallback_sweep_fks: usize,
}

impl Default for RtWorkspaceCaps {
    fn default() -> Self {
        Self::derive(135, 6)
    }
}

impl RtWorkspaceCaps {
    #[inline]
    pub const fn bridge_cells_for_slots(_total_slots: usize) -> usize {
        1
    }

    /// Derives all per-release RT workspace caps deterministically from `(total_slots, arm_dof)`.
    pub const fn derive(total_slots: usize, arm_dof: usize) -> Self {
        let dof = if arm_dof == 0 { 1 } else { arm_dof };
        let fallback_sweep_fks = if total_slots <= 119 { 7 } else { 6 };
        Self {
            total_slots,
            arm_dof: dof,
            bridge_cells: Self::bridge_cells_for_slots(total_slots),
            lead_cert_cells: 0,
            fallback_cert_cells: 0,
            parity_sweep_fks: RELEASE_SWEEP_FK_CAP,
            lead_sweep_fks: RELEASE_SWEEP_FK_CAP,
            fallback_sweep_fks,
        }
    }
}

/// Per-release RT workspace budget derived from [`RtWorkspaceCaps`], with a separate
/// install certificate allowance, a shared sweep pool and a braking-only sweep reserve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtReleaseWsBudget {
    pub install: RtCertBudget,
    pub lead: RtCertBudget,
    pub fallback: RtCertBudget,
    pub parity_sweep_fks: u16,
    /// Remaining shared bisections at the keep-out ceiling. The active interval may impose a lower cap.
    pub shared_sweep_rem: u16,
    pub fallback_reserve_rem: u16,
    pub sweep_used: u16,
}

impl Default for RtReleaseWsBudget {
    fn default() -> Self {
        Self::for_caps(RtWorkspaceCaps::default())
    }
}

impl RtReleaseWsBudget {
    pub const fn for_caps(caps: RtWorkspaceCaps) -> Self {
        const fn cap_u16(v: usize) -> u16 {
            if v > u16::MAX as usize { u16::MAX } else { v as u16 }
        }
        Self {
            install: RtCertBudget::for_cells(caps.bridge_cells, caps.total_slots, caps.arm_dof),
            lead: RtCertBudget::for_cells(caps.lead_cert_cells, caps.total_slots, caps.arm_dof),
            fallback: RtCertBudget::for_cells(caps.fallback_cert_cells, caps.total_slots, caps.arm_dof),
            parity_sweep_fks: cap_u16(caps.parity_sweep_fks),
            shared_sweep_rem: KEEPOUT_SWEEP_FK_CAP as u16,
            fallback_reserve_rem: cap_u16(caps.fallback_sweep_fks),
            sweep_used: 0,
        }
    }

    /// A policy commit can lower the braking reserve from 7 to 6 during a release.
    /// Keep prior charges and defer any increase until the next release.
    pub(crate) fn tighten_sweep_caps(&mut self, caps: RtWorkspaceCaps) {
        let reduction = self.parity_sweep_fks.saturating_sub(caps.parity_sweep_fks as u16);
        self.parity_sweep_fks -= reduction;
        let shared_used = KEEPOUT_SWEEP_FK_CAP as u16 - self.shared_sweep_rem;
        let reserve_used = self.sweep_used.saturating_sub(shared_used);
        let reserve_available = (caps.fallback_sweep_fks as u16).saturating_sub(reserve_used);
        self.fallback_reserve_rem = self.fallback_reserve_rem.min(reserve_available);
    }

    #[inline]
    pub const fn total_cells_used(&self) -> usize {
        self.install.cells_used + self.lead.cells_used + self.fallback.cells_used
    }

    #[inline]
    pub const fn total_sweep_used(&self) -> usize {
        self.sweep_used as usize
    }
}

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
        let cap = cap.max(remaining);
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

    #[test]
    fn fixed_budget_reported_cap_matches_allowance_when_caller_exceeds_base_cap() {
        let mut fixed = SweepBudget::fixed(32, BASE_SWEEP_FK_CAP);
        assert_eq!(fixed.cap(false), 32);
        assert_eq!(fixed.cap(true), 32);
        for _ in 0..32 {
            assert!(fixed.charge(false));
        }
        assert!(!fixed.charge(false));
        assert_eq!(fixed.charged(), 32);
    }
}
