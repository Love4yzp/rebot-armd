//! Owner-side requested-disable operation-key minting, retry advancement, and scope guards (T2 A3).

use std::time::Instant;

use crate::driver::ext::{RequestedDisableContext, RequestedDisableOpKey, RequestedDisablePark};
use crate::driver::DisableKind;

#[allow(unused_imports)] use super::*;
#[allow(unused_imports)] use super::super::*;

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct RequestedDisableOwnerState {
    active: Option<RequestedDisableContext>,
    next_op_seq: u64,
}

impl RequestedDisableOwnerState {
    #[inline] pub(crate) const fn new() -> Self { Self { active: None, next_op_seq: 0 } }
    #[inline] pub(crate) const fn active(&self) -> Option<RequestedDisableContext> { self.active }
    #[inline] pub(crate) fn peek_next_op_seq(&self) -> u64 { self.next_op_seq.wrapping_add(1).max(1) }
    #[inline]
    pub(crate) fn commit_active(&mut self, ctx: RequestedDisableContext) {
        self.next_op_seq = self.next_op_seq.max(ctx.key.op_seq);
        self.active = Some(ctx);
    }
    #[inline] pub(crate) fn clear(&mut self) { self.active = None; }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct RequestedDisableMintSpec {
    pub(crate) owner_generation: u64,
    pub(crate) op_seq: u64,
    pub(crate) owner_epoch: u64,
    pub(crate) lease_gen: Option<u64>,
    pub(crate) stop_gen: Option<u64>,
    pub(crate) park: Option<RequestedDisablePark>,
}

impl RequestedDisableMintSpec {
    #[inline]
    pub(crate) fn mint_at(self, started_at: Instant) -> RequestedDisableContext {
        RequestedDisableContext {
            key: RequestedDisableOpKey { owner_generation: self.owner_generation, op_seq: self.op_seq },
            attempt_id: 1,
            logical_started_at: started_at,
            attempt_started_at: started_at,
            owner_epoch: self.owner_epoch,
            lease_gen: self.lease_gen,
            stop_gen: self.stop_gen,
            park: self.park,
        }
    }

    #[inline]
    pub(crate) fn resolve_for_kind(
        self,
        retry_base: Option<RequestedDisableContext>,
        reuse_active: bool,
        kind: DisableKind,
        drv_now: Instant,
    ) -> Option<RequestedDisableContext> {
        let DisableKind::DisableRequested { started_at } = kind else { return None; };
        if reuse_active {
            if let Some(base) = retry_base {
                let attempt_at = if started_at > base.logical_started_at { started_at } else { drv_now };
                return Some(base.next_retry(attempt_at));
            }
        }
        let mut ctx = self.mint_at(started_at);
        if reuse_active && drv_now > started_at { ctx = ctx.next_retry(drv_now); }
        Some(ctx)
    }
}

pub(crate) struct RequestedDisableContextGuard<'a> { drv: &'a mut dyn crate::driver::ArmDriver }

impl<'a> RequestedDisableContextGuard<'a> {
    #[inline]
    pub(crate) fn install(drv: &'a mut dyn crate::driver::ArmDriver, ctx: Option<RequestedDisableContext>) -> Self {
        drv.tx_mut().set_requested_disable_context(ctx);
        Self { drv }
    }
    #[inline] pub(crate) fn driver_mut(&mut self) -> &mut dyn crate::driver::ArmDriver { self.drv }
}

impl Drop for RequestedDisableContextGuard<'_> {
    #[inline] fn drop(&mut self) { self.drv.tx_mut().set_requested_disable_context(None); }
}

#[inline]
pub(crate) fn with_requested_disable_context<R>(
    drv: &mut dyn crate::driver::ArmDriver,
    ctx: Option<RequestedDisableContext>,
    f: impl FnOnce(&mut dyn crate::driver::ArmDriver) -> R,
) -> R {
    let mut guard = RequestedDisableContextGuard::install(drv, ctx);
    f(guard.driver_mut())
}

impl SupervisorInner {
    #[inline]
    pub(crate) fn active_requested_disable_context(&self) -> Option<RequestedDisableContext> {
        let ctx = self.requested_disable.active()?;
        if ctx.key.owner_generation != self.owner_generation() { return None; }
        let active = matches!(self.active_disable_kind, Some(DisableKind::DisableRequested { .. }))
            || matches!(self.torque_transition, Some(TorqueTransition::Disable { kind: DisableKind::DisableRequested { .. }, .. }));
        active.then_some(ctx)
    }

    #[inline]
    pub(crate) fn active_requested_disable_context_for_kind(&self, kind: Option<DisableKind>) -> Option<RequestedDisableContext> {
        matches!(kind, Some(DisableKind::DisableRequested { .. })).then(|| self.active_requested_disable_context()).flatten()
    }

    #[inline]
    pub(crate) fn requested_disable_mint_spec(&self, lease_gen: Option<u64>, stop_gen: Option<u64>, park: Option<RequestedDisablePark>) -> RequestedDisableMintSpec {
        RequestedDisableMintSpec {
            owner_generation: self.owner_generation(),
            op_seq: self.requested_disable.peek_next_op_seq(),
            owner_epoch: self.safety.epoch_id(),
            lease_gen,
            stop_gen,
            park,
        }
    }
}

#[cfg(test)]
#[path = "requested_disable_ctx_tests.rs"]
mod requested_disable_ctx_tests;
