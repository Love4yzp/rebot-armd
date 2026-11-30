//! Keyed requested-disable context tracking for managed Feetech RT transitions (T2 A3).

use std::time::Instant;

use crate::driver::ext::{RequestedDisableContext, RequestedDisablePark};
use crate::driver::{ArmDriverError, TorqueOutcome};

pub(super) const ERR_CTX_MISSING: &str = "FEETECH_DISABLE_CONTEXT_MISSING";
pub(super) const ERR_CTX_INVALID: &str = "FEETECH_DISABLE_CONTEXT_INVALID";
pub(super) const ERR_CTX_MISMATCH: &str = "FEETECH_DISABLE_CONTEXT_MISMATCH";
pub(super) const ERR_CTX_STALE: &str = "FEETECH_DISABLE_CONTEXT_STALE";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct KeyedTerminal { ctx: RequestedDisableContext, outcome: TorqueOutcome }

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum BeginKeyDecision {
    KeepActive,
    RetryActive { ctx: RequestedDisableContext, extend_deadline_from: Option<Instant> },
    Terminal(TorqueOutcome),
    StartNew(RequestedDisableContext),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum PollKeyDecision { Proceed, Terminal(TorqueOutcome) }

#[derive(Debug, Clone, Copy)]
pub(super) struct RequestedDisableKeyState {
    installed: Option<RequestedDisableContext>,
    max_key: (u64, u64),
    last_ctx: Option<RequestedDisableContext>,
    terminal: Option<KeyedTerminal>,
}

impl RequestedDisableKeyState {
    pub(super) const fn new() -> Self {
        Self { installed: None, max_key: (0, 0), last_ctx: None, terminal: None }
    }
    #[inline] pub(super) fn set_installed(&mut self, ctx: Option<RequestedDisableContext>) { self.installed = ctx; }
    #[inline] pub(super) fn clear_installed(&mut self) { self.installed = None; }
    #[inline] pub(super) fn retire(&mut self) { self.last_ctx = None; self.terminal = None; }

    #[inline]
    pub(super) fn commit_started(&mut self, ctx: RequestedDisableContext) {
        let ord = key_ord(ctx);
        if ord > self.max_key { self.max_key = ord; }
        self.last_ctx = Some(ctx);
        self.terminal = None;
    }

    #[inline]
    pub(super) fn record_terminal(&mut self, ctx: RequestedDisableContext, outcome: TorqueOutcome) {
        let ord = key_ord(ctx);
        if ord >= self.max_key {
            self.max_key = ord;
            self.last_ctx = Some(ctx);
            self.terminal = Some(KeyedTerminal { ctx, outcome });
        }
    }

    #[inline]
    pub(super) fn terminal_outcome_for(&self, ctx: RequestedDisableContext) -> Option<TorqueOutcome> {
        let term = self.terminal?;
        (term.ctx.same_operation(ctx)
            && ((term.outcome == TorqueOutcome::Confirmed && ctx.attempt_id >= term.ctx.attempt_id)
                || (ctx.attempt_id == term.ctx.attempt_id && ctx.attempt_started_at == term.ctx.attempt_started_at)))
            .then_some(term.outcome)
    }

    pub(super) fn require_installed(&self) -> Result<RequestedDisableContext, ArmDriverError> {
        let ctx = self.installed.ok_or(ArmDriverError::ProtocolStatic(ERR_CTX_MISSING))?;
        if !ctx.is_well_formed() { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_INVALID)); }
        Ok(ctx)
    }

    pub(super) fn validate_active_scope(&self, active: RequestedDisableContext) -> Result<(), ArmDriverError> {
        let ctx = self.require_installed()?;
        if ctx == active { return Ok(()); }
        Err(ArmDriverError::ProtocolStatic(
            if key_ord(ctx) < self.max_key || (ctx.key == active.key && ctx.attempt_id < active.attempt_id) {
                ERR_CTX_STALE
            } else {
                ERR_CTX_MISMATCH
            },
        ))
    }

    fn eval_terminal(term: KeyedTerminal, ctx: RequestedDisableContext, allow_retry: bool) -> Result<BeginKeyDecision, ArmDriverError> {
        if term.ctx.key != ctx.key || !ctx.same_operation(term.ctx) {
            return Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH));
        }
        if ctx.attempt_id < term.ctx.attempt_id { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_STALE)); }
        if ctx.attempt_id == term.ctx.attempt_id {
            return if ctx.attempt_started_at == term.ctx.attempt_started_at {
                Ok(BeginKeyDecision::Terminal(term.outcome))
            } else {
                Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH))
            };
        }
        if term.outcome == TorqueOutcome::Confirmed {
            return Ok(BeginKeyDecision::Terminal(TorqueOutcome::Confirmed));
        }
        if allow_retry && ctx.attempt_started_at >= term.ctx.attempt_started_at {
            return Ok(BeginKeyDecision::StartNew(ctx));
        }
        Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH))
    }

    pub(super) fn evaluate_begin(
        &self,
        started_at: Instant,
        park: Option<(Option<u64>, Option<u64>)>,
        auth_lease: Option<u64>,
        active_requested: Option<RequestedDisableContext>,
    ) -> Result<BeginKeyDecision, ArmDriverError> {
        let ctx = self.require_installed()?;
        if !park_matches(ctx, park)
            || (ctx.lease_gen.is_some() && auth_lease.is_some() && ctx.lease_gen != auth_lease)
            || !started_at_matches(ctx, started_at)
        {
            return Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH));
        }
        if let Some(active) = active_requested {
            if ctx.key != active.key {
                return Err(ArmDriverError::ProtocolStatic(
                    if key_ord(ctx) < self.max_key { ERR_CTX_STALE } else { ERR_CTX_MISMATCH },
                ));
            }
            if !ctx.same_operation(active) { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH)); }
            if ctx.attempt_id < active.attempt_id { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_STALE)); }
            if ctx.attempt_id == active.attempt_id {
                return if ctx.attempt_started_at == active.attempt_started_at {
                    Ok(BeginKeyDecision::KeepActive)
                } else {
                    Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH))
                };
            }
            if ctx.attempt_started_at < active.attempt_started_at {
                return Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH));
            }
            let extend = (ctx.attempt_started_at > active.attempt_started_at).then_some(ctx.attempt_started_at);
            return Ok(BeginKeyDecision::RetryActive { ctx, extend_deadline_from: extend });
        }
        let ord = key_ord(ctx);
        if ord < self.max_key { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_STALE)); }
        if ord > self.max_key { return Ok(BeginKeyDecision::StartNew(ctx)); }
        if let Some(term) = self.terminal {
            return Self::eval_terminal(term, ctx, true);
        }
        if let Some(last) = self.last_ctx {
            if last.key == ctx.key && ctx.same_operation(last)
                && ctx.attempt_id > last.attempt_id && ctx.attempt_started_at >= last.attempt_started_at
            {
                return Ok(BeginKeyDecision::StartNew(ctx));
            }
        }
        Err(ArmDriverError::ProtocolStatic(ERR_CTX_STALE))
    }

    pub(super) fn evaluate_poll(&self, active: Option<Option<RequestedDisableContext>>) -> Result<PollKeyDecision, ArmDriverError> {
        match active {
            Some(Some(active_ctx)) => { self.validate_active_scope(active_ctx)?; Ok(PollKeyDecision::Proceed) }
            Some(None) => if self.installed.is_some() { Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH)) } else { Ok(PollKeyDecision::Proceed) },
            None => {
                let Some(ctx) = self.installed else { return Ok(PollKeyDecision::Proceed); };
                if !ctx.is_well_formed() { return Err(ArmDriverError::ProtocolStatic(ERR_CTX_INVALID)); }
                if let Some(term) = self.terminal.filter(|t| t.ctx.key == ctx.key) {
                    return match Self::eval_terminal(term, ctx, false)? {
                        BeginKeyDecision::Terminal(o) => Ok(PollKeyDecision::Terminal(o)),
                        _ => Err(ArmDriverError::ProtocolStatic(ERR_CTX_MISMATCH)),
                    };
                }
                Err(ArmDriverError::ProtocolStatic(if key_ord(ctx) <= self.max_key { ERR_CTX_STALE } else { ERR_CTX_MISMATCH }))
            }
        }
    }
}

#[inline] const fn key_ord(ctx: RequestedDisableContext) -> (u64, u64) { (ctx.key.owner_generation, ctx.key.op_seq) }

#[inline]
fn park_matches(ctx: RequestedDisableContext, park: Option<(Option<u64>, Option<u64>)>) -> bool {
    match (park, ctx.park) {
        (Some((_, sg)), Some(p)) => !p.watchdog && p.expected_stop_gen == sg,
        (None, None) => true,
        (None, Some(RequestedDisablePark { watchdog: true, expected_stop_gen: None, .. })) => true,
        _ => false,
    }
}

#[inline]
fn started_at_matches(ctx: RequestedDisableContext, started_at: Instant) -> bool {
    if ctx.attempt_id == 1 {
        ctx.attempt_started_at == ctx.logical_started_at && started_at == ctx.logical_started_at
    } else {
        started_at == ctx.logical_started_at || started_at == ctx.attempt_started_at
    }
}
