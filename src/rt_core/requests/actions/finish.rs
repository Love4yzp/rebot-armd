//! Owner-side macro finish admission and calibration commit authority.

use super::*;

/// **7. ONE owner-side install for `FinishMacro` (A7)**.
///
/// Stop/finish operation (never starts actuator motion, so exempt from A1 motion-start
/// consumption while strictly enforcing authority, finish submission deadline, and live
/// parent identity).
///
/// - Checks authority (`arm`, `boot`, finish submission `deadline`, `stop`, `epoch`, `lease`,
///   `parent_generation`, `ClosedConnections`/`ClosedBitset`).
/// - Refuses delayed/duplicate finishes from replaced/ended parents with `PARENT_REPLACED`
///   before ANY mutation to motion, `held`, or `last_action`.
/// - Normal finish (`FinishState::Done`): enforces physical quiescence — refuses `MOTION_BUSY`
///   if any child trajectory, settle, or deferred TX completion is still active; applies
///   optional `held` update only after passing the gate.
/// - Forced finish (`FinishState::Failed | Cancelled`): quiesces active child motion
///   (preserving gripper measured-position hold!); when a child was actively moving/settling
///   under a physical driver on RT, defers final terminal commit through `pending_deferred_done`
///   (`DeferredCompletionTarget::MacroFinish`) until Step 5's replacement hold output is accepted.
pub fn install_finish_macro(
    inner: &mut SupervisorInner,
    stamp: &ActionStamp,
    ctx: &OwnerCheckCtx,
    spec: &FinishMacroSpec,
    legacy_message: Option<String>,
) -> Result<ActionId, ActionRefusal> {
    let is_stop_finish = spec.state != FinishState::Done;
    check_action_authority_ex(
        inner,
        stamp,
        ctx,
        spec.check_workspace_revision && !is_stop_finish,
        false,
        is_stop_finish,
    )?;
    let id = spec.parent.0;
    let Some(run) = inner
        .macro_run
        .as_ref()
        .filter(|m| id != 0 && id == stamp.parent_generation && m.id == id && inner.macro_alive(id))
    else {
        return Err(ActionRefusal::new("PARENT_REPLACED"));
    };
    check_macro_parent_authority(run, stamp)?;
    // Enforce parent whole-macro deadline precedence before allowing Done completion.
    if spec.state == FinishState::Done && run.deadline.is_some_and(|d| ctx.now > d) {
        return Err(ActionRefusal::new("DEADLINE_EXPIRED"));
    }
    let child_active = inner.macro_child_running(id);
    if spec.state == FinishState::Done && child_active {
        return Err(ActionRefusal::new("MOTION_BUSY"));
    }
    if spec.state == FinishState::Done {
        inner.validate_executor_calibration_finish(run).map_err(ActionRefusal::new)?;
        if let Some(cal) = inner.macro_run.as_mut().and_then(|run| run.calibration.as_mut()) {
            if spec.held != HeldUpdate::Unchanged {
                return Err(ActionRefusal::new("INVALID_COMMAND"));
            }
            cal.finish = Some((*stamp, spec.check_workspace_revision));
        }
    }
    let code_opt = (!spec.code.is_empty()).then_some(spec.code.as_str());
    let clear_held = match spec.state {
        FinishState::Done => matches!(spec.held, HeldUpdate::Clear),
        FinishState::Failed | FinishState::Cancelled => {
            spec.held == HeldUpdate::Clear || spec.holding == Some(false)
        }
    };
    if spec.state == FinishState::Done {
        if let HeldUpdate::Set { label, spill_safe } = spec.held {
            if !inner.rt_executor_owned {
                inner.held = Some(HeldObject {
                    label: label.as_str().to_owned(),
                    spill_safe,
                });
            } else {
                inner.set_held_rt(label, spill_safe);
            }
        }
    }
    inner
        .enter_macro_finish_rt(
            id,
            spec.state.as_str(),
            code_opt,
            spec.message,
            legacy_message,
            spec.holding,
            spec.gripper_gap_rad,
            clear_held,
        )
        .map_err(ActionRefusal::new)?;
    Ok(ActionId(id))
}

pub(crate) fn recheck_calibration_finish(
    inner: &SupervisorInner,
    stamp: &ActionStamp,
    check_workspace: bool,
) -> Result<(), &'static str> {
    if crate::rt_core::safe_hold::mutations_fenced(&inner.internal_fault_lane) {
        return Err("SAFE_HOLD");
    }
    let ctx = OwnerCheckCtx::for_legacy(inner);
    if inner.estop_request_unapplied() || inner.e_stop_latched.load(Ordering::SeqCst) {
        return Err("ESTOP_ACTIVE");
    }
    if inner.urgent_stop_unapplied() {
        return Err("STOPPED");
    }
    if stamp.admission.lease_gen != 0
        && stamp.admission.lease_gen <= inner.effective_fenced_lease_generation()
    {
        return Err("LEASE_LOST");
    }
    if inner.macro_run.as_ref().and_then(|run| run.deadline).is_some_and(|deadline| ctx.now > deadline) {
        return Err("DEADLINE_EXPIRED");
    }
    check_action_authority_ex(inner, stamp, &ctx, check_workspace, false, false)
        .map_err(|err| err.code)
}
