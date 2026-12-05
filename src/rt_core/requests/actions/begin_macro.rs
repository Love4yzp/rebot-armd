use std::time::Instant;

use super::MacroKind;
use crate::model::HolderLabel;
use crate::rt_core::broker::BootId;
use crate::rt_core::mailbox::MAX_DOF;
use crate::safety::BoundedText;

/// Request descriptor payload for `BeginMacro` (A7). Reserves a parent terminal independently
/// of any subsequent `InstallChild` commands.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeginMacroSpec {
    pub kind: MacroKind,
    pub prepared_boot: BootId,
    /// Original A1 admission `request_id` (`0` = fall back to broker `RequestId`).
    pub admission_request_id: u64,
    pub check_start: bool,
    pub dof: u8,
    pub start: [f32; MAX_DOF],
    pub check_workspace_revision: bool,
    pub calibration_revision: Option<u64>,
    pub poses_revision: Option<u64>,
    pub sequences_revision: Option<u64>,
    pub grasp_setup_revision: Option<u64>,
    pub gripper_calib_revision: Option<u64>,
    pub power_budget_revision: Option<u64>,
    pub macro_deadline: Option<Instant>,
    /// Optional multiview `measurement_ref` expiry deadline checked atomically on `armd-control`
    /// in the same commit step that installs the macro (M1). When `Some`, expiry refuses with
    /// `MEASUREMENT_REF_EXPIRED` and boot/epoch/lease/revision/return-pose drift refuses with
    /// `MEASUREMENT_REF_STALE`.
    pub measurement_ref_expires_at: Option<Instant>,
    pub timeout_code: BoundedText<48>,
    pub orientation_levelled: bool,
    /// Adaptive grasp owner-side invariant: requires all 5 revision checks + start freshness at
    /// `BeginMacro` commit, and restricts J7 `PosForceIntent::Target` permission strictly to
    /// active `GripperMotion` children.
    pub j7_intent_only: bool,
    pub task: HolderLabel,
    pub tag: HolderLabel,
    /// Distinguishes an explicitly empty calibration tag from an absent tag.
    pub tag_present: bool,
}

impl BeginMacroSpec {
    pub fn new(kind: MacroKind, prepared_boot: BootId) -> Self {
        Self {
            kind,
            prepared_boot,
            admission_request_id: 0,
            check_start: false,
            dof: 0,
            start: [0.0; MAX_DOF],
            check_workspace_revision: false,
            calibration_revision: None,
            poses_revision: None,
            sequences_revision: None,
            grasp_setup_revision: None,
            gripper_calib_revision: None,
            power_budget_revision: None,
            macro_deadline: None,
            measurement_ref_expires_at: None,
            timeout_code: BoundedText::empty(),
            orientation_levelled: false,
            j7_intent_only: false,
            task: HolderLabel::default(),
            tag: HolderLabel::default(),
            tag_present: false,
        }
    }

    pub fn with_start(mut self, start: &[f32]) -> Result<Self, &'static str> {
        if start.is_empty() || start.len() > MAX_DOF || start.iter().any(|v| !v.is_finite()) {
            return Err("INVALID_COMMAND");
        }
        self.check_start = true;
        self.dof = start.len() as u8;
        self.start = [0.0; MAX_DOF];
        self.start[..start.len()].copy_from_slice(start);
        Ok(self)
    }
}

/// Atomic owner-side fence for `BeginMacro` carrying a multiview `measurement_ref` (M1).
/// Runs inside `install_begin_macro` (on `armd-control` or under the legacy write lock) in the
/// exact same step that installs the macro: zero allocation, zero external locks.
pub(super) fn check_measurement_ref_fence(
    inner: &crate::SupervisorInner,
    stamp: &super::ActionStamp,
    now: Instant,
    spec: &BeginMacroSpec,
) -> Result<(), super::ActionRefusal> {
    let Some(expires_at) = spec.measurement_ref_expires_at else {
        return Ok(());
    };
    if now > expires_at {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_EXPIRED"));
    }
    if inner.boot_id != stamp.boot || inner.safety.epoch_id() != stamp.admission.estop_epoch {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_STALE"));
    }
    if stamp.admission.lease_gen != 0
        && inner.lease_valid_at(now).map_or(0, |l| l.generation) != stamp.admission.lease_gen
    {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_STALE"));
    }
    if (spec.check_workspace_revision && inner.workspace_revision != stamp.config_revision)
        || spec.calibration_revision.is_some_and(|r| inner.calibration_revision != r)
        || spec.poses_revision.is_some_and(|r| inner.poses.revision != r)
        || spec.grasp_setup_revision.is_some_and(|r| inner.grasp_setup_revision != r)
        || spec.gripper_calib_revision.is_some_and(|r| inner.gripper_calib_revision != r)
        || spec.power_budget_revision.is_some_and(|r| inner.power_budget_revision != r)
    {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_STALE"));
    }
    if spec.check_start {
        let dof = usize::from(spec.dof);
        let arm_dof = inner.config.arm_dof().min(dof);
        let tol = crate::measure_multiview::evidence_store::RETURN_JOINT_TOL_RAD;
        if arm_dof == 0
            || inner.measured_positions.len() < arm_dof
            || (0..arm_dof).any(|i| {
                let m = inner.measured_positions[i];
                let s = spec.start[i];
                !m.is_finite() || !s.is_finite() || (m - s).abs() > tol
            })
        {
            return Err(super::ActionRefusal::new("MEASUREMENT_REF_STALE"));
        }
    }
    Ok(())
}

/// Atomic proof-path fence (`install_begin_macro_with_proof`) for `measurement_ref` expiry and
/// revisions (including `poses_revision`).
pub(super) fn check_measurement_ref_proof(
    inner: &crate::SupervisorInner,
    expected_workspace_revision: Option<u64>,
    now: Instant,
    spec: &BeginMacroSpec,
) -> Result<(), super::ActionRefusal> {
    let Some(expires_at) = spec.measurement_ref_expires_at else {
        return Ok(());
    };
    if now > expires_at {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_EXPIRED"));
    }
    if expected_workspace_revision.is_some_and(|r| spec.check_workspace_revision && inner.workspace_revision != r)
        || spec.calibration_revision.is_some_and(|r| inner.calibration_revision != r)
        || spec.poses_revision.is_some_and(|r| inner.poses.revision != r)
        || spec.grasp_setup_revision.is_some_and(|r| inner.grasp_setup_revision != r)
        || spec.gripper_calib_revision.is_some_and(|r| inner.gripper_calib_revision != r)
        || spec.power_budget_revision.is_some_and(|r| inner.power_budget_revision != r)
    {
        return Err(super::ActionRefusal::new("MEASUREMENT_REF_STALE"));
    }
    Ok(())
}

/// Map `MEASUREMENT_REF_*` commit refusal codes to 422 `ArmError::Detailed` matching preparation.
pub(super) fn map_measurement_refusal(code: &str) -> Option<crate::supervisor::ArmError> {
    let msg = match code {
        "MEASUREMENT_REF_EXPIRED" => "measurement_ref expired before motion admission",
        "MEASUREMENT_REF_STALE" => "arm state, lease, epoch, or configuration changed before motion admission",
        _ => return None,
    };
    let br = crate::grasp_select::BestRefusal {
        candidate_id: None,
        phase: "evidence".into(),
        code: code.into(),
        message: msg.into(),
        value: None,
        bound: None,
    };
    Some(crate::supervisor::ArmError::Detailed {
        status: 422,
        code: code.into(),
        message: msg.into(),
        details: Box::new(serde_json::json!({
            "failing_phase": "evidence",
            "outcome": "infeasible",
            "best_refusal": br.to_json(),
        })),
    })
}

pub(super) fn set_request_metadata(
    inner: &mut crate::SupervisorInner,
    id: u64,
    spec: &BeginMacroSpec,
    legacy_task: Option<String>,
) {
    let task = (!spec.task.is_empty()).then_some(spec.task);
    if inner.rt_executor_owned {
        inner.update_action(id, |action| {
            action.rt_macro_metadata = crate::motion::InlineMacroMetadata {
                task,
                orientation_levelled: spec.orientation_levelled,
            };
        });
    } else {
        let task = legacy_task.or_else(|| task.map(|label| label.as_str().to_owned()));
        if task.is_some() || spec.orientation_levelled {
            inner.update_action(id, |action| {
                action.task = task;
                action.orientation = spec.orientation_levelled.then(|| "levelled".into());
            });
        }
    }
}
