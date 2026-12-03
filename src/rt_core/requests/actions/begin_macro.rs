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
                admission_request_id: spec.admission_request_id,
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
