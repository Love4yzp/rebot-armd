use crate::model::HolderLabel;
use crate::rt_core::requests::actions::HeldUpdate;

/// Action-local result. Only the fenced parent finish can publish the held object.
pub struct GraspOutcome {
    pub holding: bool,
    pub gap: Option<f32>,
    pub(super) held: HeldUpdate,
}

impl GraspOutcome {
    pub fn new((holding, gap): (bool, Option<f32>), label: &str, setup: &crate::grasp::GraspSetup) -> Self {
        let held = if holding {
            HeldUpdate::Set {
                label: HolderLabel::new(label),
                spill_safe: setup.spill_safe_labels.iter().any(|s| s.eq_ignore_ascii_case(label)),
            }
        } else {
            HeldUpdate::Unchanged
        };
        Self { holding, gap, held }
    }
}
