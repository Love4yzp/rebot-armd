use serde::{Deserialize, Serialize};

/// `ActionStatus::policy_stats`: inferences done (`steps`), steps whose inference + commit
/// took longer than the period (`overruns`), periods without a committed target because the
/// previous inference had not finished (`skipped`), inference time over the last 256 steps,
/// and the run's period.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PolicyStats {
    pub steps: u64,
    pub overruns: u64,
    pub skipped: u64,
    pub infer_us: PolicyInferUs,
    pub period_us: u64,
}

/// Inference time percentiles in microseconds.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(default)]
pub struct PolicyInferUs {
    pub p50: u64,
    pub p99: u64,
    pub max: u64,
}

/// Execution diagnostics for one sub-motion in a macro action (grasp, place).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MacroMotionDiag {
    pub phase: String,
    pub ms: u32,
    pub track_mm: f32,
    pub track_deg: f32,
    pub goal_mm: f32,
    pub goal_deg: f32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contact: Option<bool>,
}

/// For a standalone joint move, store the planner's approach result in the owner and publish it
/// without allocating. The observation and terminal readers expand it into the wire fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(clippy::large_enum_variant)]
pub enum InlinePoseApproach {
    #[cfg(not(target_arch = "wasm32"))]
    SameSide { signs: [i8; crate::rt_core::mailbox::MAX_DOF], len: u8 },
    #[cfg(not(target_arch = "wasm32"))]
    Direct { reason: Option<crate::safety::BoundedText<256>> },
}

#[cfg(not(target_arch = "wasm32"))]
impl InlinePoseApproach {
    pub(crate) fn from_outcome(outcome: &crate::backlash::Outcome) -> Option<Self> {
        match outcome.approach.as_deref()? {
            "direct" => Some(Self::Direct {
                reason: outcome.reason.as_deref().map(crate::safety::BoundedText::new),
            }),
            "same_side" => {
                let source = outcome.signs.as_deref().unwrap_or_default();
                let mut signs = [0; crate::rt_core::mailbox::MAX_DOF];
                let len = source.len().min(signs.len());
                signs[..len].copy_from_slice(&source[..len]);
                Some(Self::SameSide { signs, len: len as u8 })
            }
            _ => None,
        }
    }

    pub(crate) fn attach(action: &mut super::ActionStatus) {
        if let Some(approach) = action.rt_pose_approach.take() {
            match approach {
                Self::SameSide { signs, len } => {
                    action.approach = Some("same_side".into());
                    action.approach_signs = Some(signs[..usize::from(len).min(signs.len())].to_vec());
                }
                Self::Direct { reason } => {
                    action.approach = Some("direct".into());
                    action.approach_reason = reason.map(|text| text.to_string());
                }
            }
        }
    }
}
