use super::{PreparedPath, Primitive, MAX_DOF, MAX_PATH_SAMPLES};

/// One plan slot: the primitive, the prepared path a [`Primitive::Prepared`] reads, optional
/// `Copy` prepared motion plan (`PlanSlot::motion`), and (for prepared replays) the exact
/// off-thread fitted & workspace-swept approach quintic.
#[derive(Debug, Clone, PartialEq)]
pub struct PlanSlot {
    pub primitive: Primitive,
    pub path: PreparedPath,
    pub motion: Option<crate::rt_core::requests::motion::PreparedMotionSlot>,
    #[cfg(not(target_arch = "wasm32"))]
    pub replay_approach: Option<crate::replay::PreparedReplayApproach>,
    pub return_cert: Option<crate::chain::ReturnCertificate>,
    pub measured_start: Option<[f32; MAX_DOF]>,
    pub approach_cert: Option<crate::chain::ApproachCertBinding>,
    pub static_restricted: bool,
    pub action_tag: Option<crate::model::HolderLabel>,
    pub pose_approach: Option<crate::motion::InlinePoseApproach>,
    /// `move_relative` `jog: true`: the path action ends without the settle phase.
    pub jog: bool,
}

impl Default for PlanSlot {
    fn default() -> Self { Self::with_path_capacity(MAX_PATH_SAMPLES) }
}

impl PlanSlot {
    pub fn with_path_capacity(n: usize) -> Self {
        Self {
            primitive: Primitive::None, path: PreparedPath::with_capacity(n), motion: None,
            #[cfg(not(target_arch = "wasm32"))]
            replay_approach: None,
            return_cert: None, measured_start: None, approach_cert: None, static_restricted: false, action_tag: None, pose_approach: None, jog: false,
        }
    }

    pub(crate) fn with_action_tag(mut self, tag: Option<&str>) -> Self {
        self.action_tag = tag.map(crate::model::HolderLabel::new);
        self
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn with_pose_approach(mut self, outcome: Option<&crate::backlash::Outcome>) -> Self {
        self.pose_approach = outcome.and_then(crate::motion::InlinePoseApproach::from_outcome);
        self
    }

    pub fn payload_bytes(&self) -> usize { self.path.payload_bytes() }

    pub fn set(&mut self, p: Primitive) {
        self.path.clear();
        self.reset_metadata(p);
    }

    fn reset_metadata(&mut self, p: Primitive) {
        (self.primitive, self.motion, self.action_tag, self.pose_approach) = (p, None, None, None);
        #[cfg(not(target_arch = "wasm32"))]
        { self.replay_approach = None; }
        (self.return_cert, self.measured_start, self.approach_cert, self.static_restricted) = (None, None, None, false);
        self.jog = false;
    }

    pub fn copy_from(&mut self, other: &PlanSlot) -> Result<(), &'static str> {
        self.reset_metadata(Primitive::None);
        self.path.copy_from(&other.path)?;
        (self.primitive, self.motion, self.action_tag, self.pose_approach) =
            (other.primitive, other.motion, other.action_tag, other.pose_approach);
        #[cfg(not(target_arch = "wasm32"))]
        { self.replay_approach = other.replay_approach; }
        (self.return_cert, self.measured_start, self.approach_cert, self.static_restricted) =
            (other.return_cert, other.measured_start, other.approach_cert, other.static_restricted);
        self.jog = other.jog;
        Ok(())
    }
}
