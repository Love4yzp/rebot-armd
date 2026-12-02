use crate::model::{IsolatedAxisRecord, PositionInhibitRecord};

use super::StatePublisher;

/// Preallocated per-slot spares reused across `None <-> Some(...)` action message and policy
/// observation transitions so RT publication never allocates or drops heap storage.
#[derive(Debug, Default)]
pub struct ObservationSpares {
    pub action_msg: String,
    pub prev_action_msg: String,
    pub action_durability_warning: String,
    pub prev_action_durability_warning: String,
    #[cfg(feature = "policy-runtime")]
    pub policy_obs: Option<crate::model::PolicyObservation>,
    #[cfg(feature = "policy-runtime")]
    pub policy_shadow_vec: Vec<f32>,
}

impl ObservationSpares {
    pub fn preallocated() -> Self {
        Self {
            action_msg: String::with_capacity(256),
            prev_action_msg: String::with_capacity(256),
            action_durability_warning: String::with_capacity(256),
            prev_action_durability_warning: String::with_capacity(256),
            #[cfg(feature = "policy-runtime")]
            policy_obs: Some(crate::model::PolicyObservation::preallocated_rt()),
            #[cfg(feature = "policy-runtime")]
            policy_shadow_vec: Vec::with_capacity(super::super::mailbox::MAX_DOF),
        }
    }
}

/// Heap storage reserved once per publication slot and moved in and out of its optional fields.
#[derive(Debug)]
pub(crate) struct AxisObservationSpares {
    pub(crate) inhibits: Vec<PositionInhibitRecord>,
    pub(crate) isolated: Vec<IsolatedAxisRecord>,
}

impl AxisObservationSpares {
    pub(super) fn new(capacity: usize) -> Self {
        Self {
            inhibits: Vec::with_capacity(capacity),
            isolated: Vec::with_capacity(capacity),
        }
    }
}

impl StatePublisher {
    pub(crate) fn take_back_axis_spares(&mut self) -> AxisObservationSpares {
        std::mem::replace(&mut self.producer.back_mut().axis_spares, AxisObservationSpares::new(0))
    }

    pub(crate) fn restore_back_axis_spares(&mut self, spares: AxisObservationSpares) {
        self.producer.back_mut().axis_spares = spares;
    }

    /// Moves the preallocated string spares out of the back slot (0 alloc).
    pub fn take_back_spares(&mut self) -> ObservationSpares {
        std::mem::take(&mut self.producer.back_mut().spares)
    }

    /// Returns the string spares to the back slot before publishing (0 alloc, 0 drop).
    pub fn restore_back_spares(&mut self, mut spares: ObservationSpares) {
        let slot = self.producer.back_mut();
        if spares.action_msg.capacity() > slot.spares.action_msg.capacity() {
            slot.spares.action_msg = std::mem::take(&mut spares.action_msg);
        }
        if spares.prev_action_msg.capacity() > slot.spares.prev_action_msg.capacity() {
            slot.spares.prev_action_msg = std::mem::take(&mut spares.prev_action_msg);
        }
        if spares.action_durability_warning.capacity()
            > slot.spares.action_durability_warning.capacity()
        {
            slot.spares.action_durability_warning =
                std::mem::take(&mut spares.action_durability_warning);
        }
        if spares.prev_action_durability_warning.capacity()
            > slot.spares.prev_action_durability_warning.capacity()
        {
            slot.spares.prev_action_durability_warning =
                std::mem::take(&mut spares.prev_action_durability_warning);
        }
        #[cfg(feature = "policy-runtime")]
        {
            if spares.policy_obs.is_some() && slot.spares.policy_obs.is_none() {
                slot.spares.policy_obs = spares.policy_obs.take();
            }
            if spares.policy_shadow_vec.capacity() > slot.spares.policy_shadow_vec.capacity() {
                slot.spares.policy_shadow_vec = std::mem::take(&mut spares.policy_shadow_vec);
            }
        }
    }
}
